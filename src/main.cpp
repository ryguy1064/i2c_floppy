#include <Arduino.h>
#include "ArduinoFDC.h"
#include <stdint.h>
#include "i2cHandler.h"
#include "ArduDOS.h"
#include "ff.h"
#include "sectorSkew.h"

#if 0

byte TxByte = 0x01;
byte RxByte;
// bool RxByteReady = false;
 
void I2C_TxHandler(void)
{
  Wire.write(TxByte);
  Serial.print("T ");
  Serial.print(TxByte, HEX);
  Serial.println();
  TxByte++;
}

void I2C_RxHandler(int numBytes)
{
  Serial.print("R ");
  while(Wire.available()) {  // Read Any Received Data
    RxByte = Wire.read();
    Serial.print(RxByte, HEX);
    Serial.print(' ');
  }
  Serial.println();
}
 
void setup() {
  Serial.begin(115200);
  Wire.begin(0x50); // Initialize I2C (Slave Mode: address=0x50)
  Wire.onReceive(I2C_RxHandler);
  Wire.onRequest(I2C_TxHandler);

  Serial.println("I2C Slave ready");
}

void loop() {
  // Nothing To Be Done Here
}

uint8_t data;

// ISR(TWI_vect)
// {
//   data = 1;
// }

#endif

typedef enum : uint8_t
{
  DISK_STATUS = 0,
  BUFFER
} register_pointer_t;

// Register Pointer (defaults to Disk Status on startup)
register_pointer_t regPointer = DISK_STATUS;

typedef enum : uint8_t
{
  STATUS_OK = 0,
  INVALID_PARAM,
  READ_ERROR,
  WRITE_PROTECTED,
  WRITE_ERROR,
  NOT_READY,
  TIMEOUT
} disk_status_t;

// Disk Status
disk_status_t diskStatus = STATUS_OK;

#define DATA_BUFFER_LENGTH    512
#define SECTOR_BUFFER_LENGTH  (DATA_BUFFER_LENGTH + 4)   // Sector buffer should be set to the expected size of one disk sector + 4 bytes

#define DISK_MOTOR_IDLE_TIMEOUT_MS  4000

// The logical sector skew (SECTOR_SKEW) is set in lib/Helpers/sectorSkew.h

// Read-ahead: after reading a sector, also read the next LBA into a second buffer so that
// a sequential read of it can be answered without waiting for the disk.
#define READ_AHEAD_ENABLE  1

// Background read-ahead (inactive). When 1, the next sector is prefetched while the I2C
// interface is enabled and the SBC is pulling the current sector. ArduinoFDC reads with
// interrupts disabled, so for up to ~25 ms the AVR TWI holds SCL low (clock stretching).
// Only enable this once the SBC's I2C master waits while SCL is held low.
// When 0, the next sector is read back-to-back with the requested one while I2C is disabled.
#define READ_AHEAD_BACKGROUND  0

// Rotational debug: after each disk read, print how many other sector headers passed under
// the head before the requested sector was found. For a read-ahead, 0 means the next sector
// was caught as it arrived; about numSectors-1 means it was missed and the read waited a full
// revolution (a skew between consecutive LBAs would then be needed).
#define ROTATION_DEBUG  0

extern FATFS FatFs;

// Sector and data buffer (currently served to the I2C interface).
// sectorBuffer holds the raw sector (data in sectorBuffer[1..512]); buffer points to the data.
uint8_t *sectorBuffer;
uint8_t *buffer;

#if READ_AHEAD_ENABLE
// Second sector buffer, holding the read-ahead sector
static uint8_t aheadSectorBuffer[SECTOR_BUFFER_LENGTH];
uint8_t *aheadSector;
uint8_t *aheadData;
uint16_t aheadLba;
bool aheadValid = false;

#if READ_AHEAD_BACKGROUND
// LBA waiting to be prefetched in the background
uint16_t prefetchLba;
bool prefetchPending = false;
#endif

// Swap the served buffer with the read-ahead buffer.
// Only call while the I2C interface cannot access the buffers (disabled).
static void swapBuffers()
{
  uint8_t *tmp = sectorBuffer;
  sectorBuffer = aheadSector;
  aheadSector = tmp;

  tmp = buffer;
  buffer = aheadData;
  aheadData = tmp;
}

static inline void invalidateReadAhead()
{
  aheadValid = false;
#if READ_AHEAD_BACKGROUND
  prefetchPending = false;
#endif
}
#endif

// Sector buffer offset (defaults to 0 on startup)
uint16_t bufferOffset = 0;

typedef enum : uint8_t
{
  NOP = 0x00,
  SET_REG_PTR_TO_STATUS = 0x01,
  SET_REG_PTR_TO_BUFFER = 0x02,
  WRITE_BUFFER = 0x03,
  READ_DISK = 0x04,
  WRITE_DISK = 0x05,
  FORMAT_DISK = 0x06,
  MAX_OPCODE
} opcode_t;

bool expectOpcode = true;
opcode_t activeOpcode;
uint8_t paramByteNum = 0;
uint16_t lba = 0;

typedef enum : uint8_t
{
  IDLE = 0,
  PERFORM_READ,
  PERFORM_WRITE,
  PERFORM_FORMAT
} disk_request_t;

volatile disk_request_t diskRequest;

bool i2cRx(uint8_t dataReceived)
{
  // Serial.print(dataReceived, HEX);
  // Serial.print(' ');

  bool sendACK = true;

  // If first byte received, this should be the opcode
  if (expectOpcode)
  {
    // Serial.println(F("OPCODE"));

    activeOpcode = (opcode_t)dataReceived;
    expectOpcode = false;
    paramByteNum = 0;

    // Perform immediate opcode actions
    switch (activeOpcode)
    {
      case SET_REG_PTR_TO_STATUS:
        // Serial.println(F("  SET_REG_PTR_TO_STATUS"));
        regPointer = DISK_STATUS;
        break;

      case SET_REG_PTR_TO_BUFFER:
        // Serial.println(F("  SET_REG_PTR_TO_BUFFER"));
        regPointer = BUFFER;
        bufferOffset = 0;
        break;

      case WRITE_BUFFER:
      case READ_DISK:
      case WRITE_DISK:
      case FORMAT_DISK:
        // Serial.println(F("  NO ACTIONS"));
        // Nothing to do yet
        break;

      default:
        // Unknown opcode: send NACK
        // Serial.println(F("  UNKNOWN"));
        sendACK = false;
        expectOpcode = true;
        break;
    }
  }

  // Subsequent bytes: perform additional opcode actions
  else
  {
    // Serial.print(F("PARAM "));
    // Serial.println(paramByteNum);
    switch (activeOpcode)
    {
      case SET_REG_PTR_TO_STATUS:
      case FORMAT_DISK:
        // No params for this opcode: send NACK
        // Serial.println(F("  SET_REG_PTR_TO_STATUS (ERROR)"));
        sendACK = false;
        break;

      case SET_REG_PTR_TO_BUFFER:
        // Buffer offset was reset to zero during opcode execution.
        // Now just adjust the buffer offset according to param byte number
        // Serial.println(F("  SET_REG_PTR_TO_BUFFER"));
        switch (paramByteNum)
        {
          case 0:
            bufferOffset |= (dataReceived << 8);
            break;
          case 1:
            bufferOffset |= dataReceived;
          default:
            // No more params for this opcode: send NACK
            sendACK = false;
            break;
        }
        break;

      case WRITE_BUFFER:
        // Serial.print(F("  WRITE_BUFFER @ "));
        // Serial.println(bufferOffset);
        buffer[bufferOffset] = dataReceived;
        bufferOffset++;
        if (bufferOffset >= DATA_BUFFER_LENGTH)
        {
          bufferOffset = 0;
        }
        break;

      case READ_DISK:
        // Serial.print(F("  Set LBA for Read Disk "));
        // Serial.println(dataReceived, HEX);

        // Set LBA
        switch (paramByteNum)
        {
          case 0:
            lba = (dataReceived << 8);
            break;
          case 1:
            lba |= dataReceived;
          default:
            // No more params for this opcode: send NACK
            sendACK = false;
            break;
        }
        break;

      case WRITE_DISK:
        // Serial.print(F("  Set LBA for Write Disk "));
        // Serial.println(dataReceived, HEX);

        // Set LBA
        switch (paramByteNum)
        {
          case 0:
            lba = (dataReceived << 8);
            break;
          case 1:
            lba |= dataReceived;
          default:
            // No more params for this opcode: send NACK
            sendACK = false;
            break;
        }
        break;

      default:
        // Nothing to do
        break;
    }

    paramByteNum++;
  }

  return sendACK;
}

void i2cRxComplete()
{
  // Master write completed. Perform requested action.
  // Serial.println('R');

  // Serial.println(F("OPCODE COMPLETE"));

  expectOpcode = true;

  switch (activeOpcode)
  {
    case SET_REG_PTR_TO_STATUS:
    case SET_REG_PTR_TO_BUFFER:
    case WRITE_BUFFER:
    default:
      // No actions
      // Serial.println(F("  NO ACTIONS"));
      break;

    case READ_DISK:
      // Serial.println(F("  READ_DISK"));

      // Indicate to main loop that a Read Disk operation is requested.
      diskRequest = PERFORM_READ;
      bufferOffset = 0;
      regPointer = DISK_STATUS;

      // I2C interface will be disabled while it's busy.
      break;

    case WRITE_DISK:
      // Serial.println(F("  WRITE_DISK"));

      // Indicate to main loop that a Read Disk operation is requested.
      diskRequest = PERFORM_WRITE;
      bufferOffset = 0;
      regPointer = DISK_STATUS;

      // I2C interface will be disabled while it's busy.
      break;

    case FORMAT_DISK:
      // Serial.println(F("  FORMAT_DISK"));

      // Indicate to main loop that a Format Disk operation is requested.
      diskRequest = PERFORM_FORMAT;
      bufferOffset = 0;
      regPointer = DISK_STATUS;

      // I2C interface will be disabled while it's busy.
      break;
  }

}

uint8_t i2cTxDataRequest()
{
  // Request to send data to Master
  uint8_t data;

  // Serial.println(F("SEND"));

  switch (regPointer)
  {
  case DISK_STATUS:
    // Serial.println(F("  DISK_STATUS"));
    data = diskStatus;
    break;

  case BUFFER:
    // Serial.print(F("  BUFFER @ "));
    // Serial.println(bufferOffset);
    data = buffer[bufferOffset];
    bufferOffset++;
    if (bufferOffset >= DATA_BUFFER_LENGTH)
    {
      bufferOffset = 0;
    }
    break;
  }

  return data;
}

// Print the free RAM between the heap/static data and the stack
static void printFreeRam()
{
  extern int __heap_start, *__brkval;
  int v;
  int freeRam = (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
  Serial.print(F("Free RAM: "));
  Serial.println(freeRam);
}

// void errorCheck(FRESULT rc)
// {
//     Serial.print((rc == FR_OK) ? " OK " : " FAIL ");
//     Serial.println(rc);
//     if (rc != FR_OK)
//     {
//         for (;;);
//     }
// }

void setup() {
  // FATFS fatfs;
  // FRESULT rc;

  Serial.begin(115200);
  Serial.println(F("I2C FDC Startup"));

  // Setup buffer pointer (actual sector data is in sectorBuffer[1..512])
  sectorBuffer = &FatFs.win[0];
  buffer = &sectorBuffer[1];
#if READ_AHEAD_ENABLE
  aheadSector = &aheadSectorBuffer[0];
  aheadData = &aheadSector[1];
#endif

  printFreeRam();

  // Initialize ArduinoFDC
  ArduinoFDC.begin(ArduinoFDCClass::DT_3_HD, ArduinoFDCClass::DT_5_DDonHD); // Drive A: 3.5" HD, drive B: 5.25" DD on HD
  ArduinoFDC.selectDrive(0);

  I2CH_attachSlaveRxEvent(i2cRx);
  I2CH_attachSlaveRxComplete(i2cRxComplete);
  I2CH_attachSlaveTxEvent(i2cTxDataRequest);

  I2CH_init();
  I2CH_setAddress(0x60);

  // Timing debug
  pinMode(A2, OUTPUT);
  digitalWrite(A2, LOW);

  // // Test
  // Serial.println("Mount volume");
  // rc = pf_mount(&fatfs);
  // errorCheck(rc);

  // Serial.println("Open file\r");
  // rc = pf_open("VIA.LST");
  // errorCheck(rc);
}

#if 1
// RJW: This mapping matches standard Floppies formatted in Windows
void lbaToTrackSector(uint16_t targetLba, uint8_t *diskTrack, uint8_t *diskSide, uint8_t *diskSector, bool printChs = true)
{
  uint8_t numSectors = ArduinoFDC.numSectors();
  uint8_t numSectorsX2 = numSectors * 2;

  *diskSide = 0;
  *diskTrack = targetLba / numSectorsX2;
  *diskSector = targetLba % numSectorsX2;
  if (*diskSector >= numSectors)
  {
    *diskSide = 1;
    *diskSector -= numSectors;
  }
  *diskSector += 1;

#if 0
  // Provide sector skew for performance
  const uint8_t skewMap2[]  = {1, 3, 5, 7, 9, 11, 13, 15, 17, 2, 4, 6, 8, 10, 12, 14, 16, 18};
  const uint8_t skewMap3[]  = {1, 4, 7, 10, 13, 46, 2, 5, 8, 11, 14, 17, 3, 6, 9, 12, 15, 18};
  const uint8_t skewMap6[]  = {1, 7, 13, 2, 8, 14, 3, 9, 15, 4, 10, 16, 5, 11, 17, 6, 12, 18};
  const uint8_t skewMap12[] = {1, 13, 8, 3, 15, 10, 5, 17, 12, 7, 2, 14, 9, 4, 16, 11, 6, 18};
  const uint8_t skewMap13[] = {1, 14, 10, 6, 2, 15, 11, 7, 3, 16, 12, 8, 4, 17, 13, 9, 5, 18};
  *diskSector = skewMap12[(*diskSector)-1];
#endif

  performSectorSkew(diskSector, SECTOR_SKEW, numSectors);

  // BELOW IS INCORRECT!
  // // Disk side alternates on even/odd LBA number
  // *diskSide = targetLba % 2;

  // // First find the track number
  // *diskTrack = targetLbaD2 / ArduinoFDC.numSectors();

  // // Then find the sector in that track (they start from 1)
  // *diskSector = ((targetLba/2) % ArduinoFDC.numSectors()) + 1;

  if (printChs)
  {
    Serial.print(F(" -> CHS: "));
    Serial.print(*diskTrack);
    Serial.print(' ');
    Serial.print(*diskSide);
    Serial.print(' ');
    Serial.println(*diskSector);
  }
}
#else
// RJW: Noiser version! :D (increases tracks first before sectors and applies a skew!)
void lbaToTrackSector(uint16_t targetLba, uint8_t *diskTrack, uint8_t *diskSector, uint8_t *diskSide)
{
  uint16_t trackMod1;
  uint16_t trackMod2;
  uint16_t tracks;
  #define SKEW_VALUE  20

  // First find the track number
  tracks = ArduinoFDC.numTracks();
  trackMod1 = ((targetLba % tracks) * SKEW_VALUE);
  trackMod2 = trackMod1 + (trackMod1 / tracks);
  *diskTrack = trackMod2 % tracks;

  // Then find the sector in that track (they start from 1)
  *diskSector = ((targetLba / tracks) % ArduinoFDC.numSectors()) + 1;

  // Finally, determine the side
  *diskSide = (targetLba / (tracks * ArduinoFDC.numSectors()));

  Serial.printf(F(" CHS: "));
  Serial.print(*diskTrack);
  Serial.print(' ');
  Serial.print(*diskSide);
  Serial.print(' ');
  Serial.println(*diskSector);
}
#endif

bool isTrackSectorValid(uint8_t track, uint8_t sector)
{
  return ((track >= ArduinoFDC.numTracks()) || (sector > ArduinoFDC.numSectors()));
}

disk_status_t fdcStatusToDiskStatus(uint8_t diskStatus, bool isWrite)
{
  switch (diskStatus)
  {
  case S_OK:
    return STATUS_OK;

  case S_NOTREADY:
    Serial.println(F("  ERROR: NOT READY"));
    return NOT_READY;

  case S_READONLY:
    Serial.println(F("  ERROR: WRITE PROTECTED"));
    return WRITE_PROTECTED;

  case S_NOSYNC:
  case S_NOHEADER:
  case S_INVALIDID:
  case S_CRC:
  case S_NOTRACK0:
    Serial.println(F("  ERROR: R/W ERROR"));
    return (isWrite) ? WRITE_ERROR : READ_ERROR;

  default:
    Serial.println(F("  ERROR: INVALID PARAM"));
    return INVALID_PARAM;
  }
}

#if ROTATION_DEBUG
// Print rotational debug for a read: headers skipped, approx. wait, first sector seen
static void printRotation(const __FlashStringHelper *label, uint16_t targetLba, uint8_t skipped, uint8_t firstSeen)
{
  uint8_t numSectors = ArduinoFDC.numSectors();

  Serial.print(label);
  Serial.print(targetLba);
  Serial.print(F(": skipped "));
  Serial.print(skipped);
  Serial.print(F(" hdrs (~"));
  // Approximate, assuming 300 RPM (200 ms per revolution)
  Serial.print((uint16_t)skipped * 200 / numSectors);
  Serial.print(F(" ms), first seen sector "));
  Serial.print(firstSeen);
  if (skipped == 0)
  {
    Serial.println(F(" -> caught on arrival"));
  }
  else if (skipped >= numSectors - 1)
  {
    Serial.println(F(" -> MISSED, waited a full revolution"));
  }
  else
  {
    Serial.println();
  }
}
#endif

#if READ_AHEAD_ENABLE
// Read nextLba into the read-ahead buffer.
// In foreground mode this must run immediately after nextLba-1 was read: with SECTOR_SKEW 1 the
// next physical sector is about to pass under the head (only the inter-sector gap, ~2 ms, away),
// so nothing slow (e.g. serial output) may happen before the read. If nextLba is on another
// track, the seek would miss it anyway, so it is not prefetched.
static void readAhead(uint16_t nextLba, bool sameTrackOnly)
{
  uint8_t track, side, sector, result;
  uint8_t sectorsPerCylinder = ArduinoFDC.numSectors() * 2;

  aheadValid = false;

  if ((nextLba == 0) ||
      (sameTrackOnly && ((nextLba / sectorsPerCylinder) != ((nextLba - 1) / sectorsPerCylinder))))
  {
    return;
  }

  lbaToTrackSector(nextLba, &track, &side, &sector, false);
  if (isTrackSectorValid(track, sector))
  {
    return;
  }

  digitalWrite(A2, HIGH);
  result = ArduinoFDC.readSector(track, side, sector, aheadSector);
  digitalWrite(A2, LOW);

  if (result == S_OK)
  {
    aheadLba = nextLba;
    aheadValid = true;
  }

  Serial.print(F("  READ-AHEAD @ LBA "));
  Serial.print(nextLba);
  Serial.println(aheadValid ? F(" OK") : F(" FAILED"));

#if ROTATION_DEBUG
  printRotation(F("    rotation READ-AHEAD LBA "), nextLba,
                ArduinoFDC.lastHeadersSkipped(), ArduinoFDC.lastFirstSectorSeen());
#endif
}
#endif

String serialCmd;
uint32_t diskMotorStartTime;

void loop() {
  if (Serial.available())
  {
    // Serial.println("Char detected");
    serialCmd = Serial.readString();
    Serial.println(serialCmd);
    serialCmd.trim();
    if (serialCmd == "dos")
    {
      Serial.println(F("Entering ArduDOS"));
      printFreeRam();
      arduDOS();
#if READ_AHEAD_ENABLE
      // ArduDOS uses FatFs.win, which may be either sector buffer
      invalidateReadAhead();
#endif
    }
  }

  // Check for new disk action
  // RJW: Since this is a byte-sized variable, interrupts shouldn't need to be disabled
  if (diskRequest != IDLE)
  {
    uint8_t track, side, sector, result;

    // Disable I2C Slave  interface until disk action is complete
    I2CH_disable();

    // Turn on motor early
    diskMotorStartTime = millis();
    ArduinoFDC.motorOn();

    // TODO: Perform disk action, save status
    // Serial.println(F("Perform disk action"));
    switch (diskRequest)
    {
    case PERFORM_READ:
      Serial.print(F("  READ @ LBA "));
      Serial.print(lba);

#if READ_AHEAD_ENABLE
      if (aheadValid && (lba == aheadLba))
      {
        // Cache hit: the requested sector is already in the read-ahead buffer
        Serial.println(F(" (read-ahead hit)"));
        swapBuffers();
        aheadValid = false;
        diskStatus = STATUS_OK;
#if READ_AHEAD_BACKGROUND
        prefetchLba = lba + 1;
        prefetchPending = true;
#endif
        break;
      }
      invalidateReadAhead();
#endif

      lbaToTrackSector(lba, &track, &side, &sector);

      if (isTrackSectorValid(track, sector))
      {
        diskStatus = INVALID_PARAM;
      }
      else
      {
        digitalWrite(A2, HIGH);
        result = ArduinoFDC.readSector(track, side, sector, sectorBuffer);
        digitalWrite(A2, LOW);

#if ROTATION_DEBUG
        // Capture now (cheap); print after the read-ahead, which is time critical
        uint8_t rotSkipped = ArduinoFDC.lastHeadersSkipped();
        uint8_t rotFirstSeen = ArduinoFDC.lastFirstSectorSeen();
#endif

#if READ_AHEAD_ENABLE
        if (result == S_OK)
        {
#if READ_AHEAD_BACKGROUND
          // Prefetch the next sector after I2C is re-enabled
          prefetchLba = lba + 1;
          prefetchPending = true;
#else
          // Read the next sector now, while it is passing under the head
          readAhead(lba + 1, true);
#endif
        }
#endif

#if ROTATION_DEBUG
        printRotation(F("    rotation READ LBA "), lba, rotSkipped, rotFirstSeen);
#endif

        diskStatus = fdcStatusToDiskStatus(result, false);
      }

      // delay(5000);
      break;

    case PERFORM_WRITE:
#if READ_AHEAD_ENABLE
      invalidateReadAhead();
#endif
      Serial.print(F("  WRITE @ LBA "));
      Serial.print(lba);

      lbaToTrackSector(lba, &track, &side, &sector);

      if (isTrackSectorValid(track, sector))
      {
        diskStatus = INVALID_PARAM;
      }
      else
      {
        result = ArduinoFDC.writeSector(track, side, sector, sectorBuffer, false);
        diskStatus = fdcStatusToDiskStatus(result, true);
      }

      // delay(5000);
      break;

    case PERFORM_FORMAT:
#if READ_AHEAD_ENABLE
      invalidateReadAhead();
#endif
      Serial.println(F("  FORMAT"));

      result = ArduinoFDC.formatDisk(sectorBuffer);
      diskStatus = fdcStatusToDiskStatus(result, true);
      // delay(5000);
      break;

    default:
      Serial.println("  UNKNOWN REQUEST");
      break;
    }

    // Serial.println(F("Disk action complete"));

    // Reset disk action
    diskRequest = IDLE;

    // Re-enable I2C Slave interface
    I2CH_init();
  }

#if READ_AHEAD_ENABLE && READ_AHEAD_BACKGROUND
  // Background read-ahead: read the next sector while the I2C interface stays enabled.
  // ArduinoFDC reads with interrupts disabled, so the TWI holds SCL low (clock stretching)
  // during that time. Requires an I2C master that waits while SCL is held low.
  else if (prefetchPending)
  {
    prefetchPending = false;
    diskMotorStartTime = millis();
    readAhead(prefetchLba, false);
  }
#endif

  // Turn off disk motor after idle timeout
  if (ArduinoFDC.motorRunning() && ((millis() - diskMotorStartTime) >= DISK_MOTOR_IDLE_TIMEOUT_MS))
  {
    Serial.println(F("Disk motor off (Idle timeout)"));
    ArduinoFDC.motorOff();
#if READ_AHEAD_ENABLE
    // The disk may be changed while the motor is off
    invalidateReadAhead();
#endif
  }
}
