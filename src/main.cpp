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

extern FATFS FatFs;

// Sector and data buffer
// uint8_t sectorBuffer[SECTOR_BUFFER_LENGTH];
uint8_t *sectorBuffer;
uint8_t *buffer;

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
void lbaToTrackSector(uint16_t targetLba, uint8_t *diskTrack, uint8_t *diskSide, uint8_t *diskSector)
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

  performSectorSkew(diskSector, 12, numSectors);

  // BELOW IS INCORRECT!
  // // Disk side alternates on even/odd LBA number
  // *diskSide = targetLba % 2;

  // // First find the track number
  // *diskTrack = targetLbaD2 / ArduinoFDC.numSectors();

  // // Then find the sector in that track (they start from 1)
  // *diskSector = ((targetLba/2) % ArduinoFDC.numSectors()) + 1;

  Serial.print(F(" -> CHS: "));
  Serial.print(*diskTrack);
  Serial.print(' ');
  Serial.print(*diskSide);
  Serial.print(' ');
  Serial.println(*diskSector);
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
      arduDOS();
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
        diskStatus = fdcStatusToDiskStatus(result, false);
      }

      // delay(5000);
      break;

    case PERFORM_WRITE:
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

  // Turn off disk motor after idle timeout
  if (ArduinoFDC.motorRunning() && ((millis() - diskMotorStartTime) >= DISK_MOTOR_IDLE_TIMEOUT_MS))
  {
    Serial.println(F("Disk motor off (Idle timeout)"));
    ArduinoFDC.motorOff();
  }
}
