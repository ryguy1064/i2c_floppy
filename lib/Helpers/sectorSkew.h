#include "Arduino.h"

// Logical sector skew applied when mapping an LBA to a physical sector number.
// Used by both the I2C interface (main.cpp) and ArduDOS disk image upload/download, so that
// disks written one way read back correctly the other way.
//   1  = no skew: LBA+1 is the physically next sector (matches disks formatted/written by Windows).
//        Best setting for read-ahead, which reads LBA+1 right after LBA.
//   12 = layout used by earlier firmware. Use it to read disks written by that firmware.
#ifndef SECTOR_SKEW
#define SECTOR_SKEW  1
#endif

#ifdef __cplusplus
extern "C" {
#endif

//  Function: performSectorSkew
//  Description: Performs the sector skew operation.
//
//  Inputs:
//      sector - The sector to be skewed.
//      skew - The amount of skew to apply.
//      maxSectors - The maximum number of sectors in the disk.
//
//  Outputs: New sector number in the sector variable.
//
//  Returns: None.
void performSectorSkew(uint8_t *sector, uint8_t skew, uint8_t maxSectors);

#ifdef __cplusplus
}
#endif