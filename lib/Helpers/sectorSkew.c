#include "Arduino.h"
#include "sectorSkew.h"

void performSectorSkew(uint8_t *sector, uint8_t skew, uint8_t maxSectors)
{
    uint8_t newSector = 1;

    for (uint8_t i = 0; i < (*sector)-1; i++)
    {
        newSector += skew;
        if (newSector > maxSectors)
        {
            newSector -= maxSectors;
            newSector++;
        }
    }

    *sector = newSector;
}
