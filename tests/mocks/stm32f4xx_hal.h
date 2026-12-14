#ifndef TEST_FLASH_HAL_H
#define TEST_FLASH_HAL_H

#include <stdint.h>
enum { HAL_OK, HAL_ERROR, FLASH_TYPEERASE_SECTORS, FLASH_VOLTAGE_RANGE_3,
       FLASH_TYPEPROGRAM_WORD, FLASH_SECTOR_6 = 6, FLASH_SECTOR_7 = 7 };
typedef struct { unsigned TypeErase, VoltageRange, Sector, NbSectors; } FLASH_EraseInitTypeDef;
int HAL_FLASH_Unlock(void);
int HAL_FLASH_Lock(void);
int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *error);
int HAL_FLASH_Program(unsigned type, uintptr_t address, uint32_t data);
void FLASH_FlushCaches(void);

#endif
