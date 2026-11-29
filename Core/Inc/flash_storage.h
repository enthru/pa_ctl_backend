#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

void Flash_Init(void);
bool Flash_SaveAll(void);   // false: erase/program/verify failed
void Flash_LoadAll(void);
void Flash_ErasePage(void);
bool Flash_IsDataSaved(void);

#endif
