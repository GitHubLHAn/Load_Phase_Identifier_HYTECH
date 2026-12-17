/*
 * flash.c
 * Created on: 15-Jul-2024
 * Author: Le Huu An
 * Used for Phase detect remote
 */

#include "flash.h"

/**********************************************************************************************************************************/
/*******DECLARE VARIABLE********/
#define START_TAG 0xAA55U
#define DONE_TAG  0x55AAU


static uint32_t nextSlot;
static bool bootPending;
static volatile bool bootLogFault;

	info_t vInfor_default = {
        .pw = PASSWORD_UPDATE,
        .id = 0,
        .zero_pA = 2000,
        .zero_pB = 2000,
        .zero_pC = 2000,
        .zero_pS = 2000,
    };
	info_t vInfor_cache;	

/**********************************************************************************************************************************/
/*******FUNCTION********/
#define ON_LED_DEBUG( )	HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_SET)
#define OFF_LED_DEBUG( )	HAL_GPIO_WritePin(LED_DEBUG_ON_BOARD_GPIO_Port, LED_DEBUG_ON_BOARD_Pin, GPIO_PIN_RESET)
//================================================================================*/
// Flash erase a sector
//================================================================================*/

void Flash_Erase(uint32_t address)
{
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef EraseInitStruct;
    EraseInitStruct.Banks = 1;
    EraseInitStruct.NbPages = 1;
    EraseInitStruct.PageAddress = address;
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    uint32_t page_err;
    HAL_FLASHEx_Erase(&EraseInitStruct, &page_err);
    HAL_FLASH_Lock();
}

//================================================================================*/
// Write an array into the flash
//================================================================================*/
void Flash_Write_Array(uint32_t address, uint8_t *arr, uint16_t len)
{
    uint16_t *pt = (uint16_t*)arr;
    HAL_FLASH_Unlock();
    for(uint8_t i=0; i<(len+1)/2; i++)
    {
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address + 2*i, *pt);
        pt++;
    }
    HAL_FLASH_Lock();
}

//================================================================================*/
// Write a struct into the flash
//================================================================================*/

void Flash_Write_Struct(uint32_t address, info_t pDATA)
{
    Flash_Write_Array(address, (uint8_t*)&pDATA, sizeof(pDATA));	
}

//================================================================================*/
// Read an array from the flash
//================================================================================*/

void Flash_Read_Array(uint32_t address, uint8_t *arr, uint16_t len)
{
    uint16_t *pt = (uint16_t*)arr;
    for(uint8_t i=0; i<(len+1)/2; i++)
    {
        *pt = *(__IO uint16_t*)(address + 2*i);
        pt++;
    }
}

//================================================================================*/
// Read a struct from the flash
//================================================================================*/

void Flash_Read_Struct(uint32_t address, info_t *pDATA)
{
    Flash_Read_Array(address, (uint8_t*)pDATA, sizeof(info_t));
}

//================================================================================*/
// Read information of chute from flash if the password right
// Otherwise write the default information into the flash
//================================================================================*/

void Load_Infor_Func(void)
{    
    Flash_Read_Struct(ADDRESS_DATA_STORAGE, &vInfor_cache);
    if(vInfor_cache.pw == PASSWORD_UPDATE)
    {
        //data ok
        return;
    }
    else		// no ever flash or change new version
    {			
        Flash_Erase(ADDRESS_DATA_STORAGE);
        HAL_Delay(50);
        Flash_Write_Struct(ADDRESS_DATA_STORAGE, vInfor_default);
    
        OFF_LED_DEBUG();
        ON_LED_DEBUG(); 	HAL_Delay(100);
        OFF_LED_DEBUG(); 	HAL_Delay(500);
        ON_LED_DEBUG(); 	HAL_Delay(100);
        OFF_LED_DEBUG(); 	HAL_Delay(500);
        ON_LED_DEBUG(); 	HAL_Delay(100);
        OFF_LED_DEBUG(); 	HAL_Delay(500);
        NVIC_SystemReset();
    }
}
	
/*================================================================================*/
/*												UPDATE NEW ADDRESS INTO FLASH														*/
/*================================================================================*/

uint8_t Update_NEW_Infor(void)
{
    uint8_t result = UPDATE_ERROR;
	
		info_t	vInfor_temp;
		memcpy(&vInfor_temp, &vInfor_cache, sizeof(info_t));

    /*Clear Information in flash*/
    Flash_Erase(ADDRESS_DATA_STORAGE);
    HAL_Delay(1);
    
    /*Write struct to Flash*/
    Flash_Write_Struct(ADDRESS_DATA_STORAGE, vInfor_cache);
    HAL_Delay(1);
    /*Read and check again*/
    Flash_Read_Struct(ADDRESS_DATA_STORAGE, &vInfor_cache);
    HAL_Delay(1);
    
    if(memcmp(&vInfor_cache, &vInfor_temp, sizeof(info_t)) == 0){
        result = UPDATE_SUCCESS;
    }
    else{
        Flash_Erase(ADDRESS_DATA_STORAGE);
        HAL_Delay(10);
    }
		
    return result;
}
	
	

// Boot history occupies the page immediately before the information page.
static bool Flash_Boot_Append(uint16_t tag)
{
    if (nextSlot >= ADDRESS_DATA_STORAGE || *(volatile uint16_t *)nextSlot != 0xFFFFU)
        return false;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, nextSlot, tag);
    HAL_FLASH_Lock();
    if (status != HAL_OK || *(volatile uint16_t *)nextSlot != tag) return false;
    nextSlot += 2U;
    return true;
}

static bool Flash_Boot_Erase(void)
{
    FLASH_EraseInitTypeDef e = {0};
    uint32_t error;
    e.TypeErase = FLASH_TYPEERASE_PAGES;
    e.PageAddress = ADDRESS_BOOT_STORAGE;
    e.NbPages = 1U;
    e.Banks = FLASH_BANK_1;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&e, &error);
    HAL_FLASH_Lock();
    if (status != HAL_OK) return false;
    for (uint32_t a = ADDRESS_BOOT_STORAGE; a < ADDRESS_DATA_STORAGE; a += 2U)
        if (*(volatile uint16_t *)a != 0xFFFFU) return false;
    nextSlot = ADDRESS_BOOT_STORAGE;
    return true;
}

//================================================================================*/
// Record a power-on and request SET ID after ten consecutive starts.
//================================================================================*/
bool Flash_Boot_Begin(void)
{
    uint16_t count = 0;
    bool power = __HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != RESET;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    nextSlot = ADDRESS_BOOT_STORAGE;
    for (uint32_t a = ADDRESS_BOOT_STORAGE; a < ADDRESS_DATA_STORAGE; a += 2U) {
        uint16_t tag = *(volatile uint16_t *)a;
        if (tag == 0xFFFFU) continue;
        // A gap or a damaged record breaks the streak.
        if (a != nextSlot || tag != START_TAG) count = 0;
        if (tag == START_TAG) ++count;
        nextSlot = a + 2U;
    }
    if (!power || count >= BOOT_COUNT_LIMIT) {
        if (count) bootLogFault = nextSlot == ADDRESS_DATA_STORAGE ? !Flash_Boot_Erase() : !Flash_Boot_Append(DONE_TAG);
        if (!power || bootLogFault) return false;
        count = 0;
    }
    // Reserve enough space to close the streak even on the tenth boot.
    if (ADDRESS_DATA_STORAGE - nextSlot < 2U * (BOOT_COUNT_LIMIT - count + 1U)) {
        if (!Flash_Boot_Erase()) { bootLogFault = true; return false; }
        count = 0;
    }
    if (!Flash_Boot_Append(START_TAG)) { bootLogFault = true; return false; }
    if (++count >= BOOT_COUNT_LIMIT) {
        // Close before waiting so a power cycle cancels configuration.
        bootLogFault = !Flash_Boot_Append(DONE_TAG);
        return !bootLogFault;
    }
    bootPending = true;
    return false;
}

//================================================================================*/
// Close a normal startup only if it has an outstanding START record.
//================================================================================*/
void Flash_Boot_Complete(void)
{
    if (bootPending) {
        bootLogFault = !Flash_Boot_Append(DONE_TAG);
        bootPending = false;
    }
}

/**********************************************************************************************************************************/
/*******END PAGE********/
