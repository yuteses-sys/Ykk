#ifndef BSP_W25Q64_H
#define BSP_W25Q64_H

#include "stm32f4xx_hal.h"

#define W25Q64_CAPACITY_BYTES 0x00800000UL
#define W25Q64_PAGE_SIZE      256U
#define W25Q64_SECTOR_SIZE    4096U
#define W25Q64_JEDEC_ID_SIZE  3U

/* 初始化 GPIO 和 SPI2 后调用。同一时刻只执行一个闪存操作。 */
HAL_StatusTypeDef W25Q64_ReadJedecId(uint8_t id[W25Q64_JEDEC_ID_SIZE]);
HAL_StatusTypeDef W25Q64_ReadStatus1(uint8_t *status);
HAL_StatusTypeDef W25Q64_WaitReady(uint32_t timeout_ms);
/* 芯片空闲时发送写使能。 */
HAL_StatusTypeDef W25Q64_WriteEnable(void);
HAL_StatusTypeDef W25Q64_ReadData(uint32_t address, uint8_t *data, uint16_t size);

/* 扇区起始地址须按 W25Q64_SECTOR_SIZE 对齐。 */
HAL_StatusTypeDef W25Q64_EraseSector4K(uint32_t sector_address);

/* 写前由调用者准备已擦除的区域。单次页编程须落在同一页内。 */
HAL_StatusTypeDef W25Q64_PageProgram(uint32_t address, const uint8_t *data, uint16_t size);
/* 跨页写入时，失败前已经写完的页会保留。 */
HAL_StatusTypeDef W25Q64_WriteData(uint32_t address, const uint8_t *data, uint16_t size);

#endif
