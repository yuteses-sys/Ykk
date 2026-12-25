#include "bsp_w25q64.h"
#include "main.h"
#include "spi.h"
#include <stdbool.h>
#include <string.h>

#define W25Q64_CMD_READ_JEDEC_ID       0x9FU
#define W25Q64_CMD_READ_STATUS1        0x05U
#define W25Q64_CMD_WRITE_ENABLE        0x06U
#define W25Q64_CMD_READ_DATA           0x03U
#define W25Q64_CMD_PAGE_PROGRAM        0x02U
#define W25Q64_CMD_SECTOR_ERASE_4K      0x20U

#define W25Q64_STATUS1_BUSY            0x01U
#define W25Q64_STATUS1_WEL             0x02U

#define W25Q64_ADDRESS_COMMAND_SIZE    4U
#define W25Q64_READ_CHUNK_SIZE         64U

#define W25Q64_SPI_TIMEOUT_MS          20U
#define W25Q64_PAGE_PROGRAM_TIMEOUT_MS 10U
#define W25Q64_SECTOR_ERASE_TIMEOUT_MS 500U

static bool W25Q64_IsValidRange(uint32_t address, uint16_t size)
{
    return size > 0U && address < W25Q64_CAPACITY_BYTES &&
           size <= W25Q64_CAPACITY_BYTES - address;
}

static void W25Q64_Select(void)
{
    HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET);
}

static void W25Q64_Deselect(void)
{
    HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
}

static void W25Q64_MakeAddressCommand(uint8_t command[W25Q64_ADDRESS_COMMAND_SIZE],
                                      uint8_t opcode, uint32_t address)
{
    command[0] = opcode;
    command[1] = (uint8_t)(address >> 16U);
    command[2] = (uint8_t)(address >> 8U);
    command[3] = (uint8_t)address;
}

static HAL_StatusTypeDef W25Q64_TransmitCommand(const uint8_t *command, uint16_t size)
{
    W25Q64_Select();
    HAL_StatusTypeDef Status = HAL_SPI_Transmit(&hspi2, command, size, W25Q64_SPI_TIMEOUT_MS);
    W25Q64_Deselect();

    return Status;
}

static HAL_StatusTypeDef W25Q64_ReadCommand(const uint8_t *command, uint16_t command_size,
                                          uint8_t *data, uint16_t size)
{
    uint8_t dummy[W25Q64_READ_CHUNK_SIZE] = {0};

    W25Q64_Select();
    HAL_StatusTypeDef Status = HAL_SPI_Transmit(&hspi2, command, command_size, W25Q64_SPI_TIMEOUT_MS);

    while (Status == HAL_OK && size > 0U)
    {
        uint16_t chunk = size;
        if(chunk > sizeof(dummy))chunk = sizeof(dummy);

        Status = HAL_SPI_TransmitReceive(&hspi2, dummy, data, chunk, W25Q64_SPI_TIMEOUT_MS);
        data += chunk;
        size -= chunk;
    }

    W25Q64_Deselect();
    return Status;
}

HAL_StatusTypeDef W25Q64_ReadJedecId(uint8_t id[W25Q64_JEDEC_ID_SIZE])
{
    const uint8_t command = W25Q64_CMD_READ_JEDEC_ID;
    uint8_t raw[W25Q64_JEDEC_ID_SIZE];

    if(id == NULL)return HAL_ERROR;

    HAL_StatusTypeDef Status = W25Q64_ReadCommand(&command, 1U, raw, sizeof(raw));
    if(Status != HAL_OK)return Status;

    memcpy(id, raw, sizeof(raw));
    return HAL_OK;
}

HAL_StatusTypeDef W25Q64_ReadStatus1(uint8_t *status)
{
    const uint8_t command = W25Q64_CMD_READ_STATUS1;
    uint8_t raw;

    if(status == NULL)return HAL_ERROR;

    HAL_StatusTypeDef Status = W25Q64_ReadCommand(&command, 1U, &raw, 1U);
    if(Status != HAL_OK)return Status;

    *status = raw;
    return HAL_OK;
}

HAL_StatusTypeDef W25Q64_WaitReady(uint32_t timeout_ms)
{
    const uint32_t start_tick = HAL_GetTick();
    uint8_t status;

    for (;;)
    {
        HAL_StatusTypeDef Status = W25Q64_ReadStatus1(&status);
        if(Status != HAL_OK)return Status;
        if((status & W25Q64_STATUS1_BUSY) == 0U)return HAL_OK;
        if((uint32_t)(HAL_GetTick() - start_tick) >= timeout_ms)return HAL_TIMEOUT;

        HAL_Delay(1U);
    }
}

HAL_StatusTypeDef W25Q64_WriteEnable(void)
{
    const uint8_t command = W25Q64_CMD_WRITE_ENABLE;
    uint8_t status;

    HAL_StatusTypeDef Status = W25Q64_TransmitCommand(&command, 1U);
    if(Status != HAL_OK)return Status;

    Status = W25Q64_ReadStatus1(&status);
    if(Status != HAL_OK)return Status;
    if((status & W25Q64_STATUS1_BUSY) != 0U)return HAL_BUSY;
    if((status & W25Q64_STATUS1_WEL) == 0U)return HAL_ERROR;

    return HAL_OK;
}

HAL_StatusTypeDef W25Q64_ReadData(uint32_t address, uint8_t *data, uint16_t size)
{
    uint8_t command[W25Q64_ADDRESS_COMMAND_SIZE];
    uint8_t status;

    if(data == NULL || !W25Q64_IsValidRange(address, size))return HAL_ERROR;

    HAL_StatusTypeDef Status = W25Q64_ReadStatus1(&status);
    if(Status != HAL_OK)return Status;
    if((status & W25Q64_STATUS1_BUSY) != 0U)return HAL_BUSY;

    W25Q64_MakeAddressCommand(command, W25Q64_CMD_READ_DATA, address);
    return W25Q64_ReadCommand(command, sizeof(command), data, size);
}

HAL_StatusTypeDef W25Q64_EraseSector4K(uint32_t sector_address)
{
    uint8_t command[W25Q64_ADDRESS_COMMAND_SIZE];
    uint8_t raw[W25Q64_READ_CHUNK_SIZE];

    if(sector_address >= W25Q64_CAPACITY_BYTES ||
       (sector_address % W25Q64_SECTOR_SIZE) != 0U)return HAL_ERROR;

    HAL_StatusTypeDef Status = W25Q64_WaitReady(W25Q64_SECTOR_ERASE_TIMEOUT_MS);
    if(Status != HAL_OK)return Status;

    Status = W25Q64_WriteEnable();
    if(Status != HAL_OK)return Status;

    W25Q64_MakeAddressCommand(command, W25Q64_CMD_SECTOR_ERASE_4K, sector_address);
    Status = W25Q64_TransmitCommand(command, sizeof(command));
    if(Status != HAL_OK)return Status;

    Status = W25Q64_WaitReady(W25Q64_SECTOR_ERASE_TIMEOUT_MS);
    if(Status != HAL_OK)return Status;

    for (uint32_t offset = 0U; offset < W25Q64_SECTOR_SIZE; offset += sizeof(raw))
    {
        Status = W25Q64_ReadData(sector_address + offset, raw, sizeof(raw));
        if(Status != HAL_OK)return Status;

        for (uint16_t index = 0U; index < sizeof(raw); index++)
        {
            if(raw[index] != 0xFFU)return HAL_ERROR;
        }
    }

    return HAL_OK;
}

HAL_StatusTypeDef W25Q64_PageProgram(uint32_t address, const uint8_t *data, uint16_t size)
{
    uint8_t command[W25Q64_ADDRESS_COMMAND_SIZE];
    uint8_t raw[W25Q64_PAGE_SIZE];

    if(data == NULL || !W25Q64_IsValidRange(address, size))return HAL_ERROR;
    if(size > W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE))return HAL_ERROR;

    HAL_StatusTypeDef Status = W25Q64_WaitReady(W25Q64_SECTOR_ERASE_TIMEOUT_MS);
    if(Status != HAL_OK)return Status;

    Status = W25Q64_WriteEnable();
    if(Status != HAL_OK)return Status;

    W25Q64_MakeAddressCommand(command, W25Q64_CMD_PAGE_PROGRAM, address);

    W25Q64_Select();
    Status = HAL_SPI_Transmit(&hspi2, command, sizeof(command), W25Q64_SPI_TIMEOUT_MS);
    if(Status == HAL_OK)
    {
        Status = HAL_SPI_Transmit(&hspi2, data, size, W25Q64_SPI_TIMEOUT_MS);
    }
    W25Q64_Deselect();
    if(Status != HAL_OK)return Status;

    Status = W25Q64_WaitReady(W25Q64_PAGE_PROGRAM_TIMEOUT_MS);
    if(Status != HAL_OK)return Status;

    Status = W25Q64_ReadData(address, raw, size);
    if(Status != HAL_OK)return Status;
    if(memcmp(raw, data, size) != 0)return HAL_ERROR;

    return HAL_OK;
}

HAL_StatusTypeDef W25Q64_WriteData(uint32_t address, const uint8_t *data, uint16_t size)
{
    if(data == NULL || !W25Q64_IsValidRange(address, size))return HAL_ERROR;

    while (size > 0U)
    {
        const uint16_t page_remaining = (uint16_t)(W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE));
        uint16_t chunk = size;
        if(chunk > page_remaining)chunk = page_remaining;

        HAL_StatusTypeDef Status = W25Q64_PageProgram(address, data, chunk);
        if(Status != HAL_OK)return Status;

        size -= chunk;
        address += chunk;
        data += chunk;
    }

    return HAL_OK;
}
