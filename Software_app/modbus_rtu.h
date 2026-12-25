#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum
{
    MODBUS_MAX_FRAME_SIZE = 256U,
    MODBUS_READ_REQUEST_SIZE = 8U,
    MODBUS_WRITE_REQUEST_SIZE = 8U,
    MODBUS_READ_HOLDING_REGISTERS = 0x03U,
    MODBUS_WRITE_SINGLE_REGISTER = 0x06U,
    MODBUS_MAX_READ_REGISTERS = 125U,
    MODBUS_EXCEPTION_ILLEGAL_FUNCTION = 0x01U,
    MODBUS_EXCEPTION_ILLEGAL_ADDRESS = 0x02U,
    MODBUS_EXCEPTION_ILLEGAL_VALUE = 0x03U,
    MODBUS_EXCEPTION_DEVICE_BUSY = 0x06U
};

/* Compute the CRC of length bytes. Exclude any CRC bytes already in the frame. */
uint16_t Modbus_Crc16(const uint8_t *data, size_t length);

/* Check the two CRC bytes at the end of a complete RTU frame. */
bool Modbus_CheckFrameCrc(const uint8_t *frame, size_t length);

/* Decode an addressed 0x03 request. The caller checks its register map. */
bool Modbus_ParseReadRequest(const uint8_t *frame, size_t length, uint8_t address,
                             uint16_t *start, uint16_t *count);

/* Decode an addressed 0x06 request. The caller checks its register map. */
bool Modbus_ParseWriteRequest(const uint8_t *frame, size_t length, uint8_t address,
                              uint16_t *reg, uint16_t *value);

/* Return the response length, or zero if the output buffer or input is invalid. */
size_t Modbus_BuildReadResponse(uint8_t address, const uint16_t *values, uint16_t count,
                                uint8_t *response, size_t capacity);
size_t Modbus_BuildWriteResponse(uint8_t address, uint16_t reg, uint16_t value,
                                 uint8_t *response, size_t capacity);
size_t Modbus_BuildException(uint8_t address, uint8_t function, uint8_t exception,
                             uint8_t *response, size_t capacity);
size_t Modbus_BuildReadException(uint8_t address, uint8_t exception,
                                 uint8_t *response, size_t capacity);

#endif
