#include "modbus_rtu.h"

enum
{
    MODBUS_CRC_SIZE = 2U,
    MODBUS_MIN_FRAME_SIZE = 4U,
    MODBUS_REGISTER_REQUEST_SIZE = 8U,
    MODBUS_EXCEPTION_FLAG = 0x80U
};

uint16_t Modbus_Crc16(const uint8_t *data, size_t length)
{   
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= data[i];
        for (unsigned j = 0; j < 8U; ++j)
        {
            const uint16_t low_bit = crc & 1U;
            crc >>= 1U;
            if(low_bit != 0U){
                crc ^= 0XA001;
            }
        }
    }
    return crc;
}

bool Modbus_CheckFrameCrc(const uint8_t *frame, size_t length)
{
    if (frame == NULL || length < MODBUS_MIN_FRAME_SIZE || length > MODBUS_MAX_FRAME_SIZE)
    {
        return false;
    }

    const size_t payload_size = length - MODBUS_CRC_SIZE;
    const uint16_t received_crc = (uint16_t)frame[payload_size] |
                                  ((uint16_t)frame[payload_size + 1U] << 8U);
    return Modbus_Crc16(frame, payload_size) == received_crc;
}

static bool ParseRegisterRequest(const uint8_t *frame, size_t length, uint8_t address,
                                 uint8_t function, uint16_t *reg, uint16_t *argument)
{
    if (length != MODBUS_REGISTER_REQUEST_SIZE || reg == NULL || argument == NULL ||
        !Modbus_CheckFrameCrc(frame, length) || frame[0] != address ||
        frame[1] != function)
    {
        return false;
    }
    *reg = ((uint16_t)frame[2] << 8U) | frame[3];
    *argument = ((uint16_t)frame[4] << 8U) | frame[5];
    return true;
}

bool Modbus_ParseReadRequest(const uint8_t *frame, size_t length, uint8_t address,
                             uint16_t *start, uint16_t *count)
{
    return ParseRegisterRequest(frame, length, address, MODBUS_READ_HOLDING_REGISTERS, start, count);
}

bool Modbus_ParseWriteRequest(const uint8_t *frame, size_t length, uint8_t address,
                              uint16_t *reg, uint16_t *value)
{
    return ParseRegisterRequest(frame, length, address, MODBUS_WRITE_SINGLE_REGISTER, reg, value);
}

static size_t AppendCrc(uint8_t *response, size_t payload_size)
{
    const uint16_t crc = Modbus_Crc16(response, payload_size);
    response[payload_size] = (uint8_t)crc;
    response[payload_size + 1U] = (uint8_t)(crc >> 8U);
    return payload_size + MODBUS_CRC_SIZE;
}

size_t Modbus_BuildReadResponse(uint8_t address, const uint16_t *values, uint16_t count,
                                uint8_t *response, size_t capacity)
{
    if (values == NULL || response == NULL || count == 0U || count > MODBUS_MAX_READ_REGISTERS)
    {
        return 0U;
    }

    const size_t payload_size = 3U + 2U * (size_t)count;
    if (capacity < payload_size + MODBUS_CRC_SIZE)
    {
        return 0U;
    }

    response[0] = address;
    response[1] = MODBUS_READ_HOLDING_REGISTERS;
    response[2] = (uint8_t)(2U * count);
    for (uint16_t i = 0U; i < count; ++i)
    {
        response[3U + 2U * i] = (uint8_t)(values[i] >> 8U);
        response[4U + 2U * i] = (uint8_t)values[i];
    }
    return AppendCrc(response, payload_size);
}

size_t Modbus_BuildWriteResponse(uint8_t address, uint16_t reg, uint16_t value,
                                 uint8_t *response, size_t capacity)
{
    if (response == NULL || capacity < MODBUS_WRITE_REQUEST_SIZE)
    {
        return 0U;
    }
    response[0] = address;
    response[1] = MODBUS_WRITE_SINGLE_REGISTER;
    response[2] = (uint8_t)(reg >> 8U);
    response[3] = (uint8_t)reg;
    response[4] = (uint8_t)(value >> 8U);
    response[5] = (uint8_t)value;
    return AppendCrc(response, 6U);
}

size_t Modbus_BuildException(uint8_t address, uint8_t function, uint8_t exception,
                             uint8_t *response, size_t capacity)
{
    if (response == NULL || capacity < 3U + MODBUS_CRC_SIZE)
    {
        return 0U;
    }
    response[0] = address;
    response[1] = function | MODBUS_EXCEPTION_FLAG;
    response[2] = exception;
    return AppendCrc(response, 3U);
}

size_t Modbus_BuildReadException(uint8_t address, uint8_t exception,
                                 uint8_t *response, size_t capacity)
{
    return Modbus_BuildException(address, MODBUS_READ_HOLDING_REGISTERS, exception,
                                  response, capacity);
}
