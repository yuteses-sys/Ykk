#include "rs485_task.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "bsp_rs485.h"
#include "modbus_rtu.h"
#include "motor_speed_task.h"
#include "sensor_task.h"
#include "usart.h"

#include <math.h>

enum
{
    RS485_TASK_STACK_WORDS = 256U,
    RS485_TASK_PRIORITY = tskIDLE_PRIORITY + 2U,
    RS485_RX_QUEUE_LENGTH = 32U,
    RS485_FRAME_WAIT_MS = 3U,
    RS485_SEND_TIMEOUT_MS = 10U,
    RS485_CHARACTER_BITS = 10U, /* USART3 uses 115200 8N1. */
    MODBUS_INTER_CHARACTER_US = 750U,
    MODBUS_INTER_FRAME_US = 1750U,
    MODBUS_DEVICE_ADDRESS = 1U,
    MODBUS_TEST_REGISTER = 0U,
    MODBUS_TELEMETRY_START = 0x0100U,
    MODBUS_TELEMETRY_VERSION = 1U,
    MODBUS_RUN_REGISTER = 0x0200U,
    MODBUS_FAULT_RESET_REGISTER = 0x0201U,
    MODBUS_SET_TARGET_REGISTER = 0x0202U,
    MODBUS_MIN_TARGET_CPS = 600U,
    MODBUS_MAX_TARGET_CPS = 1200U,
    MODBUS_MOTOR_MAX_AGE_MS = 40U,
    MODBUS_POWER_MAX_AGE_MS = 150U,
    MODBUS_TEMPERATURE_MAX_AGE_MS = 3000U,
    MODBUS_ACCEL_MAX_AGE_MS = 350U
};

enum
{
    TELEMETRY_VERSION = 0U,
    TELEMETRY_VALID,
    TELEMETRY_STATE,
    TELEMETRY_FAULT,
    TELEMETRY_SPEED,
    TELEMETRY_TARGET,
    TELEMETRY_DUTY,
    TELEMETRY_VOLTAGE,
    TELEMETRY_CURRENT,
    TELEMETRY_MOTOR_TEMPERATURE,
    TELEMETRY_DRIVER_TEMPERATURE,
    TELEMETRY_ACCEL_X,
    TELEMETRY_ACCEL_Y,
    TELEMETRY_ACCEL_Z,
    TELEMETRY_VIBRATION_RMS,
    TELEMETRY_VIBRATION_PEAK,
    TELEMETRY_WORDS = 16U
};

enum
{
    TELEMETRY_VALID_MOTOR = 1U << 0,
    TELEMETRY_VALID_VOLTAGE = 1U << 1,
    TELEMETRY_VALID_CURRENT = 1U << 2,
    TELEMETRY_VALID_MOTOR_TEMPERATURE = 1U << 3,
    TELEMETRY_VALID_DRIVER_TEMPERATURE = 1U << 4,
    TELEMETRY_VALID_ACCEL = 1U << 5,
    TELEMETRY_VALID_VIBRATION = 1U << 6,
    TELEMETRY_OVERLOAD_WARNING = 1U << 7
};

typedef struct
{
    uint32_t cycle;
    uint32_t receive_errors;
    uint8_t value;
} ReceivedByte;

static QueueHandle_t rs485_rx_queue;
static uint8_t rx_buf;
static volatile uint32_t receive_errors;

static bool IsFresh(const SensorReadingStatus *reading, uint32_t now_ms, uint32_t max_age_ms)
{
    return reading->valid && now_ms - reading->sampled_ms <= max_age_ms;
}

static bool EncodeSensorWord(uint16_t *word, float value, bool fresh, bool signed_word)
{
    const float minimum = signed_word ? (float)INT16_MIN : 0.0f;
    const float maximum = signed_word ? (float)INT16_MAX : (float)UINT16_MAX;
    if (!fresh || !(value >= minimum && value <= maximum))
    {
        return false;
    }
    *word = (uint16_t)lroundf(value);
    return true;
}

static void ReadTelemetry(uint16_t values[TELEMETRY_WORDS])
{
    MotorControlStatus motor;
    SensorSnapshot data;
    const bool motor_ready = MotorSpeedTask_ReadStatus(&motor);
    const bool sensor_ready = SensorTask_ReadLatest(&data);
    const uint32_t now_ms = HAL_GetTick();
    values[TELEMETRY_VERSION] = MODBUS_TELEMETRY_VERSION;

    if (motor_ready && now_ms - motor.sampled_ms <= MODBUS_MOTOR_MAX_AGE_MS &&
        isfinite(motor.speed_cps) && isfinite(motor.target_cps))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_MOTOR;
        if (motor.overload_warning)
        {
            values[TELEMETRY_VALID] |= TELEMETRY_OVERLOAD_WARNING;
        }
        values[TELEMETRY_STATE] = (uint16_t)motor.state;
        values[TELEMETRY_FAULT] = (uint16_t)motor.fault;
        /* Preserve state and fault when a very large speed saturates the wire format. */
        const float speed = fminf(fmaxf(motor.speed_cps, (float)INT16_MIN), (float)INT16_MAX);
        values[TELEMETRY_SPEED] = (uint16_t)lroundf(speed);
        values[TELEMETRY_TARGET] = (uint16_t)lroundf(motor.target_cps);
        values[TELEMETRY_DUTY] = (uint16_t)motor.duty_permille;
    }
    if (!sensor_ready)
    {
        return;
    }

    if (EncodeSensorWord(&values[TELEMETRY_VOLTAGE], data.bus_voltage_v * 1000.0f,
                         IsFresh(&data.bus_voltage_status, now_ms, MODBUS_POWER_MAX_AGE_MS), false))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_VOLTAGE;
    }
    if (EncodeSensorWord(&values[TELEMETRY_CURRENT], data.current_a * 1000.0f,
                         IsFresh(&data.current_status, now_ms, MODBUS_POWER_MAX_AGE_MS), true))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_CURRENT;
    }
    if (EncodeSensorWord(&values[TELEMETRY_MOTOR_TEMPERATURE], data.motor_temperature_c * 100.0f,
                         IsFresh(&data.motor_temperature_status, now_ms, MODBUS_TEMPERATURE_MAX_AGE_MS), true))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_MOTOR_TEMPERATURE;
    }
    if (EncodeSensorWord(&values[TELEMETRY_DRIVER_TEMPERATURE], data.driver_temperature_c * 100.0f,
                         IsFresh(&data.driver_temperature_status, now_ms, MODBUS_TEMPERATURE_MAX_AGE_MS), true))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_DRIVER_TEMPERATURE;
    }
    if (IsFresh(&data.imu_status, now_ms, MODBUS_ACCEL_MAX_AGE_MS))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_ACCEL;
        values[TELEMETRY_ACCEL_X] = (uint16_t)data.imu.accel_x;
        values[TELEMETRY_ACCEL_Y] = (uint16_t)data.imu.accel_y;
        values[TELEMETRY_ACCEL_Z] = (uint16_t)data.imu.accel_z;
    }
    const bool vibration_fresh = IsFresh(&data.vibration_status, now_ms, MODBUS_ACCEL_MAX_AGE_MS);
    if (EncodeSensorWord(&values[TELEMETRY_VIBRATION_RMS], data.vibration_rms_g * 1000.0f,
                         vibration_fresh, false) &&
        EncodeSensorWord(&values[TELEMETRY_VIBRATION_PEAK], data.vibration_peak_g * 1000.0f,
                         vibration_fresh, false))
    {
        values[TELEMETRY_VALID] |= TELEMETRY_VALID_VIBRATION;
    }
}

static size_t ReadRegisters(uint16_t start, uint16_t count, uint8_t *response, size_t capacity)
{
    if (count == 0U || count > MODBUS_MAX_READ_REGISTERS)
    {
        return Modbus_BuildReadException(MODBUS_DEVICE_ADDRESS, MODBUS_EXCEPTION_ILLEGAL_VALUE,
                                         response, capacity);
    }
    if (start == MODBUS_TEST_REGISTER && count == 1U)
    {
        const uint16_t value = 0x1234U;
        return Modbus_BuildReadResponse(MODBUS_DEVICE_ADDRESS, &value, 1U, response, capacity);
    }
    if (start < MODBUS_TELEMETRY_START ||
        (uint32_t)start + count > MODBUS_TELEMETRY_START + TELEMETRY_WORDS)
    {
        return Modbus_BuildReadException(MODBUS_DEVICE_ADDRESS, MODBUS_EXCEPTION_ILLEGAL_ADDRESS,
                                         response, capacity);
    }
    uint16_t values[TELEMETRY_WORDS] = {0U};
    ReadTelemetry(values);
    return Modbus_BuildReadResponse(MODBUS_DEVICE_ADDRESS, &values[start - MODBUS_TELEMETRY_START],
                                    count, response, capacity);
}

static uint8_t SubmitCommand(uint16_t reg, uint16_t value)
{
    if (reg == MODBUS_RUN_REGISTER && value == 0U)
    {
        MotorSpeedTask_RequestStop();
        return 0U;
    }
    if (reg == MODBUS_RUN_REGISTER || reg == MODBUS_SET_TARGET_REGISTER)
    {
        if (value < MODBUS_MIN_TARGET_CPS || value > MODBUS_MAX_TARGET_CPS)
        {
            return MODBUS_EXCEPTION_ILLEGAL_VALUE;
        }
        const bool accepted = reg == MODBUS_RUN_REGISTER
            ? MotorSpeedTask_RequestRun((float)value)
            : MotorSpeedTask_RequestSetTarget((float)value);
        return accepted ? 0U : MODBUS_EXCEPTION_DEVICE_BUSY;
    }
    if (reg == MODBUS_FAULT_RESET_REGISTER)
    {
        if (value != 1U)
        {
            return MODBUS_EXCEPTION_ILLEGAL_VALUE;
        }
        return MotorSpeedTask_RequestFaultReset() ? 0U : MODBUS_EXCEPTION_DEVICE_BUSY;
    }
    return MODBUS_EXCEPTION_ILLEGAL_ADDRESS;
}

static void ProcessFrame(const uint8_t *frame, size_t length)
{
    /* Keep the original link check for a complete, single-byte test request. */
    if (length == 1U && frame[0] == 0xA5U)
    {
        const uint8_t reply = 0x5AU;
        (void)BSP_RS485_Send(&reply, 1U, RS485_SEND_TIMEOUT_MS);
        return;
    }
    if (length < 2U || frame[0] != MODBUS_DEVICE_ADDRESS || frame[1] >= 0x80U)
    {
        return;
    }

    uint8_t response[5U + 2U * TELEMETRY_WORDS];
    size_t response_size = 0U;
    uint16_t reg, value;
    const uint8_t function = frame[1];
    switch (function)
    {
    case MODBUS_READ_HOLDING_REGISTERS:
        if (Modbus_ParseReadRequest(frame, length, MODBUS_DEVICE_ADDRESS, &reg, &value))
        {
            response_size = ReadRegisters(reg, value, response, sizeof(response));
        }
        break;
    case MODBUS_WRITE_SINGLE_REGISTER:
        if (Modbus_ParseWriteRequest(frame, length, MODBUS_DEVICE_ADDRESS, &reg, &value))
        {
            const uint8_t exception = SubmitCommand(reg, value);
            /* The echo confirms queuing. The next read reports the motor task's decision. */
            response_size = exception == 0U
                ? Modbus_BuildWriteResponse(MODBUS_DEVICE_ADDRESS, reg, value, response, sizeof(response))
                : Modbus_BuildException(MODBUS_DEVICE_ADDRESS, function, exception, response, sizeof(response));
        }
        break;
    default:
        if (Modbus_CheckFrameCrc(frame, length))
        {
            response_size = Modbus_BuildException(MODBUS_DEVICE_ADDRESS, function,
                                    MODBUS_EXCEPTION_ILLEGAL_FUNCTION, response, sizeof(response));
        }
        break;
    }
    if (response_size != 0U)
    {
        (void)BSP_RS485_Send(response, (uint16_t)response_size, RS485_SEND_TIMEOUT_MS);
    }
}

static void StartRS485Task(void *argument)
{
    (void)argument;
    BSP_RS485_Init();
    rs485_rx_queue = xQueueCreate(RS485_RX_QUEUE_LENGTH, sizeof(ReceivedByte));
    if (rs485_rx_queue == NULL)
    {
        Error_Handler();
    }

    /* Timestamp RX completion in the ISR, independently of task scheduling. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    const uint32_t character_cycles = (SystemCoreClock / huart3.Init.BaudRate) *
                                      RS485_CHARACTER_BITS;
    /* RX timestamps are from end-of-byte, so include the next character's duration. */
    const uint32_t character_limit = MODBUS_INTER_CHARACTER_US * cycles_per_us + character_cycles;
    const uint32_t frame_limit = MODBUS_INTER_FRAME_US * cycles_per_us + character_cycles;
    if (HAL_UART_Receive_IT(&huart3, &rx_buf, 1U) != HAL_OK)
    {
        Error_Handler();
    }

    static uint8_t frame[MODBUS_MAX_FRAME_SIZE];
    for (;;)
    {
        ReceivedByte byte;
        if (xQueueReceive(rs485_rx_queue, &byte, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        size_t length = 0U;
        bool valid = true;
        uint32_t frame_errors = byte.receive_errors;
        for (;;)
        {
            if (length < sizeof(frame))
            {
                frame[length++] = byte.value;
            }
            else
            {
                valid = false;
            }

            const uint32_t previous_cycle = byte.cycle;
            if (xQueueReceive(rs485_rx_queue, &byte, pdMS_TO_TICKS(RS485_FRAME_WAIT_MS)) != pdPASS)
            {
                break;
            }

            const uint32_t gap = byte.cycle - previous_cycle;
            if (gap >= frame_limit)
            {
                /* A newer frame is already on the bus. Start with its first byte. */
                length = 0U;
                valid = true;
                frame_errors = byte.receive_errors;
            }
            else if (gap > character_limit || byte.receive_errors != frame_errors)
            {
                valid = false;
            }
        }

        if (valid && frame_errors == receive_errors)
        {
            ProcessFrame(frame, length);
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart3 || HAL_UART_GetError(uart) != HAL_UART_ERROR_NONE)
    {
        return;
    }

    const ReceivedByte byte = {DWT->CYCCNT, receive_errors, rx_buf};
    BaseType_t task_woken = pdFALSE;
    if (xQueueSendFromISR(rs485_rx_queue, &byte, &task_woken) != pdPASS)
    {
        ++receive_errors;
    }
    if (HAL_UART_Receive_IT(uart, &rx_buf, 1U) != HAL_OK)
    {
        ++receive_errors;
    }
    portYIELD_FROM_ISR(task_woken);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3)
    {
        ++receive_errors;
        if (uart->RxState == HAL_UART_STATE_READY)
        {
            (void)HAL_UART_Receive_IT(uart, &rx_buf, 1U);
        }
    }
}

bool RS485Task_Create(void)
{
    return xTaskCreate(StartRS485Task, "RS485", RS485_TASK_STACK_WORDS,
                       NULL, RS485_TASK_PRIORITY, NULL) == pdPASS;
}
