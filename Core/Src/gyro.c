#pragma GCC optimize ("Os")

#include "gyro.h"
#include "micromouse_config.h"

#define GYRO_SPI_READ_BIT              0x80U
#define GYRO_REG_ACCEL_XOUT_H          0x3BU
#define GYRO_REG_GYRO_CONFIG           0x1BU
#define GYRO_REG_ACCEL_CONFIG          0x1CU
#define GYRO_REG_SIGNAL_PATH_RESET     0x68U
#define GYRO_REG_USER_CTRL             0x6AU
#define GYRO_GYRO_CONFIG_VALUE         ((uint8_t)(MM_GYRO_FS_SEL << 3U))
#define GYRO_BURST_LENGTH              14U
#define GYRO_INIT_RETRY_MAX            10U

typedef enum
{
    GYRO_INIT_WAIT_POWER = 0,
    GYRO_INIT_RESET_DEVICE,
    GYRO_INIT_WAKE_0,
    GYRO_INIT_CLOCK_PLL,
    GYRO_INIT_RESET_SIGNAL,
    GYRO_INIT_DISABLE_I2C,
    GYRO_INIT_CONFIG_DLPF,
    GYRO_INIT_CONFIG_RATE,
    GYRO_INIT_CONFIG_GYRO,
    GYRO_INIT_CONFIG_ACCEL,
    GYRO_INIT_CHECK_ID,
    GYRO_INIT_DONE
} Gyro_InitStep;

static void Gyro_Select(const Gyro_HandleTypeDef *gyro)
{
    HAL_GPIO_WritePin(gyro->cs_port, gyro->cs_pin, GPIO_PIN_RESET);
}

static void Gyro_Deselect(const Gyro_HandleTypeDef *gyro)
{
    HAL_GPIO_WritePin(gyro->cs_port, gyro->cs_pin, GPIO_PIN_SET);
}

static uint8_t Gyro_Elapsed(uint32_t start_ms, uint32_t delay_ms)
{
    return ((uint32_t)(HAL_GetTick() - start_ms) >= delay_ms) ? 1U : 0U;
}

static uint8_t Gyro_TransferOk(Gyro_HandleTypeDef *gyro, HAL_StatusTypeDef status)
{
    if (status != HAL_OK)
    {
        gyro->error_flags |= GYRO_ERROR_SPI;
        gyro->state = GYRO_STATE_ERROR;
        return 0U;
    }

    return 1U;
}

static uint8_t Gyro_ReadRegister(Gyro_HandleTypeDef *gyro, uint8_t reg, uint8_t *value)
{
    uint8_t tx[2];
    uint8_t rx[2];
    HAL_StatusTypeDef status;

    if ((gyro == 0) || (gyro->spi == 0) || (gyro->cs_port == 0) || (value == 0))
    {
        return 0U;
    }

    tx[0] = (uint8_t)(reg | GYRO_SPI_READ_BIT);
    tx[1] = 0x00U;
    rx[0] = 0U;
    rx[1] = 0U;

    Gyro_Select(gyro);
    status = HAL_SPI_TransmitReceive(gyro->spi, tx, rx, 2U, MM_GYRO_SPI_TIMEOUT_MS);
    Gyro_Deselect(gyro);

    if (Gyro_TransferOk(gyro, status) == 0U)
    {
        return 0U;
    }

    *value = rx[1];
    return 1U;
}

static uint8_t Gyro_ReadBurst(Gyro_HandleTypeDef *gyro, uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t address;
    uint8_t tx[GYRO_BURST_LENGTH];
    HAL_StatusTypeDef status;
    uint8_t index;

    if ((gyro == 0) || (gyro->spi == 0) || (gyro->cs_port == 0) || (data == 0) ||
        (length == 0U) || (length > GYRO_BURST_LENGTH))
    {
        return 0U;
    }

    address = (uint8_t)(reg | GYRO_SPI_READ_BIT);
    for (index = 0U; index < length; index++)
    {
        tx[index] = 0xFFU;
    }

    Gyro_Select(gyro);
    status = HAL_SPI_Transmit(gyro->spi, &address, 1U, MM_GYRO_SPI_TIMEOUT_MS);
    if (status == HAL_OK)
    {
        status = HAL_SPI_TransmitReceive(gyro->spi, tx, data, length, MM_GYRO_SPI_TIMEOUT_MS);
    }
    Gyro_Deselect(gyro);

    return Gyro_TransferOk(gyro, status);
}

static uint8_t Gyro_WriteRegister(Gyro_HandleTypeDef *gyro, uint8_t reg, uint8_t value)
{
    uint8_t tx[2];
    HAL_StatusTypeDef status;

    if ((gyro == 0) || (gyro->spi == 0) || (gyro->cs_port == 0))
    {
        return 0U;
    }

    tx[0] = (uint8_t)(reg & 0x7FU);
    tx[1] = value;

    Gyro_Select(gyro);
    status = HAL_SPI_Transmit(gyro->spi, tx, 2U, MM_GYRO_SPI_TIMEOUT_MS);
    Gyro_Deselect(gyro);

    return Gyro_TransferOk(gyro, status);
}

static Gyro_Model Gyro_ModelFromWhoAmI(uint8_t who_am_i)
{
    if (who_am_i == 0x68U)
    {
        return GYRO_MODEL_MPU6000;
    }
    if (who_am_i == 0x70U)
    {
        return GYRO_MODEL_MPU6500;
    }
    if ((who_am_i == 0x71U) || (who_am_i == 0x73U))
    {
        return GYRO_MODEL_MPU9250;
    }
    if ((who_am_i == 0x12U) || (who_am_i == 0x98U) || (who_am_i == 0xAFU))
    {
        return GYRO_MODEL_ICM206XX;
    }

    return GYRO_MODEL_UNKNOWN;
}

static int16_t Gyro_Be16(const uint8_t *data)
{
    return (int16_t)((uint16_t)(((uint16_t)data[0] << 8U) | (uint16_t)data[1]));
}

static uint8_t Gyro_ReadRawZ(Gyro_HandleTypeDef *gyro, int16_t *raw_z)
{
    uint8_t raw[GYRO_BURST_LENGTH];

    if ((gyro == 0) || (raw_z == 0))
    {
        return 0U;
    }

    /*
     * Misma estrategia que la libreria GY91 probada: lectura burst completa
     * desde ACCEL_XOUT_H. El eje Z del gyro queda en bytes 12 y 13.
     */
    if (Gyro_ReadBurst(gyro, GYRO_REG_ACCEL_XOUT_H, raw, GYRO_BURST_LENGTH) == 0U)
    {
        return 0U;
    }

    *raw_z = Gyro_Be16(&raw[12]);
    return 1U;
}

static void Gyro_ClearRuntimeValues(Gyro_HandleTypeDef *gyro)
{
    gyro->raw_z = 0;
    gyro->bias_z_raw = 0.0f;
    gyro->bias_z_dps = 0.0f;
    gyro->rate_z_dps = 0.0f;
    gyro->angle_z_deg = 0.0f;
    gyro->filtered_rate_z_dps = 0.0f;
    gyro->calibration_sum_z = 0.0f;
    gyro->calibration_samples = 0U;
    gyro->calibration_target_samples = 0U;
}

static void Gyro_StartInitSequence(Gyro_HandleTypeDef *gyro)
{
    gyro->init_step = (uint8_t)GYRO_INIT_WAIT_POWER;
    gyro->init_retries = 0U;
    gyro->init_wait_start_ms = HAL_GetTick();
    gyro->state = GYRO_STATE_INITIALIZING;
}

static void Gyro_UpdateInit(Gyro_HandleTypeDef *gyro)
{
    uint8_t who_am_i;

    switch ((Gyro_InitStep)gyro->init_step)
    {
    case GYRO_INIT_WAIT_POWER:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 200U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, MM_GYRO_PWR_MGMT_1_REG, 0x80U) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_WAKE_0;
        break;

    case GYRO_INIT_WAKE_0:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 200U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, MM_GYRO_PWR_MGMT_1_REG, 0x00U) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_CLOCK_PLL;
        break;

    case GYRO_INIT_CLOCK_PLL:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 50U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, MM_GYRO_PWR_MGMT_1_REG, 0x01U) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_RESET_SIGNAL;
        break;

    case GYRO_INIT_RESET_SIGNAL:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 50U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, GYRO_REG_SIGNAL_PATH_RESET, 0x07U) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_DISABLE_I2C;
        break;

    case GYRO_INIT_DISABLE_I2C:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 50U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, GYRO_REG_USER_CTRL, 0x10U) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_CONFIG_DLPF;
        break;

    case GYRO_INIT_CONFIG_DLPF:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 10U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, MM_GYRO_CONFIG_REG, MM_GYRO_CONFIG_VALUE) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_CONFIG_RATE;
        break;

    case GYRO_INIT_CONFIG_RATE:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 10U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, MM_GYRO_SMPLRT_DIV_REG, MM_GYRO_SAMPLE_DIV) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_CONFIG_GYRO;
        break;

    case GYRO_INIT_CONFIG_GYRO:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 10U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, GYRO_REG_GYRO_CONFIG, GYRO_GYRO_CONFIG_VALUE) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_CONFIG_ACCEL;
        break;

    case GYRO_INIT_CONFIG_ACCEL:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 10U) == 0U)
        {
            return;
        }
        if (Gyro_WriteRegister(gyro, GYRO_REG_ACCEL_CONFIG, 0x00U) == 0U)
        {
            return;
        }
        gyro->init_wait_start_ms = HAL_GetTick();
        gyro->init_step = (uint8_t)GYRO_INIT_CHECK_ID;
        break;

    case GYRO_INIT_CHECK_ID:
        if (Gyro_Elapsed(gyro->init_wait_start_ms, 10U) == 0U)
        {
            return;
        }
        if (Gyro_ReadRegister(gyro, MM_GYRO_WHO_AM_I_REG, &who_am_i) == 0U)
        {
            return;
        }
        gyro->who_am_i = who_am_i;
        gyro->model = Gyro_ModelFromWhoAmI(who_am_i);
        if (gyro->model != GYRO_MODEL_UNKNOWN)
        {
            gyro->init_step = (uint8_t)GYRO_INIT_DONE;
            gyro->state = GYRO_STATE_READY;
            Gyro_ResetAngle(gyro);
            return;
        }

        if (gyro->init_retries < GYRO_INIT_RETRY_MAX)
        {
            gyro->init_retries++;
            gyro->init_wait_start_ms = HAL_GetTick();
            return;
        }

        gyro->error_flags |= GYRO_ERROR_WHO_AM_I;
        gyro->state = GYRO_STATE_ERROR;
        break;

    case GYRO_INIT_RESET_DEVICE:
    case GYRO_INIT_DONE:
    default:
        break;
    }
}

void Gyro_Init(Gyro_HandleTypeDef *gyro, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    if (gyro == 0)
    {
        return;
    }

    gyro->spi = spi;
    gyro->cs_port = cs_port;
    gyro->cs_pin = cs_pin;
    gyro->state = GYRO_STATE_IDLE;
    gyro->model = GYRO_MODEL_UNKNOWN;
    gyro->who_am_i = 0U;
    gyro->error_flags = GYRO_ERROR_NONE;
    gyro->init_step = 0U;
    gyro->init_retries = 0U;
    gyro->init_wait_start_ms = 0U;
    Gyro_ClearRuntimeValues(gyro);

    if ((spi == 0) || (cs_port == 0))
    {
        gyro->error_flags = GYRO_ERROR_NULL_HANDLE;
        gyro->state = GYRO_STATE_ERROR;
        return;
    }

    Gyro_Deselect(gyro);
    Gyro_StartInitSequence(gyro);
}

void Gyro_CalibrateBias(Gyro_HandleTypeDef *gyro)
{
    Gyro_StartCalibration(gyro, MM_GYRO_CALIBRATION_SAMPLES);
}

void Gyro_StartCalibration(Gyro_HandleTypeDef *gyro, uint16_t samples)
{
    if (gyro == 0)
    {
        return;
    }

    if ((gyro->state != GYRO_STATE_READY) || (samples == 0U))
    {
        return;
    }

    gyro->calibration_sum_z = 0.0f;
    gyro->calibration_samples = 0U;
    gyro->calibration_target_samples = samples;
    gyro->bias_z_raw = 0.0f;
    gyro->bias_z_dps = 0.0f;
    gyro->rate_z_dps = 0.0f;
    gyro->filtered_rate_z_dps = 0.0f;
    gyro->angle_z_deg = 0.0f;
    gyro->state = GYRO_STATE_CALIBRATING;
}

void Gyro_Update(Gyro_HandleTypeDef *gyro, float dt_seconds)
{
    int16_t raw_z;
    float rate_z;
    float alpha;

    if (gyro == 0)
    {
        return;
    }

    if ((gyro->state == GYRO_STATE_INITIALIZING) || (gyro->state == GYRO_STATE_IDLE))
    {
        Gyro_UpdateInit(gyro);
        return;
    }

    if ((gyro->state != GYRO_STATE_READY) && (gyro->state != GYRO_STATE_CALIBRATING))
    {
        return;
    }

    if (Gyro_ReadRawZ(gyro, &raw_z) == 0U)
    {
        return;
    }

    gyro->raw_z = raw_z;

    if (gyro->state == GYRO_STATE_CALIBRATING)
    {
        gyro->calibration_sum_z += (float)raw_z;
        gyro->calibration_samples++;
        if (gyro->calibration_samples >= gyro->calibration_target_samples)
        {
            gyro->bias_z_raw = gyro->calibration_sum_z / (float)gyro->calibration_samples;
            gyro->bias_z_dps = gyro->bias_z_raw / MM_GYRO_SENSITIVITY_LSB_DPS;
            gyro->filtered_rate_z_dps = 0.0f;
            gyro->rate_z_dps = 0.0f;
            gyro->angle_z_deg = 0.0f;
            gyro->state = GYRO_STATE_READY;
        }
        return;
    }

    rate_z = (((float)raw_z) - gyro->bias_z_raw) / MM_GYRO_SENSITIVITY_LSB_DPS;
    if ((rate_z > MM_GYRO_MAX_VALID_RATE_DPS) || (rate_z < -MM_GYRO_MAX_VALID_RATE_DPS))
    {
        gyro->error_flags |= GYRO_ERROR_INVALID_READING;
        gyro->state = GYRO_STATE_ERROR;
        return;
    }

    if ((rate_z < MM_GYRO_RATE_DEADBAND_DPS) && (rate_z > -MM_GYRO_RATE_DEADBAND_DPS))
    {
        rate_z = 0.0f;
    }

    alpha = ((float)MM_GYRO_FILTER_ALPHA_NUM) / ((float)MM_GYRO_FILTER_ALPHA_DEN);
    gyro->filtered_rate_z_dps += alpha * (rate_z - gyro->filtered_rate_z_dps);
    gyro->rate_z_dps = gyro->filtered_rate_z_dps;
    gyro->angle_z_deg += gyro->rate_z_dps * dt_seconds;
}

void Gyro_ResetAngle(Gyro_HandleTypeDef *gyro)
{
    if (gyro != 0)
    {
        gyro->angle_z_deg = 0.0f;
    }
}

Gyro_State Gyro_GetState(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->state : GYRO_STATE_ERROR;
}

Gyro_Model Gyro_GetModel(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->model : GYRO_MODEL_UNKNOWN;
}

uint8_t Gyro_GetWhoAmI(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->who_am_i : 0U;
}

uint8_t Gyro_GetErrorFlags(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->error_flags : GYRO_ERROR_NULL_HANDLE;
}

int16_t Gyro_GetRawZ(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->raw_z : 0;
}

float Gyro_GetBiasZ(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->bias_z_dps : 0.0f;
}

float Gyro_GetRateZ(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->rate_z_dps : 0.0f;
}

float Gyro_GetAngleZ(const Gyro_HandleTypeDef *gyro)
{
    return (gyro != 0) ? gyro->angle_z_deg : 0.0f;
}
