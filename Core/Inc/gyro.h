#ifndef GYRO_H
#define GYRO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

typedef enum
{
    GYRO_STATE_UNINIT = 0,
    GYRO_STATE_IDLE,
    GYRO_STATE_INITIALIZING,
    GYRO_STATE_CALIBRATING,
    GYRO_STATE_READY,
    GYRO_STATE_ERROR
} Gyro_State;

typedef enum
{
    GYRO_MODEL_UNKNOWN = 0,
    GYRO_MODEL_MPU6000,
    GYRO_MODEL_MPU6500,
    GYRO_MODEL_MPU9250,
    GYRO_MODEL_ICM206XX
} Gyro_Model;

typedef enum
{
    GYRO_ERROR_NONE = 0x00,
    GYRO_ERROR_NULL_HANDLE = 0x01,
    GYRO_ERROR_SPI = 0x02,
    GYRO_ERROR_WHO_AM_I = 0x04,
    GYRO_ERROR_INVALID_READING = 0x08
} Gyro_ErrorFlags;

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    Gyro_State state;
    Gyro_Model model;
    uint8_t who_am_i;
    uint8_t error_flags;
    int16_t raw_z;
    float bias_z_raw;
    float bias_z_dps;
    float rate_z_dps;
    float angle_z_deg;
    float filtered_rate_z_dps;
    float calibration_sum_z;
    uint16_t calibration_samples;
    uint16_t calibration_target_samples;
    uint32_t init_wait_start_ms;
    uint8_t init_step;
    uint8_t init_retries;
} Gyro_HandleTypeDef;

void Gyro_Init(Gyro_HandleTypeDef *gyro, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
void Gyro_CalibrateBias(Gyro_HandleTypeDef *gyro);
void Gyro_StartCalibration(Gyro_HandleTypeDef *gyro, uint16_t samples);
void Gyro_Update(Gyro_HandleTypeDef *gyro, float dt_seconds);
void Gyro_ResetAngle(Gyro_HandleTypeDef *gyro);

Gyro_State Gyro_GetState(const Gyro_HandleTypeDef *gyro);
Gyro_Model Gyro_GetModel(const Gyro_HandleTypeDef *gyro);
uint8_t Gyro_GetWhoAmI(const Gyro_HandleTypeDef *gyro);
uint8_t Gyro_GetErrorFlags(const Gyro_HandleTypeDef *gyro);
int16_t Gyro_GetRawZ(const Gyro_HandleTypeDef *gyro);
float Gyro_GetBiasZ(const Gyro_HandleTypeDef *gyro);
float Gyro_GetRateZ(const Gyro_HandleTypeDef *gyro);
float Gyro_GetAngleZ(const Gyro_HandleTypeDef *gyro);

#ifdef __cplusplus
}
#endif

#endif /* GYRO_H */
