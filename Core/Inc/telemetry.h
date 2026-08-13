#ifndef TELEMETRY_H
#define TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "encoder.h"
#include "pose.h"
#include "wall_detection.h"
#include "stm32f1xx_hal.h"
#include <stdint.h>

/*
 * Telemetria por UART para depuracion.
 * Las funciones se mantienen no bloqueantes a nivel de arquitectura; el envio
 * concreto se completara cuando se defina la politica de depuracion.
 */

typedef enum
{
    TELEMETRY_STATE_IDLE = 0,
    TELEMETRY_STATE_PENDING,
    TELEMETRY_STATE_SENDING,
    TELEMETRY_STATE_ERROR
} Telemetry_State;

typedef struct
{
    UART_HandleTypeDef *uart;
    Telemetry_State state;
    uint32_t last_tx_ms;
    uint32_t period_ms;
} Telemetry_HandleTypeDef;

void Telemetry_Init(Telemetry_HandleTypeDef *telemetry, UART_HandleTypeDef *uart, uint32_t period_ms);
void Telemetry_Update(Telemetry_HandleTypeDef *telemetry, uint32_t now_ms);
void Telemetry_RequestStatus(Telemetry_HandleTypeDef *telemetry,
                             const Encoder_Snapshot *encoders,
                             const Pose_HandleTypeDef *pose,
                             const WallDetection_HandleTypeDef *walls);
Telemetry_State Telemetry_GetState(const Telemetry_HandleTypeDef *telemetry);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
