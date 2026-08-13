#pragma GCC optimize ("Os")

#include "telemetry.h"

void Telemetry_Init(Telemetry_HandleTypeDef *telemetry, UART_HandleTypeDef *uart, uint32_t period_ms)
{
    if (telemetry == 0)
    {
        return;
    }

    telemetry->uart = uart;
    telemetry->state = TELEMETRY_STATE_IDLE;
    telemetry->last_tx_ms = 0U;
    telemetry->period_ms = period_ms;
}

void Telemetry_Update(Telemetry_HandleTypeDef *telemetry, uint32_t now_ms)
{
    if (telemetry == 0)
    {
        return;
    }

    (void)now_ms;

    /* Pendiente: envio UART no bloqueante con HAL_UART_Transmit_IT o DMA. */
    if (telemetry->state == TELEMETRY_STATE_PENDING)
    {
        telemetry->state = TELEMETRY_STATE_IDLE;
    }
}

void Telemetry_RequestStatus(Telemetry_HandleTypeDef *telemetry,
                             const Encoder_Snapshot *encoders,
                             const Pose_HandleTypeDef *pose,
                             const WallDetection_HandleTypeDef *walls)
{
    (void)encoders;
    (void)pose;
    (void)walls;

    if (telemetry == 0)
    {
        return;
    }

    telemetry->state = TELEMETRY_STATE_PENDING;
}

Telemetry_State Telemetry_GetState(const Telemetry_HandleTypeDef *telemetry)
{
    return (telemetry != 0) ? telemetry->state : TELEMETRY_STATE_ERROR;
}
