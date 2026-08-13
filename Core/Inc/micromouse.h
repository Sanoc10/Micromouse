#ifndef MICROMOUSE_H
#define MICROMOUSE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "encoder.h"
#include "exploration.h"
#include "autodrive.h"
#include "front_alignment.h"
#include "gyro.h"
#include "ir_sensors.h"
#include "motors.h"
#include "route.h"
#include "slalom.h"
#include "telemetry.h"
#include "stm32f1xx_hal.h"
#include <stdint.h>

/*
 * Coordinador principal del firmware del Micromouse.
 * No duplica handles de CubeMX: recibe punteros a los handles generados.
 */

typedef enum
{
    MICROMOUSE_STATE_INIT = 0,
    MICROMOUSE_STATE_WAIT_START,
    MICROMOUSE_STATE_EXPLORE,
    MICROMOUSE_STATE_PLAN_FAST_RUN,
    MICROMOUSE_STATE_FAST_RUN,
    MICROMOUSE_STATE_STOPPED,
    MICROMOUSE_STATE_ERROR
} Micromouse_State;

typedef struct
{
    ADC_HandleTypeDef *adc;
    SPI_HandleTypeDef *gyro_spi;
    UART_HandleTypeDef *debug_uart;
    TIM_HandleTypeDef *left_pwm_timer;
    TIM_HandleTypeDef *right_pwm_timer;
} Micromouse_Hardware;

typedef struct
{
    Micromouse_State state;
    uint8_t start_requested;
    Gyro_HandleTypeDef gyro;
    IrSensors_HandleTypeDef ir_sensors;
    WallDetection_HandleTypeDef wall_detection;
    Pose_HandleTypeDef pose;
    Maze_HandleTypeDef maze;
    FloodFill_HandleTypeDef floodfill;
    Motion_HandleTypeDef motion;
    Slalom_HandleTypeDef slalom;
    Autodrive_HandleTypeDef autodrive;
    FrontAlignment_HandleTypeDef front_alignment;
    Exploration_HandleTypeDef exploration;
    Route_HandleTypeDef route;
    Telemetry_HandleTypeDef telemetry;
} Micromouse_HandleTypeDef;

void Micromouse_Init(Micromouse_HandleTypeDef *micromouse, const Micromouse_Hardware *hardware);
void Micromouse_Update(Micromouse_HandleTypeDef *micromouse, uint32_t now_ms);
void Micromouse_RequestStart(Micromouse_HandleTypeDef *micromouse);
void Micromouse_Stop(Micromouse_HandleTypeDef *micromouse);
Micromouse_State Micromouse_GetState(const Micromouse_HandleTypeDef *micromouse);

#ifdef __cplusplus
}
#endif

#endif /* MICROMOUSE_H */
