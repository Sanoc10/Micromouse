#ifndef SLALOM_H
#define SLALOM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gyro.h"
#include "wall_detection.h"
#include <stdint.h>

/*
 * Prueba experimental de giro tipo slalom.
 *
 * Este modulo no reemplaza Motion/MCOR. Solo ejecuta un giro en movimiento:
 * entrada por encoder, curva con giroscopio y salida por encoder.
 */

typedef enum
{
    SLALOM_STATE_IDLE = 0,
    SLALOM_STATE_ENTRY,
    SLALOM_STATE_TURNING,
    SLALOM_STATE_EXIT,
    SLALOM_STATE_BRAKING,
    SLALOM_STATE_FINISHED,
    SLALOM_STATE_ERROR
} Slalom_State;

typedef enum
{
    SLALOM_DIR_LEFT = -1,
    SLALOM_DIR_RIGHT = 1
} Slalom_Direction;

typedef enum
{
    SLALOM_MODE_SINGLE = 0,
    SLALOM_MODE_CHAIN,
    SLALOM_MODE_AUTO
} Slalom_Mode;

typedef enum
{
    SLALOM_ERROR_NONE = 0x00,
    SLALOM_ERROR_GYRO = 0x01,
    SLALOM_ERROR_TIMEOUT = 0x02,
    SLALOM_ERROR_INVALID_CONFIG = 0x04
} Slalom_ErrorFlags;

typedef enum
{
    SLALOM_WALL_MODE_NONE = 0,
    SLALOM_WALL_MODE_BOTH,
    SLALOM_WALL_MODE_LEFT,
    SLALOM_WALL_MODE_RIGHT,
    SLALOM_WALL_MODE_FRONT
} Slalom_WallMode;

typedef struct
{
    int16_t base_pwm;
    int16_t u_pwm;
    int16_t kp;
    float left_target_deg;
    float right_target_deg;
    int32_t entry_counts;
    int32_t exit_counts;
    int32_t chain_counts;
    int32_t u_counts;
    int32_t u_exit_counts;
    float chain_corridor_min_deg;
    int16_t min_correction_pwm;
    int16_t max_correction_pwm;
    uint16_t timeout_ms;
    uint16_t finish_brake_ms;
} Slalom_Config;

typedef struct
{
    Slalom_State state;
    Slalom_Mode mode;
    Slalom_Direction direction;
    int32_t traveled_counts;
    int32_t target_counts;
    int32_t turn_left_counts;
    int32_t turn_right_counts;
    int32_t turn_max_counts;
    int32_t auto_probe_counts;
    Slalom_Direction auto_decision;
    uint8_t chain_pending;
    uint8_t u_turn;
    int16_t left_pwm;
    int16_t right_pwm;
    int16_t correction_pwm;
    int16_t wall_correction_pwm;
    int32_t wall_error;
    float angle_deg;
    float target_deg;
    Slalom_WallMode wall_mode;
    uint8_t percent;
    uint8_t turn_count;
    uint8_t error_flags;
} Slalom_Progress;

typedef struct
{
    Gyro_HandleTypeDef *gyro;
    WallDetection_HandleTypeDef *wall_detection;
    Slalom_State state;
    Slalom_Mode mode;
    Slalom_Direction direction;
    Slalom_Config config;
    Slalom_Progress progress;
    uint32_t elapsed_ms;
    uint32_t brake_start_ms;
    float turn_start_angle_deg;
    int16_t filtered_wall_correction;
    uint8_t auto_mode;
    Slalom_Direction auto_preference;
    Slalom_Direction auto_candidate;
    uint8_t auto_waiting_to_turn;
    int32_t auto_turn_start_counts;
    int32_t exit_target_counts;
    uint8_t auto_confirm;
    uint8_t chain_pending;
    Slalom_Direction chain_direction;
    uint8_t chain_turning;
    uint8_t u_pending;
    uint8_t u_turning;
    uint8_t corridor_confirm;
    uint8_t turn_count;
    uint8_t error_flags;
} Slalom_HandleTypeDef;

void Slalom_Init(Slalom_HandleTypeDef *slalom,
                 Gyro_HandleTypeDef *gyro,
                 WallDetection_HandleTypeDef *wall_detection);
void Slalom_SetConfig(Slalom_HandleTypeDef *slalom, const Slalom_Config *config);
Slalom_Config Slalom_GetConfig(const Slalom_HandleTypeDef *slalom);
void Slalom_StartAuto(Slalom_HandleTypeDef *slalom, Slalom_Direction preference);
void Slalom_StartChain(Slalom_HandleTypeDef *slalom, Slalom_Direction preference);
void Slalom_Update(Slalom_HandleTypeDef *slalom, float dt_seconds);
void Slalom_Abort(Slalom_HandleTypeDef *slalom);
uint8_t Slalom_IsBusy(const Slalom_HandleTypeDef *slalom);
uint8_t Slalom_IsFinished(const Slalom_HandleTypeDef *slalom);
uint8_t Slalom_HasError(const Slalom_HandleTypeDef *slalom);
uint8_t Slalom_GetErrorFlags(const Slalom_HandleTypeDef *slalom);
Slalom_State Slalom_GetState(const Slalom_HandleTypeDef *slalom);
Slalom_Progress Slalom_GetProgress(const Slalom_HandleTypeDef *slalom);

#ifdef __cplusplus
}
#endif

#endif /* SLALOM_H */
