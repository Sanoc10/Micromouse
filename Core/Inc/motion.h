#ifndef MOTION_H
#define MOTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "encoder.h"
#include "gyro.h"
#include "wall_detection.h"
#include <stdint.h>

typedef enum
{
    MOTION_STATE_IDLE = 0,
    MOTION_STATE_ACCELERATING,
    MOTION_STATE_CRUISING,
    MOTION_STATE_BRAKING,
    MOTION_STATE_TURNING,
    MOTION_STATE_TURN_STOPPING,
    MOTION_STATE_TURN_SETTLING,
    MOTION_STATE_FINISHED,
    MOTION_STATE_ERROR
} Motion_State;

typedef enum
{
    MOTION_COMMAND_NONE = 0,
    MOTION_COMMAND_FORWARD_CELLS,
    MOTION_COMMAND_TURN_DEGREES,
    MOTION_COMMAND_STOP
} Motion_CommandType;

typedef struct
{
    Motion_CommandType type;
    float target_value;
    float max_speed;
} Motion_Command;

typedef struct
{
    int16_t start_pwm;
    int16_t cruise_pwm;
    int16_t end_pwm;
    int16_t accel_pwm_per_s;
    int16_t decel_pwm_per_s;
    int32_t brake_distance_counts;
    int16_t min_pwm;
    int16_t max_pwm;
    int16_t straight_kp;
    int16_t straight_ki;
    int16_t straight_kd;
    int16_t correction_max;
    int16_t wall_kp;
    int16_t wall_ki;
    int16_t wall_kd;
    int16_t wall_correction_max;
    int16_t total_correction_max;
    uint8_t wall_invert;
    float turn_left_90_target_deg;
    float turn_right_90_target_deg;
    float turn_180_target_deg;
    float turn_90_slowdown_deg;
    float turn_180_slowdown_deg;
    uint16_t turn_90_slow_percent;
    uint16_t turn_180_slow_percent;
    uint16_t turn_settle_ms;
} Motion_ProfileConfig;

typedef enum
{
    MOTION_WALL_CONTROL_ENCODERS_ONLY = 0,
    MOTION_WALL_CONTROL_BOTH_WALLS,
    MOTION_WALL_CONTROL_LEFT_WALL,
    MOTION_WALL_CONTROL_RIGHT_WALL,
    MOTION_WALL_CONTROL_OPEN,
    MOTION_WALL_CONTROL_INVALID_WINDOW,
    MOTION_WALL_CONTROL_CORNER
} Motion_WallControlMode;

typedef struct
{
    int32_t target_counts;
    int32_t traveled_counts;
    int32_t remaining_counts;
    int32_t encoder_error;
    int32_t encoder_integral;
    int32_t encoder_derivative;
    int32_t lateral_error;
    int32_t lateral_integral;
    int32_t lateral_derivative;
    int16_t encoder_correction;
    int16_t wall_correction;
    int16_t correction;
    int16_t left_pwm;
    int16_t right_pwm;
    int16_t current_pwm;
    Motion_WallControlMode wall_mode;
    uint8_t percent;
} Motion_Progress;

typedef enum
{
    MOTION_ERROR_NONE = 0,
    MOTION_ERROR_TIMEOUT = 0x01,
    MOTION_ERROR_LEFT_ENCODER_STALLED = 0x02,
    MOTION_ERROR_RIGHT_ENCODER_STALLED = 0x04,
    MOTION_ERROR_REVERSE_MOTION = 0x08,
    MOTION_ERROR_INVALID_TARGET = 0x10,
    MOTION_ERROR_GYRO = 0x20
} Motion_ErrorFlags;

typedef struct
{
    Encoder_HandleTypeDef *left_encoder;
    Encoder_HandleTypeDef *right_encoder;
    Gyro_HandleTypeDef *gyro;
    WallDetection_HandleTypeDef *wall_detection;
    Motion_State state;
    Motion_Command command;
    Motion_ProfileConfig profile;
    Motion_Progress progress;
    Motion_WallControlMode last_wall_pid_mode;
    uint32_t elapsed_ms;
    uint32_t brake_start_ms;
    uint32_t last_motion_ms;
    uint32_t last_left_motion_ms;
    uint32_t last_right_motion_ms;
    int32_t last_average_counts;
    int32_t last_left_counts;
    int32_t last_right_counts;
    int32_t last_encoder_error;
    int32_t last_lateral_error;
    float encoder_integral_error;
    float lateral_integral_error;
    int16_t filtered_wall_correction;
    uint16_t last_side_left;
    uint16_t last_side_right;
    uint8_t side_reference_valid;
    uint8_t left_wall_loss_count;
    uint8_t right_wall_loss_count;
    uint8_t encoder_pid_ready;
    uint8_t wall_pid_ready;
    uint8_t wall_control_enabled;
    uint8_t single_wall_latch;
    uint8_t wall_presence_initialized;
    uint8_t center_left_wall;
    uint8_t center_right_wall;
    uint8_t center_left_confirm;
    uint8_t center_right_confirm;
    uint8_t turn_is_180;
    uint8_t turn_slowdown_applied;
    uint8_t error_flags;
    float distance_mm;
    float angle_deg;
    float turn_start_angle_deg;
    float turn_target_abs_deg;
} Motion_HandleTypeDef;

void Motion_Init(Motion_HandleTypeDef *motion,
                 Encoder_HandleTypeDef *left_encoder,
                 Encoder_HandleTypeDef *right_encoder,
                 Gyro_HandleTypeDef *gyro);
void Motion_SetProfile(Motion_HandleTypeDef *motion, const Motion_ProfileConfig *profile);
Motion_ProfileConfig Motion_GetProfile(const Motion_HandleTypeDef *motion);
void Motion_SetWallDetection(Motion_HandleTypeDef *motion, WallDetection_HandleTypeDef *wall_detection);
void Motion_EnableWallControl(Motion_HandleTypeDef *motion, uint8_t enable);
void Motion_StartStraightCounts(Motion_HandleTypeDef *motion, int32_t target_counts);
void Motion_StartMoveCells(Motion_HandleTypeDef *motion, uint8_t cells);
void Motion_StartCorridorCells(Motion_HandleTypeDef *motion, uint8_t cells);
void Motion_StartForwardCells(Motion_HandleTypeDef *motion, uint8_t cells, float speed_mm_s);
void Motion_StartTurnDegrees(Motion_HandleTypeDef *motion, float degrees, float speed_dps);
void Motion_Stop(Motion_HandleTypeDef *motion);
void Motion_Update(Motion_HandleTypeDef *motion, float dt_seconds);

Motion_State Motion_GetState(const Motion_HandleTypeDef *motion);
Motion_Progress Motion_GetProgress(const Motion_HandleTypeDef *motion);
uint8_t Motion_IsBusy(const Motion_HandleTypeDef *motion);
uint8_t Motion_IsFinished(const Motion_HandleTypeDef *motion);
uint8_t Motion_HasError(const Motion_HandleTypeDef *motion);
uint8_t Motion_GetErrorFlags(const Motion_HandleTypeDef *motion);
void Motion_Abort(Motion_HandleTypeDef *motion);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_H */
