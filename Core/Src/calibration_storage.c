#pragma GCC optimize ("Os")

#include "calibration_storage.h"
#include "micromouse_config.h"
#include "stm32f1xx_hal.h"
#include <string.h>

#define CAL_STORAGE_MAGIC   0x4D4D4341UL
#define CAL_STORAGE_VERSION 11UL
#define CAL_STORAGE_VERSION_V10 10UL
#define CAL_STORAGE_VERSION_V9 9UL
#define CAL_STORAGE_VERSION_V8 8UL
#define CAL_STORAGE_VERSION_V7 7UL
#define CAL_STORAGE_VERSION_V6 6UL
#define CAL_STORAGE_VERSION_V5 5UL
#define CAL_STORAGE_VERSION_V4 4UL

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    int16_t motion_wall_kp;
    int16_t motion_wall_ki;
    int16_t motion_wall_kd;
    int16_t motion_wall_correction_max;
    int16_t motion_total_correction_max;
    uint16_t motion_wall_invert;
    float motion_turn_left_90_target_deg;
    float motion_turn_right_90_target_deg;
    float motion_turn_180_target_deg;
    float motion_turn_90_slowdown_deg;
    float motion_turn_180_slowdown_deg;
    uint16_t motion_turn_90_slow_percent;
    uint16_t motion_turn_180_slow_percent;
    uint16_t motion_turn_settle_ms;
    uint16_t reserved3;
    int16_t slalom_base_pwm;
    int16_t slalom_kp;
    float slalom_left_target_deg;
    float slalom_right_target_deg;
    int32_t slalom_entry_counts;
    int32_t slalom_exit_counts;
    int16_t slalom_min_correction_pwm;
    int16_t slalom_max_correction_pwm;
    uint16_t slalom_timeout_ms;
    uint16_t slalom_finish_brake_ms;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV10_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    int16_t motion_wall_kp;
    int16_t motion_wall_ki;
    int16_t motion_wall_kd;
    int16_t motion_wall_correction_max;
    int16_t motion_total_correction_max;
    uint16_t motion_wall_invert;
    float motion_turn_left_90_target_deg;
    float motion_turn_right_90_target_deg;
    float motion_turn_180_target_deg;
    float motion_turn_90_slowdown_deg;
    float motion_turn_180_slowdown_deg;
    uint16_t motion_turn_90_slow_percent;
    uint16_t motion_turn_180_slow_percent;
    uint16_t motion_turn_settle_ms;
    uint16_t reserved3;
    int16_t slalom_base_pwm;
    int16_t slalom_kp;
    float slalom_left_target_deg;
    float slalom_right_target_deg;
    int32_t slalom_entry_counts;
    int32_t slalom_exit_counts;
    int16_t slalom_min_correction_pwm;
    int16_t slalom_max_correction_pwm;
    uint16_t slalom_timeout_ms;
    uint16_t slalom_finish_brake_ms;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    int16_t front_align_approach_pwm;
    int16_t front_align_align_pwm;
    int16_t front_align_reverse_pwm;
    int16_t front_align_correction_max;
    int16_t front_align_kp;
    int16_t front_align_error_divisor;
    int16_t front_align_correction_sign;
    uint16_t front_align_target_band;
    int16_t front_align_angle_band;
    uint8_t front_align_stable_samples;
    uint8_t front_align_continuous_mode;
    uint16_t front_align_no_wall_timeout_ms;
    uint16_t front_align_timeout_ms;
    uint16_t front_align_brake_ms;
    uint16_t front_align_reserved;
    uint32_t checksum;
} CalibrationFlashRecord_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    int16_t motion_wall_kp;
    int16_t motion_wall_ki;
    int16_t motion_wall_kd;
    int16_t motion_wall_correction_max;
    int16_t motion_total_correction_max;
    uint16_t motion_wall_invert;
    float motion_turn_left_90_target_deg;
    float motion_turn_right_90_target_deg;
    float motion_turn_180_target_deg;
    float motion_turn_90_slowdown_deg;
    float motion_turn_180_slowdown_deg;
    uint16_t motion_turn_90_slow_percent;
    uint16_t motion_turn_180_slow_percent;
    uint16_t motion_turn_settle_ms;
    uint16_t reserved3;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV9_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    int16_t motion_wall_kp;
    int16_t motion_wall_ki;
    int16_t motion_wall_kd;
    int16_t motion_wall_correction_max;
    int16_t motion_total_correction_max;
    uint16_t motion_wall_invert;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV7_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    int16_t motion_wall_kp;
    int16_t motion_wall_ki;
    int16_t motion_wall_kd;
    int16_t motion_wall_correction_max;
    int16_t motion_single_wall_correction_max;
    int16_t motion_total_correction_max;
    uint16_t motion_wall_invert;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV8_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    int16_t motion_wall_kp;
    int16_t motion_wall_ki;
    int16_t motion_wall_kd;
    int16_t motion_wall_correction_max;
    int16_t motion_total_correction_max;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV6_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint16_t wall_side_left_reference;
    uint16_t wall_side_right_reference;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV5_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
    uint8_t reserved;
    int16_t motion_start_pwm;
    int16_t motion_cruise_pwm;
    int16_t motion_end_pwm;
    int16_t motion_accel_pwm_per_s;
    int16_t motion_decel_pwm_per_s;
    int32_t motion_brake_distance_counts;
    int16_t motion_min_pwm;
    int16_t motion_max_pwm;
    int16_t motion_straight_kp;
    int16_t motion_straight_ki;
    int16_t motion_straight_kd;
    int16_t motion_correction_max;
    uint16_t wall_front_left_on;
    uint16_t wall_front_left_off;
    uint16_t wall_front_right_on;
    uint16_t wall_front_right_off;
    uint16_t wall_side_left_on;
    uint16_t wall_side_left_off;
    uint16_t wall_side_right_on;
    uint16_t wall_side_right_off;
    uint16_t wall_front_left_strong_on;
    uint16_t wall_front_right_strong_on;
    uint8_t wall_min_votes;
    uint8_t reserved2;
    float wall_side_valid_progress_min;
    float wall_side_valid_progress_max;
    uint32_t checksum;
} CalibrationFlashRecordV4_t;

static CalibrationData_t calibration_storage_data = {
    MM_ENCODER_COUNTS_PER_CELL,
    MM_ENCODER_CALIBRATION_PWM,
    MM_ENCODER_CALIBRATION_TEST_CELLS,
    MM_MOTION_START_PWM,
    MM_MOTION_CRUISE_PWM,
    MM_MOTION_END_PWM,
    MM_MOTION_ACCEL_PWM_PER_S,
    MM_MOTION_DECEL_PWM_PER_S,
    MM_MOTION_BRAKE_DISTANCE_COUNTS,
    MM_MOTION_MIN_PWM,
    MM_MOTION_MAX_PWM,
    MM_MOTION_STRAIGHT_KP,
    MM_MOTION_STRAIGHT_KI,
    MM_MOTION_STRAIGHT_KD,
    MM_MOTION_CORRECTION_MAX,
    MM_MOTION_WALL_KP,
    MM_MOTION_WALL_KI,
    MM_MOTION_WALL_KD,
    MM_MOTION_WALL_CORRECTION_MAX,
    MM_MOTION_TOTAL_CORRECTION_MAX,
    MM_MOTION_WALL_INVERT,
    MM_MOTION_TURN_LEFT_90_TARGET_DEG,
    MM_MOTION_TURN_RIGHT_90_TARGET_DEG,
    MM_MOTION_TURN_180_TARGET_DEG,
    MM_MOTION_TURN_90_SLOWDOWN_DEG,
    MM_MOTION_TURN_180_SLOWDOWN_DEG,
    MM_MOTION_TURN_90_SLOW_PERCENT,
    MM_MOTION_TURN_180_SLOW_PERCENT,
    MM_MOTION_TURN_SETTLE_MS,
    {
        MM_SLALOM_BASE_PWM,
        MM_SLALOM_U_PWM,
        MM_SLALOM_KP,
        MM_SLALOM_LEFT_TARGET_DEG,
        MM_SLALOM_RIGHT_TARGET_DEG,
        MM_SLALOM_ENTRY_COUNTS,
        MM_SLALOM_EXIT_COUNTS,
        MM_SLALOM_CHAIN_COUNTS,
        MM_SLALOM_U_COUNTS,
        MM_SLALOM_U_EXIT_COUNTS,
        MM_SLALOM_CHAIN_CORRIDOR_MIN_DEG,
        MM_SLALOM_MIN_CORRECTION_PWM,
        MM_SLALOM_MAX_CORRECTION_PWM,
        MM_SLALOM_TIMEOUT_MS,
        MM_SLALOM_FINISH_BRAKE_MS
    },
    {
        MM_FRONT_ALIGN_APPROACH_PWM,
        MM_FRONT_ALIGN_ALIGN_PWM,
        MM_FRONT_ALIGN_REVERSE_PWM,
        MM_FRONT_ALIGN_CORRECTION_MAX,
        MM_FRONT_ALIGN_TARGET_BAND,
        MM_FRONT_ALIGN_ANGLE_BAND
    },
    {
        {MM_WALL_FRONT_LEFT_ON, MM_WALL_FRONT_LEFT_OFF},
        {MM_WALL_FRONT_RIGHT_ON, MM_WALL_FRONT_RIGHT_OFF},
        {MM_WALL_SIDE_LEFT_ON, MM_WALL_SIDE_LEFT_OFF},
        {MM_WALL_SIDE_RIGHT_ON, MM_WALL_SIDE_RIGHT_OFF},
        MM_WALL_FRONT_LEFT_STRONG_ON,
        MM_WALL_FRONT_RIGHT_STRONG_ON,
        MM_WALL_SIDE_LEFT_REFERENCE,
        MM_WALL_SIDE_RIGHT_REFERENCE,
        MM_WALL_MIN_VOTES,
        MM_WALL_SIDE_VALID_PROGRESS_MIN,
        MM_WALL_SIDE_VALID_PROGRESS_MAX
    },
    0U
};

static uint32_t CalibrationStorage_FloatBits(float value)
{
    uint32_t bits;

    (void)memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static uint32_t CalibrationStorage_Checksum(const CalibrationFlashRecord_t *record)
{
    uint32_t checksum = 0xA5A55A5AUL;

    checksum ^= record->magic;
    checksum ^= record->version;
    checksum ^= record->encoder_counts_per_cell;
    checksum ^= (uint32_t)((uint16_t)record->encoder_calibration_pwm);
    checksum ^= (uint32_t)record->encoder_calibration_cells;
    checksum ^= (uint32_t)record->reserved;
    checksum ^= (uint32_t)((uint16_t)record->motion_start_pwm);
    checksum ^= (uint32_t)((uint16_t)record->motion_cruise_pwm);
    checksum ^= (uint32_t)((uint16_t)record->motion_end_pwm);
    checksum ^= (uint32_t)((uint16_t)record->motion_accel_pwm_per_s);
    checksum ^= (uint32_t)((uint16_t)record->motion_decel_pwm_per_s);
    checksum ^= (uint32_t)record->motion_brake_distance_counts;
    checksum ^= (uint32_t)((uint16_t)record->motion_min_pwm);
    checksum ^= (uint32_t)((uint16_t)record->motion_max_pwm);
    checksum ^= (uint32_t)((uint16_t)record->motion_straight_kp);
    checksum ^= (uint32_t)((uint16_t)record->motion_straight_ki);
    checksum ^= (uint32_t)((uint16_t)record->motion_straight_kd);
    checksum ^= (uint32_t)((uint16_t)record->motion_correction_max);
    checksum ^= (uint32_t)((uint16_t)record->motion_wall_kp);
    checksum ^= (uint32_t)((uint16_t)record->motion_wall_ki);
    checksum ^= (uint32_t)((uint16_t)record->motion_wall_kd);
    checksum ^= (uint32_t)((uint16_t)record->motion_wall_correction_max);
    checksum ^= (uint32_t)((uint16_t)record->motion_total_correction_max);
    checksum ^= (uint32_t)record->motion_wall_invert;
    checksum ^= CalibrationStorage_FloatBits(record->motion_turn_left_90_target_deg);
    checksum ^= CalibrationStorage_FloatBits(record->motion_turn_right_90_target_deg);
    checksum ^= CalibrationStorage_FloatBits(record->motion_turn_180_target_deg);
    checksum ^= CalibrationStorage_FloatBits(record->motion_turn_90_slowdown_deg);
    checksum ^= CalibrationStorage_FloatBits(record->motion_turn_180_slowdown_deg);
    checksum ^= (uint32_t)record->motion_turn_90_slow_percent;
    checksum ^= (uint32_t)record->motion_turn_180_slow_percent;
    checksum ^= (uint32_t)record->motion_turn_settle_ms;
    checksum ^= (uint32_t)record->reserved3;
    checksum ^= (uint32_t)((uint16_t)record->slalom_base_pwm);
    checksum ^= (uint32_t)((uint16_t)record->slalom_kp);
    checksum ^= CalibrationStorage_FloatBits(record->slalom_left_target_deg);
    checksum ^= CalibrationStorage_FloatBits(record->slalom_right_target_deg);
    checksum ^= (uint32_t)record->slalom_entry_counts;
    checksum ^= (uint32_t)record->slalom_exit_counts;
    checksum ^= (uint32_t)((uint16_t)record->slalom_min_correction_pwm);
    checksum ^= (uint32_t)((uint16_t)record->slalom_max_correction_pwm);
    checksum ^= (uint32_t)record->slalom_timeout_ms;
    checksum ^= (uint32_t)record->slalom_finish_brake_ms;
    checksum ^= (uint32_t)record->wall_front_left_on;
    checksum ^= (uint32_t)record->wall_front_left_off;
    checksum ^= (uint32_t)record->wall_front_right_on;
    checksum ^= (uint32_t)record->wall_front_right_off;
    checksum ^= (uint32_t)record->wall_side_left_on;
    checksum ^= (uint32_t)record->wall_side_left_off;
    checksum ^= (uint32_t)record->wall_side_right_on;
    checksum ^= (uint32_t)record->wall_side_right_off;
    checksum ^= (uint32_t)record->wall_front_left_strong_on;
    checksum ^= (uint32_t)record->wall_front_right_strong_on;
    checksum ^= (uint32_t)record->wall_side_left_reference;
    checksum ^= (uint32_t)record->wall_side_right_reference;
    checksum ^= (uint32_t)record->wall_min_votes;
    checksum ^= (uint32_t)record->reserved2;
    checksum ^= CalibrationStorage_FloatBits(record->wall_side_valid_progress_min);
    checksum ^= CalibrationStorage_FloatBits(record->wall_side_valid_progress_max);
    checksum ^= (uint32_t)((uint16_t)record->front_align_approach_pwm);
    checksum ^= (uint32_t)((uint16_t)record->front_align_align_pwm);
    checksum ^= (uint32_t)((uint16_t)record->front_align_reverse_pwm);
    checksum ^= (uint32_t)((uint16_t)record->front_align_correction_max);
    checksum ^= (uint32_t)((uint16_t)record->front_align_kp);
    checksum ^= (uint32_t)((uint16_t)record->front_align_error_divisor);
    checksum ^= (uint32_t)((uint16_t)record->front_align_correction_sign);
    checksum ^= (uint32_t)record->front_align_target_band;
    checksum ^= (uint32_t)((uint16_t)record->front_align_angle_band);
    checksum ^= (uint32_t)record->front_align_stable_samples;
    checksum ^= (uint32_t)record->front_align_continuous_mode;
    checksum ^= (uint32_t)record->front_align_no_wall_timeout_ms;
    checksum ^= (uint32_t)record->front_align_timeout_ms;
    checksum ^= (uint32_t)record->front_align_brake_ms;
    checksum ^= (uint32_t)record->front_align_reserved;

    return checksum;
}

static uint32_t CalibrationStorage_ChecksumV10(const CalibrationFlashRecordV10_t *record)
{
    CalibrationFlashRecord_t temp;

    (void)memset(&temp, 0, sizeof(temp));
    (void)memcpy(&temp, record, sizeof(CalibrationFlashRecordV10_t) - sizeof(uint32_t));
    return CalibrationStorage_Checksum(&temp);
}

static const CalibrationFlashRecord_t *CalibrationStorage_FlashRecord(void)
{
    return (const CalibrationFlashRecord_t *)MM_FLASH_STORAGE_ADDRESS;
}

static const CalibrationFlashRecordV10_t *CalibrationStorage_FlashRecordV10(void)
{
    return (const CalibrationFlashRecordV10_t *)MM_FLASH_STORAGE_ADDRESS;
}

static int16_t CalibrationStorage_LimitMovementPwm(int16_t pwm)
{
    if (pwm < MM_ENCODER_CALIBRATION_PWM_MIN)
    {
        return MM_ENCODER_CALIBRATION_PWM_MIN;
    }
    if (pwm > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    return pwm;
}

static void CalibrationStorage_ApplyCommonMovementPwm(int16_t pwm)
{
    int16_t limited_pwm = CalibrationStorage_LimitMovementPwm(pwm);

    /*
     * PWM comun de avance:
     * - CAL lo usa como PWM de calibracion de encoder.
     * - MMOVE/MCOR lo usan como PWM de crucero del perfil de movimiento.
     */
    calibration_storage_data.encoder_calibration_pwm = limited_pwm;
    calibration_storage_data.motion_cruise_pwm = limited_pwm;
    calibration_storage_data.motion_max_pwm = MM_MOTOR_COMMAND_MAX;

    if (calibration_storage_data.motion_start_pwm > limited_pwm)
    {
        calibration_storage_data.motion_start_pwm = limited_pwm;
    }
    if (calibration_storage_data.motion_end_pwm > limited_pwm)
    {
        calibration_storage_data.motion_end_pwm = limited_pwm;
    }
}

static uint8_t CalibrationStorage_IsRecordValid(const CalibrationFlashRecord_t *record)
{
    if ((record->magic != CAL_STORAGE_MAGIC) || (record->version != CAL_STORAGE_VERSION))
    {
        return 0U;
    }

    return (record->checksum == CalibrationStorage_Checksum(record)) ? 1U : 0U;
}

static uint8_t CalibrationStorage_IsRecordValidV10(const CalibrationFlashRecordV10_t *record)
{
    if ((record->magic != CAL_STORAGE_MAGIC) || (record->version != CAL_STORAGE_VERSION_V10))
    {
        return 0U;
    }

    return (record->checksum == CalibrationStorage_ChecksumV10(record)) ? 1U : 0U;
}

static CalibrationStorageStatus_t CalibrationStorage_SaveCurrentData(void)
{
    FLASH_EraseInitTypeDef erase;
    CalibrationFlashRecord_t record;
    uint32_t page_error = 0U;
    uint32_t address = MM_FLASH_STORAGE_ADDRESS;
    const uint16_t *halfwords = (const uint16_t *)&record;
    uint32_t halfword_count = (uint32_t)(sizeof(record) / sizeof(uint16_t));
    uint32_t i;
    HAL_StatusTypeDef status;

    record.magic = CAL_STORAGE_MAGIC;
    record.version = CAL_STORAGE_VERSION;
    record.encoder_counts_per_cell = calibration_storage_data.encoder_counts_per_cell;
    record.encoder_calibration_pwm = calibration_storage_data.encoder_calibration_pwm;
    record.encoder_calibration_cells = calibration_storage_data.encoder_calibration_cells;
    record.reserved = (uint8_t)calibration_storage_data.slalom_config.u_counts;
    record.motion_start_pwm = calibration_storage_data.motion_start_pwm;
    record.motion_cruise_pwm = calibration_storage_data.motion_cruise_pwm;
    record.motion_end_pwm = calibration_storage_data.motion_end_pwm;
    record.motion_accel_pwm_per_s = calibration_storage_data.motion_accel_pwm_per_s;
    record.motion_decel_pwm_per_s = calibration_storage_data.motion_decel_pwm_per_s;
    record.motion_brake_distance_counts = calibration_storage_data.motion_brake_distance_counts;
    record.motion_min_pwm = calibration_storage_data.motion_min_pwm;
    record.motion_max_pwm = calibration_storage_data.motion_max_pwm;
    record.motion_straight_kp = calibration_storage_data.motion_straight_kp;
    record.motion_straight_ki = calibration_storage_data.motion_straight_ki;
    record.motion_straight_kd = calibration_storage_data.motion_straight_kd;
    record.motion_correction_max = calibration_storage_data.motion_correction_max;
    record.motion_wall_kp = calibration_storage_data.motion_wall_kp;
    record.motion_wall_ki = calibration_storage_data.motion_wall_ki;
    record.motion_wall_kd = calibration_storage_data.motion_wall_kd;
    record.motion_wall_correction_max = calibration_storage_data.motion_wall_correction_max;
    record.motion_total_correction_max = calibration_storage_data.motion_total_correction_max;
    record.motion_wall_invert =
        ((uint16_t)((uint16_t)calibration_storage_data.slalom_config.u_pwm << 1)) |
        (uint16_t)(calibration_storage_data.motion_wall_invert & 0x01U);
    record.motion_turn_left_90_target_deg = calibration_storage_data.motion_turn_left_90_target_deg;
    record.motion_turn_right_90_target_deg = calibration_storage_data.motion_turn_right_90_target_deg;
    record.motion_turn_180_target_deg = calibration_storage_data.motion_turn_180_target_deg;
    record.motion_turn_90_slowdown_deg = calibration_storage_data.motion_turn_90_slowdown_deg;
    record.motion_turn_180_slowdown_deg = calibration_storage_data.motion_turn_180_slowdown_deg;
    record.motion_turn_90_slow_percent = calibration_storage_data.motion_turn_90_slow_percent;
    record.motion_turn_180_slow_percent = calibration_storage_data.motion_turn_180_slow_percent;
    record.motion_turn_settle_ms = calibration_storage_data.motion_turn_settle_ms;
    record.reserved3 =
        (((uint16_t)calibration_storage_data.slalom_config.u_exit_counts) << 8) |
        ((uint16_t)calibration_storage_data.slalom_config.chain_counts & 0x00FFU);
    record.slalom_base_pwm = calibration_storage_data.slalom_config.base_pwm;
    record.slalom_kp = calibration_storage_data.slalom_config.kp;
    record.slalom_left_target_deg = calibration_storage_data.slalom_config.left_target_deg;
    record.slalom_right_target_deg = calibration_storage_data.slalom_config.right_target_deg;
    record.slalom_entry_counts = calibration_storage_data.slalom_config.entry_counts;
    record.slalom_exit_counts = calibration_storage_data.slalom_config.exit_counts;
    record.slalom_min_correction_pwm = calibration_storage_data.slalom_config.min_correction_pwm;
    record.slalom_max_correction_pwm = calibration_storage_data.slalom_config.max_correction_pwm;
    record.slalom_timeout_ms = calibration_storage_data.slalom_config.timeout_ms;
    record.slalom_finish_brake_ms = calibration_storage_data.slalom_config.finish_brake_ms;
    record.wall_front_left_on = calibration_storage_data.wall_thresholds.front_left.on;
    record.wall_front_left_off = calibration_storage_data.wall_thresholds.front_left.off;
    record.wall_front_right_on = calibration_storage_data.wall_thresholds.front_right.on;
    record.wall_front_right_off = calibration_storage_data.wall_thresholds.front_right.off;
    record.wall_side_left_on = calibration_storage_data.wall_thresholds.side_left.on;
    record.wall_side_left_off = calibration_storage_data.wall_thresholds.side_left.off;
    record.wall_side_right_on = calibration_storage_data.wall_thresholds.side_right.on;
    record.wall_side_right_off = calibration_storage_data.wall_thresholds.side_right.off;
    record.wall_front_left_strong_on = calibration_storage_data.wall_thresholds.front_left_strong_on;
    record.wall_front_right_strong_on = calibration_storage_data.wall_thresholds.front_right_strong_on;
    record.wall_side_left_reference = calibration_storage_data.wall_thresholds.side_left_reference;
    record.wall_side_right_reference = calibration_storage_data.wall_thresholds.side_right_reference;
    record.wall_min_votes = calibration_storage_data.wall_thresholds.min_votes;
    record.reserved2 = (uint8_t)((calibration_storage_data.slalom_config.chain_corridor_min_deg * 2.0f) + 0.5f);
    record.wall_side_valid_progress_min = calibration_storage_data.wall_thresholds.side_valid_progress_min;
    record.wall_side_valid_progress_max = calibration_storage_data.wall_thresholds.side_valid_progress_max;
    record.front_align_approach_pwm = calibration_storage_data.front_alignment_config.approach_pwm;
    record.front_align_align_pwm = calibration_storage_data.front_alignment_config.align_pwm;
    record.front_align_reverse_pwm = calibration_storage_data.front_alignment_config.reverse_pwm;
    record.front_align_correction_max = calibration_storage_data.front_alignment_config.max_correction;
    record.front_align_kp = 1;
    record.front_align_error_divisor = 0;
    record.front_align_correction_sign = -1;
    record.front_align_target_band = calibration_storage_data.front_alignment_config.target_band;
    record.front_align_angle_band = calibration_storage_data.front_alignment_config.angle_band;
    record.front_align_stable_samples = MM_FRONT_ALIGN_STABLE_SAMPLES;
    record.front_align_continuous_mode = 0U;
    record.front_align_no_wall_timeout_ms = 0U;
    record.front_align_timeout_ms = 0U;
    record.front_align_brake_ms = 0U;
    record.front_align_reserved = 0U;
    record.checksum = CalibrationStorage_Checksum(&record);

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.PageAddress = MM_FLASH_STORAGE_ADDRESS;
    erase.NbPages = 1U;

    status = HAL_FLASHEx_Erase(&erase, &page_error);
    if (status == HAL_OK)
    {
        for (i = 0U; i < halfword_count; i++)
        {
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address, halfwords[i]);
            if (status != HAL_OK)
            {
                break;
            }
            address += 2U;
        }
    }

    HAL_FLASH_Lock();

    if ((status != HAL_OK) || (CalibrationStorage_IsRecordValid(CalibrationStorage_FlashRecord()) == 0U))
    {
        return CAL_STORAGE_STATUS_ERROR;
    }

    calibration_storage_data.valid = 1U;
    return CAL_STORAGE_STATUS_OK;
}

void CalibrationStorage_Init(void)
{
    CalibrationData_t loaded;

    if (CalibrationStorage_Load(&loaded) == CAL_STORAGE_STATUS_OK)
    {
        calibration_storage_data = loaded;
        CalibrationStorage_ApplyCommonMovementPwm(calibration_storage_data.encoder_calibration_pwm);
    }
}

static void CalibrationStorage_SetDefaultSlalomConfig(CalibrationData_t *data)
{
    if (data == 0)
    {
        return;
    }

    data->slalom_config.base_pwm = MM_SLALOM_BASE_PWM;
    data->slalom_config.u_pwm = MM_SLALOM_U_PWM;
    data->slalom_config.kp = MM_SLALOM_KP;
    data->slalom_config.left_target_deg = MM_SLALOM_LEFT_TARGET_DEG;
    data->slalom_config.right_target_deg = MM_SLALOM_RIGHT_TARGET_DEG;
    data->slalom_config.entry_counts = MM_SLALOM_ENTRY_COUNTS;
    data->slalom_config.exit_counts = MM_SLALOM_EXIT_COUNTS;
    data->slalom_config.chain_counts = MM_SLALOM_CHAIN_COUNTS;
    data->slalom_config.u_counts = MM_SLALOM_U_COUNTS;
    data->slalom_config.u_exit_counts = MM_SLALOM_U_EXIT_COUNTS;
    data->slalom_config.chain_corridor_min_deg = MM_SLALOM_CHAIN_CORRIDOR_MIN_DEG;
    data->slalom_config.min_correction_pwm = MM_SLALOM_MIN_CORRECTION_PWM;
    data->slalom_config.max_correction_pwm = MM_SLALOM_MAX_CORRECTION_PWM;
    data->slalom_config.timeout_ms = MM_SLALOM_TIMEOUT_MS;
    data->slalom_config.finish_brake_ms = MM_SLALOM_FINISH_BRAKE_MS;
}

static void CalibrationStorage_SetDefaultFrontAlignmentConfig(CalibrationData_t *data)
{
    if (data == 0)
    {
        return;
    }

    data->front_alignment_config.approach_pwm = MM_FRONT_ALIGN_APPROACH_PWM;
    data->front_alignment_config.align_pwm = MM_FRONT_ALIGN_ALIGN_PWM;
    data->front_alignment_config.reverse_pwm = MM_FRONT_ALIGN_REVERSE_PWM;
    data->front_alignment_config.max_correction = MM_FRONT_ALIGN_CORRECTION_MAX;
    data->front_alignment_config.target_band = MM_FRONT_ALIGN_TARGET_BAND;
    data->front_alignment_config.angle_band = MM_FRONT_ALIGN_ANGLE_BAND;
}

static uint8_t CalibrationStorage_IsSlalomConfigValid(const Slalom_Config *config)
{
    if (config == 0)
    {
        return 0U;
    }
    if ((config->base_pwm < 0) || (config->base_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->u_pwm < 0) || (config->u_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->kp < 0) ||
        (config->left_target_deg < 10.0f) || (config->left_target_deg > 180.0f) ||
        (config->right_target_deg < 10.0f) || (config->right_target_deg > 180.0f) ||
        (config->entry_counts < 0) || (config->exit_counts < 0) ||
        (config->chain_counts < 0) || (config->chain_counts > 255L) ||
        (config->u_counts < 0) || (config->u_counts > 255L) ||
        (config->u_exit_counts < 0) || (config->u_exit_counts > 255L) ||
        (config->chain_corridor_min_deg < 0.0f) ||
        (config->chain_corridor_min_deg > 127.5f) ||
        (config->min_correction_pwm < 0) ||
        (config->max_correction_pwm < config->min_correction_pwm) ||
        (config->max_correction_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->timeout_ms == 0U) || (config->finish_brake_ms == 0U))
    {
        return 0U;
    }
    return 1U;
}

static uint8_t CalibrationStorage_IsFrontAlignmentConfigValid(const FrontAlignment_Config *config)
{
    if (config == 0)
    {
        return 0U;
    }
    if ((config->approach_pwm < 0) || (config->approach_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->align_pwm < 0) || (config->align_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->reverse_pwm < 0) || (config->reverse_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->max_correction < 0) || (config->max_correction > MM_MOTOR_COMMAND_MAX) ||
        (config->target_band == 0U) ||
        (config->angle_band < -4095) ||
        (config->angle_band > 4095))
    {
        return 0U;
    }
    return 1U;
}

static void CalibrationStorage_LoadFromV10(CalibrationData_t *data, const CalibrationFlashRecordV10_t *record)
{
    if ((data == 0) || (record == 0))
    {
        return;
    }

    data->encoder_counts_per_cell = record->encoder_counts_per_cell;
    data->encoder_calibration_pwm = record->encoder_calibration_pwm;
    data->encoder_calibration_cells = record->encoder_calibration_cells;
    data->motion_start_pwm = record->motion_start_pwm;
    data->motion_cruise_pwm = record->motion_cruise_pwm;
    data->motion_end_pwm = record->motion_end_pwm;
    data->motion_accel_pwm_per_s = record->motion_accel_pwm_per_s;
    data->motion_decel_pwm_per_s = record->motion_decel_pwm_per_s;
    data->motion_brake_distance_counts = record->motion_brake_distance_counts;
    data->motion_min_pwm = record->motion_min_pwm;
    data->motion_max_pwm = record->motion_max_pwm;
    data->motion_straight_kp = record->motion_straight_kp;
    data->motion_straight_ki = record->motion_straight_ki;
    data->motion_straight_kd = record->motion_straight_kd;
    data->motion_correction_max = record->motion_correction_max;
    data->motion_wall_kp = record->motion_wall_kp;
    data->motion_wall_ki = record->motion_wall_ki;
    data->motion_wall_kd = record->motion_wall_kd;
    data->motion_wall_correction_max = record->motion_wall_correction_max;
    data->motion_total_correction_max = record->motion_total_correction_max;
    data->motion_wall_invert = (record->motion_wall_invert & 0x01U) ? 1U : 0U;
    data->motion_turn_left_90_target_deg = record->motion_turn_left_90_target_deg;
    data->motion_turn_right_90_target_deg = record->motion_turn_right_90_target_deg;
    data->motion_turn_180_target_deg = record->motion_turn_180_target_deg;
    data->motion_turn_90_slowdown_deg = record->motion_turn_90_slowdown_deg;
    data->motion_turn_180_slowdown_deg = record->motion_turn_180_slowdown_deg;
    data->motion_turn_90_slow_percent = record->motion_turn_90_slow_percent;
    data->motion_turn_180_slow_percent = record->motion_turn_180_slow_percent;
    data->motion_turn_settle_ms = record->motion_turn_settle_ms;
    data->slalom_config.base_pwm = record->slalom_base_pwm;
    data->slalom_config.u_pwm = ((record->motion_wall_invert >> 1) != 0U) ?
                                (int16_t)(record->motion_wall_invert >> 1) :
                                MM_SLALOM_U_PWM;
    data->slalom_config.kp = record->slalom_kp;
    data->slalom_config.left_target_deg = record->slalom_left_target_deg;
    data->slalom_config.right_target_deg = record->slalom_right_target_deg;
    data->slalom_config.entry_counts = record->slalom_entry_counts;
    data->slalom_config.exit_counts = record->slalom_exit_counts;
    data->slalom_config.chain_counts = ((record->reserved3 & 0x00FFU) != 0U) ?
                                       (int32_t)(record->reserved3 & 0x00FFU) :
                                       MM_SLALOM_CHAIN_COUNTS;
    data->slalom_config.u_counts = (record->reserved != 0U) ?
                                   (int32_t)record->reserved :
                                   MM_SLALOM_U_COUNTS;
    data->slalom_config.u_exit_counts = ((record->reserved3 >> 8) != 0U) ?
                                        (int32_t)(record->reserved3 >> 8) :
                                        MM_SLALOM_U_EXIT_COUNTS;
    data->slalom_config.chain_corridor_min_deg = (record->reserved2 != 0U) ?
                                                 (((float)record->reserved2) / 2.0f) :
                                                 MM_SLALOM_CHAIN_CORRIDOR_MIN_DEG;
    data->slalom_config.min_correction_pwm = record->slalom_min_correction_pwm;
    data->slalom_config.max_correction_pwm = record->slalom_max_correction_pwm;
    data->slalom_config.timeout_ms = record->slalom_timeout_ms;
    data->slalom_config.finish_brake_ms = record->slalom_finish_brake_ms;
    if (CalibrationStorage_IsSlalomConfigValid(&data->slalom_config) == 0U)
    {
        CalibrationStorage_SetDefaultSlalomConfig(data);
    }
    CalibrationStorage_SetDefaultFrontAlignmentConfig(data);
    data->wall_thresholds.front_left.on = record->wall_front_left_on;
    data->wall_thresholds.front_left.off = record->wall_front_left_off;
    data->wall_thresholds.front_right.on = record->wall_front_right_on;
    data->wall_thresholds.front_right.off = record->wall_front_right_off;
    data->wall_thresholds.side_left.on = record->wall_side_left_on;
    data->wall_thresholds.side_left.off = record->wall_side_left_off;
    data->wall_thresholds.side_right.on = record->wall_side_right_on;
    data->wall_thresholds.side_right.off = record->wall_side_right_off;
    data->wall_thresholds.front_left_strong_on = record->wall_front_left_strong_on;
    data->wall_thresholds.front_right_strong_on = record->wall_front_right_strong_on;
    data->wall_thresholds.side_left_reference = record->wall_side_left_reference;
    data->wall_thresholds.side_right_reference = record->wall_side_right_reference;
    data->wall_thresholds.min_votes = record->wall_min_votes;
    data->wall_thresholds.side_valid_progress_min = record->wall_side_valid_progress_min;
    data->wall_thresholds.side_valid_progress_max = record->wall_side_valid_progress_max;
    data->valid = 1U;
}

CalibrationStorageStatus_t CalibrationStorage_Load(CalibrationData_t *data)
{
    const CalibrationFlashRecord_t *record = CalibrationStorage_FlashRecord();
    const CalibrationFlashRecordV10_t *record_v10 = CalibrationStorage_FlashRecordV10();

    if (record->magic == 0xFFFFFFFFUL)
    {
        return CAL_STORAGE_STATUS_EMPTY;
    }

    if (CalibrationStorage_IsRecordValid(record) == 0U)
    {
        if (CalibrationStorage_IsRecordValidV10(record_v10) != 0U)
        {
            CalibrationStorage_LoadFromV10(data, record_v10);
            return CAL_STORAGE_STATUS_OK;
        }

        return CAL_STORAGE_STATUS_INVALID;
    }

    if (data != 0)
    {
        data->encoder_counts_per_cell = record->encoder_counts_per_cell;
        data->encoder_calibration_pwm = record->encoder_calibration_pwm;
        data->encoder_calibration_cells = record->encoder_calibration_cells;
        data->motion_start_pwm = record->motion_start_pwm;
        data->motion_cruise_pwm = record->motion_cruise_pwm;
        data->motion_end_pwm = record->motion_end_pwm;
        data->motion_accel_pwm_per_s = record->motion_accel_pwm_per_s;
        data->motion_decel_pwm_per_s = record->motion_decel_pwm_per_s;
        data->motion_brake_distance_counts = record->motion_brake_distance_counts;
        data->motion_min_pwm = record->motion_min_pwm;
        data->motion_max_pwm = record->motion_max_pwm;
        data->motion_straight_kp = record->motion_straight_kp;
        data->motion_straight_ki = record->motion_straight_ki;
        data->motion_straight_kd = record->motion_straight_kd;
        data->motion_correction_max = record->motion_correction_max;
        data->motion_wall_kp = record->motion_wall_kp;
        data->motion_wall_ki = record->motion_wall_ki;
        data->motion_wall_kd = record->motion_wall_kd;
        data->motion_wall_correction_max = record->motion_wall_correction_max;
        data->motion_total_correction_max = record->motion_total_correction_max;
        data->motion_wall_invert = (record->motion_wall_invert & 0x01U) ? 1U : 0U;
        data->motion_turn_left_90_target_deg = record->motion_turn_left_90_target_deg;
        data->motion_turn_right_90_target_deg = record->motion_turn_right_90_target_deg;
        data->motion_turn_180_target_deg = record->motion_turn_180_target_deg;
        data->motion_turn_90_slowdown_deg = record->motion_turn_90_slowdown_deg;
        data->motion_turn_180_slowdown_deg = record->motion_turn_180_slowdown_deg;
        data->motion_turn_90_slow_percent = record->motion_turn_90_slow_percent;
        data->motion_turn_180_slow_percent = record->motion_turn_180_slow_percent;
        data->motion_turn_settle_ms = record->motion_turn_settle_ms;
        data->slalom_config.base_pwm = record->slalom_base_pwm;
        data->slalom_config.u_pwm = ((record->motion_wall_invert >> 1) != 0U) ?
                                    (int16_t)(record->motion_wall_invert >> 1) :
                                    MM_SLALOM_U_PWM;
        data->slalom_config.kp = record->slalom_kp;
        data->slalom_config.left_target_deg = record->slalom_left_target_deg;
        data->slalom_config.right_target_deg = record->slalom_right_target_deg;
        data->slalom_config.entry_counts = record->slalom_entry_counts;
        data->slalom_config.exit_counts = record->slalom_exit_counts;
        data->slalom_config.chain_counts = ((record->reserved3 & 0x00FFU) != 0U) ?
                                           (int32_t)(record->reserved3 & 0x00FFU) :
                                           MM_SLALOM_CHAIN_COUNTS;
        data->slalom_config.u_counts = (record->reserved != 0U) ?
                                       (int32_t)record->reserved :
                                       MM_SLALOM_U_COUNTS;
        data->slalom_config.u_exit_counts = ((record->reserved3 >> 8) != 0U) ?
                                            (int32_t)(record->reserved3 >> 8) :
                                            MM_SLALOM_U_EXIT_COUNTS;
        data->slalom_config.chain_corridor_min_deg = (record->reserved2 != 0U) ?
                                                     (((float)record->reserved2) / 2.0f) :
                                                     MM_SLALOM_CHAIN_CORRIDOR_MIN_DEG;
        data->slalom_config.min_correction_pwm = record->slalom_min_correction_pwm;
        data->slalom_config.max_correction_pwm = record->slalom_max_correction_pwm;
        data->slalom_config.timeout_ms = record->slalom_timeout_ms;
        data->slalom_config.finish_brake_ms = record->slalom_finish_brake_ms;
        if (CalibrationStorage_IsSlalomConfigValid(&data->slalom_config) == 0U)
        {
            CalibrationStorage_SetDefaultSlalomConfig(data);
        }
        data->front_alignment_config.approach_pwm = (record->front_align_approach_pwm != 0) ?
                                                    record->front_align_approach_pwm :
                                                    MM_FRONT_ALIGN_APPROACH_PWM;
        data->front_alignment_config.align_pwm = (record->front_align_align_pwm != 0) ?
                                                 record->front_align_align_pwm :
                                                 MM_FRONT_ALIGN_ALIGN_PWM;
        data->front_alignment_config.reverse_pwm = (record->front_align_reverse_pwm != 0) ?
                                                   record->front_align_reverse_pwm :
                                                   MM_FRONT_ALIGN_REVERSE_PWM;
        data->front_alignment_config.max_correction = record->front_align_correction_max;
        data->front_alignment_config.target_band = record->front_align_target_band;
        data->front_alignment_config.angle_band = record->front_align_angle_band;
        if (CalibrationStorage_IsFrontAlignmentConfigValid(&data->front_alignment_config) == 0U)
        {
            CalibrationStorage_SetDefaultFrontAlignmentConfig(data);
        }
        data->wall_thresholds.front_left.on = record->wall_front_left_on;
        data->wall_thresholds.front_left.off = record->wall_front_left_off;
        data->wall_thresholds.front_right.on = record->wall_front_right_on;
        data->wall_thresholds.front_right.off = record->wall_front_right_off;
        data->wall_thresholds.side_left.on = record->wall_side_left_on;
        data->wall_thresholds.side_left.off = record->wall_side_left_off;
        data->wall_thresholds.side_right.on = record->wall_side_right_on;
        data->wall_thresholds.side_right.off = record->wall_side_right_off;
        data->wall_thresholds.front_left_strong_on = record->wall_front_left_strong_on;
        data->wall_thresholds.front_right_strong_on = record->wall_front_right_strong_on;
        data->wall_thresholds.side_left_reference = record->wall_side_left_reference;
        data->wall_thresholds.side_right_reference = record->wall_side_right_reference;
        data->wall_thresholds.min_votes = record->wall_min_votes;
        data->wall_thresholds.side_valid_progress_min = record->wall_side_valid_progress_min;
        data->wall_thresholds.side_valid_progress_max = record->wall_side_valid_progress_max;
        data->valid = 1U;
    }

    return CAL_STORAGE_STATUS_OK;
}

CalibrationStorageStatus_t CalibrationStorage_SaveEncoderCalibration(uint32_t counts_per_cell,
                                                                     int16_t pwm,
                                                                     uint8_t cells)
{
    if ((counts_per_cell == 0U) || ((cells != 1U) && (cells != 3U) && (cells != 5U)))
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    calibration_storage_data.encoder_counts_per_cell = counts_per_cell;
    calibration_storage_data.encoder_calibration_cells = cells;
    CalibrationStorage_ApplyCommonMovementPwm(pwm);

    return CalibrationStorage_SaveCurrentData();
}

CalibrationStorageStatus_t CalibrationStorage_SaveMovementPwm(int16_t pwm)
{
    CalibrationStorage_ApplyCommonMovementPwm(pwm);
    return CalibrationStorage_SaveCurrentData();
}

CalibrationStorageStatus_t CalibrationStorage_SetEncoderCalibration(uint32_t counts_per_cell,
                                                                    int16_t pwm,
                                                                    uint8_t cells)
{
    if ((counts_per_cell == 0U) || ((cells != 1U) && (cells != 3U) && (cells != 5U)))
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    calibration_storage_data.encoder_counts_per_cell = counts_per_cell;
    calibration_storage_data.encoder_calibration_cells = cells;
    CalibrationStorage_ApplyCommonMovementPwm(pwm);

    return CAL_STORAGE_STATUS_OK;
}

CalibrationStorageStatus_t CalibrationStorage_SaveMotionProfile(int16_t start_pwm,
                                                                int16_t cruise_pwm,
                                                                int16_t end_pwm,
                                                                int16_t accel_pwm_per_s,
                                                                int16_t decel_pwm_per_s,
                                                                int32_t brake_distance_counts,
                                                                int16_t min_pwm,
                                                                int16_t max_pwm,
                                                                int16_t straight_kp,
                                                                int16_t straight_ki,
                                                                int16_t straight_kd,
                                                                int16_t correction_max,
                                                                int16_t wall_kp,
                                                                int16_t wall_ki,
                                                                int16_t wall_kd,
                                                                int16_t wall_correction_max,
                                                                int16_t total_correction_max,
                                                                uint8_t wall_invert,
                                                                float turn_left_90_target_deg,
                                                                float turn_right_90_target_deg,
                                                                float turn_180_target_deg,
                                                                float turn_90_slowdown_deg,
                                                                float turn_180_slowdown_deg,
                                                                uint16_t turn_90_slow_percent,
                                                                uint16_t turn_180_slow_percent,
                                                                uint16_t turn_settle_ms)
{
    if ((start_pwm < 0) || (cruise_pwm < 0) || (end_pwm < 0) ||
        (start_pwm > MM_MOTOR_COMMAND_MAX) || (cruise_pwm > MM_MOTOR_COMMAND_MAX) ||
        (end_pwm > MM_MOTOR_COMMAND_MAX) || (max_pwm > MM_MOTOR_COMMAND_MAX) ||
        (accel_pwm_per_s <= 0) || (decel_pwm_per_s <= 0) ||
        (brake_distance_counts <= 0) || (min_pwm < 0) || (max_pwm < min_pwm) ||
        (straight_kp < 0) || (straight_ki < 0) || (straight_kd < 0) || (correction_max < 0) ||
        (wall_kp < 0) || (wall_ki < 0) || (wall_kd < 0) ||
        (wall_correction_max < 0) || (total_correction_max < 0) ||
        (turn_left_90_target_deg < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (turn_left_90_target_deg > MM_MOTION_TURN_MAX_TARGET_DEG) ||
        (turn_right_90_target_deg < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (turn_right_90_target_deg > MM_MOTION_TURN_MAX_TARGET_DEG) ||
        (turn_180_target_deg < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (turn_180_target_deg > MM_MOTION_TURN_MAX_TARGET_DEG) ||
        (turn_90_slowdown_deg < 0.0f) ||
        (turn_180_slowdown_deg < 0.0f) ||
        (turn_90_slow_percent > 100U) ||
        (turn_180_slow_percent > 100U))
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    calibration_storage_data.motion_start_pwm = start_pwm;
    calibration_storage_data.motion_end_pwm = end_pwm;
    calibration_storage_data.motion_accel_pwm_per_s = accel_pwm_per_s;
    calibration_storage_data.motion_decel_pwm_per_s = decel_pwm_per_s;
    calibration_storage_data.motion_brake_distance_counts = brake_distance_counts;
    calibration_storage_data.motion_min_pwm = min_pwm;
    calibration_storage_data.motion_max_pwm = max_pwm;
    calibration_storage_data.motion_straight_kp = straight_kp;
    calibration_storage_data.motion_straight_ki = straight_ki;
    calibration_storage_data.motion_straight_kd = straight_kd;
    calibration_storage_data.motion_correction_max = correction_max;
    calibration_storage_data.motion_wall_kp = wall_kp;
    calibration_storage_data.motion_wall_ki = wall_ki;
    calibration_storage_data.motion_wall_kd = wall_kd;
    calibration_storage_data.motion_wall_correction_max = wall_correction_max;
    calibration_storage_data.motion_total_correction_max = total_correction_max;
    calibration_storage_data.motion_wall_invert = (wall_invert != 0U) ? 1U : 0U;
    calibration_storage_data.motion_turn_left_90_target_deg = turn_left_90_target_deg;
    calibration_storage_data.motion_turn_right_90_target_deg = turn_right_90_target_deg;
    calibration_storage_data.motion_turn_180_target_deg = turn_180_target_deg;
    calibration_storage_data.motion_turn_90_slowdown_deg = turn_90_slowdown_deg;
    calibration_storage_data.motion_turn_180_slowdown_deg = turn_180_slowdown_deg;
    calibration_storage_data.motion_turn_90_slow_percent = turn_90_slow_percent;
    calibration_storage_data.motion_turn_180_slow_percent = turn_180_slow_percent;
    calibration_storage_data.motion_turn_settle_ms = turn_settle_ms;
    CalibrationStorage_ApplyCommonMovementPwm(cruise_pwm);

    return CalibrationStorage_SaveCurrentData();
}

CalibrationStorageStatus_t CalibrationStorage_SaveWallThresholds(const WallDetection_Thresholds *thresholds)
{
    if ((thresholds == 0) ||
        (thresholds->front_left.off >= thresholds->front_left.on) ||
        (thresholds->front_right.off >= thresholds->front_right.on) ||
        (thresholds->side_left.off >= thresholds->side_left.on) ||
        (thresholds->side_right.off >= thresholds->side_right.on) ||
        (thresholds->min_votes == 0U) ||
        (thresholds->side_valid_progress_min >= thresholds->side_valid_progress_max))
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    calibration_storage_data.wall_thresholds = *thresholds;
    return CalibrationStorage_SaveCurrentData();
}

CalibrationStorageStatus_t CalibrationStorage_SaveSlalomConfig(const Slalom_Config *config)
{
    if (CalibrationStorage_IsSlalomConfigValid(config) == 0U)
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    calibration_storage_data.slalom_config = *config;
    return CalibrationStorage_SaveCurrentData();
}

CalibrationStorageStatus_t CalibrationStorage_SaveFrontAlignmentConfig(const FrontAlignment_Config *config)
{
    if (CalibrationStorage_IsFrontAlignmentConfigValid(config) == 0U)
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    calibration_storage_data.front_alignment_config = *config;
    return CalibrationStorage_SaveCurrentData();
}

uint32_t CalibrationStorage_GetEncoderCountsPerCell(void)
{
    return calibration_storage_data.encoder_counts_per_cell;
}

int16_t CalibrationStorage_GetEncoderCalibrationPwm(void)
{
    return calibration_storage_data.encoder_calibration_pwm;
}

uint8_t CalibrationStorage_GetEncoderCalibrationCells(void)
{
    return calibration_storage_data.encoder_calibration_cells;
}

int16_t CalibrationStorage_GetMotionStartPwm(void)
{
    return calibration_storage_data.motion_start_pwm;
}

int16_t CalibrationStorage_GetMotionCruisePwm(void)
{
    return calibration_storage_data.encoder_calibration_pwm;
}

int16_t CalibrationStorage_GetMotionEndPwm(void)
{
    return calibration_storage_data.motion_end_pwm;
}

int16_t CalibrationStorage_GetMotionAccelPwmPerS(void)
{
    return calibration_storage_data.motion_accel_pwm_per_s;
}

int16_t CalibrationStorage_GetMotionDecelPwmPerS(void)
{
    return calibration_storage_data.motion_decel_pwm_per_s;
}

int32_t CalibrationStorage_GetMotionBrakeDistanceCounts(void)
{
    return calibration_storage_data.motion_brake_distance_counts;
}

int16_t CalibrationStorage_GetMotionMinPwm(void)
{
    return calibration_storage_data.motion_min_pwm;
}

int16_t CalibrationStorage_GetMotionMaxPwm(void)
{
    return calibration_storage_data.motion_max_pwm;
}

int16_t CalibrationStorage_GetMotionStraightKp(void)
{
    return calibration_storage_data.motion_straight_kp;
}

int16_t CalibrationStorage_GetMotionStraightKi(void)
{
    return calibration_storage_data.motion_straight_ki;
}

int16_t CalibrationStorage_GetMotionStraightKd(void)
{
    return calibration_storage_data.motion_straight_kd;
}

int16_t CalibrationStorage_GetMotionCorrectionMax(void)
{
    return calibration_storage_data.motion_correction_max;
}

int16_t CalibrationStorage_GetMotionWallKp(void)
{
    return calibration_storage_data.motion_wall_kp;
}

int16_t CalibrationStorage_GetMotionWallKi(void)
{
    return calibration_storage_data.motion_wall_ki;
}

int16_t CalibrationStorage_GetMotionWallKd(void)
{
    return calibration_storage_data.motion_wall_kd;
}

int16_t CalibrationStorage_GetMotionWallCorrectionMax(void)
{
    return calibration_storage_data.motion_wall_correction_max;
}

int16_t CalibrationStorage_GetMotionTotalCorrectionMax(void)
{
    return calibration_storage_data.motion_total_correction_max;
}

uint8_t CalibrationStorage_GetMotionWallInvert(void)
{
    return calibration_storage_data.motion_wall_invert;
}

float CalibrationStorage_GetMotionTurnLeft90TargetDeg(void)
{
    return calibration_storage_data.motion_turn_left_90_target_deg;
}

float CalibrationStorage_GetMotionTurnRight90TargetDeg(void)
{
    return calibration_storage_data.motion_turn_right_90_target_deg;
}

float CalibrationStorage_GetMotionTurn180TargetDeg(void)
{
    return calibration_storage_data.motion_turn_180_target_deg;
}

float CalibrationStorage_GetMotionTurn90SlowdownDeg(void)
{
    return calibration_storage_data.motion_turn_90_slowdown_deg;
}

float CalibrationStorage_GetMotionTurn180SlowdownDeg(void)
{
    return calibration_storage_data.motion_turn_180_slowdown_deg;
}

uint16_t CalibrationStorage_GetMotionTurn90SlowPercent(void)
{
    return calibration_storage_data.motion_turn_90_slow_percent;
}

uint16_t CalibrationStorage_GetMotionTurn180SlowPercent(void)
{
    return calibration_storage_data.motion_turn_180_slow_percent;
}

uint16_t CalibrationStorage_GetMotionTurnSettleMs(void)
{
    return calibration_storage_data.motion_turn_settle_ms;
}

Slalom_Config CalibrationStorage_GetSlalomConfig(void)
{
    return calibration_storage_data.slalom_config;
}

FrontAlignment_Config CalibrationStorage_GetFrontAlignmentConfig(void)
{
    return calibration_storage_data.front_alignment_config;
}

void CalibrationStorage_GetWallThresholds(WallDetection_Thresholds *thresholds)
{
    if (thresholds != 0)
    {
        *thresholds = calibration_storage_data.wall_thresholds;
    }
}

uint8_t CalibrationStorage_HasValidData(void)
{
    return calibration_storage_data.valid;
}
