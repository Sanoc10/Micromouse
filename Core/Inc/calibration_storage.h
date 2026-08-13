#ifndef CALIBRATION_STORAGE_H
#define CALIBRATION_STORAGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "wall_detection.h"
#include "front_alignment.h"
#include "slalom.h"
#include <stdint.h>

/*
 * Almacenamiento persistente de calibraciones en Flash interna.
 * Usa una pagina reservada al final de la Flash.
 */

typedef enum
{
    CAL_STORAGE_STATUS_OK = 0,
    CAL_STORAGE_STATUS_EMPTY,
    CAL_STORAGE_STATUS_INVALID,
    CAL_STORAGE_STATUS_ERROR
} CalibrationStorageStatus_t;

typedef struct
{
    uint32_t encoder_counts_per_cell;
    int16_t encoder_calibration_pwm;
    uint8_t encoder_calibration_cells;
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
    uint8_t motion_wall_invert;
    float motion_turn_left_90_target_deg;
    float motion_turn_right_90_target_deg;
    float motion_turn_180_target_deg;
    float motion_turn_90_slowdown_deg;
    float motion_turn_180_slowdown_deg;
    uint16_t motion_turn_90_slow_percent;
    uint16_t motion_turn_180_slow_percent;
    uint16_t motion_turn_settle_ms;
    Slalom_Config slalom_config;
    FrontAlignment_Config front_alignment_config;
    WallDetection_Thresholds wall_thresholds;
    uint8_t valid;
} CalibrationData_t;

void CalibrationStorage_Init(void);
CalibrationStorageStatus_t CalibrationStorage_Load(CalibrationData_t *data);
CalibrationStorageStatus_t CalibrationStorage_SaveEncoderCalibration(uint32_t counts_per_cell,
                                                                     int16_t pwm,
                                                                     uint8_t cells);
CalibrationStorageStatus_t CalibrationStorage_SaveMovementPwm(int16_t pwm);
CalibrationStorageStatus_t CalibrationStorage_SetEncoderCalibration(uint32_t counts_per_cell,
                                                                    int16_t pwm,
                                                                    uint8_t cells);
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
                                                                uint16_t turn_settle_ms);
CalibrationStorageStatus_t CalibrationStorage_SaveWallThresholds(const WallDetection_Thresholds *thresholds);
CalibrationStorageStatus_t CalibrationStorage_SaveSlalomConfig(const Slalom_Config *config);
CalibrationStorageStatus_t CalibrationStorage_SaveFrontAlignmentConfig(const FrontAlignment_Config *config);
uint32_t CalibrationStorage_GetEncoderCountsPerCell(void);
int16_t CalibrationStorage_GetEncoderCalibrationPwm(void);
uint8_t CalibrationStorage_GetEncoderCalibrationCells(void);
int16_t CalibrationStorage_GetMotionStartPwm(void);
int16_t CalibrationStorage_GetMotionCruisePwm(void);
int16_t CalibrationStorage_GetMotionEndPwm(void);
int16_t CalibrationStorage_GetMotionAccelPwmPerS(void);
int16_t CalibrationStorage_GetMotionDecelPwmPerS(void);
int32_t CalibrationStorage_GetMotionBrakeDistanceCounts(void);
int16_t CalibrationStorage_GetMotionMinPwm(void);
int16_t CalibrationStorage_GetMotionMaxPwm(void);
int16_t CalibrationStorage_GetMotionStraightKp(void);
int16_t CalibrationStorage_GetMotionStraightKi(void);
int16_t CalibrationStorage_GetMotionStraightKd(void);
int16_t CalibrationStorage_GetMotionCorrectionMax(void);
int16_t CalibrationStorage_GetMotionWallKp(void);
int16_t CalibrationStorage_GetMotionWallKi(void);
int16_t CalibrationStorage_GetMotionWallKd(void);
int16_t CalibrationStorage_GetMotionWallCorrectionMax(void);
int16_t CalibrationStorage_GetMotionTotalCorrectionMax(void);
uint8_t CalibrationStorage_GetMotionWallInvert(void);
float CalibrationStorage_GetMotionTurnLeft90TargetDeg(void);
float CalibrationStorage_GetMotionTurnRight90TargetDeg(void);
float CalibrationStorage_GetMotionTurn180TargetDeg(void);
float CalibrationStorage_GetMotionTurn90SlowdownDeg(void);
float CalibrationStorage_GetMotionTurn180SlowdownDeg(void);
uint16_t CalibrationStorage_GetMotionTurn90SlowPercent(void);
uint16_t CalibrationStorage_GetMotionTurn180SlowPercent(void);
uint16_t CalibrationStorage_GetMotionTurnSettleMs(void);
Slalom_Config CalibrationStorage_GetSlalomConfig(void);
FrontAlignment_Config CalibrationStorage_GetFrontAlignmentConfig(void);
void CalibrationStorage_GetWallThresholds(WallDetection_Thresholds *thresholds);
uint8_t CalibrationStorage_HasValidData(void);

#ifdef __cplusplus
}
#endif

#endif /* CALIBRATION_STORAGE_H */
