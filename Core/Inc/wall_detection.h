#ifndef WALL_DETECTION_H
#define WALL_DETECTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ir_sensors.h"
#include <stdint.h>

typedef enum
{
    WALL_NONE  = 0x00,
    WALL_FRONT = 0x01,
    WALL_LEFT  = 0x02,
    WALL_RIGHT = 0x04
} Wall_Flags;

typedef struct
{
    uint16_t on;
    uint16_t off;
} WallDetection_HysteresisThreshold;

typedef struct
{
    WallDetection_HysteresisThreshold front_left;
    WallDetection_HysteresisThreshold front_right;
    WallDetection_HysteresisThreshold side_left;
    WallDetection_HysteresisThreshold side_right;
    uint16_t front_left_strong_on;
    uint16_t front_right_strong_on;
    uint16_t side_left_reference;
    uint16_t side_right_reference;
    uint8_t min_votes;
    float side_valid_progress_min;
    float side_valid_progress_max;
} WallDetection_Thresholds;

typedef struct
{
    uint16_t front_left;
    uint16_t front_right;
    uint16_t side_left;
    uint16_t side_right;
    uint8_t left_votes;
    uint8_t front_votes;
    uint8_t right_votes;
    uint8_t valid_side_samples;
    uint8_t total_samples;
    uint8_t has_left;
    uint8_t has_front;
    uint8_t has_right;
    int16_t front_error;
} WallObservation_t;

typedef struct
{
    WallDetection_Thresholds thresholds;
    WallObservation_t observation;
    uint8_t walls;
    uint8_t front_left_state;
    uint8_t front_right_state;
    uint8_t side_left_state;
    uint8_t side_right_state;
    uint8_t observing_cell;
} WallDetection_HandleTypeDef;

void WallDetection_Init(WallDetection_HandleTypeDef *wall_detection, const WallDetection_Thresholds *thresholds);
void WallDetection_SetThresholds(WallDetection_HandleTypeDef *wall_detection, const WallDetection_Thresholds *thresholds);
void WallDetection_Update(WallDetection_HandleTypeDef *wall_detection, const IrSensors_HandleTypeDef *ir);
uint8_t WallDetection_GetWalls(const WallDetection_HandleTypeDef *wall_detection);
uint8_t WallDetection_HasWall(const WallDetection_HandleTypeDef *wall_detection, Wall_Flags wall);
uint8_t WallDetection_HasFront(const WallDetection_HandleTypeDef *wall_detection);
uint8_t WallDetection_HasLeft(const WallDetection_HandleTypeDef *wall_detection);
uint8_t WallDetection_HasRight(const WallDetection_HandleTypeDef *wall_detection);
int16_t WallDetection_GetFrontError(const WallDetection_HandleTypeDef *wall_detection);
uint16_t WallDetection_GetSideLeftReference(const WallDetection_HandleTypeDef *wall_detection);
uint16_t WallDetection_GetSideRightReference(const WallDetection_HandleTypeDef *wall_detection);
uint16_t WallDetection_GetSideLeftOnThreshold(const WallDetection_HandleTypeDef *wall_detection);
uint16_t WallDetection_GetSideRightOnThreshold(const WallDetection_HandleTypeDef *wall_detection);
uint16_t WallDetection_GetSideLeftOffThreshold(const WallDetection_HandleTypeDef *wall_detection);
uint16_t WallDetection_GetSideRightOffThreshold(const WallDetection_HandleTypeDef *wall_detection);
WallObservation_t WallDetection_GetObservation(const WallDetection_HandleTypeDef *wall_detection);
void WallDetection_BeginCellObservation(WallDetection_HandleTypeDef *wall_detection);
void WallDetection_AddSample(WallDetection_HandleTypeDef *wall_detection, float cell_progress);
WallObservation_t WallDetection_EndCellObservation(WallDetection_HandleTypeDef *wall_detection);

#ifdef __cplusplus
}
#endif

#endif /* WALL_DETECTION_H */
