#ifndef POSE_H
#define POSE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    POSE_DIR_NORTH = 0,
    POSE_DIR_EAST,
    POSE_DIR_SOUTH,
    POSE_DIR_WEST
} Pose_Direction;

typedef struct
{
    uint8_t x;
    uint8_t y;
    Pose_Direction direction;
} Pose_Cell;

typedef struct
{
    Pose_Cell cell;
    float x_mm;
    float y_mm;
    float heading_deg;
} Pose_HandleTypeDef;

void Pose_Init(Pose_HandleTypeDef *pose, uint8_t x, uint8_t y, Pose_Direction direction);
void Pose_Reset(Pose_HandleTypeDef *pose, uint8_t x, uint8_t y, Pose_Direction direction);
void Pose_MoveForwardCell(Pose_HandleTypeDef *pose);
void Pose_TurnLeft(Pose_HandleTypeDef *pose);
void Pose_TurnRight(Pose_HandleTypeDef *pose);
void Pose_TurnAround(Pose_HandleTypeDef *pose);
const Pose_Cell *Pose_GetCell(const Pose_HandleTypeDef *pose);

#ifdef __cplusplus
}
#endif

#endif /* POSE_H */
