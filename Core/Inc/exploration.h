#ifndef EXPLORATION_H
#define EXPLORATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "floodfill.h"
#include "motion.h"
#include "pose.h"
#include "wall_detection.h"
#include <stdint.h>

typedef enum
{
    EXPLORATION_STATE_IDLE = 0,
    EXPLORATION_STATE_READ_WALLS,
    EXPLORATION_STATE_UPDATE_MAP,
    EXPLORATION_STATE_PLAN_STEP,
    EXPLORATION_STATE_EXECUTE_STEP,
    EXPLORATION_STATE_FINISHED,
    EXPLORATION_STATE_ERROR
} Exploration_State;

typedef enum
{
    EXPLORATION_ACTION_NONE = 0,
    EXPLORATION_ACTION_FORWARD,
    EXPLORATION_ACTION_TURN_LEFT,
    EXPLORATION_ACTION_TURN_RIGHT,
    EXPLORATION_ACTION_TURN_AROUND
} Exploration_Action;

typedef struct
{
    Maze_HandleTypeDef *maze;
    FloodFill_HandleTypeDef *floodfill;
    Pose_HandleTypeDef *pose;
    Motion_HandleTypeDef *motion;
    WallDetection_HandleTypeDef *wall_detection;
    Exploration_State state;
    Exploration_Action pending_action;
} Exploration_HandleTypeDef;

void Exploration_Init(Exploration_HandleTypeDef *exploration,
                      Maze_HandleTypeDef *maze,
                      FloodFill_HandleTypeDef *floodfill,
                      Pose_HandleTypeDef *pose,
                      Motion_HandleTypeDef *motion,
                      WallDetection_HandleTypeDef *wall_detection);
void Exploration_Start(Exploration_HandleTypeDef *exploration);
void Exploration_Update(Exploration_HandleTypeDef *exploration);
void Exploration_Stop(Exploration_HandleTypeDef *exploration);
Exploration_State Exploration_GetState(const Exploration_HandleTypeDef *exploration);

#ifdef __cplusplus
}
#endif

#endif /* EXPLORATION_H */
