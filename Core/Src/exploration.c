#pragma GCC optimize ("Os")

#include "exploration.h"
#include "micromouse_config.h"

void Exploration_Init(Exploration_HandleTypeDef *exploration,
                      Maze_HandleTypeDef *maze,
                      FloodFill_HandleTypeDef *floodfill,
                      Pose_HandleTypeDef *pose,
                      Motion_HandleTypeDef *motion,
                      WallDetection_HandleTypeDef *wall_detection)
{
    if (exploration == 0)
    {
        return;
    }

    exploration->maze = maze;
    exploration->floodfill = floodfill;
    exploration->pose = pose;
    exploration->motion = motion;
    exploration->wall_detection = wall_detection;
    exploration->state = EXPLORATION_STATE_IDLE;
    exploration->pending_action = EXPLORATION_ACTION_NONE;
}

void Exploration_Start(Exploration_HandleTypeDef *exploration)
{
    if (exploration != 0)
    {
        exploration->state = EXPLORATION_STATE_READ_WALLS;
        exploration->pending_action = EXPLORATION_ACTION_NONE;
    }
}

void Exploration_Update(Exploration_HandleTypeDef *exploration)
{
    if (exploration == 0)
    {
        return;
    }

    /*
     * Coordinador de exploracion por maquina de estados.
     * Todavia no decide rutas completas; solo deja los puntos de extension.
     */
    switch (exploration->state)
    {
    case EXPLORATION_STATE_READ_WALLS:
        exploration->state = EXPLORATION_STATE_UPDATE_MAP;
        break;
    case EXPLORATION_STATE_UPDATE_MAP:
        exploration->state = EXPLORATION_STATE_PLAN_STEP;
        break;
    case EXPLORATION_STATE_PLAN_STEP:
        exploration->pending_action = EXPLORATION_ACTION_NONE;
        exploration->state = EXPLORATION_STATE_EXECUTE_STEP;
        break;
    case EXPLORATION_STATE_EXECUTE_STEP:
        exploration->state = EXPLORATION_STATE_FINISHED;
        break;
    case EXPLORATION_STATE_IDLE:
    case EXPLORATION_STATE_FINISHED:
    case EXPLORATION_STATE_ERROR:
    default:
        break;
    }
}

void Exploration_Stop(Exploration_HandleTypeDef *exploration)
{
    if (exploration != 0)
    {
        exploration->state = EXPLORATION_STATE_IDLE;
        exploration->pending_action = EXPLORATION_ACTION_NONE;
    }
}

Exploration_State Exploration_GetState(const Exploration_HandleTypeDef *exploration)
{
    return (exploration != 0) ? exploration->state : EXPLORATION_STATE_ERROR;
}
