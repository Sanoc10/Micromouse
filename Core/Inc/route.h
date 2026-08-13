#ifndef ROUTE_H
#define ROUTE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "maze.h"
#include "pose.h"
#include <stdint.h>

/*
 * Planificador de ruta rapida.
 * Por ahora solo define tipos y puntos de entrada no bloqueantes.
 */

typedef enum
{
    ROUTE_ACTION_NONE = 0,
    ROUTE_ACTION_FORWARD,
    ROUTE_ACTION_TURN_LEFT,
    ROUTE_ACTION_TURN_RIGHT,
    ROUTE_ACTION_TURN_AROUND
} Route_Action;

typedef enum
{
    ROUTE_STATE_IDLE = 0,
    ROUTE_STATE_PLANNING,
    ROUTE_STATE_READY,
    ROUTE_STATE_ERROR
} Route_State;

typedef struct
{
    Route_State state;
    Route_Action actions[MM_MAZE_MAX_WIDTH_CELLS * MM_MAZE_MAX_HEIGHT_CELLS];
    uint16_t action_count;
    uint16_t action_index;
} Route_HandleTypeDef;

void Route_Init(Route_HandleTypeDef *route);
void Route_StartPlanning(Route_HandleTypeDef *route, const Maze_HandleTypeDef *maze, const Pose_Cell *start, const Pose_Cell *goal);
void Route_Update(Route_HandleTypeDef *route);
Route_Action Route_GetNextAction(Route_HandleTypeDef *route);
Route_State Route_GetState(const Route_HandleTypeDef *route);

#ifdef __cplusplus
}
#endif

#endif /* ROUTE_H */
