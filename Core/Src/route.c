#pragma GCC optimize ("Os")

#include "route.h"

void Route_Init(Route_HandleTypeDef *route)
{
    if (route == 0)
    {
        return;
    }

    route->state = ROUTE_STATE_IDLE;
    route->action_count = 0U;
    route->action_index = 0U;
}

void Route_StartPlanning(Route_HandleTypeDef *route, const Maze_HandleTypeDef *maze, const Pose_Cell *start, const Pose_Cell *goal)
{
    (void)maze;
    (void)start;
    (void)goal;

    if (route == 0)
    {
        return;
    }

    /* Pendiente: generar una ruta rapida minimizando distancia y giros. */
    route->state = ROUTE_STATE_PLANNING;
}

void Route_Update(Route_HandleTypeDef *route)
{
    if (route == 0)
    {
        return;
    }

    /* Maquina de estados no bloqueante pendiente de implementar. */
    if (route->state == ROUTE_STATE_PLANNING)
    {
        route->state = ROUTE_STATE_READY;
    }
}

Route_Action Route_GetNextAction(Route_HandleTypeDef *route)
{
    if ((route == 0) || (route->action_index >= route->action_count))
    {
        return ROUTE_ACTION_NONE;
    }

    return route->actions[route->action_index++];
}

Route_State Route_GetState(const Route_HandleTypeDef *route)
{
    return (route != 0) ? route->state : ROUTE_STATE_ERROR;
}
