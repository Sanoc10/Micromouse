#pragma GCC optimize ("Os")

#include "autodrive.h"
#include "micromouse_config.h"
#include "motors.h"

static void Autodrive_SetState(Autodrive_HandleTypeDef *autodrive,
                               Autodrive_State state,
                               uint32_t now_ms)
{
    autodrive->progress.state = state;
    autodrive->state_start_ms = now_ms;
}

static void Autodrive_EnterError(Autodrive_HandleTypeDef *autodrive, uint8_t error)
{
    if (autodrive == 0)
    {
        return;
    }

    autodrive->progress.error_flags |= error;
    autodrive->progress.state = AUTODRIVE_STATE_ERROR;
    if (autodrive->motion != 0)
    {
        Motion_Abort(autodrive->motion);
    }
    if (autodrive->slalom != 0)
    {
        Slalom_Abort(autodrive->slalom);
    }
    Motors_Brake();
}

static void Autodrive_ReadWalls(Autodrive_HandleTypeDef *autodrive)
{
    WallDetection_HandleTypeDef *wall = autodrive->wall_detection;

    autodrive->progress.left_wall = WallDetection_HasLeft(wall);
    autodrive->progress.front_wall = WallDetection_HasFront(wall);
    autodrive->progress.right_wall = WallDetection_HasRight(wall);
}

static void Autodrive_Decide(Autodrive_HandleTypeDef *autodrive, uint32_t now_ms)
{
    uint8_t left_open = (autodrive->progress.left_wall == 0U) ? 1U : 0U;
    uint8_t front_open = (autodrive->progress.front_wall == 0U) ? 1U : 0U;
    uint8_t right_open = (autodrive->progress.right_wall == 0U) ? 1U : 0U;

#if MM_AUTODRIVE_RIGHT_HAND_RULE
    if (right_open != 0U)
    {
        autodrive->progress.action = AUTODRIVE_ACTION_RIGHT;
        autodrive->pending_slalom_direction = SLALOM_DIR_RIGHT;
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_SLALOM, now_ms);
    }
    else if (front_open != 0U)
    {
        autodrive->progress.action = AUTODRIVE_ACTION_FORWARD;
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_FORWARD, now_ms);
    }
    else if (left_open != 0U)
    {
        autodrive->progress.action = AUTODRIVE_ACTION_LEFT;
        autodrive->pending_slalom_direction = SLALOM_DIR_LEFT;
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_SLALOM, now_ms);
    }
#else
    if (front_open != 0U)
    {
        autodrive->progress.action = AUTODRIVE_ACTION_FORWARD;
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_FORWARD, now_ms);
    }
    else if (right_open != 0U)
    {
        autodrive->progress.action = AUTODRIVE_ACTION_RIGHT;
        autodrive->pending_slalom_direction = SLALOM_DIR_RIGHT;
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_SLALOM, now_ms);
    }
    else if (left_open != 0U)
    {
        autodrive->progress.action = AUTODRIVE_ACTION_LEFT;
        autodrive->pending_slalom_direction = SLALOM_DIR_LEFT;
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_SLALOM, now_ms);
    }
#endif
    else
    {
        if (autodrive->next_u_turn_right != 0U)
        {
            autodrive->progress.action = AUTODRIVE_ACTION_U_TURN_RIGHT;
            autodrive->pending_turn_degrees = 180;
            autodrive->next_u_turn_right = 0U;
        }
        else
        {
            autodrive->progress.action = AUTODRIVE_ACTION_U_TURN_LEFT;
            autodrive->pending_turn_degrees = -180;
            autodrive->next_u_turn_right = 1U;
        }
        Autodrive_SetState(autodrive, AUTODRIVE_STATE_START_U_TURN, now_ms);
    }
}

void Autodrive_Init(Autodrive_HandleTypeDef *autodrive,
                    Motion_HandleTypeDef *motion,
                    Slalom_HandleTypeDef *slalom,
                    WallDetection_HandleTypeDef *wall_detection)
{
    if (autodrive == 0)
    {
        return;
    }

    autodrive->motion = motion;
    autodrive->slalom = slalom;
    autodrive->wall_detection = wall_detection;
    autodrive->progress.state = AUTODRIVE_STATE_IDLE;
    autodrive->progress.action = AUTODRIVE_ACTION_NONE;
    autodrive->progress.left_wall = 0U;
    autodrive->progress.front_wall = 0U;
    autodrive->progress.right_wall = 0U;
    autodrive->progress.action_count = 0U;
    autodrive->progress.error_flags = AUTODRIVE_ERROR_NONE;
    autodrive->state_start_ms = 0U;
    autodrive->pending_slalom_direction = SLALOM_DIR_RIGHT;
    autodrive->pending_turn_degrees = 180;
    autodrive->next_u_turn_right = MM_AUTODRIVE_180_RIGHT_FIRST;
}

void Autodrive_Start(Autodrive_HandleTypeDef *autodrive, uint32_t now_ms)
{
    if ((autodrive == 0) ||
        (autodrive->motion == 0) ||
        (autodrive->slalom == 0) ||
        (autodrive->wall_detection == 0))
    {
        Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_NOT_READY);
        return;
    }

    Motion_Abort(autodrive->motion);
    Slalom_Abort(autodrive->slalom);
    autodrive->progress.action = AUTODRIVE_ACTION_NONE;
    autodrive->progress.action_count = 0U;
    autodrive->progress.error_flags = AUTODRIVE_ERROR_NONE;
    autodrive->next_u_turn_right = MM_AUTODRIVE_180_RIGHT_FIRST;
    Autodrive_SetState(autodrive, AUTODRIVE_STATE_OBSERVE, now_ms);
}

void Autodrive_Update(Autodrive_HandleTypeDef *autodrive, uint32_t now_ms)
{
    if ((autodrive == 0) ||
        (autodrive->progress.state == AUTODRIVE_STATE_IDLE) ||
        (autodrive->progress.state == AUTODRIVE_STATE_FINISHED) ||
        (autodrive->progress.state == AUTODRIVE_STATE_ERROR))
    {
        return;
    }

    switch (autodrive->progress.state)
    {
    case AUTODRIVE_STATE_OBSERVE:
        if ((uint32_t)(now_ms - autodrive->state_start_ms) < MM_AUTODRIVE_OBSERVE_MS)
        {
            break;
        }
        Autodrive_ReadWalls(autodrive);
        Autodrive_Decide(autodrive, now_ms);
        break;

    case AUTODRIVE_STATE_START_FORWARD:
        Motion_StartCorridorCells(autodrive->motion, 1U);
        if (Motion_IsBusy(autodrive->motion) != 0U)
        {
            Autodrive_SetState(autodrive, AUTODRIVE_STATE_WAIT_FORWARD, now_ms);
        }
        else
        {
            Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_MOTION);
        }
        break;

    case AUTODRIVE_STATE_WAIT_FORWARD:
        if (Motion_HasError(autodrive->motion) != 0U)
        {
            Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_MOTION);
        }
        else if (Motion_IsFinished(autodrive->motion) != 0U)
        {
            autodrive->progress.action_count++;
            if ((MM_AUTODRIVE_MAX_ACTIONS != 0U) &&
                (autodrive->progress.action_count >= MM_AUTODRIVE_MAX_ACTIONS))
            {
                Autodrive_SetState(autodrive, AUTODRIVE_STATE_FINISHED, now_ms);
            }
            else
            {
                Autodrive_SetState(autodrive, AUTODRIVE_STATE_OBSERVE, now_ms);
            }
        }
        break;

    case AUTODRIVE_STATE_START_SLALOM:
        Slalom_StartAuto(autodrive->slalom, autodrive->pending_slalom_direction);
        if (Slalom_IsBusy(autodrive->slalom) != 0U)
        {
            Autodrive_SetState(autodrive, AUTODRIVE_STATE_WAIT_SLALOM, now_ms);
        }
        else
        {
            Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_SLALOM);
        }
        break;

    case AUTODRIVE_STATE_WAIT_SLALOM:
        if (Slalom_HasError(autodrive->slalom) != 0U)
        {
            Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_SLALOM);
        }
        else if (Slalom_IsFinished(autodrive->slalom) != 0U)
        {
            autodrive->progress.action_count++;
            if ((MM_AUTODRIVE_MAX_ACTIONS != 0U) &&
                (autodrive->progress.action_count >= MM_AUTODRIVE_MAX_ACTIONS))
            {
                Autodrive_SetState(autodrive, AUTODRIVE_STATE_FINISHED, now_ms);
            }
            else
            {
                Autodrive_SetState(autodrive, AUTODRIVE_STATE_OBSERVE, now_ms);
            }
        }
        break;

    case AUTODRIVE_STATE_START_U_TURN:
        Motion_StartTurnDegrees(autodrive->motion,
                                (float)autodrive->pending_turn_degrees,
                                MM_DEFAULT_ANGULAR_SPEED_DPS);
        if (Motion_IsBusy(autodrive->motion) != 0U)
        {
            Autodrive_SetState(autodrive, AUTODRIVE_STATE_WAIT_U_TURN, now_ms);
        }
        else
        {
            Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_MOTION);
        }
        break;

    case AUTODRIVE_STATE_WAIT_U_TURN:
        if (Motion_HasError(autodrive->motion) != 0U)
        {
            Autodrive_EnterError(autodrive, AUTODRIVE_ERROR_MOTION);
        }
        else if (Motion_IsFinished(autodrive->motion) != 0U)
        {
            autodrive->progress.action_count++;
            Autodrive_SetState(autodrive, AUTODRIVE_STATE_OBSERVE, now_ms);
        }
        break;

    case AUTODRIVE_STATE_IDLE:
    case AUTODRIVE_STATE_FINISHED:
    case AUTODRIVE_STATE_ERROR:
    default:
        break;
    }
}

void Autodrive_Abort(Autodrive_HandleTypeDef *autodrive)
{
    if (autodrive == 0)
    {
        return;
    }

    if (autodrive->motion != 0)
    {
        Motion_Abort(autodrive->motion);
    }
    if (autodrive->slalom != 0)
    {
        Slalom_Abort(autodrive->slalom);
    }
    Motors_Brake();
    autodrive->progress.state = AUTODRIVE_STATE_IDLE;
    autodrive->progress.action = AUTODRIVE_ACTION_NONE;
}

uint8_t Autodrive_IsBusy(const Autodrive_HandleTypeDef *autodrive)
{
    Autodrive_State state = Autodrive_GetState(autodrive);

    return ((state != AUTODRIVE_STATE_IDLE) &&
            (state != AUTODRIVE_STATE_FINISHED) &&
            (state != AUTODRIVE_STATE_ERROR)) ? 1U : 0U;
}

uint8_t Autodrive_HasError(const Autodrive_HandleTypeDef *autodrive)
{
    return (Autodrive_GetState(autodrive) == AUTODRIVE_STATE_ERROR) ? 1U : 0U;
}

Autodrive_State Autodrive_GetState(const Autodrive_HandleTypeDef *autodrive)
{
    return (autodrive != 0) ? autodrive->progress.state : AUTODRIVE_STATE_ERROR;
}

Autodrive_Progress Autodrive_GetProgress(const Autodrive_HandleTypeDef *autodrive)
{
    Autodrive_Progress progress = {0};

    if (autodrive != 0)
    {
        return autodrive->progress;
    }

    progress.state = AUTODRIVE_STATE_ERROR;
    progress.error_flags = AUTODRIVE_ERROR_NOT_READY;
    return progress;
}
