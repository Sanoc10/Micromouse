#pragma GCC optimize ("Os")

#include "pose.h"

void Pose_Init(Pose_HandleTypeDef *pose, uint8_t x, uint8_t y, Pose_Direction direction)
{
    Pose_Reset(pose, x, y, direction);
}

void Pose_Reset(Pose_HandleTypeDef *pose, uint8_t x, uint8_t y, Pose_Direction direction)
{
    if (pose == 0)
    {
        return;
    }

    pose->cell.x = x;
    pose->cell.y = y;
    pose->cell.direction = direction;
    pose->x_mm = 0.0f;
    pose->y_mm = 0.0f;
    pose->heading_deg = 0.0f;
}

void Pose_MoveForwardCell(Pose_HandleTypeDef *pose)
{
    if (pose == 0)
    {
        return;
    }

    switch (pose->cell.direction)
    {
    case POSE_DIR_NORTH:
        pose->cell.y++;
        break;
    case POSE_DIR_EAST:
        pose->cell.x++;
        break;
    case POSE_DIR_SOUTH:
        if (pose->cell.y > 0U)
        {
            pose->cell.y--;
        }
        break;
    case POSE_DIR_WEST:
        if (pose->cell.x > 0U)
        {
            pose->cell.x--;
        }
        break;
    default:
        break;
    }
}

void Pose_TurnLeft(Pose_HandleTypeDef *pose)
{
    if (pose != 0)
    {
        pose->cell.direction = (Pose_Direction)((pose->cell.direction + 3U) % 4U);
    }
}

void Pose_TurnRight(Pose_HandleTypeDef *pose)
{
    if (pose != 0)
    {
        pose->cell.direction = (Pose_Direction)((pose->cell.direction + 1U) % 4U);
    }
}

void Pose_TurnAround(Pose_HandleTypeDef *pose)
{
    if (pose != 0)
    {
        pose->cell.direction = (Pose_Direction)((pose->cell.direction + 2U) % 4U);
    }
}

const Pose_Cell *Pose_GetCell(const Pose_HandleTypeDef *pose)
{
    return (pose != 0) ? &pose->cell : 0;
}
