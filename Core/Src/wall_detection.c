#pragma GCC optimize ("Os")

#include "wall_detection.h"

static uint8_t WallDetection_ApplyHysteresis(uint16_t value,
                                             WallDetection_HysteresisThreshold threshold,
                                             uint8_t previous_state)
{
    if (previous_state != 0U)
    {
        return (value > threshold.off) ? 1U : 0U;
    }

    return (value > threshold.on) ? 1U : 0U;
}

static uint8_t WallDetection_IsSideProgressValid(const WallDetection_HandleTypeDef *wall_detection,
                                                 float cell_progress)
{
    if (wall_detection == 0)
    {
        return 0U;
    }

    return ((cell_progress >= wall_detection->thresholds.side_valid_progress_min) &&
            (cell_progress <= wall_detection->thresholds.side_valid_progress_max)) ? 1U : 0U;
}

static void WallDetection_ClearObservation(WallObservation_t *observation)
{
    if (observation == 0)
    {
        return;
    }

    observation->front_left = 0U;
    observation->front_right = 0U;
    observation->side_left = 0U;
    observation->side_right = 0U;
    observation->left_votes = 0U;
    observation->front_votes = 0U;
    observation->right_votes = 0U;
    observation->valid_side_samples = 0U;
    observation->total_samples = 0U;
    observation->has_left = 0U;
    observation->has_front = 0U;
    observation->has_right = 0U;
    observation->front_error = 0;
}

void WallDetection_Init(WallDetection_HandleTypeDef *wall_detection, const WallDetection_Thresholds *thresholds)
{
    if (wall_detection == 0)
    {
        return;
    }

    wall_detection->walls = WALL_NONE;
    wall_detection->front_left_state = 0U;
    wall_detection->front_right_state = 0U;
    wall_detection->side_left_state = 0U;
    wall_detection->side_right_state = 0U;
    wall_detection->observing_cell = 0U;
    WallDetection_ClearObservation(&wall_detection->observation);
    WallDetection_SetThresholds(wall_detection, thresholds);
}

void WallDetection_SetThresholds(WallDetection_HandleTypeDef *wall_detection, const WallDetection_Thresholds *thresholds)
{
    if ((wall_detection == 0) || (thresholds == 0))
    {
        return;
    }

    wall_detection->thresholds = *thresholds;
    if (wall_detection->thresholds.min_votes == 0U)
    {
        wall_detection->thresholds.min_votes = 1U;
    }
}

void WallDetection_Update(WallDetection_HandleTypeDef *wall_detection, const IrSensors_HandleTypeDef *ir)
{
    uint16_t front_left;
    uint16_t front_right;
    uint16_t side_left;
    uint16_t side_right;
    uint8_t front_strong;
    uint8_t walls = WALL_NONE;

    if ((wall_detection == 0) || (ir == 0))
    {
        return;
    }

    front_left = IrSensors_GetReflected(ir, IR_FRONT_LEFT);
    front_right = IrSensors_GetReflected(ir, IR_FRONT_RIGHT);
    side_left = IrSensors_GetReflected(ir, IR_SIDE_LEFT);
    side_right = IrSensors_GetReflected(ir, IR_SIDE_RIGHT);

    wall_detection->front_left_state = WallDetection_ApplyHysteresis(front_left,
                                                                     wall_detection->thresholds.front_left,
                                                                     wall_detection->front_left_state);
    wall_detection->front_right_state = WallDetection_ApplyHysteresis(front_right,
                                                                      wall_detection->thresholds.front_right,
                                                                      wall_detection->front_right_state);
    wall_detection->side_left_state = WallDetection_ApplyHysteresis(side_left,
                                                                    wall_detection->thresholds.side_left,
                                                                    wall_detection->side_left_state);
    wall_detection->side_right_state = WallDetection_ApplyHysteresis(side_right,
                                                                     wall_detection->thresholds.side_right,
                                                                     wall_detection->side_right_state);

    front_strong = ((front_left > wall_detection->thresholds.front_left_strong_on) ||
                    (front_right > wall_detection->thresholds.front_right_strong_on)) ? 1U : 0U;

    if (((wall_detection->front_left_state != 0U) && (wall_detection->front_right_state != 0U)) ||
        (front_strong != 0U))
    {
        walls |= WALL_FRONT;
    }
    if (wall_detection->side_left_state != 0U)
    {
        walls |= WALL_LEFT;
    }
    if (wall_detection->side_right_state != 0U)
    {
        walls |= WALL_RIGHT;
    }

    wall_detection->walls = walls;
    wall_detection->observation.front_left = front_left;
    wall_detection->observation.front_right = front_right;
    wall_detection->observation.side_left = side_left;
    wall_detection->observation.side_right = side_right;
    wall_detection->observation.front_error = (int16_t)((int32_t)front_left - (int32_t)front_right);
}

uint8_t WallDetection_GetWalls(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->walls : WALL_NONE;
}

uint8_t WallDetection_HasWall(const WallDetection_HandleTypeDef *wall_detection, Wall_Flags wall)
{
    return ((wall_detection != 0) && ((wall_detection->walls & wall) != 0U)) ? 1U : 0U;
}

uint8_t WallDetection_HasFront(const WallDetection_HandleTypeDef *wall_detection)
{
    return WallDetection_HasWall(wall_detection, WALL_FRONT);
}

uint8_t WallDetection_HasLeft(const WallDetection_HandleTypeDef *wall_detection)
{
    return WallDetection_HasWall(wall_detection, WALL_LEFT);
}

uint8_t WallDetection_HasRight(const WallDetection_HandleTypeDef *wall_detection)
{
    return WallDetection_HasWall(wall_detection, WALL_RIGHT);
}

int16_t WallDetection_GetFrontError(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->observation.front_error : 0;
}

uint16_t WallDetection_GetSideLeftReference(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->thresholds.side_left_reference : 0U;
}

uint16_t WallDetection_GetSideRightReference(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->thresholds.side_right_reference : 0U;
}

uint16_t WallDetection_GetSideLeftOnThreshold(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->thresholds.side_left.on : 0U;
}

uint16_t WallDetection_GetSideRightOnThreshold(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->thresholds.side_right.on : 0U;
}

uint16_t WallDetection_GetSideLeftOffThreshold(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->thresholds.side_left.off : 0U;
}

uint16_t WallDetection_GetSideRightOffThreshold(const WallDetection_HandleTypeDef *wall_detection)
{
    return (wall_detection != 0) ? wall_detection->thresholds.side_right.off : 0U;
}

WallObservation_t WallDetection_GetObservation(const WallDetection_HandleTypeDef *wall_detection)
{
    WallObservation_t empty;

    WallDetection_ClearObservation(&empty);
    return (wall_detection != 0) ? wall_detection->observation : empty;
}

void WallDetection_BeginCellObservation(WallDetection_HandleTypeDef *wall_detection)
{
    if (wall_detection == 0)
    {
        return;
    }

    WallDetection_ClearObservation(&wall_detection->observation);
    wall_detection->observing_cell = 1U;
}

void WallDetection_AddSample(WallDetection_HandleTypeDef *wall_detection, float cell_progress)
{
    if ((wall_detection == 0) || (wall_detection->observing_cell == 0U))
    {
        return;
    }

    wall_detection->observation.total_samples++;

    if (WallDetection_HasFront(wall_detection) != 0U)
    {
        wall_detection->observation.front_votes++;
    }

    if (WallDetection_IsSideProgressValid(wall_detection, cell_progress) != 0U)
    {
        wall_detection->observation.valid_side_samples++;
        if (WallDetection_HasLeft(wall_detection) != 0U)
        {
            wall_detection->observation.left_votes++;
        }
        if (WallDetection_HasRight(wall_detection) != 0U)
        {
            wall_detection->observation.right_votes++;
        }
    }
}

WallObservation_t WallDetection_EndCellObservation(WallDetection_HandleTypeDef *wall_detection)
{
    uint8_t min_votes;

    if (wall_detection == 0)
    {
        WallObservation_t empty;

        WallDetection_ClearObservation(&empty);
        return empty;
    }

    min_votes = wall_detection->thresholds.min_votes;
    wall_detection->observation.has_front = (wall_detection->observation.front_votes >= min_votes) ? 1U : 0U;
    wall_detection->observation.has_left = (wall_detection->observation.left_votes >= min_votes) ? 1U : 0U;
    wall_detection->observation.has_right = (wall_detection->observation.right_votes >= min_votes) ? 1U : 0U;
    wall_detection->observing_cell = 0U;

    return wall_detection->observation;
}
