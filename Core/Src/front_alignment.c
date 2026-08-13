#pragma GCC optimize ("Os")

#include "front_alignment.h"
#include "micromouse_config.h"
#include "motors.h"

static int16_t FrontAlignment_LimitSigned(int32_t value, int16_t limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return (int16_t)(-limit);
    }
    return (int16_t)value;
}

static int16_t FrontAlignment_LimitMotorCommand(int32_t value)
{
    if (value > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    if (value < -MM_MOTOR_COMMAND_MAX)
    {
        return (int16_t)(-MM_MOTOR_COMMAND_MAX);
    }
    return (int16_t)value;
}

static uint16_t FrontAlignment_TargetLeft(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return front_alignment->wall_detection->thresholds.front_left.on;
}

static uint16_t FrontAlignment_TargetRight(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return front_alignment->wall_detection->thresholds.front_right.on;
}

static void FrontAlignment_SetState(FrontAlignment_HandleTypeDef *front_alignment,
                                    FrontAlignment_State state,
                                    uint32_t now_ms)
{
    (void)now_ms;
    front_alignment->progress.state = state;
}

static uint8_t FrontAlignment_IsDistanceReady(const FrontAlignment_HandleTypeDef *front_alignment)
{
    const FrontAlignment_Progress *progress = &front_alignment->progress;
    uint16_t band = front_alignment->config.target_band;
    uint16_t left_target = (progress->target_left > band) ? (uint16_t)(progress->target_left - band) : 0U;
    uint16_t right_target = (progress->target_right > band) ? (uint16_t)(progress->target_right - band) : 0U;

    return ((progress->front_left >= left_target) &&
            (progress->front_right >= right_target)) ? 1U : 0U;
}

static uint8_t FrontAlignment_IsTooClose(const FrontAlignment_HandleTypeDef *front_alignment)
{
    const FrontAlignment_Progress *progress = &front_alignment->progress;
    uint16_t band = front_alignment->config.target_band;
    uint16_t left_limit = (uint16_t)(progress->target_left + band);
    uint16_t right_limit = (uint16_t)(progress->target_right + band);

    return ((progress->front_left > left_limit) ||
            (progress->front_right > right_limit)) ? 1U : 0U;
}

static uint8_t FrontAlignment_IsAngleReady(const FrontAlignment_HandleTypeDef *front_alignment)
{
    int16_t error = front_alignment->progress.front_error;
    int16_t band = (int16_t)front_alignment->config.target_band;

    if (error < 0)
    {
        error = (int16_t)(-error);
    }

    return (error <= band) ? 1U : 0U;
}

static void FrontAlignment_ReadSensors(FrontAlignment_HandleTypeDef *front_alignment)
{
    FrontAlignment_Progress *progress = &front_alignment->progress;

    progress->front_left = IrSensors_GetReflected(front_alignment->ir, IR_FRONT_LEFT);
    progress->front_right = IrSensors_GetReflected(front_alignment->ir, IR_FRONT_RIGHT);
    progress->target_left = FrontAlignment_TargetLeft(front_alignment);
    progress->target_right = FrontAlignment_TargetRight(front_alignment);
    /*
     * ABAND se usa como compensacion angular:
     * error real = (FR - FL) - ABAND.
     * Si los sensores no quedan exactamente iguales cuando el robot esta recto,
     * ABAND permite mover el punto objetivo sin agregar mas parametros.
     */
    progress->front_error = (int16_t)(((int32_t)progress->front_right - (int32_t)progress->front_left) -
                                      (int32_t)front_alignment->config.angle_band);
}

static void FrontAlignment_Drive(FrontAlignment_HandleTypeDef *front_alignment, int16_t base_pwm)
{
    FrontAlignment_Progress *progress = &front_alignment->progress;
    int32_t correction;

    correction = (int32_t)progress->front_error;
    progress->correction = FrontAlignment_LimitSigned(correction, front_alignment->config.max_correction);

    /*
     * Si FL lee mas que FR, el frente izquierdo esta mas cerca de la pared.
     * Se reduce PWM izquierdo y se aumenta el derecho para cuadrar el robot.
     */
    progress->left_pwm = FrontAlignment_LimitMotorCommand((int32_t)base_pwm - progress->correction);
    progress->right_pwm = FrontAlignment_LimitMotorCommand((int32_t)base_pwm + progress->correction);
    Motors_Set(progress->left_pwm, progress->right_pwm);
}

static void FrontAlignment_HoldCorrection(FrontAlignment_HandleTypeDef *front_alignment)
{
    FrontAlignment_Progress *progress = &front_alignment->progress;
    int32_t correction;

    correction = (int32_t)progress->front_error;
    progress->correction = FrontAlignment_LimitSigned(correction, front_alignment->config.max_correction);

    if (FrontAlignment_IsAngleReady(front_alignment) != 0U)
    {
        progress->left_pwm = 0;
        progress->right_pwm = 0;
        Motors_Brake();
    }
    else
    {
        /*
         * Mantenimiento frontal: sin avance base. Solo gira suave en el sitio
         * para igualar FL y FR mientras el comando FCOR siga activo.
         */
        progress->left_pwm = FrontAlignment_LimitSigned((int32_t)(-progress->correction),
                                                        front_alignment->config.max_correction);
        progress->right_pwm = FrontAlignment_LimitSigned((int32_t)progress->correction,
                                                         front_alignment->config.max_correction);
        Motors_Set(progress->left_pwm, progress->right_pwm);
    }
}

static FrontAlignment_Config FrontAlignment_DefaultConfig(void)
{
    FrontAlignment_Config config;

    config.approach_pwm = MM_FRONT_ALIGN_APPROACH_PWM;
    config.align_pwm = MM_FRONT_ALIGN_ALIGN_PWM;
    config.reverse_pwm = MM_FRONT_ALIGN_REVERSE_PWM;
    config.max_correction = MM_FRONT_ALIGN_CORRECTION_MAX;
    config.target_band = MM_FRONT_ALIGN_TARGET_BAND;
    config.angle_band = MM_FRONT_ALIGN_ANGLE_BAND;
    return config;
}

void FrontAlignment_Init(FrontAlignment_HandleTypeDef *front_alignment,
                         IrSensors_HandleTypeDef *ir,
                         WallDetection_HandleTypeDef *wall_detection)
{
    if (front_alignment == 0)
    {
        return;
    }

    front_alignment->ir = ir;
    front_alignment->wall_detection = wall_detection;
    front_alignment->config = FrontAlignment_DefaultConfig();
    front_alignment->progress.state = FRONT_ALIGN_STATE_IDLE;
    front_alignment->progress.error_flags = FRONT_ALIGN_ERROR_NONE;
    front_alignment->progress.front_left = 0U;
    front_alignment->progress.front_right = 0U;
    front_alignment->progress.target_left = 0U;
    front_alignment->progress.target_right = 0U;
    front_alignment->progress.front_error = 0;
    front_alignment->progress.correction = 0;
    front_alignment->progress.left_pwm = 0;
    front_alignment->progress.right_pwm = 0;
    front_alignment->progress.stable_count = 0U;
}

void FrontAlignment_Start(FrontAlignment_HandleTypeDef *front_alignment)
{
    if ((front_alignment == 0) || (front_alignment->ir == 0) || (front_alignment->wall_detection == 0))
    {
        if (front_alignment != 0)
        {
            front_alignment->progress.error_flags = FRONT_ALIGN_ERROR_NOT_READY;
            front_alignment->progress.state = FRONT_ALIGN_STATE_ERROR;
        }
        return;
    }

    front_alignment->progress.error_flags = FRONT_ALIGN_ERROR_NONE;
    front_alignment->progress.stable_count = 0U;
    front_alignment->progress.left_pwm = 0;
    front_alignment->progress.right_pwm = 0;
    Motors_Enable();
    FrontAlignment_SetState(front_alignment, FRONT_ALIGN_STATE_APPROACH, 0U);
}

void FrontAlignment_Update(FrontAlignment_HandleTypeDef *front_alignment,
                           float dt_seconds,
                           uint32_t now_ms)
{
    (void)dt_seconds;

    if ((front_alignment == 0) ||
        (front_alignment->progress.state == FRONT_ALIGN_STATE_IDLE) ||
        (front_alignment->progress.state == FRONT_ALIGN_STATE_FINISHED) ||
        (front_alignment->progress.state == FRONT_ALIGN_STATE_ERROR))
    {
        return;
    }

    FrontAlignment_ReadSensors(front_alignment);

    switch (front_alignment->progress.state)
    {
    case FRONT_ALIGN_STATE_APPROACH:
        if (FrontAlignment_IsTooClose(front_alignment) != 0U)
        {
            FrontAlignment_Drive(front_alignment, (int16_t)(-front_alignment->config.reverse_pwm));
            front_alignment->progress.stable_count = 0U;
            FrontAlignment_SetState(front_alignment, FRONT_ALIGN_STATE_ALIGNING, now_ms);
        }
        else
        {
            FrontAlignment_Drive(front_alignment, front_alignment->config.approach_pwm);
        }
        if ((FrontAlignment_IsDistanceReady(front_alignment) != 0U) &&
            (FrontAlignment_IsTooClose(front_alignment) == 0U))
        {
            front_alignment->progress.stable_count = 0U;
            FrontAlignment_SetState(front_alignment, FRONT_ALIGN_STATE_ALIGNING, now_ms);
        }
        break;

    case FRONT_ALIGN_STATE_ALIGNING:
        if (FrontAlignment_IsTooClose(front_alignment) != 0U)
        {
            FrontAlignment_Drive(front_alignment, (int16_t)(-front_alignment->config.reverse_pwm));
            front_alignment->progress.stable_count = 0U;
            break;
        }

        FrontAlignment_Drive(front_alignment, front_alignment->config.align_pwm);
        if ((FrontAlignment_IsDistanceReady(front_alignment) != 0U) &&
            (FrontAlignment_IsAngleReady(front_alignment) != 0U))
        {
            if (front_alignment->progress.stable_count < 255U)
            {
                front_alignment->progress.stable_count++;
            }
            if (front_alignment->progress.stable_count >= MM_FRONT_ALIGN_STABLE_SAMPLES)
            {
                FrontAlignment_SetState(front_alignment, FRONT_ALIGN_STATE_HOLDING, now_ms);
                FrontAlignment_HoldCorrection(front_alignment);
            }
        }
        else
        {
            front_alignment->progress.stable_count = 0U;
        }
        break;

    case FRONT_ALIGN_STATE_HOLDING:
        if (FrontAlignment_IsTooClose(front_alignment) != 0U)
        {
            FrontAlignment_Drive(front_alignment, (int16_t)(-front_alignment->config.reverse_pwm));
        }
        else if (FrontAlignment_IsDistanceReady(front_alignment) == 0U)
        {
            front_alignment->progress.stable_count = 0U;
            FrontAlignment_SetState(front_alignment, FRONT_ALIGN_STATE_APPROACH, now_ms);
            FrontAlignment_Drive(front_alignment, front_alignment->config.approach_pwm);
        }
        else
        {
            FrontAlignment_HoldCorrection(front_alignment);
        }
        break;

    case FRONT_ALIGN_STATE_IDLE:
    case FRONT_ALIGN_STATE_FINISHED:
    case FRONT_ALIGN_STATE_ERROR:
    default:
        break;
    }
}

void FrontAlignment_Abort(FrontAlignment_HandleTypeDef *front_alignment)
{
    if (front_alignment == 0)
    {
        return;
    }

    Motors_Brake();
    front_alignment->progress.left_pwm = 0;
    front_alignment->progress.right_pwm = 0;
    front_alignment->progress.state = FRONT_ALIGN_STATE_IDLE;
    front_alignment->progress.stable_count = 0U;
}

uint8_t FrontAlignment_IsBusy(const FrontAlignment_HandleTypeDef *front_alignment)
{
    FrontAlignment_State state = FrontAlignment_GetState(front_alignment);

    return ((state == FRONT_ALIGN_STATE_APPROACH) ||
            (state == FRONT_ALIGN_STATE_ALIGNING) ||
            (state == FRONT_ALIGN_STATE_HOLDING)) ? 1U : 0U;
}

uint8_t FrontAlignment_IsFinished(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return (FrontAlignment_GetState(front_alignment) == FRONT_ALIGN_STATE_FINISHED) ? 1U : 0U;
}

uint8_t FrontAlignment_HasError(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return (FrontAlignment_GetState(front_alignment) == FRONT_ALIGN_STATE_ERROR) ? 1U : 0U;
}

FrontAlignment_State FrontAlignment_GetState(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return (front_alignment != 0) ? front_alignment->progress.state : FRONT_ALIGN_STATE_ERROR;
}

uint8_t FrontAlignment_GetErrorFlags(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return (front_alignment != 0) ? front_alignment->progress.error_flags : FRONT_ALIGN_ERROR_NOT_READY;
}

FrontAlignment_Progress FrontAlignment_GetProgress(const FrontAlignment_HandleTypeDef *front_alignment)
{
    FrontAlignment_Progress progress;

    if (front_alignment != 0)
    {
        return front_alignment->progress;
    }

    progress.state = FRONT_ALIGN_STATE_ERROR;
    progress.error_flags = FRONT_ALIGN_ERROR_NOT_READY;
    progress.front_left = 0U;
    progress.front_right = 0U;
    progress.target_left = 0U;
    progress.target_right = 0U;
    progress.front_error = 0;
    progress.correction = 0;
    progress.left_pwm = 0;
    progress.right_pwm = 0;
    progress.stable_count = 0U;
    return progress;
}

FrontAlignment_Config FrontAlignment_GetConfig(const FrontAlignment_HandleTypeDef *front_alignment)
{
    return (front_alignment != 0) ? front_alignment->config : FrontAlignment_DefaultConfig();
}

void FrontAlignment_SetConfig(FrontAlignment_HandleTypeDef *front_alignment,
                              const FrontAlignment_Config *config)
{
    if ((front_alignment == 0) || (config == 0))
    {
        return;
    }

    front_alignment->config = *config;
}
