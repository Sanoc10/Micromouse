#pragma GCC optimize ("Os")

#include "slalom.h"
#include "calibration_storage.h"
#include "encoder.h"
#include "micromouse_config.h"
#include "motors.h"

static float Slalom_AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static int16_t Slalom_LimitPwm(int32_t value)
{
    if (value < 0)
    {
        return 0;
    }
    if (value > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    return (int16_t)value;
}

static int16_t Slalom_LimitSigned(int32_t value, int16_t limit)
{
    if (limit < 0)
    {
        limit = (int16_t)-limit;
    }
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return (int16_t)-limit;
    }
    return (int16_t)value;
}

static int32_t Slalom_AbsCounts(int32_t value)
{
    return (value < 0) ? -value : value;
}

static Slalom_Direction Slalom_OppositeDirection(Slalom_Direction direction)
{
    return (direction == SLALOM_DIR_LEFT) ? SLALOM_DIR_RIGHT : SLALOM_DIR_LEFT;
}

static uint8_t Slalom_IsAdaptiveMode(Slalom_Mode mode)
{
    return ((mode == SLALOM_MODE_CHAIN) || (mode == SLALOM_MODE_AUTO)) ? 1U : 0U;
}

static uint16_t Slalom_PercentOf(uint16_t value, uint8_t percent)
{
    return (uint16_t)(((uint32_t)value * (uint32_t)percent) / 100UL);
}

static Slalom_Config Slalom_DefaultConfig(void)
{
    Slalom_Config config;

    config.base_pwm = Slalom_LimitPwm(MM_SLALOM_BASE_PWM);
    config.u_pwm = Slalom_LimitPwm(MM_SLALOM_U_PWM);
    config.kp = MM_SLALOM_KP;
    config.left_target_deg = MM_SLALOM_LEFT_TARGET_DEG;
    config.right_target_deg = MM_SLALOM_RIGHT_TARGET_DEG;
    config.entry_counts = MM_SLALOM_ENTRY_COUNTS;
    config.exit_counts = MM_SLALOM_EXIT_COUNTS;
    config.chain_counts = MM_SLALOM_CHAIN_COUNTS;
    config.u_counts = MM_SLALOM_U_COUNTS;
    config.u_exit_counts = MM_SLALOM_U_EXIT_COUNTS;
    config.chain_corridor_min_deg = MM_SLALOM_CHAIN_CORRIDOR_MIN_DEG;
    config.min_correction_pwm = Slalom_LimitPwm(MM_SLALOM_MIN_CORRECTION_PWM);
    config.max_correction_pwm = Slalom_LimitPwm(MM_SLALOM_MAX_CORRECTION_PWM);
    config.timeout_ms = MM_SLALOM_TIMEOUT_MS;
    config.finish_brake_ms = MM_SLALOM_FINISH_BRAKE_MS;

    if (config.kp < 0)
    {
        config.kp = 0;
    }
    if (config.entry_counts < 0)
    {
        config.entry_counts = 0;
    }
    if (config.exit_counts < 0)
    {
        config.exit_counts = 0;
    }
    if (config.chain_counts < 0)
    {
        config.chain_counts = 0;
    }
    if (config.u_counts < 0)
    {
        config.u_counts = 0;
    }
    if (config.u_exit_counts < 0)
    {
        config.u_exit_counts = 0;
    }
    if (config.max_correction_pwm < config.min_correction_pwm)
    {
        config.max_correction_pwm = config.min_correction_pwm;
    }
    return config;
}

static void Slalom_NormalizeConfig(Slalom_Config *config)
{
    if (config == 0)
    {
        return;
    }

    config->base_pwm = Slalom_LimitPwm(config->base_pwm);
    config->u_pwm = Slalom_LimitPwm(config->u_pwm);
    if (config->kp < 0)
    {
        config->kp = 0;
    }
    if (config->entry_counts < 0)
    {
        config->entry_counts = 0;
    }
    if (config->exit_counts < 0)
    {
        config->exit_counts = 0;
    }
    if (config->chain_counts < 0)
    {
        config->chain_counts = 0;
    }
    if (config->u_counts < 0)
    {
        config->u_counts = 0;
    }
    if (config->u_exit_counts < 0)
    {
        config->u_exit_counts = 0;
    }
    if (config->chain_corridor_min_deg < 0.0f)
    {
        config->chain_corridor_min_deg = 0.0f;
    }
    config->min_correction_pwm = Slalom_LimitPwm(config->min_correction_pwm);
    config->max_correction_pwm = Slalom_LimitPwm(config->max_correction_pwm);
    if (config->max_correction_pwm < config->min_correction_pwm)
    {
        config->max_correction_pwm = config->min_correction_pwm;
    }
}

static uint8_t Slalom_ConfigIsValid(const Slalom_Config *config)
{
    if (config == 0)
    {
        return 0U;
    }
    if ((config->base_pwm < 0) || (config->base_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->u_pwm < 0) || (config->u_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->kp < 0) ||
        (config->left_target_deg < 10.0f) || (config->left_target_deg > 180.0f) ||
        (config->right_target_deg < 10.0f) || (config->right_target_deg > 180.0f) ||
        (config->entry_counts < 0) || (config->exit_counts < 0) ||
        (config->chain_counts < 0) || (config->chain_counts > 255L) ||
        (config->u_counts < 0) || (config->u_counts > 255L) ||
        (config->u_exit_counts < 0) || (config->u_exit_counts > 255L) ||
        (config->chain_corridor_min_deg < 0.0f) ||
        (config->chain_corridor_min_deg > 127.5f) ||
        (config->min_correction_pwm < 0) ||
        (config->max_correction_pwm < config->min_correction_pwm) ||
        (config->max_correction_pwm > MM_MOTOR_COMMAND_MAX) ||
        (config->timeout_ms == 0U) || (config->finish_brake_ms == 0U))
    {
        return 0U;
    }
    return 1U;
}

static void Slalom_ClearProgress(Slalom_HandleTypeDef *slalom)
{
    slalom->progress.state = slalom->state;
    slalom->progress.mode = slalom->mode;
    slalom->progress.direction = slalom->direction;
    slalom->progress.traveled_counts = 0;
    slalom->progress.target_counts = 0;
    slalom->progress.turn_left_counts = 0;
    slalom->progress.turn_right_counts = 0;
    slalom->progress.turn_max_counts = 0;
    slalom->progress.auto_probe_counts = 0;
    slalom->progress.auto_decision = (Slalom_Direction)0;
    slalom->progress.chain_pending = 0U;
    slalom->progress.u_turn = 0U;
    slalom->progress.left_pwm = 0;
    slalom->progress.right_pwm = 0;
    slalom->progress.correction_pwm = 0;
    slalom->progress.wall_correction_pwm = 0;
    slalom->progress.wall_error = 0;
    slalom->progress.angle_deg = 0.0f;
    slalom->progress.target_deg = 0.0f;
    slalom->progress.wall_mode = SLALOM_WALL_MODE_NONE;
    slalom->progress.percent = 0U;
    slalom->progress.turn_count = slalom->turn_count;
    slalom->progress.error_flags = slalom->error_flags;
}

static void Slalom_EnterError(Slalom_HandleTypeDef *slalom, uint8_t error)
{
    Slalom_State failed_state = slalom->state;

    slalom->error_flags |= error;
    slalom->state = SLALOM_STATE_ERROR;
    slalom->progress.state = failed_state;
    slalom->progress.error_flags = slalom->error_flags;
    slalom->progress.left_pwm = 0;
    slalom->progress.right_pwm = 0;
    slalom->progress.wall_correction_pwm = 0;
    Motors_Brake();
}

static void Slalom_ResetWallCenter(Slalom_HandleTypeDef *slalom)
{
    slalom->filtered_wall_correction = 0;
    slalom->progress.wall_mode = SLALOM_WALL_MODE_NONE;
    slalom->progress.wall_error = 0;
    slalom->progress.wall_correction_pwm = 0;
}

static int16_t Slalom_FilterWallCorrection(Slalom_HandleTypeDef *slalom, int16_t target)
{
    int32_t filtered;

    if (MM_MOTION_WALL_FILTER_DEN <= 1U)
    {
        slalom->filtered_wall_correction = target;
        return target;
    }

    filtered = ((int32_t)slalom->filtered_wall_correction *
                (int32_t)(MM_MOTION_WALL_FILTER_DEN - MM_MOTION_WALL_FILTER_NUM)) +
               ((int32_t)target * (int32_t)MM_MOTION_WALL_FILTER_NUM);
    filtered /= (int32_t)MM_MOTION_WALL_FILTER_DEN;
    slalom->filtered_wall_correction = Slalom_LimitSigned(filtered, MM_MOTION_WALL_CORRECTION_MAX);
    return slalom->filtered_wall_correction;
}

static int16_t Slalom_ComputeWallCorrection(Slalom_HandleTypeDef *slalom)
{
    WallObservation_t observation;
    uint16_t left_reference;
    uint16_t right_reference;
    uint8_t use_left;
    uint8_t use_right;
    int32_t left_error;
    int32_t right_error;
    int32_t error = 0;
    int32_t correction;
    int32_t divisor = MM_MOTION_WALL_ERROR_DIVISOR;

    if (slalom->wall_detection == 0)
    {
        Slalom_ResetWallCenter(slalom);
        return 0;
    }

    slalom->progress.wall_mode = SLALOM_WALL_MODE_NONE;
    slalom->progress.wall_error = 0;
    slalom->progress.wall_correction_pwm = 0;

    observation = WallDetection_GetObservation(slalom->wall_detection);
    /*
     * En la entrada a la curva una pared frontal suele indicar esquina, por eso
     * se anula el centrado lateral. En la salida del slalom no se bloquea por
     * frontal: los sensores frontales pueden seguir viendo poste/pared mientras
     * el robot ya necesita recuperar el centro del pasillo.
     */
    if ((slalom->state == SLALOM_STATE_ENTRY) &&
        (WallDetection_HasFront(slalom->wall_detection) != 0U))
    {
        slalom->progress.wall_mode = SLALOM_WALL_MODE_FRONT;
        return Slalom_FilterWallCorrection(slalom, 0);
    }

    left_reference = WallDetection_GetSideLeftReference(slalom->wall_detection);
    right_reference = WallDetection_GetSideRightReference(slalom->wall_detection);
    if (left_reference == 0U)
    {
        left_reference = WallDetection_GetSideLeftOnThreshold(slalom->wall_detection);
    }
    if (right_reference == 0U)
    {
        right_reference = WallDetection_GetSideRightOnThreshold(slalom->wall_detection);
    }

    if ((left_reference == 0U) || (right_reference == 0U) ||
        (observation.side_left > MM_MOTION_WALL_MAX_EXPECTED) ||
        (observation.side_right > MM_MOTION_WALL_MAX_EXPECTED))
    {
        Slalom_ResetWallCenter(slalom);
        return 0;
    }

    /*
     * Para slalom se usa directamente la deteccion lateral ya filtrada por
     * wall_detection. Asi la salida de curva no espera una segunda histeresis
     * interna antes de empezar a corregir.
    */
    use_left = WallDetection_HasLeft(slalom->wall_detection);
    use_right = WallDetection_HasRight(slalom->wall_detection);

    left_error = (int32_t)observation.side_left - (int32_t)left_reference;
    right_error = (int32_t)observation.side_right - (int32_t)right_reference;

    if ((use_left != 0U) && (use_right != 0U))
    {
        error = left_error - right_error;
        slalom->progress.wall_mode = SLALOM_WALL_MODE_BOTH;
    }
    else if (use_left != 0U)
    {
        error = left_error;
        slalom->progress.wall_mode = SLALOM_WALL_MODE_LEFT;
    }
    else if (use_right != 0U)
    {
        error = -right_error;
        slalom->progress.wall_mode = SLALOM_WALL_MODE_RIGHT;
    }
    else
    {
        slalom->progress.wall_mode = SLALOM_WALL_MODE_NONE;
        return Slalom_FilterWallCorrection(slalom, 0);
    }

    slalom->progress.wall_error = error;
    if (divisor <= 0)
    {
        divisor = 1;
    }

    correction = (error * (int32_t)MM_MOTION_WALL_KP) / divisor;
    if (slalom->progress.wall_mode == SLALOM_WALL_MODE_RIGHT)
    {
        correction += MM_MOTION_WALL_OPEN_BIAS_PWM;
    }
    else if (slalom->progress.wall_mode == SLALOM_WALL_MODE_LEFT)
    {
        correction -= MM_MOTION_WALL_OPEN_BIAS_PWM;
    }

    correction = Slalom_LimitSigned(correction, MM_MOTION_WALL_CORRECTION_MAX);
    return Slalom_FilterWallCorrection(slalom, (int16_t)correction);
}

static void Slalom_StartTurn(Slalom_HandleTypeDef *slalom)
{
    uint8_t chain_turn = slalom->chain_pending;
    uint8_t u_turn = slalom->u_pending;

    Encoder_Reset();
    Slalom_ResetWallCenter(slalom);
    slalom->auto_waiting_to_turn = 0U;
    slalom->auto_candidate = (Slalom_Direction)0;
    slalom->auto_confirm = 0U;
    slalom->chain_pending = 0U;
    slalom->chain_turning = chain_turn;
    slalom->u_pending = 0U;
    slalom->u_turning = u_turn;
    slalom->corridor_confirm = 0U;
    slalom->progress.turn_left_counts = 0;
    slalom->progress.turn_right_counts = 0;
    slalom->progress.turn_max_counts = 0;
    slalom->turn_start_angle_deg = Gyro_GetAngleZ(slalom->gyro);
    slalom->state = SLALOM_STATE_TURNING;
    slalom->progress.chain_pending = chain_turn;
    slalom->progress.u_turn = u_turn;
    slalom->progress.target_counts = 0;
    slalom->progress.percent = 0U;
}

static uint8_t Slalom_CanExtendChain(const Slalom_HandleTypeDef *slalom)
{
    if ((slalom == 0) || (Slalom_IsAdaptiveMode(slalom->mode) == 0U))
    {
        return 0U;
    }
    if ((slalom->chain_pending != 0U) || (slalom->u_pending != 0U) ||
        (slalom->u_turning != 0U))
    {
        return 0U;
    }
    if ((slalom->mode == SLALOM_MODE_CHAIN) &&
        (slalom->turn_count >= (uint8_t)(MM_SLALOM_CHAIN_MAX_TURNS - 1U)))
    {
        return 0U;
    }
    if ((slalom->mode == SLALOM_MODE_AUTO) && (slalom->chain_turning != 0U))
    {
        return 0U;
    }
    return 1U;
}

static uint8_t Slalom_IsSideOpen(Slalom_HandleTypeDef *slalom, uint8_t left_side)
{
    WallObservation_t observation;
    uint16_t reference;
    uint16_t down_threshold;
    uint8_t has_wall;
    uint16_t reading;

    if ((slalom == 0) || (slalom->wall_detection == 0))
    {
        return 0U;
    }

    observation = WallDetection_GetObservation(slalom->wall_detection);
    if (left_side != 0U)
    {
        reference = WallDetection_GetSideLeftReference(slalom->wall_detection);
        if (reference == 0U)
        {
            reference = WallDetection_GetSideLeftOnThreshold(slalom->wall_detection);
        }
        has_wall = WallDetection_HasLeft(slalom->wall_detection);
        reading = observation.side_left;
    }
    else
    {
        reference = WallDetection_GetSideRightReference(slalom->wall_detection);
        if (reference == 0U)
        {
            reference = WallDetection_GetSideRightOnThreshold(slalom->wall_detection);
        }
        has_wall = WallDetection_HasRight(slalom->wall_detection);
        reading = observation.side_right;
    }

    if (reference == 0U)
    {
        return (has_wall == 0U) ? 1U : 0U;
    }

    down_threshold = Slalom_PercentOf(reference, MM_MOTION_WALL_DOWN_PERCENT);
    return ((has_wall == 0U) || (reading <= down_threshold)) ? 1U : 0U;
}

static uint8_t Slalom_ReadAutoCandidate(Slalom_HandleTypeDef *slalom,
                                        uint8_t require_opposite,
                                        Slalom_Direction *candidate)
{
    Slalom_Direction detected = (Slalom_Direction)0;
    uint8_t left_open;
    uint8_t right_open;

    if ((slalom == 0) || (candidate == 0))
    {
        return 0U;
    }

    left_open = Slalom_IsSideOpen(slalom, 1U);
    right_open = Slalom_IsSideOpen(slalom, 0U);

    if ((left_open != 0U) && (right_open != 0U))
    {
        detected = (require_opposite != 0U) ?
                   Slalom_OppositeDirection(slalom->direction) :
                   slalom->auto_preference;
    }
    else if (left_open != 0U)
    {
        /*
         * Los sensores laterales inclinados detectan la apertura anticipada
         * desde el lado opuesto al sentido real del giro en este montaje.
         */
        detected = SLALOM_DIR_RIGHT;
    }
    else if (right_open != 0U)
    {
        detected = SLALOM_DIR_LEFT;
    }
    else
    {
        return 0U;
    }

    if ((require_opposite != 0U) &&
        (detected != Slalom_OppositeDirection(slalom->direction)))
    {
        return 0U;
    }

    *candidate = detected;
    return 1U;
}

static uint8_t Slalom_ReadSameDirectionCandidate(Slalom_HandleTypeDef *slalom,
                                                 Slalom_Direction *candidate)
{
    uint8_t same_open;

    if ((slalom == 0) || (candidate == 0))
    {
        return 0U;
    }

    if (slalom->direction == SLALOM_DIR_RIGHT)
    {
        same_open = Slalom_IsSideOpen(slalom, 1U);
    }
    else
    {
        same_open = Slalom_IsSideOpen(slalom, 0U);
    }

    /*
     * En una U real pueden aparecer ambos laterales abiertos por postes o por
     * la geometria de los sensores a 45 grados. Si la apertura del mismo
     * sentido aparece en la ventana de U, se prioriza SCHAUN sobre SCHAIN.
     */
    if (same_open != 0U)
    {
        *candidate = slalom->direction;
        return 1U;
    }

    return 0U;
}

static uint8_t Slalom_ConfirmCandidate(Slalom_HandleTypeDef *slalom,
                                       Slalom_Direction candidate)
{
    if (candidate == slalom->auto_candidate)
    {
        if (slalom->auto_confirm < MM_SLALOM_AUTO_CONFIRM_SAMPLES)
        {
            slalom->auto_confirm++;
        }
    }
    else
    {
        slalom->auto_candidate = candidate;
        slalom->auto_confirm = 1U;
    }

    return (slalom->auto_confirm >= MM_SLALOM_AUTO_CONFIRM_SAMPLES) ? 1U : 0U;
}

static uint8_t Slalom_ConfirmCorridor(Slalom_HandleTypeDef *slalom, float angle)
{
    if ((slalom == 0) || (slalom->wall_detection == 0) ||
        (angle < slalom->config.chain_corridor_min_deg))
    {
        if (slalom != 0)
        {
            slalom->corridor_confirm = 0U;
        }
        return 0U;
    }

    /*
     * En una S o U encadenada el giro no se cierra por angulo fijo: se
     * cierra cuando los dos laterales vuelven a indicar pasillo estable.
     */
    if ((WallDetection_HasLeft(slalom->wall_detection) != 0U) &&
        (WallDetection_HasRight(slalom->wall_detection) != 0U))
    {
        if (slalom->corridor_confirm < MM_SLALOM_CHAIN_CORRIDOR_CONFIRM_SAMPLES)
        {
            slalom->corridor_confirm++;
        }
    }
    else
    {
        slalom->corridor_confirm = 0U;
    }

    return (slalom->corridor_confirm >= MM_SLALOM_CHAIN_CORRIDOR_CONFIRM_SAMPLES) ? 1U : 0U;
}

static uint8_t Slalom_UpdateAutoDecision(Slalom_HandleTypeDef *slalom)
{
    Slalom_Direction candidate = (Slalom_Direction)0;

    if ((slalom == 0) || (slalom->auto_mode == 0U))
    {
        return 0U;
    }

    slalom->progress.auto_probe_counts = slalom->progress.traveled_counts;
    if (slalom->auto_waiting_to_turn != 0U)
    {
        slalom->progress.target_counts = slalom->auto_turn_start_counts;
        if (slalom->progress.traveled_counts >= slalom->auto_turn_start_counts)
        {
            Slalom_StartTurn(slalom);
            return 1U;
        }
        return 0U;
    }

    if (slalom->progress.traveled_counts < MM_SLALOM_AUTO_MIN_COUNTS)
    {
        slalom->auto_candidate = (Slalom_Direction)0;
        slalom->auto_confirm = 0U;
        return 0U;
    }

    if (Slalom_ReadAutoCandidate(slalom, (Slalom_IsAdaptiveMode(slalom->mode) != 0U) &&
                                 (slalom->turn_count > 0U), &candidate) == 0U)
    {
        slalom->auto_candidate = (Slalom_Direction)0;
        slalom->auto_confirm = 0U;
        return 0U;
    }

    if (Slalom_ConfirmCandidate(slalom, candidate) != 0U)
    {
        uint8_t chain_link = ((Slalom_IsAdaptiveMode(slalom->mode) != 0U) &&
                              (slalom->turn_count > 0U)) ? 1U : 0U;
        int32_t extra_counts = ((Slalom_IsAdaptiveMode(slalom->mode) != 0U) &&
                                (slalom->turn_count > 0U)) ?
                               slalom->config.chain_counts :
                               slalom->config.entry_counts;

        slalom->direction = candidate;
        slalom->progress.direction = candidate;
        slalom->progress.auto_decision = candidate;
        slalom->progress.auto_probe_counts = slalom->progress.traveled_counts;
        /*
         * La deteccion lateral ocurre cuando apenas asoma la punta del robot.
         * Se avanza SENTRY pulsos adicionales antes de girar para evitar
         * morder el poste de la esquina.
         */
        slalom->auto_turn_start_counts =
            slalom->progress.traveled_counts + extra_counts;
        slalom->auto_waiting_to_turn = 1U;
        slalom->chain_pending = chain_link;
        slalom->u_pending = 0U;
        slalom->progress.chain_pending = chain_link;
        slalom->progress.u_turn = 0U;
        slalom->progress.target_counts = slalom->auto_turn_start_counts;
        return 0U;
    }

    return 0U;
}

static void Slalom_UpdateTurnEncoderProgress(Slalom_HandleTypeDef *slalom)
{
    EncoderSnapshot_t snapshot;
    int32_t left_counts;
    int32_t right_counts;

    if (slalom == 0)
    {
        return;
    }

    snapshot = Encoder_GetSnapshot();
    left_counts = Slalom_AbsCounts(snapshot.left);
    right_counts = Slalom_AbsCounts(snapshot.right);

    slalom->progress.turn_left_counts = left_counts;
    slalom->progress.turn_right_counts = right_counts;
    slalom->progress.turn_max_counts = (left_counts > right_counts) ? left_counts : right_counts;
}

static void Slalom_StartExitWithTarget(Slalom_HandleTypeDef *slalom, int32_t target_counts)
{
    Encoder_Reset();
    Slalom_ResetWallCenter(slalom);
    slalom->chain_turning = 0U;
    slalom->u_turning = 0U;
    slalom->corridor_confirm = 0U;
    slalom->state = SLALOM_STATE_EXIT;
    slalom->exit_target_counts = (target_counts >= 0) ? target_counts : 0;
    slalom->progress.chain_pending = 0U;
    slalom->progress.u_turn = 0U;
    slalom->progress.target_counts = slalom->exit_target_counts;
    slalom->progress.percent = 0U;
}

static void Slalom_StartExit(Slalom_HandleTypeDef *slalom)
{
    Slalom_StartExitWithTarget(slalom, slalom->config.exit_counts);
}

static void Slalom_StartChainDelay(Slalom_HandleTypeDef *slalom)
{
    Slalom_Direction next_direction = slalom->chain_direction;
    uint8_t u_turn = slalom->u_pending;

    Slalom_StartExit(slalom);
    slalom->direction = next_direction;
    slalom->progress.direction = next_direction;
    slalom->progress.auto_decision = next_direction;
    slalom->auto_waiting_to_turn = 1U;
    slalom->auto_turn_start_counts = (u_turn != 0U) ?
                                      slalom->config.u_counts :
                                      slalom->config.chain_counts;
    slalom->progress.target_counts = slalom->auto_turn_start_counts;
    slalom->chain_pending = 1U;
    slalom->progress.chain_pending = 1U;
    slalom->u_pending = u_turn;
    slalom->progress.u_turn = u_turn;
}

static void Slalom_StartChainBridge(Slalom_HandleTypeDef *slalom,
                                    Slalom_Direction next_direction,
                                    uint8_t u_turn)
{
    if (slalom->turn_count < 255U)
    {
        slalom->turn_count++;
    }

    Slalom_StartExit(slalom);
    slalom->direction = next_direction;
    slalom->progress.direction = next_direction;
    slalom->progress.auto_decision = next_direction;
    slalom->auto_candidate = (Slalom_Direction)0;
    slalom->auto_confirm = 0U;
    slalom->auto_waiting_to_turn = 1U;
    slalom->auto_turn_start_counts = (u_turn != 0U) ?
                                      slalom->config.u_counts :
                                      slalom->config.chain_counts;
    slalom->chain_pending = 1U;
    slalom->u_pending = u_turn;
    slalom->chain_turning = 0U;
    slalom->u_turning = 0U;
    slalom->corridor_confirm = 0U;
    slalom->progress.chain_pending = 1U;
    slalom->progress.u_turn = u_turn;
    slalom->progress.turn_count = slalom->turn_count;
    slalom->progress.target_counts = slalom->auto_turn_start_counts;
    slalom->progress.percent = 0U;

    if (slalom->auto_turn_start_counts <= 0)
    {
        Slalom_StartTurn(slalom);
    }
}

static void Slalom_StartBrake(Slalom_HandleTypeDef *slalom)
{
    Motors_Set(0, 0);
    Motors_Brake();
    slalom->progress.left_pwm = 0;
    slalom->progress.right_pwm = 0;
    slalom->progress.correction_pwm = 0;
    slalom->brake_start_ms = slalom->elapsed_ms;
    slalom->state = SLALOM_STATE_BRAKING;
}

static void Slalom_UpdateCountProgress(Slalom_HandleTypeDef *slalom, int32_t target_counts)
{
    int32_t traveled = Slalom_AbsCounts(Encoder_GetAverage());

    slalom->progress.traveled_counts = traveled;
    slalom->progress.target_counts = target_counts;
    if (target_counts > 0)
    {
        int32_t percent = (traveled * 100L) / target_counts;
        if (percent > 100L)
        {
            percent = 100L;
        }
        slalom->progress.percent = (uint8_t)percent;
    }
    else
    {
        slalom->progress.percent = 100U;
    }
}

static void Slalom_DriveForward(Slalom_HandleTypeDef *slalom)
{
    int16_t pwm = Slalom_LimitPwm(slalom->config.base_pwm);
    int16_t correction = Slalom_ComputeWallCorrection(slalom);
    int16_t left = Slalom_LimitPwm((int32_t)pwm + correction);
    int16_t right = Slalom_LimitPwm((int32_t)pwm - correction);

    slalom->progress.left_pwm = left;
    slalom->progress.right_pwm = right;
    slalom->progress.correction_pwm = 0;
    slalom->progress.wall_correction_pwm = correction;
    Motors_Set(left, right);
}

static uint8_t Slalom_ObserveChainDuringTurn(Slalom_HandleTypeDef *slalom, float angle)
{
    Slalom_Direction candidate = (Slalom_Direction)0;

    if ((Slalom_CanExtendChain(slalom) == 0U) ||
        (angle < MM_SLALOM_CHAIN_OBS_START_DEG) ||
        (angle > MM_SLALOM_CHAIN_OBS_END_DEG))
    {
        return 0U;
    }

    if (Slalom_ReadAutoCandidate(slalom, 1U, &candidate) == 0U)
    {
        slalom->auto_candidate = (Slalom_Direction)0;
        slalom->auto_confirm = 0U;
        return 0U;
    }

    if (Slalom_ConfirmCandidate(slalom, candidate) != 0U)
    {
        slalom->chain_direction = candidate;
        slalom->progress.auto_decision = candidate;
        slalom->progress.auto_probe_counts = slalom->progress.turn_max_counts;
        Slalom_StartChainBridge(slalom, candidate, 0U);
        return 1U;
    }

    return 0U;
}

static uint8_t Slalom_ObserveUTurnDuringTurn(Slalom_HandleTypeDef *slalom, float angle)
{
    Slalom_Direction candidate = (Slalom_Direction)0;

    if ((Slalom_IsAdaptiveMode(slalom->mode) == 0U) ||
        (slalom->chain_turning != 0U) ||
        (slalom->chain_pending != 0U) ||
        (angle < MM_SLALOM_U_OBS_START_DEG) ||
        (angle > MM_SLALOM_U_OBS_END_DEG))
    {
        return 0U;
    }

    if (Slalom_ReadSameDirectionCandidate(slalom, &candidate) == 0U)
    {
        return 0U;
    }

    if (Slalom_ConfirmCandidate(slalom, candidate) != 0U)
    {
        slalom->chain_direction = candidate;
        slalom->progress.auto_decision = candidate;
        slalom->progress.auto_probe_counts = slalom->progress.turn_max_counts;
        Slalom_StartChainBridge(slalom, candidate, 1U);
        return 1U;
    }

    return 0U;
}

static void Slalom_DriveTurn(Slalom_HandleTypeDef *slalom)
{
    float target;
    float angle;
    float error;
    int16_t correction;
    int16_t base_pwm;
    int16_t left;
    int16_t right;

    target = (slalom->direction == SLALOM_DIR_LEFT) ?
             slalom->config.left_target_deg :
             slalom->config.right_target_deg;
    angle = Slalom_AbsFloat(Gyro_GetAngleZ(slalom->gyro) - slalom->turn_start_angle_deg);
    error = target - angle;

    Slalom_UpdateTurnEncoderProgress(slalom);
    slalom->progress.angle_deg = angle;
    slalom->progress.target_deg = target;
    /*
     * Las ventanas de S y U se solapan. Se evalua primero la U para que una
     * curva del mismo sentido use SCHAUN y no sea capturada como SCHAIN.
     */
    if (Slalom_ObserveUTurnDuringTurn(slalom, angle) != 0U)
    {
        return;
    }
    if (Slalom_ObserveChainDuringTurn(slalom, angle) != 0U)
    {
        return;
    }
    if ((slalom->chain_turning != 0U) &&
        (Slalom_ConfirmCorridor(slalom, angle) != 0U))
    {
        int32_t exit_counts = (slalom->u_turning != 0U) ?
                              slalom->config.u_exit_counts :
                              slalom->config.exit_counts;

        if (slalom->turn_count < 255U)
        {
            slalom->turn_count++;
        }
        slalom->chain_turning = 0U;
        slalom->u_turning = 0U;
        slalom->progress.chain_pending = 0U;
        slalom->progress.turn_count = slalom->turn_count;
        Slalom_StartExitWithTarget(slalom, exit_counts);
        return;
    }
    if (target > 0.0f)
    {
        int32_t percent = (int32_t)((angle * 100.0f) / target);
        if (percent > 100L)
        {
            percent = 100L;
        }
        slalom->progress.percent = (uint8_t)percent;
    }

    if (error <= 0.0f)
    {
        int32_t next_target;

        if (slalom->turn_count < 255U)
        {
            slalom->turn_count++;
        }
        slalom->progress.turn_count = slalom->turn_count;
        if ((Slalom_IsAdaptiveMode(slalom->mode) != 0U) && (slalom->chain_pending != 0U))
        {
            Slalom_StartChainDelay(slalom);
        }
        else
        {
            Slalom_StartExitWithTarget(slalom,
                                       (slalom->u_turning != 0U) ?
                                       slalom->config.u_exit_counts :
                                       slalom->config.exit_counts);
        }
        /*
         * El slalom necesita recuperar el centro apenas termina el giro.
         * Se aplica el primer ciclo de salida inmediatamente, sin esperar al
         * siguiente tick de la maquina de estados.
         */
        next_target = (slalom->auto_waiting_to_turn != 0U) ?
                      slalom->auto_turn_start_counts :
                      slalom->exit_target_counts;
        if (next_target <= 0)
        {
            if (slalom->auto_waiting_to_turn != 0U)
            {
                Slalom_StartTurn(slalom);
            }
            else
            {
                Slalom_StartBrake(slalom);
            }
        }
        else
        {
            Slalom_UpdateCountProgress(slalom, next_target);
            Slalom_DriveForward(slalom);
            slalom->progress.state = slalom->state;
        }
        return;
    }

    correction = Slalom_LimitSigned((int32_t)(error * (float)slalom->config.kp),
                                    slalom->config.max_correction_pwm);
    if ((correction < slalom->config.min_correction_pwm) && (error > 2.0f))
    {
        correction = slalom->config.min_correction_pwm;
    }

    base_pwm = Slalom_LimitPwm((slalom->u_turning != 0U) ?
                               slalom->config.u_pwm :
                               slalom->config.base_pwm);

    if (slalom->direction == SLALOM_DIR_LEFT)
    {
        left = Slalom_LimitPwm((int32_t)base_pwm - correction);
        right = Slalom_LimitPwm((int32_t)base_pwm + correction);
    }
    else
    {
        left = Slalom_LimitPwm((int32_t)base_pwm + correction);
        right = Slalom_LimitPwm((int32_t)base_pwm - correction);
    }

    slalom->progress.left_pwm = left;
    slalom->progress.right_pwm = right;
    slalom->progress.correction_pwm = correction;
    slalom->progress.wall_correction_pwm = 0;
    slalom->progress.wall_mode = SLALOM_WALL_MODE_NONE;
    Motors_Set(left, right);
}

static void Slalom_StartAutoMode(Slalom_HandleTypeDef *slalom,
                                 Slalom_Direction preference,
                                 Slalom_Mode mode)
{
    if (slalom == 0)
    {
        return;
    }

    slalom->state = SLALOM_STATE_IDLE;
    slalom->mode = mode;
    slalom->error_flags = SLALOM_ERROR_NONE;
    slalom->direction = preference;
    slalom->auto_mode = 1U;
    slalom->auto_preference = preference;
    slalom->auto_candidate = (Slalom_Direction)0;
    slalom->auto_waiting_to_turn = 0U;
    slalom->auto_turn_start_counts = 0;
    slalom->exit_target_counts = slalom->config.exit_counts;
    slalom->auto_confirm = 0U;
    slalom->chain_pending = 0U;
    slalom->chain_direction = preference;
    slalom->chain_turning = 0U;
    slalom->u_pending = 0U;
    slalom->u_turning = 0U;
    slalom->corridor_confirm = 0U;
    slalom->turn_count = 0U;
    slalom->elapsed_ms = 0U;
    slalom->brake_start_ms = 0U;
    Slalom_ClearProgress(slalom);

    if (Slalom_ConfigIsValid(&slalom->config) == 0U)
    {
        Slalom_EnterError(slalom, SLALOM_ERROR_INVALID_CONFIG);
        return;
    }
    if ((slalom->gyro == 0) || (Gyro_GetState(slalom->gyro) != GYRO_STATE_READY))
    {
        Slalom_EnterError(slalom, SLALOM_ERROR_GYRO);
        return;
    }

    Encoder_Reset();
    Gyro_ResetAngle(slalom->gyro);
    Motors_Enable();

    slalom->state = SLALOM_STATE_ENTRY;
    slalom->progress.state = slalom->state;
    slalom->progress.mode = slalom->mode;
    slalom->progress.target_counts = slalom->config.entry_counts;
}

void Slalom_Init(Slalom_HandleTypeDef *slalom,
                 Gyro_HandleTypeDef *gyro,
                 WallDetection_HandleTypeDef *wall_detection)
{
    if (slalom == 0)
    {
        return;
    }

    slalom->gyro = gyro;
    slalom->wall_detection = wall_detection;
    slalom->state = SLALOM_STATE_IDLE;
    slalom->mode = SLALOM_MODE_SINGLE;
    slalom->direction = SLALOM_DIR_LEFT;
    slalom->config = Slalom_DefaultConfig();
    slalom->elapsed_ms = 0U;
    slalom->brake_start_ms = 0U;
    slalom->turn_start_angle_deg = 0.0f;
    slalom->error_flags = SLALOM_ERROR_NONE;
    slalom->auto_mode = 0U;
    slalom->auto_preference = SLALOM_DIR_LEFT;
    slalom->auto_candidate = (Slalom_Direction)0;
    slalom->auto_waiting_to_turn = 0U;
    slalom->auto_turn_start_counts = 0;
    slalom->exit_target_counts = slalom->config.exit_counts;
    slalom->auto_confirm = 0U;
    slalom->chain_pending = 0U;
    slalom->chain_direction = SLALOM_DIR_LEFT;
    slalom->chain_turning = 0U;
    slalom->u_pending = 0U;
    slalom->u_turning = 0U;
    slalom->corridor_confirm = 0U;
    slalom->turn_count = 0U;
    Slalom_ResetWallCenter(slalom);
    Slalom_ClearProgress(slalom);
}

void Slalom_SetConfig(Slalom_HandleTypeDef *slalom, const Slalom_Config *config)
{
    Slalom_Config normalized;

    if ((slalom == 0) || (Slalom_ConfigIsValid(config) == 0U))
    {
        return;
    }

    normalized = *config;
    Slalom_NormalizeConfig(&normalized);
    slalom->config = normalized;
}

Slalom_Config Slalom_GetConfig(const Slalom_HandleTypeDef *slalom)
{
    return (slalom != 0) ? slalom->config : Slalom_DefaultConfig();
}

void Slalom_StartAuto(Slalom_HandleTypeDef *slalom, Slalom_Direction preference)
{
    Slalom_StartAutoMode(slalom, preference, SLALOM_MODE_AUTO);
}

void Slalom_StartChain(Slalom_HandleTypeDef *slalom, Slalom_Direction preference)
{
    Slalom_StartAutoMode(slalom, preference, SLALOM_MODE_CHAIN);
}

void Slalom_Update(Slalom_HandleTypeDef *slalom, float dt_seconds)
{
    uint32_t dt_ms;

    if (slalom == 0)
    {
        return;
    }

    if ((slalom->state == SLALOM_STATE_IDLE) ||
        (slalom->state == SLALOM_STATE_FINISHED) ||
        (slalom->state == SLALOM_STATE_ERROR))
    {
        return;
    }

    dt_ms = (uint32_t)(dt_seconds * 1000.0f);
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    slalom->elapsed_ms += dt_ms;

    slalom->progress.state = slalom->state;
    slalom->progress.mode = slalom->mode;
    slalom->progress.direction = slalom->direction;
    slalom->progress.error_flags = slalom->error_flags;
    slalom->progress.turn_count = slalom->turn_count;

    switch (slalom->state)
    {
    case SLALOM_STATE_ENTRY:
        if (slalom->auto_mode != 0U)
        {
            int32_t entry_target = (slalom->auto_waiting_to_turn != 0U) ?
                                   slalom->auto_turn_start_counts :
                                   slalom->config.entry_counts;

            Slalom_UpdateCountProgress(slalom, entry_target);
            if (Slalom_UpdateAutoDecision(slalom) != 0U)
            {
                break;
            }
            Slalom_DriveForward(slalom);
        }
        else
        {
            Slalom_UpdateCountProgress(slalom, slalom->config.entry_counts);
            if (slalom->progress.traveled_counts >= slalom->config.entry_counts)
            {
                Slalom_StartTurn(slalom);
            }
            else
            {
                Slalom_DriveForward(slalom);
            }
        }
        break;

    case SLALOM_STATE_TURNING:
        if (Gyro_GetState(slalom->gyro) == GYRO_STATE_ERROR)
        {
            Slalom_EnterError(slalom, SLALOM_ERROR_GYRO);
        }
        else
        {
            Slalom_DriveTurn(slalom);
        }
        break;

    case SLALOM_STATE_EXIT:
        if ((Slalom_IsAdaptiveMode(slalom->mode) != 0U) && (slalom->auto_mode != 0U))
        {
            int32_t exit_target = (slalom->auto_waiting_to_turn != 0U) ?
                                  slalom->auto_turn_start_counts :
                                  slalom->exit_target_counts;

            Slalom_UpdateCountProgress(slalom, exit_target);
            if (Slalom_UpdateAutoDecision(slalom) != 0U)
            {
                break;
            }
            if ((slalom->auto_waiting_to_turn == 0U) &&
                (slalom->progress.traveled_counts >= slalom->exit_target_counts))
            {
                Slalom_StartBrake(slalom);
            }
            else
            {
                Slalom_DriveForward(slalom);
            }
        }
        else
        {
            Slalom_UpdateCountProgress(slalom, slalom->exit_target_counts);
            if (slalom->progress.traveled_counts >= slalom->exit_target_counts)
            {
                Slalom_StartBrake(slalom);
            }
            else
            {
                Slalom_DriveForward(slalom);
            }
        }
        break;

    case SLALOM_STATE_BRAKING:
        Motors_Brake();
        if ((slalom->elapsed_ms - slalom->brake_start_ms) >= slalom->config.finish_brake_ms)
        {
            /*
             * En slalom se conserva el freno al finalizar para que el robot no
             * quede en rueda libre y se pase de la celda objetivo.
             */
            Motors_Brake();
            slalom->state = SLALOM_STATE_FINISHED;
            slalom->progress.state = slalom->state;
        }
        break;

    case SLALOM_STATE_IDLE:
    case SLALOM_STATE_FINISHED:
    case SLALOM_STATE_ERROR:
    default:
        break;
    }
}

void Slalom_Abort(Slalom_HandleTypeDef *slalom)
{
    if (slalom == 0)
    {
        return;
    }

    Motors_Brake();
    slalom->state = SLALOM_STATE_IDLE;
    slalom->error_flags = SLALOM_ERROR_NONE;
    slalom->chain_pending = 0U;
    slalom->chain_turning = 0U;
    slalom->u_pending = 0U;
    slalom->u_turning = 0U;
    slalom->corridor_confirm = 0U;
    Slalom_ClearProgress(slalom);
}

uint8_t Slalom_IsBusy(const Slalom_HandleTypeDef *slalom)
{
    return ((slalom != 0) &&
            ((slalom->state == SLALOM_STATE_ENTRY) ||
             (slalom->state == SLALOM_STATE_TURNING) ||
             (slalom->state == SLALOM_STATE_EXIT) ||
             (slalom->state == SLALOM_STATE_BRAKING))) ? 1U : 0U;
}

uint8_t Slalom_IsFinished(const Slalom_HandleTypeDef *slalom)
{
    return ((slalom != 0) && (slalom->state == SLALOM_STATE_FINISHED)) ? 1U : 0U;
}

uint8_t Slalom_HasError(const Slalom_HandleTypeDef *slalom)
{
    return ((slalom != 0) && (slalom->state == SLALOM_STATE_ERROR)) ? 1U : 0U;
}

uint8_t Slalom_GetErrorFlags(const Slalom_HandleTypeDef *slalom)
{
    return (slalom != 0) ? slalom->error_flags : SLALOM_ERROR_INVALID_CONFIG;
}

Slalom_State Slalom_GetState(const Slalom_HandleTypeDef *slalom)
{
    return (slalom != 0) ? slalom->state : SLALOM_STATE_ERROR;
}

Slalom_Progress Slalom_GetProgress(const Slalom_HandleTypeDef *slalom)
{
    Slalom_Progress progress;

    if (slalom != 0)
    {
        return slalom->progress;
    }

    progress.state = SLALOM_STATE_ERROR;
    progress.mode = SLALOM_MODE_SINGLE;
    progress.direction = SLALOM_DIR_LEFT;
    progress.traveled_counts = 0;
    progress.target_counts = 0;
    progress.turn_left_counts = 0;
    progress.turn_right_counts = 0;
    progress.turn_max_counts = 0;
    progress.auto_probe_counts = 0;
    progress.auto_decision = (Slalom_Direction)0;
    progress.chain_pending = 0U;
    progress.u_turn = 0U;
    progress.left_pwm = 0;
    progress.right_pwm = 0;
    progress.correction_pwm = 0;
    progress.wall_correction_pwm = 0;
    progress.wall_error = 0;
    progress.angle_deg = 0.0f;
    progress.target_deg = 0.0f;
    progress.wall_mode = SLALOM_WALL_MODE_NONE;
    progress.percent = 0U;
    progress.turn_count = 0U;
    progress.error_flags = SLALOM_ERROR_INVALID_CONFIG;
    return progress;
}
