#pragma GCC optimize ("Os")

#include "motion.h"
#include "calibration_storage.h"
#include "micromouse_config.h"
#include "motors.h"
#include <limits.h>

static int32_t Motion_FloatToInt32(float value);

/*
 * Perfil de movimiento no bloqueante.
 * Por ahora el avance recto usa solo encoders y una correccion proporcional
 * simple entre ruedas. El PID completo se puede montar encima de esta base.
 */

static int32_t Motion_Abs32(int32_t value)
{
    if (value == INT32_MIN)
    {
        return INT32_MAX;
    }
    return (value < 0) ? -value : value;
}

static float Motion_AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static int16_t Motion_LimitPwm(int16_t pwm)
{
    if (pwm < 0)
    {
        return 0;
    }
    if (pwm > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    return pwm;
}

static int16_t Motion_LimitPwmRange(int32_t pwm, int16_t min_pwm, int16_t max_pwm)
{
    if (pwm < min_pwm)
    {
        return min_pwm;
    }
    if (pwm > max_pwm)
    {
        return max_pwm;
    }
    return (int16_t)pwm;
}

static int16_t Motion_LimitCommand(int32_t command)
{
    if (command > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    if (command < -MM_MOTOR_COMMAND_MAX)
    {
        return -MM_MOTOR_COMMAND_MAX;
    }
    return (int16_t)command;
}

static int32_t Motion_LimitSigned(int32_t value, int32_t limit)
{
    if (limit < 0)
    {
        limit = -limit;
    }
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

static float Motion_LimitFloat(float value, float limit)
{
    if (limit < 0.0f)
    {
        limit = -limit;
    }
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

static float Motion_SelectTurnTarget(const Motion_HandleTypeDef *motion, float degrees)
{
    float target_abs = Motion_AbsFloat(degrees);

    /*
     * Los giros principales del Micromouse se calibran por separado porque
     * izquierda, derecha y 180 grados suelen frenar en puntos distintos.
     * Para otros angulos se conserva el valor pedido por UART.
     */
    if ((target_abs >= 80.0f) && (target_abs <= 100.0f))
    {
        return (degrees < 0.0f) ? motion->profile.turn_left_90_target_deg :
                                  motion->profile.turn_right_90_target_deg;
    }

    if ((target_abs >= 170.0f) && (target_abs <= 190.0f))
    {
        return motion->profile.turn_180_target_deg;
    }

    return target_abs;
}

static uint8_t Motion_IsTurn180(float target_abs)
{
    return (target_abs >= 135.0f) ? 1U : 0U;
}

static float Motion_TurnSlowdownStartDeg(const Motion_HandleTypeDef *motion)
{
    float slowdown = (motion->turn_is_180 != 0U) ? motion->profile.turn_180_slowdown_deg :
                                                   motion->profile.turn_90_slowdown_deg;
    float margin = 5.0f;

    if (slowdown > (motion->turn_target_abs_deg - margin))
    {
        slowdown = motion->turn_target_abs_deg - margin;
    }
    if (slowdown < 0.0f)
    {
        slowdown = 0.0f;
    }

    return slowdown;
}

static uint16_t Motion_TurnSlowPercent(const Motion_HandleTypeDef *motion)
{
    uint16_t percent = (motion->turn_is_180 != 0U) ? motion->profile.turn_180_slow_percent :
                                                     motion->profile.turn_90_slow_percent;

    if (percent > 100U)
    {
        percent = 100U;
    }
    return percent;
}

static void Motion_UpdateTurnProgress(Motion_HandleTypeDef *motion, float delta_abs)
{
    float remaining = motion->turn_target_abs_deg - delta_abs;
    float percent;

    if (remaining < 0.0f)
    {
        remaining = 0.0f;
    }

    motion->angle_deg = delta_abs;
    motion->progress.target_counts = Motion_FloatToInt32(motion->turn_target_abs_deg * 100.0f);
    motion->progress.traveled_counts = Motion_FloatToInt32(delta_abs * 100.0f);
    motion->progress.remaining_counts = Motion_FloatToInt32(remaining * 100.0f);

    if (motion->turn_target_abs_deg > 0.0f)
    {
        percent = (delta_abs * 100.0f) / motion->turn_target_abs_deg;
        motion->progress.percent = (percent >= 100.0f) ? 100U : (uint8_t)percent;
    }
    else
    {
        motion->progress.percent = 0U;
    }
}

static int32_t Motion_FloatToInt32(float value)
{
    if (value > (float)INT32_MAX)
    {
        return INT32_MAX;
    }
    if (value < (float)INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int16_t Motion_RampUp(int16_t current, int16_t target, int16_t rate_per_s, uint32_t dt_ms)
{
    int32_t step;
    int32_t next;

    if (current >= target)
    {
        return target;
    }

    step = ((int32_t)rate_per_s * (int32_t)dt_ms) / 1000;
    if (step < 1)
    {
        step = 1;
    }

    next = (int32_t)current + step;
    return (next > target) ? target : (int16_t)next;
}

static int16_t Motion_RampDown(int16_t current, int16_t target, int16_t rate_per_s, uint32_t dt_ms)
{
    int32_t step;
    int32_t next;

    if (current <= target)
    {
        return target;
    }

    step = ((int32_t)rate_per_s * (int32_t)dt_ms) / 1000;
    if (step < 1)
    {
        step = 1;
    }

    next = (int32_t)current - step;
    return (next < target) ? target : (int16_t)next;
}

static Motion_ProfileConfig Motion_DefaultProfile(void)
{
    Motion_ProfileConfig profile;

    profile.start_pwm = Motion_LimitPwm(MM_MOTION_START_PWM);
    profile.cruise_pwm = Motion_LimitPwm(MM_MOTION_CRUISE_PWM);
    profile.end_pwm = Motion_LimitPwm(MM_MOTION_END_PWM);
    profile.accel_pwm_per_s = Motion_LimitPwm(MM_MOTION_ACCEL_PWM_PER_S);
    profile.decel_pwm_per_s = Motion_LimitPwm(MM_MOTION_DECEL_PWM_PER_S);
    profile.brake_distance_counts = MM_MOTION_BRAKE_DISTANCE_COUNTS;
    profile.min_pwm = Motion_LimitPwm(MM_MOTION_MIN_PWM);
    profile.max_pwm = Motion_LimitPwm(MM_MOTION_MAX_PWM);
    profile.straight_kp = MM_MOTION_STRAIGHT_KP;
    profile.straight_ki = MM_MOTION_STRAIGHT_KI;
    profile.straight_kd = MM_MOTION_STRAIGHT_KD;
    profile.correction_max = Motion_LimitPwm(MM_MOTION_CORRECTION_MAX);
    profile.wall_kp = MM_MOTION_WALL_KP;
    profile.wall_ki = MM_MOTION_WALL_KI;
    profile.wall_kd = MM_MOTION_WALL_KD;
    profile.wall_correction_max = Motion_LimitPwm(MM_MOTION_WALL_CORRECTION_MAX);
    profile.total_correction_max = Motion_LimitPwm(MM_MOTION_TOTAL_CORRECTION_MAX);
    profile.wall_invert = MM_MOTION_WALL_INVERT;
    profile.turn_left_90_target_deg = MM_MOTION_TURN_LEFT_90_TARGET_DEG;
    profile.turn_right_90_target_deg = MM_MOTION_TURN_RIGHT_90_TARGET_DEG;
    profile.turn_180_target_deg = MM_MOTION_TURN_180_TARGET_DEG;
    profile.turn_90_slowdown_deg = MM_MOTION_TURN_90_SLOWDOWN_DEG;
    profile.turn_180_slowdown_deg = MM_MOTION_TURN_180_SLOWDOWN_DEG;
    profile.turn_90_slow_percent = MM_MOTION_TURN_90_SLOW_PERCENT;
    profile.turn_180_slow_percent = MM_MOTION_TURN_180_SLOW_PERCENT;
    profile.turn_settle_ms = MM_MOTION_TURN_SETTLE_MS;

    if (profile.max_pwm < profile.min_pwm)
    {
        profile.max_pwm = profile.min_pwm;
    }
    profile.start_pwm = Motion_LimitPwmRange(profile.start_pwm, profile.min_pwm, profile.max_pwm);
    profile.cruise_pwm = Motion_LimitPwmRange(profile.cruise_pwm, profile.min_pwm, profile.max_pwm);
    profile.end_pwm = Motion_LimitPwmRange(profile.end_pwm, profile.min_pwm, profile.max_pwm);
    if (profile.cruise_pwm < profile.start_pwm)
    {
        profile.cruise_pwm = profile.start_pwm;
    }
    if (profile.end_pwm > profile.cruise_pwm)
    {
        profile.end_pwm = profile.cruise_pwm;
    }
    if (profile.brake_distance_counts < 1)
    {
        profile.brake_distance_counts = 1;
    }
    if (profile.straight_kp < 0)
    {
        profile.straight_kp = 0;
    }
    if (profile.straight_ki < 0)
    {
        profile.straight_ki = 0;
    }
    if (profile.straight_kd < 0)
    {
        profile.straight_kd = 0;
    }
    if (profile.wall_kp < 0)
    {
        profile.wall_kp = 0;
    }
    if (profile.wall_ki < 0)
    {
        profile.wall_ki = 0;
    }
    if (profile.wall_kd < 0)
    {
        profile.wall_kd = 0;
    }
    if (profile.turn_90_slow_percent > 100U)
    {
        profile.turn_90_slow_percent = 100U;
    }
    if (profile.turn_180_slow_percent > 100U)
    {
        profile.turn_180_slow_percent = 100U;
    }

    return profile;
}

static Motion_ProfileConfig Motion_StoredProfile(void)
{
    Motion_ProfileConfig profile = Motion_DefaultProfile();

    if (CalibrationStorage_HasValidData() != 0U)
    {
        profile.start_pwm = CalibrationStorage_GetMotionStartPwm();
        profile.cruise_pwm = CalibrationStorage_GetMotionCruisePwm();
        profile.end_pwm = CalibrationStorage_GetMotionEndPwm();
        profile.accel_pwm_per_s = CalibrationStorage_GetMotionAccelPwmPerS();
        profile.decel_pwm_per_s = CalibrationStorage_GetMotionDecelPwmPerS();
        profile.brake_distance_counts = CalibrationStorage_GetMotionBrakeDistanceCounts();
        profile.min_pwm = CalibrationStorage_GetMotionMinPwm();
        profile.max_pwm = CalibrationStorage_GetMotionMaxPwm();
        profile.straight_kp = CalibrationStorage_GetMotionStraightKp();
        profile.straight_ki = CalibrationStorage_GetMotionStraightKi();
        profile.straight_kd = CalibrationStorage_GetMotionStraightKd();
        profile.correction_max = CalibrationStorage_GetMotionCorrectionMax();
        profile.wall_kp = CalibrationStorage_GetMotionWallKp();
        profile.wall_ki = CalibrationStorage_GetMotionWallKi();
        profile.wall_kd = CalibrationStorage_GetMotionWallKd();
        profile.wall_correction_max = CalibrationStorage_GetMotionWallCorrectionMax();
        profile.total_correction_max = CalibrationStorage_GetMotionTotalCorrectionMax();
        profile.wall_invert = CalibrationStorage_GetMotionWallInvert();
        profile.turn_left_90_target_deg = CalibrationStorage_GetMotionTurnLeft90TargetDeg();
        profile.turn_right_90_target_deg = CalibrationStorage_GetMotionTurnRight90TargetDeg();
        profile.turn_180_target_deg = CalibrationStorage_GetMotionTurn180TargetDeg();
        profile.turn_90_slowdown_deg = CalibrationStorage_GetMotionTurn90SlowdownDeg();
        profile.turn_180_slowdown_deg = CalibrationStorage_GetMotionTurn180SlowdownDeg();
        profile.turn_90_slow_percent = CalibrationStorage_GetMotionTurn90SlowPercent();
        profile.turn_180_slow_percent = CalibrationStorage_GetMotionTurn180SlowPercent();
        profile.turn_settle_ms = CalibrationStorage_GetMotionTurnSettleMs();
    }

    return profile;
}

static void Motion_UpdateProgress(Motion_HandleTypeDef *motion)
{
    EncoderSnapshot_t snapshot = Encoder_GetSnapshot();
    int32_t average = (int32_t)(((int64_t)snapshot.left + (int64_t)snapshot.right) / 2);
    int32_t traveled = Motion_Abs32(average);
    int32_t remaining = motion->progress.target_counts - traveled;

    if (remaining < 0)
    {
        remaining = 0;
    }

    motion->progress.traveled_counts = traveled;
    motion->progress.remaining_counts = remaining;
    motion->progress.encoder_error = Encoder_GetDifference();

    if (motion->progress.target_counts > 0)
    {
        int32_t percent = (traveled * 100L) / motion->progress.target_counts;
        motion->progress.percent = (percent > 100L) ? 100U : (uint8_t)percent;
    }
    else
    {
        motion->progress.percent = 0U;
    }
}

static float Motion_GetCellProgress(const Motion_HandleTypeDef *motion)
{
    uint32_t counts_per_cell;
    int32_t counts_in_cell;

    if ((motion == 0) || (motion->progress.target_counts <= 0))
    {
        return 0.0f;
    }

    counts_per_cell = CalibrationStorage_GetEncoderCountsPerCell();
    if (counts_per_cell == 0U)
    {
        return ((float)motion->progress.traveled_counts) / ((float)motion->progress.target_counts);
    }

    counts_in_cell = motion->progress.traveled_counts % (int32_t)counts_per_cell;
    return ((float)counts_in_cell) / ((float)counts_per_cell);
}

static int16_t Motion_FilterWallCorrection(Motion_HandleTypeDef *motion, int32_t target)
{
    int32_t filtered;
    int32_t delta;
    int32_t step;
    uint32_t denominator = MM_MOTION_WALL_FILTER_DEN;
    uint32_t numerator = MM_MOTION_WALL_FILTER_NUM;

    if (denominator == 0U)
    {
        denominator = 1U;
    }
    if (numerator > denominator)
    {
        numerator = denominator;
    }

    filtered = (int32_t)motion->filtered_wall_correction;
    delta = target - filtered;
    step = (delta * (int32_t)numerator) / (int32_t)denominator;
    if ((step == 0) && (delta != 0))
    {
        step = (delta > 0) ? 1 : -1;
    }
    filtered += step;
    motion->filtered_wall_correction = (int16_t)Motion_LimitSigned(filtered,
                                                                    motion->profile.wall_correction_max);

    return motion->filtered_wall_correction;
}

static uint16_t Motion_PercentOf(uint16_t value, uint16_t percent)
{
    return (uint16_t)(((uint32_t)value * (uint32_t)percent) / 100U);
}

static uint8_t Motion_UpdateWallPresence(uint16_t value,
                                         uint16_t target,
                                         uint8_t *wall,
                                         uint8_t *confirm)
{
    uint16_t up_value;
    uint16_t down_value;
    uint8_t candidate;

    if ((wall == 0) || (confirm == 0) || (target == 0U))
    {
        return 0U;
    }

    up_value = Motion_PercentOf(target, MM_MOTION_WALL_UP_PERCENT);
    down_value = Motion_PercentOf(target, MM_MOTION_WALL_DOWN_PERCENT);

    if (*wall != 0U)
    {
        candidate = (value > down_value) ? 1U : 0U;
    }
    else
    {
        candidate = (value >= up_value) ? 1U : 0U;
    }

    if (candidate == *wall)
    {
        *confirm = 0U;
    }
    else
    {
        if (*confirm < MM_MOTION_WALL_CONFIRM_SAMPLES)
        {
            (*confirm)++;
        }
        if (*confirm >= MM_MOTION_WALL_CONFIRM_SAMPLES)
        {
            *wall = candidate;
            *confirm = 0U;
        }
    }

    /*
     * Igual que OjosCenter: un hueco se excluye de inmediato para evitar
     * que una pared perdida genere una correccion brusca.
     */
    return ((*wall != 0U) && (value > down_value)) ? 1U : 0U;
}

static void Motion_ResetWallPid(Motion_HandleTypeDef *motion)
{
    if (motion == 0)
    {
        return;
    }

    motion->last_lateral_error = 0;
    motion->lateral_integral_error = 0.0f;
    motion->wall_pid_ready = 0U;
    motion->last_wall_pid_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->progress.lateral_integral = 0;
    motion->progress.lateral_derivative = 0;
    motion->single_wall_latch = 0U;
    motion->wall_presence_initialized = 0U;
    motion->center_left_wall = 0U;
    motion->center_right_wall = 0U;
    motion->center_left_confirm = 0U;
    motion->center_right_confirm = 0U;
}

static int16_t Motion_ComputeWallCorrection(Motion_HandleTypeDef *motion)
{
    WallObservation_t observation;
    float cell_progress;
    uint16_t left_reference;
    uint16_t right_reference;
    uint8_t use_left;
    uint8_t use_right;
    int32_t left_error = 0;
    int32_t right_error = 0;
    int32_t error = 0;
    int32_t correction = 0;
    int32_t divisor = MM_MOTION_WALL_ERROR_DIVISOR;

    motion->progress.lateral_error = 0;
    motion->progress.lateral_integral = 0;
    motion->progress.lateral_derivative = 0;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;

    if ((motion->wall_detection == 0) || (motion->wall_control_enabled == 0U))
    {
        Motion_ResetWallPid(motion);
        return Motion_FilterWallCorrection(motion, 0);
    }

    cell_progress = Motion_GetCellProgress(motion);
    if ((cell_progress < MM_MOTION_WALL_VALID_PROGRESS_MIN) ||
        (cell_progress > MM_MOTION_WALL_VALID_PROGRESS_MAX))
    {
        motion->progress.wall_mode = MOTION_WALL_CONTROL_INVALID_WINDOW;
        Motion_ResetWallPid(motion);
        return Motion_FilterWallCorrection(motion, 0);
    }

    observation = WallDetection_GetObservation(motion->wall_detection);
    motion->last_side_left = observation.side_left;
    motion->last_side_right = observation.side_right;
    motion->side_reference_valid = 1U;

    if (WallDetection_HasFront(motion->wall_detection) != 0U)
    {
        motion->progress.wall_mode = MOTION_WALL_CONTROL_CORNER;
        Motion_ResetWallPid(motion);
        return Motion_FilterWallCorrection(motion, 0);
    }

    left_reference = WallDetection_GetSideLeftReference(motion->wall_detection);
    right_reference = WallDetection_GetSideRightReference(motion->wall_detection);
    if (left_reference == 0U)
    {
        left_reference = WallDetection_GetSideLeftOnThreshold(motion->wall_detection);
    }
    if (right_reference == 0U)
    {
        right_reference = WallDetection_GetSideRightOnThreshold(motion->wall_detection);
    }

    if ((left_reference == 0U) ||
        (right_reference == 0U) ||
        (observation.side_left > MM_MOTION_WALL_MAX_EXPECTED) ||
        (observation.side_right > MM_MOTION_WALL_MAX_EXPECTED))
    {
        motion->progress.wall_mode = MOTION_WALL_CONTROL_OPEN;
        return Motion_FilterWallCorrection(motion, 0);
    }

    if (motion->wall_presence_initialized == 0U)
    {
        motion->center_left_wall =
            (observation.side_left >= Motion_PercentOf(left_reference, MM_MOTION_WALL_UP_PERCENT)) ? 1U : 0U;
        motion->center_right_wall =
            (observation.side_right >= Motion_PercentOf(right_reference, MM_MOTION_WALL_UP_PERCENT)) ? 1U : 0U;
        motion->center_left_confirm = 0U;
        motion->center_right_confirm = 0U;
        motion->wall_presence_initialized = 1U;
    }

    use_left = Motion_UpdateWallPresence(observation.side_left,
                                         left_reference,
                                         &motion->center_left_wall,
                                         &motion->center_left_confirm);
    use_right = Motion_UpdateWallPresence(observation.side_right,
                                          right_reference,
                                          &motion->center_right_wall,
                                          &motion->center_right_confirm);

    left_error = (int32_t)observation.side_left - (int32_t)left_reference;
    right_error = (int32_t)observation.side_right - (int32_t)right_reference;

    if ((use_left != 0U) && (use_right != 0U))
    {
        /*
         * Logica OjosCenter:
         * con dos paredes, el centro es la diferencia entre ambos errores.
         */
        error = left_error - right_error;
        motion->progress.wall_mode = MOTION_WALL_CONTROL_BOTH_WALLS;
    }
    else if (use_left != 0U)
    {
        /*
         * Con una sola pared izquierda se usa su error contra la referencia
         * calibrada. El bias de lado abierto se agrega luego en PWM.
         */
        error = left_error;
        motion->progress.wall_mode = MOTION_WALL_CONTROL_LEFT_WALL;
    }
    else if (use_right != 0U)
    {
        /*
         * Con una sola pared derecha se invierte el error, igual que OjosCenter,
         * y el bias de lado abierto se agrega luego en PWM.
         */
        error = -right_error;
        motion->progress.wall_mode = MOTION_WALL_CONTROL_RIGHT_WALL;
    }
    else
    {
        motion->progress.wall_mode = MOTION_WALL_CONTROL_OPEN;
        return Motion_FilterWallCorrection(motion, 0);
    }

    if (motion->profile.wall_invert != 0U)
    {
        error = -error;
    }

    motion->progress.lateral_error = error;
    if ((motion->wall_pid_ready != 0U) &&
        (motion->last_wall_pid_mode != motion->progress.wall_mode))
    {
        Motion_ResetWallPid(motion);
    }
    motion->last_wall_pid_mode = motion->progress.wall_mode;

    if (divisor <= 0)
    {
        divisor = 1;
    }
    correction = (error * (int32_t)motion->profile.wall_kp) / divisor;
    if (motion->progress.wall_mode == MOTION_WALL_CONTROL_RIGHT_WALL)
    {
        correction += (motion->profile.wall_invert == 0U) ? MM_MOTION_WALL_OPEN_BIAS_PWM :
                                                            -MM_MOTION_WALL_OPEN_BIAS_PWM;
    }
    else if (motion->progress.wall_mode == MOTION_WALL_CONTROL_LEFT_WALL)
    {
        correction -= (motion->profile.wall_invert == 0U) ? MM_MOTION_WALL_OPEN_BIAS_PWM :
                                                            -MM_MOTION_WALL_OPEN_BIAS_PWM;
    }
    correction = Motion_LimitSigned(correction, motion->profile.wall_correction_max);

    return Motion_FilterWallCorrection(motion, correction);
}

static int16_t Motion_ComputeEncoderPid(Motion_HandleTypeDef *motion, float dt_seconds)
{
    int32_t error = motion->progress.encoder_error;
    int32_t derivative = 0;
    float output;

    if (dt_seconds <= 0.0f)
    {
        dt_seconds = ((float)MM_CONTROL_PERIOD_MS) / 1000.0f;
    }

    if (motion->encoder_pid_ready != 0U)
    {
        derivative = error - motion->last_encoder_error;
    }

    motion->encoder_integral_error += ((float)error * dt_seconds);
    motion->encoder_integral_error = Motion_LimitFloat(motion->encoder_integral_error,
                                                       MM_MOTION_INTEGRAL_LIMIT_COUNTS);
    motion->last_encoder_error = error;
    motion->encoder_pid_ready = 1U;

    output = ((float)motion->profile.straight_kp * (float)error) +
             ((float)motion->profile.straight_ki * motion->encoder_integral_error) +
             ((float)motion->profile.straight_kd * (float)derivative);

    motion->progress.encoder_integral = Motion_FloatToInt32(motion->encoder_integral_error);
    motion->progress.encoder_derivative = derivative;

    return (int16_t)Motion_LimitSigned(Motion_FloatToInt32(output), motion->profile.correction_max);
}

static void Motion_ApplyStraightControl(Motion_HandleTypeDef *motion, float dt_seconds)
{
    int32_t encoder_correction = 0;
    int32_t wall_correction = 0;
    int32_t correction = 0;
    int32_t left_command;
    int32_t right_command;

    if (motion->wall_control_enabled != 0U)
    {
        /*
         * MCOR: los encoders siguen midiendo distancia y seguridad, pero la
         * correccion de direccion se realiza solo con sensores laterales.
         *
         * Logica tipo OjosCenter:
         * wall_correction > 0: aumenta izquierdo y reduce derecho.
         * wall_correction < 0: reduce izquierdo y aumenta derecho.
         */
        wall_correction = Motion_ComputeWallCorrection(motion);
        correction = Motion_LimitSigned(wall_correction, motion->profile.total_correction_max);

        left_command = (int32_t)motion->progress.current_pwm + correction;
        right_command = (int32_t)motion->progress.current_pwm - correction;
    }
    else
    {
        /*
         * MMOVE: se conserva la correccion por encoders tal como estaba.
         */
        encoder_correction = Motion_ComputeEncoderPid(motion, dt_seconds);
        correction = Motion_LimitSigned(encoder_correction, motion->profile.total_correction_max);

        left_command = (int32_t)motion->progress.current_pwm - correction;
        right_command = (int32_t)motion->progress.current_pwm + correction;
    }

    motion->progress.encoder_correction = (int16_t)encoder_correction;
    motion->progress.wall_correction = (int16_t)wall_correction;
    motion->progress.correction = (int16_t)correction;
    motion->progress.left_pwm = Motion_LimitPwmRange(left_command, motion->profile.min_pwm, motion->profile.max_pwm);
    motion->progress.right_pwm = Motion_LimitPwmRange(right_command, motion->profile.min_pwm, motion->profile.max_pwm);

    Motors_Set(Motion_LimitCommand(motion->progress.left_pwm), Motion_LimitCommand(motion->progress.right_pwm));
}

static void Motion_EnterError(Motion_HandleTypeDef *motion, uint8_t error_flags)
{
    Motors_Set(0, 0);
    Motors_Brake();
    motion->error_flags |= error_flags;
    motion->state = MOTION_STATE_ERROR;
}

void Motion_Init(Motion_HandleTypeDef *motion,
                 Encoder_HandleTypeDef *left_encoder,
                 Encoder_HandleTypeDef *right_encoder,
                 Gyro_HandleTypeDef *gyro)
{
    if (motion == 0)
    {
        return;
    }

    motion->left_encoder = left_encoder;
    motion->right_encoder = right_encoder;
    motion->gyro = gyro;
    motion->wall_detection = 0;
    motion->state = MOTION_STATE_IDLE;
    motion->command.type = MOTION_COMMAND_NONE;
    motion->command.target_value = 0.0f;
    motion->command.max_speed = 0.0f;
    motion->profile = Motion_StoredProfile();
    motion->last_wall_pid_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->progress.target_counts = 0;
    motion->progress.traveled_counts = 0;
    motion->progress.remaining_counts = 0;
    motion->progress.encoder_error = 0;
    motion->progress.encoder_integral = 0;
    motion->progress.encoder_derivative = 0;
    motion->progress.lateral_error = 0;
    motion->progress.lateral_integral = 0;
    motion->progress.lateral_derivative = 0;
    motion->progress.encoder_correction = 0;
    motion->progress.wall_correction = 0;
    motion->progress.correction = 0;
    motion->progress.left_pwm = 0;
    motion->progress.right_pwm = 0;
    motion->progress.current_pwm = 0;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->progress.percent = 0U;
    motion->elapsed_ms = 0U;
    motion->brake_start_ms = 0U;
    motion->last_motion_ms = 0U;
    motion->last_left_motion_ms = 0U;
    motion->last_right_motion_ms = 0U;
    motion->last_average_counts = 0;
    motion->last_left_counts = 0;
    motion->last_right_counts = 0;
    motion->last_encoder_error = 0;
    motion->last_lateral_error = 0;
    motion->encoder_integral_error = 0.0f;
    motion->lateral_integral_error = 0.0f;
    motion->filtered_wall_correction = 0;
    motion->last_side_left = 0U;
    motion->last_side_right = 0U;
    motion->side_reference_valid = 0U;
    motion->left_wall_loss_count = 0U;
    motion->right_wall_loss_count = 0U;
    motion->encoder_pid_ready = 0U;
    motion->wall_pid_ready = 0U;
    motion->wall_control_enabled = 0U;
    motion->single_wall_latch = 0U;
    motion->wall_presence_initialized = 0U;
    motion->center_left_wall = 0U;
    motion->center_right_wall = 0U;
    motion->center_left_confirm = 0U;
    motion->center_right_confirm = 0U;
    motion->turn_is_180 = 0U;
    motion->turn_slowdown_applied = 0U;
    motion->error_flags = MOTION_ERROR_NONE;
    motion->distance_mm = 0.0f;
    motion->angle_deg = 0.0f;
    motion->turn_start_angle_deg = 0.0f;
    motion->turn_target_abs_deg = 0.0f;
}

void Motion_SetProfile(Motion_HandleTypeDef *motion, const Motion_ProfileConfig *profile)
{
    if ((motion == 0) || (profile == 0))
    {
        return;
    }

    motion->profile.start_pwm = Motion_LimitPwm(profile->start_pwm);
    motion->profile.cruise_pwm = Motion_LimitPwm(profile->cruise_pwm);
    motion->profile.end_pwm = Motion_LimitPwm(profile->end_pwm);
    motion->profile.accel_pwm_per_s = Motion_LimitPwm(profile->accel_pwm_per_s);
    motion->profile.decel_pwm_per_s = Motion_LimitPwm(profile->decel_pwm_per_s);
    motion->profile.brake_distance_counts = profile->brake_distance_counts;
    motion->profile.min_pwm = Motion_LimitPwm(profile->min_pwm);
    motion->profile.max_pwm = Motion_LimitPwm(profile->max_pwm);

    if (motion->profile.max_pwm < motion->profile.min_pwm)
    {
        motion->profile.max_pwm = motion->profile.min_pwm;
    }

    motion->profile.start_pwm = Motion_LimitPwmRange(motion->profile.start_pwm,
                                                     motion->profile.min_pwm,
                                                     motion->profile.max_pwm);
    motion->profile.cruise_pwm = Motion_LimitPwmRange(motion->profile.cruise_pwm,
                                                      motion->profile.min_pwm,
                                                      motion->profile.max_pwm);
    motion->profile.end_pwm = Motion_LimitPwmRange(motion->profile.end_pwm,
                                                   motion->profile.min_pwm,
                                                   motion->profile.max_pwm);

    if (motion->profile.cruise_pwm < motion->profile.start_pwm)
    {
        motion->profile.cruise_pwm = motion->profile.start_pwm;
    }
    if (motion->profile.end_pwm > motion->profile.cruise_pwm)
    {
        motion->profile.end_pwm = motion->profile.cruise_pwm;
    }
    if (motion->profile.brake_distance_counts < 1)
    {
        motion->profile.brake_distance_counts = 1;
    }
    motion->profile.straight_kp = profile->straight_kp;
    if (motion->profile.straight_kp < 0)
    {
        motion->profile.straight_kp = 0;
    }
    motion->profile.straight_ki = profile->straight_ki;
    motion->profile.straight_kd = profile->straight_kd;
    motion->profile.correction_max = Motion_LimitPwm(profile->correction_max);
    if (motion->profile.straight_ki < 0)
    {
        motion->profile.straight_ki = 0;
    }
    if (motion->profile.straight_kd < 0)
    {
        motion->profile.straight_kd = 0;
    }
    motion->profile.wall_kp = profile->wall_kp;
    if (motion->profile.wall_kp < 0)
    {
        motion->profile.wall_kp = 0;
    }
    motion->profile.wall_correction_max = Motion_LimitPwm(profile->wall_correction_max);
    motion->profile.total_correction_max = Motion_LimitPwm(profile->total_correction_max);
    motion->profile.wall_ki = profile->wall_ki;
    motion->profile.wall_kd = profile->wall_kd;
    motion->profile.wall_invert = (profile->wall_invert != 0U) ? 1U : 0U;
    if (motion->profile.wall_ki < 0)
    {
        motion->profile.wall_ki = 0;
    }
    if (motion->profile.wall_kd < 0)
    {
        motion->profile.wall_kd = 0;
    }
    motion->profile.turn_left_90_target_deg = profile->turn_left_90_target_deg;
    motion->profile.turn_right_90_target_deg = profile->turn_right_90_target_deg;
    motion->profile.turn_180_target_deg = profile->turn_180_target_deg;
    motion->profile.turn_90_slowdown_deg = profile->turn_90_slowdown_deg;
    motion->profile.turn_180_slowdown_deg = profile->turn_180_slowdown_deg;
    motion->profile.turn_90_slow_percent = profile->turn_90_slow_percent;
    motion->profile.turn_180_slow_percent = profile->turn_180_slow_percent;
    motion->profile.turn_settle_ms = profile->turn_settle_ms;

    if ((motion->profile.turn_left_90_target_deg < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (motion->profile.turn_left_90_target_deg > MM_MOTION_TURN_MAX_TARGET_DEG))
    {
        motion->profile.turn_left_90_target_deg = MM_MOTION_TURN_LEFT_90_TARGET_DEG;
    }
    if ((motion->profile.turn_right_90_target_deg < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (motion->profile.turn_right_90_target_deg > MM_MOTION_TURN_MAX_TARGET_DEG))
    {
        motion->profile.turn_right_90_target_deg = MM_MOTION_TURN_RIGHT_90_TARGET_DEG;
    }
    if ((motion->profile.turn_180_target_deg < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (motion->profile.turn_180_target_deg > MM_MOTION_TURN_MAX_TARGET_DEG))
    {
        motion->profile.turn_180_target_deg = MM_MOTION_TURN_180_TARGET_DEG;
    }
    if (motion->profile.turn_90_slowdown_deg < 0.0f)
    {
        motion->profile.turn_90_slowdown_deg = 0.0f;
    }
    if (motion->profile.turn_180_slowdown_deg < 0.0f)
    {
        motion->profile.turn_180_slowdown_deg = 0.0f;
    }
    if (motion->profile.turn_90_slow_percent > 100U)
    {
        motion->profile.turn_90_slow_percent = 100U;
    }
    if (motion->profile.turn_180_slow_percent > 100U)
    {
        motion->profile.turn_180_slow_percent = 100U;
    }
}

Motion_ProfileConfig Motion_GetProfile(const Motion_HandleTypeDef *motion)
{
    return (motion != 0) ? motion->profile : Motion_DefaultProfile();
}

void Motion_SetWallDetection(Motion_HandleTypeDef *motion, WallDetection_HandleTypeDef *wall_detection)
{
    if (motion == 0)
    {
        return;
    }

    motion->wall_detection = wall_detection;
}

void Motion_EnableWallControl(Motion_HandleTypeDef *motion, uint8_t enable)
{
    if (motion == 0)
    {
        return;
    }

    motion->wall_control_enabled = (enable != 0U) ? 1U : 0U;
    motion->filtered_wall_correction = 0;
    Motion_ResetWallPid(motion);
    motion->progress.wall_correction = 0;
    motion->progress.lateral_error = 0;
    motion->progress.lateral_integral = 0;
    motion->progress.lateral_derivative = 0;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
}

void Motion_StartStraightCounts(Motion_HandleTypeDef *motion, int32_t target_counts)
{
    if (motion == 0)
    {
        return;
    }
    if (target_counts <= 0)
    {
        Motion_EnterError(motion, MOTION_ERROR_INVALID_TARGET);
        return;
    }

    Encoder_Reset();
    Motors_Enable();

    motion->command.type = MOTION_COMMAND_FORWARD_CELLS;
    motion->command.target_value = (float)target_counts;
    motion->progress.target_counts = target_counts;
    motion->progress.traveled_counts = 0;
    motion->progress.remaining_counts = target_counts;
    motion->progress.encoder_error = 0;
    motion->progress.encoder_integral = 0;
    motion->progress.encoder_derivative = 0;
    motion->progress.lateral_error = 0;
    motion->progress.lateral_integral = 0;
    motion->progress.lateral_derivative = 0;
    motion->progress.encoder_correction = 0;
    motion->progress.wall_correction = 0;
    motion->progress.correction = 0;
    motion->progress.left_pwm = motion->profile.start_pwm;
    motion->progress.right_pwm = motion->profile.start_pwm;
    motion->progress.current_pwm = motion->profile.start_pwm;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->progress.percent = 0U;
    motion->elapsed_ms = 0U;
    motion->brake_start_ms = 0U;
    motion->last_motion_ms = 0U;
    motion->last_left_motion_ms = 0U;
    motion->last_right_motion_ms = 0U;
    motion->last_average_counts = 0;
    motion->last_left_counts = 0;
    motion->last_right_counts = 0;
    motion->last_encoder_error = 0;
    motion->last_lateral_error = 0;
    motion->encoder_integral_error = 0.0f;
    motion->lateral_integral_error = 0.0f;
    motion->encoder_pid_ready = 0U;
    motion->wall_pid_ready = 0U;
    motion->last_wall_pid_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->filtered_wall_correction = 0;
    motion->last_side_left = 0U;
    motion->last_side_right = 0U;
    motion->side_reference_valid = 0U;
    motion->left_wall_loss_count = 0U;
    motion->right_wall_loss_count = 0U;
    motion->error_flags = MOTION_ERROR_NONE;
    motion->distance_mm = 0.0f;
    Motion_ResetWallPid(motion);
    motion->state = MOTION_STATE_ACCELERATING;

    Motion_ApplyStraightControl(motion, ((float)MM_CONTROL_PERIOD_MS) / 1000.0f);
}

void Motion_StartMoveCells(Motion_HandleTypeDef *motion, uint8_t cells)
{
    uint32_t counts_per_cell;
    uint32_t target_counts;

    if ((motion == 0) || (cells == 0U))
    {
        return;
    }

    counts_per_cell = CalibrationStorage_GetEncoderCountsPerCell();
    target_counts = counts_per_cell * (uint32_t)cells;

    if ((counts_per_cell == 0U) || (target_counts > (uint32_t)INT32_MAX))
    {
        Motion_EnterError(motion, MOTION_ERROR_INVALID_TARGET);
        return;
    }

    Motion_EnableWallControl(motion, 0U);
    Motion_StartStraightCounts(motion, (int32_t)target_counts);
    motion->command.target_value = (float)cells * MM_CELL_SIZE_MM;
}

void Motion_StartCorridorCells(Motion_HandleTypeDef *motion, uint8_t cells)
{
    uint32_t counts_per_cell;
    uint32_t target_counts;

    if ((motion == 0) || (cells == 0U))
    {
        return;
    }

    counts_per_cell = CalibrationStorage_GetEncoderCountsPerCell();
    target_counts = counts_per_cell * (uint32_t)cells;

    if ((counts_per_cell == 0U) || (target_counts > (uint32_t)INT32_MAX))
    {
        Motion_EnterError(motion, MOTION_ERROR_INVALID_TARGET);
        return;
    }

    Motion_EnableWallControl(motion, 1U);
    Motion_StartStraightCounts(motion, (int32_t)target_counts);
    motion->command.target_value = (float)cells * MM_CELL_SIZE_MM;
}

void Motion_StartForwardCells(Motion_HandleTypeDef *motion, uint8_t cells, float speed_mm_s)
{
    if (motion == 0)
    {
        return;
    }

    Motion_StartMoveCells(motion, cells);
    motion->command.max_speed = speed_mm_s;
}

void Motion_StartTurnDegrees(Motion_HandleTypeDef *motion, float degrees, float speed_dps)
{
    float requested_abs;
    float target_abs;

    if (motion == 0)
    {
        return;
    }

    requested_abs = Motion_AbsFloat(degrees);
    target_abs = Motion_SelectTurnTarget(motion, degrees);
    if ((motion->gyro == 0) || (Gyro_GetState(motion->gyro) != GYRO_STATE_READY))
    {
        Motion_EnterError(motion, MOTION_ERROR_GYRO);
        return;
    }

    if ((requested_abs < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (requested_abs > MM_MOTION_TURN_MAX_TARGET_DEG) ||
        (target_abs < MM_MOTION_TURN_MIN_TARGET_DEG) ||
        (target_abs > MM_MOTION_TURN_MAX_TARGET_DEG))
    {
        Motion_EnterError(motion, MOTION_ERROR_INVALID_TARGET);
        return;
    }

    Motors_Enable();

    motion->command.type = MOTION_COMMAND_TURN_DEGREES;
    motion->command.target_value = degrees;
    motion->command.max_speed = speed_dps;
    motion->progress.target_counts = Motion_FloatToInt32(target_abs * 100.0f);
    motion->progress.traveled_counts = 0;
    motion->progress.remaining_counts = motion->progress.target_counts;
    motion->progress.encoder_error = 0;
    motion->progress.lateral_error = 0;
    motion->progress.encoder_correction = 0;
    motion->progress.wall_correction = 0;
    motion->progress.correction = 0;
    motion->progress.current_pwm = Motion_LimitPwmRange(motion->profile.cruise_pwm,
                                                        motion->profile.min_pwm,
                                                        motion->profile.max_pwm);
    motion->progress.left_pwm = 0;
    motion->progress.right_pwm = 0;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->progress.percent = 0U;
    motion->elapsed_ms = 0U;
    motion->brake_start_ms = 0U;
    motion->error_flags = MOTION_ERROR_NONE;
    motion->angle_deg = 0.0f;
    motion->turn_start_angle_deg = Gyro_GetAngleZ(motion->gyro);
    motion->turn_target_abs_deg = target_abs;
    motion->turn_is_180 = Motion_IsTurn180(target_abs);
    motion->turn_slowdown_applied = 0U;
    motion->state = MOTION_STATE_TURNING;
}

void Motion_Stop(Motion_HandleTypeDef *motion)
{
    if (motion == 0)
    {
        return;
    }

    motion->command.type = MOTION_COMMAND_STOP;
    motion->progress.current_pwm = 0;
    motion->progress.encoder_integral = 0;
    motion->progress.encoder_derivative = 0;
    motion->turn_is_180 = 0U;
    motion->turn_slowdown_applied = 0U;
    motion->turn_start_angle_deg = 0.0f;
    motion->turn_target_abs_deg = 0.0f;
    motion->encoder_integral_error = 0.0f;
    motion->last_encoder_error = 0;
    motion->encoder_pid_ready = 0U;
    Motion_ResetWallPid(motion);
    motion->progress.wall_correction = 0;
    motion->progress.lateral_error = 0;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->wall_control_enabled = 0U;
    motion->state = MOTION_STATE_IDLE;

    Motors_StopCoast();
}

void Motion_Abort(Motion_HandleTypeDef *motion)
{
    if (motion == 0)
    {
        return;
    }

    Motors_Set(0, 0);
    Motors_Brake();
    motion->progress.current_pwm = 0;
    motion->progress.left_pwm = 0;
    motion->progress.right_pwm = 0;
    motion->progress.encoder_integral = 0;
    motion->progress.encoder_derivative = 0;
    motion->turn_is_180 = 0U;
    motion->turn_slowdown_applied = 0U;
    motion->turn_start_angle_deg = 0.0f;
    motion->turn_target_abs_deg = 0.0f;
    motion->encoder_integral_error = 0.0f;
    motion->last_encoder_error = 0;
    motion->encoder_pid_ready = 0U;
    motion->filtered_wall_correction = 0;
    Motion_ResetWallPid(motion);
    motion->progress.wall_correction = 0;
    motion->progress.lateral_error = 0;
    motion->progress.wall_mode = MOTION_WALL_CONTROL_ENCODERS_ONLY;
    motion->wall_control_enabled = 0U;
    motion->state = MOTION_STATE_IDLE;
    motion->command.type = MOTION_COMMAND_STOP;
}

void Motion_Update(Motion_HandleTypeDef *motion, float dt_seconds)
{
    uint32_t dt_ms;
    EncoderSnapshot_t snapshot;

    if ((motion == 0) || (dt_seconds <= 0.0f))
    {
        return;
    }

    dt_ms = (uint32_t)(dt_seconds * 1000.0f);
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }

    switch (motion->state)
    {
    case MOTION_STATE_ACCELERATING:
    case MOTION_STATE_CRUISING:
    case MOTION_STATE_BRAKING:
        motion->elapsed_ms += dt_ms;
        snapshot = Encoder_GetSnapshot();
        Motion_UpdateProgress(motion);

        if (motion->progress.traveled_counts != Motion_Abs32(motion->last_average_counts))
        {
            motion->last_average_counts = motion->progress.traveled_counts;
            motion->last_motion_ms = motion->elapsed_ms;
        }

        if (snapshot.left != motion->last_left_counts)
        {
            motion->last_left_counts = snapshot.left;
            motion->last_left_motion_ms = motion->elapsed_ms;
        }

        if (snapshot.right != motion->last_right_counts)
        {
            motion->last_right_counts = snapshot.right;
            motion->last_right_motion_ms = motion->elapsed_ms;
        }

        if (((snapshot.left + snapshot.right) / 2) < -MM_MOTION_REVERSE_ERROR_COUNTS)
        {
            Motion_EnterError(motion, MOTION_ERROR_REVERSE_MOTION);
            break;
        }

        if (motion->progress.remaining_counts <= 0)
        {
            Motors_Set(0, 0);
            Motors_Brake();
            motion->brake_start_ms = motion->elapsed_ms;
            motion->state = MOTION_STATE_FINISHED;
            break;
        }

        if (motion->elapsed_ms >= MM_MOTION_TIMEOUT_MS)
        {
            Motion_EnterError(motion, MOTION_ERROR_TIMEOUT);
            break;
        }

        if ((motion->elapsed_ms - motion->last_motion_ms) >= MM_MOTION_STALL_TIMEOUT_MS)
        {
            Motion_EnterError(motion, MOTION_ERROR_LEFT_ENCODER_STALLED | MOTION_ERROR_RIGHT_ENCODER_STALLED);
            break;
        }

        if ((motion->progress.traveled_counts > MM_MOTION_REVERSE_ERROR_COUNTS) &&
            ((motion->elapsed_ms - motion->last_left_motion_ms) >= MM_MOTION_STALL_TIMEOUT_MS))
        {
            Motion_EnterError(motion, MOTION_ERROR_LEFT_ENCODER_STALLED);
            break;
        }

        if ((motion->progress.traveled_counts > MM_MOTION_REVERSE_ERROR_COUNTS) &&
            ((motion->elapsed_ms - motion->last_right_motion_ms) >= MM_MOTION_STALL_TIMEOUT_MS))
        {
            Motion_EnterError(motion, MOTION_ERROR_RIGHT_ENCODER_STALLED);
            break;
        }

        if (motion->progress.remaining_counts <= motion->profile.brake_distance_counts)
        {
            motion->state = MOTION_STATE_BRAKING;
        }

        if (motion->state == MOTION_STATE_ACCELERATING)
        {
            motion->progress.current_pwm = Motion_RampUp(motion->progress.current_pwm,
                                                         motion->profile.cruise_pwm,
                                                         motion->profile.accel_pwm_per_s,
                                                         dt_ms);
            if (motion->progress.current_pwm >= motion->profile.cruise_pwm)
            {
                motion->state = MOTION_STATE_CRUISING;
            }
        }
        else if (motion->state == MOTION_STATE_BRAKING)
        {
            motion->progress.current_pwm = Motion_RampDown(motion->progress.current_pwm,
                                                           motion->profile.end_pwm,
                                                           motion->profile.decel_pwm_per_s,
                                                           dt_ms);
        }

        Motion_ApplyStraightControl(motion, dt_seconds);
        break;

    case MOTION_STATE_FINISHED:
        if ((motion->elapsed_ms - motion->brake_start_ms) >= MM_MOTION_FINISH_BRAKE_MS)
        {
            Motors_Disable();
        }
        else
        {
            motion->elapsed_ms += dt_ms;
        }
        break;

    case MOTION_STATE_TURNING:
    {
        float angle_delta;
        float angle_abs;
        int16_t turn_direction;
        int16_t turn_pwm;
        uint16_t slow_percent;

        motion->elapsed_ms += dt_ms;

        if ((motion->gyro == 0) || (Gyro_GetState(motion->gyro) == GYRO_STATE_ERROR))
        {
            Motion_EnterError(motion, MOTION_ERROR_GYRO);
            break;
        }

        angle_delta = Gyro_GetAngleZ(motion->gyro) - motion->turn_start_angle_deg;
        angle_abs = Motion_AbsFloat(angle_delta);
        Motion_UpdateTurnProgress(motion, angle_abs);

        if (angle_abs >= motion->turn_target_abs_deg)
        {
            Motors_Set(0, 0);
            Motors_Brake();
            motion->progress.left_pwm = 0;
            motion->progress.right_pwm = 0;
            motion->progress.current_pwm = 0;
            motion->brake_start_ms = motion->elapsed_ms;
            motion->state = MOTION_STATE_TURN_STOPPING;
            break;
        }

        if (motion->elapsed_ms >= MM_MOTION_TURN_TIMEOUT_MS)
        {
            Motion_EnterError(motion, MOTION_ERROR_TIMEOUT);
            break;
        }

        turn_pwm = motion->profile.cruise_pwm;
        if (angle_abs >= Motion_TurnSlowdownStartDeg(motion))
        {
            slow_percent = Motion_TurnSlowPercent(motion);
            turn_pwm = (int16_t)(((int32_t)motion->profile.cruise_pwm *
                                  (int32_t)slow_percent) / 100L);
            motion->turn_slowdown_applied = 1U;
        }

        motion->progress.current_pwm = Motion_LimitPwmRange(turn_pwm,
                                                            motion->profile.min_pwm,
                                                            motion->profile.max_pwm);
        turn_direction = (motion->command.target_value >= 0.0f) ? 1 : -1;
        turn_direction = (int16_t)(turn_direction * MM_MOTION_TURN_SIGN);
        motion->progress.left_pwm = Motion_LimitCommand((int32_t)motion->progress.current_pwm * turn_direction);
        motion->progress.right_pwm = Motion_LimitCommand(-((int32_t)motion->progress.current_pwm * turn_direction));

        Motors_Set(motion->progress.left_pwm, motion->progress.right_pwm);
        break;
    }

    case MOTION_STATE_TURN_STOPPING:
        motion->elapsed_ms += dt_ms;
        Motors_Brake();
        motion->progress.left_pwm = 0;
        motion->progress.right_pwm = 0;
        motion->progress.current_pwm = 0;
        if ((motion->elapsed_ms - motion->brake_start_ms) >= MM_MOTION_FINISH_BRAKE_MS)
        {
            motion->brake_start_ms = motion->elapsed_ms;
            motion->state = MOTION_STATE_TURN_SETTLING;
        }
        break;

    case MOTION_STATE_TURN_SETTLING:
        motion->elapsed_ms += dt_ms;
        Motors_Brake();
        if ((motion->elapsed_ms - motion->brake_start_ms) >= motion->profile.turn_settle_ms)
        {
            motion->brake_start_ms = motion->elapsed_ms;
            motion->state = MOTION_STATE_FINISHED;
        }
        break;

    case MOTION_STATE_IDLE:
    case MOTION_STATE_ERROR:
    default:
        break;
    }
}

Motion_State Motion_GetState(const Motion_HandleTypeDef *motion)
{
    return (motion != 0) ? motion->state : MOTION_STATE_ERROR;
}

Motion_Progress Motion_GetProgress(const Motion_HandleTypeDef *motion)
{
    Motion_Progress empty_progress = {0};

    return (motion != 0) ? motion->progress : empty_progress;
}

uint8_t Motion_IsBusy(const Motion_HandleTypeDef *motion)
{
    if (motion == 0)
    {
        return 0U;
    }

    return (motion->state == MOTION_STATE_ACCELERATING) ||
           (motion->state == MOTION_STATE_CRUISING) ||
           (motion->state == MOTION_STATE_BRAKING) ||
           (motion->state == MOTION_STATE_TURNING) ||
           (motion->state == MOTION_STATE_TURN_STOPPING) ||
           (motion->state == MOTION_STATE_TURN_SETTLING);
}

uint8_t Motion_IsFinished(const Motion_HandleTypeDef *motion)
{
    return ((motion != 0) && (motion->state == MOTION_STATE_FINISHED)) ? 1U : 0U;
}

uint8_t Motion_HasError(const Motion_HandleTypeDef *motion)
{
    return ((motion != 0) && (motion->state == MOTION_STATE_ERROR)) ? 1U : 0U;
}

uint8_t Motion_GetErrorFlags(const Motion_HandleTypeDef *motion)
{
    return (motion != 0) ? motion->error_flags : MOTION_ERROR_INVALID_TARGET;
}
