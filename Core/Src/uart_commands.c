#pragma GCC optimize ("Os")

#include "uart_commands.h"
#include "calibration_storage.h"
#include "encoder.h"
#include "encoder_calibration.h"
#include "micromouse_config.h"
#include "motors.h"
#include <limits.h>
#include <stdio.h>

#if MM_UART_COMMANDS_ENABLE
#define UART_MCOR_CELL_REPORT_MAX 5U

static UART_HandleTypeDef *uart_commands_uart = 0;
static Gyro_HandleTypeDef *uart_commands_gyro = 0;
static Motion_HandleTypeDef *uart_commands_motion = 0;
static Slalom_HandleTypeDef *uart_commands_slalom = 0;
static Autodrive_HandleTypeDef *uart_commands_autodrive = 0;
static FrontAlignment_HandleTypeDef *uart_commands_front_alignment = 0;
static IrSensors_HandleTypeDef *uart_commands_ir = 0;
static WallDetection_HandleTypeDef *uart_commands_wall_detection = 0;
static uint8_t uart_commands_rx_byte = 0U;
static char uart_commands_line[MM_UART_COMMAND_LINE_SIZE];
static uint8_t uart_commands_line_index = 0U;
static volatile uint8_t uart_commands_line_ready = 0U;
static char uart_commands_tx_buffer[MM_UART_COMMAND_TX_BUFFER_SIZE];
static volatile uint8_t uart_commands_tx_busy = 0U;
static uint32_t uart_commands_last_motion_ms = 0U;
static uint32_t uart_commands_last_slalom_ms = 0U;
static uint32_t uart_commands_last_front_alignment_ms = 0U;
static uint32_t uart_commands_last_ir_telemetry_ms = 0U;
static uint32_t uart_commands_last_gyro_update_ms = 0U;
static uint32_t uart_commands_last_gyro_telemetry_ms = 0U;
static uint8_t uart_commands_gyro_test_enabled = 0U;
static uint8_t uart_commands_ir_test_enabled = 0U;
static uint8_t uart_commands_ir_test_single = 0U;
static uint8_t uart_commands_wall_observation_enabled = 0U;
static uint8_t uart_commands_mcor_report_enabled = 0U;
static uint8_t uart_commands_mcor_last_reported_cell = 0U;
static uint8_t uart_commands_mcor_target_cells = 0U;
static uint8_t uart_commands_mcor_completed_cells = 0U;
static uint8_t uart_commands_mcor_flush_index = 0U;
static uint8_t uart_commands_mcor_flush_enabled = 0U;
static uint8_t uart_commands_mcor_final_sent = 0U;
static uint8_t uart_commands_mcor_error_flags = 0U;
static uint8_t uart_commands_slalom_final_sent = 0U;
static uint8_t uart_commands_front_alignment_final_sent = 0U;
static uint16_t uart_commands_autodrive_last_action_count = 0U;
static uint8_t uart_commands_autodrive_final_sent = 0U;
static uint8_t uart_commands_cal_mcor_enabled = 0U;
static uint8_t uart_commands_cal_mcor_cells = 0U;
static uint8_t uart_commands_mcor_left[UART_MCOR_CELL_REPORT_MAX];
static uint8_t uart_commands_mcor_front[UART_MCOR_CELL_REPORT_MAX];
static uint8_t uart_commands_mcor_right[UART_MCOR_CELL_REPORT_MAX];
static IrSensor_Id uart_commands_ir_test_sensor = IR_FRONT_LEFT;

typedef enum
{
    UART_WCAL_MODE_IDLE = 0,
    UART_WCAL_MODE_NONE,
    UART_WCAL_MODE_FRONT,
    UART_WCAL_MODE_LEFT,
    UART_WCAL_MODE_RIGHT
} UartWallCalMode;

typedef struct
{
    uint32_t fl_sum;
    uint32_t fr_sum;
    uint32_t sl_sum;
    uint32_t sr_sum;
    uint16_t samples;
} UartWallCalAccumulator;

typedef struct
{
    UartWallCalAccumulator no_wall;
    UartWallCalAccumulator front_wall;
    UartWallCalAccumulator left_wall;
    UartWallCalAccumulator right_wall;
    WallDetection_Thresholds calculated;
    UartWallCalMode mode;
    uint32_t start_ms;
    uint8_t has_no_wall;
    uint8_t has_front_wall;
    uint8_t has_left_wall;
    uint8_t has_right_wall;
    uint8_t has_calculated;
} UartWallCalState;

static UartWallCalState uart_wall_cal;
#endif

#if MM_UART_COMMANDS_ENABLE
static void UartCommands_StartRx(void)
{
    if (uart_commands_uart != 0)
    {
        (void)HAL_UART_Receive_IT(uart_commands_uart, &uart_commands_rx_byte, 1U);
    }
}

static void UartCommands_Send(const char *text)
{
    uint16_t length = 0U;

    if ((uart_commands_uart == 0) || (text == 0) || (uart_commands_tx_busy != 0U))
    {
        return;
    }

    while ((text[length] != '\0') && (length < (MM_UART_COMMAND_TX_BUFFER_SIZE - 1U)))
    {
        uart_commands_tx_buffer[length] = text[length];
        length++;
    }
    uart_commands_tx_buffer[length] = '\0';

    if (length > 0U)
    {
        uart_commands_tx_busy = 1U;
        if (HAL_UART_Transmit_IT(uart_commands_uart, (uint8_t *)uart_commands_tx_buffer, length) != HAL_OK)
        {
            uart_commands_tx_busy = 0U;
        }
    }
}

static int32_t UartCommands_FloatToCenti(float value)
{
    if (value >= 0.0f)
    {
        return (int32_t)((value * 100.0f) + 0.5f);
    }

    return (int32_t)((value * 100.0f) - 0.5f);
}

static uint8_t UartCommands_ParseCells(const char *line, uint8_t *cells)
{
    if ((line[0] == 'C') && (line[1] == 'A') && (line[2] == 'L') && (line[3] == ' '))
    {
        if (line[4] == '1')
        {
            *cells = 1U;
            return 1U;
        }
        if (line[4] == '3')
        {
            *cells = 3U;
            return 1U;
        }
        if (line[4] == '5')
        {
            *cells = 5U;
            return 1U;
        }
    }
    return 0U;
}

static uint8_t UartCommands_ParseUnsigned(const char *text, uint32_t *value)
{
    uint32_t parsed = 0U;
    uint8_t digits = 0U;

    while ((*text >= '0') && (*text <= '9'))
    {
        parsed = (uint32_t)((parsed * 10U) + (uint32_t)(*text - '0'));
        text++;
        digits++;
    }

    if (digits == 0U)
    {
        return 0U;
    }

    *value = parsed;
    return 1U;
}

static uint8_t UartCommands_ParseUnsignedCenti(const char *text, uint32_t *centi_value)
{
    uint32_t integer = 0U;
    uint32_t fraction = 0U;
    uint8_t digits = 0U;
    uint8_t fraction_digits = 0U;

    if ((text == 0) || (centi_value == 0))
    {
        return 0U;
    }

    while ((*text >= '0') && (*text <= '9'))
    {
        integer = (uint32_t)((integer * 10U) + (uint32_t)(*text - '0'));
        text++;
        digits++;
    }

    if (*text == '.')
    {
        text++;
        while ((*text >= '0') && (*text <= '9') && (fraction_digits < 2U))
        {
            fraction = (uint32_t)((fraction * 10U) + (uint32_t)(*text - '0'));
            text++;
            fraction_digits++;
        }
    }

    if (digits == 0U)
    {
        return 0U;
    }
    if (fraction_digits == 1U)
    {
        fraction *= 10U;
    }

    *centi_value = (integer * 100U) + fraction;
    return 1U;
}

static uint8_t UartCommands_ParseSigned(const char *text, int32_t *value)
{
    uint32_t parsed;
    int32_t sign = 1L;

    if ((text == 0) || (value == 0))
    {
        return 0U;
    }

    if (*text == '-')
    {
        sign = -1L;
        text++;
    }
    else if (*text == '+')
    {
        text++;
    }

    if (UartCommands_ParseUnsigned(text, &parsed) == 0U)
    {
        return 0U;
    }

    *value = (int32_t)parsed * sign;
    return 1U;
}

static uint8_t UartCommands_TextEquals(const char *text, const char *expected)
{
    while ((*text != '\0') && (*expected != '\0') && (*text == *expected))
    {
        text++;
        expected++;
    }

    return ((*text == '\0') && (*expected == '\0')) ? 1U : 0U;
}

static uint8_t UartCommands_ParseCal(const char *line, uint8_t *cells, int16_t *pwm, uint8_t *has_pwm)
{
    uint32_t parsed_pwm;

    if (UartCommands_ParseCells(line, cells) == 0U)
    {
        return 0U;
    }

    *has_pwm = 0U;
    if ((line[5] == ' ') && (UartCommands_ParseUnsigned(&line[6], &parsed_pwm) != 0U))
    {
        *pwm = (int16_t)parsed_pwm;
        *has_pwm = 1U;
    }

    return 1U;
}

static uint8_t UartCommands_ParseMotionCells(const char *line, uint8_t *cells)
{
    if ((line[0] == 'M') && (line[1] == 'M') && (line[2] == 'O') && (line[3] == 'V') &&
        (line[4] == 'E') && (line[5] == ' '))
    {
        if (line[6] == '1')
        {
            *cells = 1U;
            return 1U;
        }
        if (line[6] == '3')
        {
            *cells = 3U;
            return 1U;
        }
        if (line[6] == '5')
        {
            *cells = 5U;
            return 1U;
        }
    }

    return 0U;
}

static uint8_t UartCommands_ParseCorridorCells(const char *line, uint8_t *cells)
{
    if ((line[0] == 'M') && (line[1] == 'C') && (line[2] == 'O') && (line[3] == 'R') &&
        (line[4] == ' ') && ((line[5] == '1') || (line[5] == '3') || (line[5] == '5')))
    {
        *cells = (uint8_t)(line[5] - '0');
        return 1U;
    }

    return 0U;
}

static int32_t UartCommands_Abs32(int32_t value)
{
    if (value == INT32_MIN)
    {
        return INT32_MAX;
    }
    return (value < 0) ? -value : value;
}

static void UartCommands_ClearMcorCellReport(void)
{
    uint8_t index;

    uart_commands_mcor_last_reported_cell = 0U;
    uart_commands_mcor_target_cells = 0U;
    uart_commands_mcor_completed_cells = 0U;
    uart_commands_mcor_flush_index = 0U;
    uart_commands_mcor_flush_enabled = 0U;
    uart_commands_mcor_final_sent = 0U;
    uart_commands_mcor_error_flags = 0U;
    for (index = 0U; index < UART_MCOR_CELL_REPORT_MAX; index++)
    {
        uart_commands_mcor_left[index] = 0U;
        uart_commands_mcor_front[index] = 0U;
        uart_commands_mcor_right[index] = 0U;
    }
}

static void UartCommands_StartMcorCellReport(uint8_t cells)
{
    UartCommands_ClearMcorCellReport();
    uart_commands_mcor_report_enabled = 1U;
    uart_commands_mcor_target_cells = (cells > UART_MCOR_CELL_REPORT_MAX) ? UART_MCOR_CELL_REPORT_MAX : cells;
}

static void UartCommands_StopMcorCellReport(void)
{
    uart_commands_mcor_report_enabled = 0U;
    UartCommands_ClearMcorCellReport();
}

static void UartCommands_StopCalMcor(void)
{
    uart_commands_cal_mcor_enabled = 0U;
    uart_commands_cal_mcor_cells = 0U;
}

static void UartCommands_PrepareMotionTest(void)
{
    EncoderCalibration_Abort();
    UartCommands_StopCalMcor();
    UartCommands_StopMcorCellReport();
    if (uart_commands_autodrive != 0)
    {
        Autodrive_Abort(uart_commands_autodrive);
        uart_commands_autodrive_final_sent = 0U;
    }
    if (uart_commands_front_alignment != 0)
    {
        FrontAlignment_Abort(uart_commands_front_alignment);
        uart_commands_front_alignment_final_sent = 0U;
    }
    if (uart_commands_slalom != 0)
    {
        Slalom_Abort(uart_commands_slalom);
        uart_commands_slalom_final_sent = 0U;
    }
    if (uart_commands_motion != 0)
    {
        Motion_Abort(uart_commands_motion);
    }
}

static void UartCommands_PrepareSlalomTest(void)
{
    EncoderCalibration_Abort();
    UartCommands_StopCalMcor();
    UartCommands_StopMcorCellReport();
    if (uart_commands_autodrive != 0)
    {
        Autodrive_Abort(uart_commands_autodrive);
        uart_commands_autodrive_final_sent = 0U;
    }
    if (uart_commands_front_alignment != 0)
    {
        FrontAlignment_Abort(uart_commands_front_alignment);
        uart_commands_front_alignment_final_sent = 0U;
    }
    if (uart_commands_motion != 0)
    {
        Motion_Abort(uart_commands_motion);
    }
    if (uart_commands_slalom != 0)
    {
        Slalom_Abort(uart_commands_slalom);
    }
    uart_commands_slalom_final_sent = 0U;
    uart_commands_last_slalom_ms = 0U;
}

static void UartCommands_PrepareEncoderCalibration(void)
{
    UartCommands_StopCalMcor();
    UartCommands_StopMcorCellReport();
    if (uart_commands_autodrive != 0)
    {
        Autodrive_Abort(uart_commands_autodrive);
        uart_commands_autodrive_final_sent = 0U;
    }
    if (uart_commands_front_alignment != 0)
    {
        FrontAlignment_Abort(uart_commands_front_alignment);
        uart_commands_front_alignment_final_sent = 0U;
    }
    if (uart_commands_slalom != 0)
    {
        Slalom_Abort(uart_commands_slalom);
        uart_commands_slalom_final_sent = 0U;
    }
    if (uart_commands_motion != 0)
    {
        Motion_Abort(uart_commands_motion);
    }
}

static void UartCommands_PrepareFrontAlignmentTest(void)
{
    EncoderCalibration_Abort();
    UartCommands_StopCalMcor();
    UartCommands_StopMcorCellReport();
    if (uart_commands_autodrive != 0)
    {
        Autodrive_Abort(uart_commands_autodrive);
        uart_commands_autodrive_final_sent = 0U;
    }
    if (uart_commands_motion != 0)
    {
        Motion_Abort(uart_commands_motion);
    }
    if (uart_commands_slalom != 0)
    {
        Slalom_Abort(uart_commands_slalom);
        uart_commands_slalom_final_sent = 0U;
    }
    uart_commands_front_alignment_final_sent = 0U;
    uart_commands_last_front_alignment_ms = 0U;
}

static void UartCommands_PrepareAutodriveTest(void)
{
    EncoderCalibration_Abort();
    UartCommands_StopCalMcor();
    UartCommands_StopMcorCellReport();
    if (uart_commands_front_alignment != 0)
    {
        FrontAlignment_Abort(uart_commands_front_alignment);
        uart_commands_front_alignment_final_sent = 0U;
    }
    if (uart_commands_motion != 0)
    {
        Motion_Abort(uart_commands_motion);
    }
    if (uart_commands_slalom != 0)
    {
        Slalom_Abort(uart_commands_slalom);
        uart_commands_slalom_final_sent = 1U;
    }
    uart_commands_autodrive_last_action_count = 0U;
    uart_commands_autodrive_final_sent = 0U;
}

static int16_t UartCommands_LimitCommonMovementPwm(uint32_t value)
{
    if (value < MM_ENCODER_CALIBRATION_PWM_MIN)
    {
        return MM_ENCODER_CALIBRATION_PWM_MIN;
    }
    if (value > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    return (int16_t)value;
}

static CalibrationStorageStatus_t UartCommands_ApplyCommonMovementPwm(uint32_t value, uint8_t save)
{
    Motion_ProfileConfig profile;
    int16_t pwm = UartCommands_LimitCommonMovementPwm(value);
    CalibrationStorageStatus_t status;

    /*
     * Unico PWM base de avance:
     * - CAL lo usa como PWM directo durante calibracion.
     * - MMOVE/MCOR lo usan como PWM de crucero.
     */
    EncoderCalibration_SetPwm(pwm);

    if (uart_commands_motion != 0)
    {
        profile = Motion_GetProfile(uart_commands_motion);
        profile.cruise_pwm = pwm;
        profile.max_pwm = MM_MOTOR_COMMAND_MAX;
        if (profile.min_pwm > pwm)
        {
            profile.min_pwm = pwm;
        }
        if (profile.start_pwm > pwm)
        {
            profile.start_pwm = pwm;
        }
        if (profile.end_pwm > pwm)
        {
            profile.end_pwm = pwm;
        }
        Motion_SetProfile(uart_commands_motion, &profile);
    }

    status = CalibrationStorage_SetEncoderCalibration(CalibrationStorage_GetEncoderCountsPerCell(),
                                                      pwm,
                                                      CalibrationStorage_GetEncoderCalibrationCells());
    if (status != CAL_STORAGE_STATUS_OK)
    {
        return status;
    }

    if (save == 0U)
    {
        return CAL_STORAGE_STATUS_OK;
    }

    if (uart_commands_motion != 0)
    {
        profile = Motion_GetProfile(uart_commands_motion);
        return CalibrationStorage_SaveMotionProfile(profile.start_pwm,
                                                    profile.cruise_pwm,
                                                    profile.end_pwm,
                                                    profile.accel_pwm_per_s,
                                                    profile.decel_pwm_per_s,
                                                    profile.brake_distance_counts,
                                                    profile.min_pwm,
                                                    profile.max_pwm,
                                                    profile.straight_kp,
                                                    profile.straight_ki,
                                                    profile.straight_kd,
                                                    profile.correction_max,
                                                    profile.wall_kp,
                                                    profile.wall_ki,
                                                    profile.wall_kd,
                                                    profile.wall_correction_max,
                                                    profile.total_correction_max,
                                                    profile.wall_invert,
                                                    profile.turn_left_90_target_deg,
                                                    profile.turn_right_90_target_deg,
                                                    profile.turn_180_target_deg,
                                                    profile.turn_90_slowdown_deg,
                                                    profile.turn_180_slowdown_deg,
                                                    profile.turn_90_slow_percent,
                                                    profile.turn_180_slow_percent,
                                                    profile.turn_settle_ms);
    }

    return CalibrationStorage_SaveMovementPwm(pwm);
}

static CalibrationStorageStatus_t UartCommands_SaveMotionRuntime(void)
{
    Motion_ProfileConfig profile;

    if (uart_commands_motion == 0)
    {
        return CAL_STORAGE_STATUS_INVALID;
    }

    profile = Motion_GetProfile(uart_commands_motion);
    return CalibrationStorage_SaveMotionProfile(profile.start_pwm,
                                                profile.cruise_pwm,
                                                profile.end_pwm,
                                                profile.accel_pwm_per_s,
                                                profile.decel_pwm_per_s,
                                                profile.brake_distance_counts,
                                                profile.min_pwm,
                                                profile.max_pwm,
                                                profile.straight_kp,
                                                profile.straight_ki,
                                                profile.straight_kd,
                                                profile.correction_max,
                                                profile.wall_kp,
                                                profile.wall_ki,
                                                profile.wall_kd,
                                                profile.wall_correction_max,
                                                profile.total_correction_max,
                                                profile.wall_invert,
                                                profile.turn_left_90_target_deg,
                                                profile.turn_right_90_target_deg,
                                                profile.turn_180_target_deg,
                                                profile.turn_90_slowdown_deg,
                                                profile.turn_180_slowdown_deg,
                                                profile.turn_90_slow_percent,
                                                profile.turn_180_slow_percent,
                                                profile.turn_settle_ms);
}

static void UartCommands_SaveAll(void)
{
    CalibrationStorageStatus_t encoder_status;
    CalibrationStorageStatus_t motion_status;
    CalibrationStorageStatus_t wall_status = CAL_STORAGE_STATUS_INVALID;
    CalibrationStorageStatus_t slalom_status = CAL_STORAGE_STATUS_INVALID;
    CalibrationStorageStatus_t front_status = CAL_STORAGE_STATUS_INVALID;
    int length;

    encoder_status = CalibrationStorage_SaveEncoderCalibration(CalibrationStorage_GetEncoderCountsPerCell(),
                                                               EncoderCalibration_GetPwm(),
                                                               CalibrationStorage_GetEncoderCalibrationCells());
    motion_status = UartCommands_SaveMotionRuntime();
    if (uart_commands_wall_detection != 0)
    {
        wall_status = CalibrationStorage_SaveWallThresholds(&uart_commands_wall_detection->thresholds);
    }
    if (uart_commands_slalom != 0)
    {
        Slalom_Config config = Slalom_GetConfig(uart_commands_slalom);
        slalom_status = CalibrationStorage_SaveSlalomConfig(&config);
    }
    if (uart_commands_front_alignment != 0)
    {
        FrontAlignment_Config config = FrontAlignment_GetConfig(uart_commands_front_alignment);
        front_status = CalibrationStorage_SaveFrontAlignmentConfig(&config);
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "SAVE ENC:%u MOT:%u WALL:%u SL:%u F:%u\r\n",
                      (unsigned int)encoder_status,
                      (unsigned int)motion_status,
                      (unsigned int)wall_status,
                      (unsigned int)slalom_status,
                      (unsigned int)front_status);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static uint8_t UartCommands_SendMcorCellReport(uint8_t cell, uint8_t left, uint8_t front, uint8_t right)
{
    int length;

    if (uart_commands_tx_busy != 0U)
    {
        return 0U;
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "MCELL N:%u L:%u F:%u R:%u\r\n",
                      (unsigned int)cell,
                      (unsigned int)left,
                      (unsigned int)front,
                      (unsigned int)right);
    if (length <= 0)
    {
        return 0U;
    }

    UartCommands_Send(uart_commands_tx_buffer);
    return 1U;
}

static void UartCommands_CaptureMcorCell(uint8_t cell)
{
    uint8_t index;

    if ((cell == 0U) || (cell > UART_MCOR_CELL_REPORT_MAX) || (uart_commands_wall_detection == 0))
    {
        return;
    }

    index = (uint8_t)(cell - 1U);
    uart_commands_mcor_left[index] = WallDetection_HasLeft(uart_commands_wall_detection);
    uart_commands_mcor_front[index] = WallDetection_HasFront(uart_commands_wall_detection);
    uart_commands_mcor_right[index] = WallDetection_HasRight(uart_commands_wall_detection);
}

static void UartCommands_FlushMcorCellReport(void)
{
    int length;

    if ((uart_commands_mcor_flush_enabled == 0U) || (uart_commands_tx_busy != 0U))
    {
        return;
    }

    if (uart_commands_mcor_final_sent == 0U)
    {
        length = snprintf(uart_commands_tx_buffer,
                          sizeof(uart_commands_tx_buffer),
                          "MCOR END CELLS:%u ERR:%u\r\n",
                          (unsigned int)uart_commands_mcor_completed_cells,
                          (unsigned int)uart_commands_mcor_error_flags);
        if (length > 0)
        {
            uart_commands_mcor_final_sent = 1U;
            UartCommands_Send(uart_commands_tx_buffer);
        }
        return;
    }

    if (uart_commands_mcor_flush_index < uart_commands_mcor_completed_cells)
    {
        uint8_t index = uart_commands_mcor_flush_index;

        if (UartCommands_SendMcorCellReport((uint8_t)(index + 1U),
                                            uart_commands_mcor_left[index],
                                            uart_commands_mcor_front[index],
                                            uart_commands_mcor_right[index]) != 0U)
        {
            uart_commands_mcor_flush_index++;
        }
        return;
    }

    UartCommands_StopMcorCellReport();
}

static void UartCommands_UpdateMcorCellReport(void)
{
    Motion_Progress progress;
    uint32_t counts_per_cell;
    uint32_t completed_cells;
    uint32_t target_cells;

    if ((uart_commands_mcor_report_enabled == 0U) || (uart_commands_motion == 0))
    {
        return;
    }

    if (uart_commands_mcor_flush_enabled != 0U)
    {
        UartCommands_FlushMcorCellReport();
        return;
    }

    counts_per_cell = CalibrationStorage_GetEncoderCountsPerCell();
    if (counts_per_cell == 0U)
    {
        return;
    }

    progress = Motion_GetProgress(uart_commands_motion);
    completed_cells = (uint32_t)progress.traveled_counts / counts_per_cell;
    target_cells = (uint32_t)progress.target_counts / counts_per_cell;
    if ((target_cells > 0U) && (completed_cells > target_cells))
    {
        completed_cells = target_cells;
    }

    if (completed_cells > 255U)
    {
        completed_cells = 255U;
    }
    if (completed_cells > uart_commands_mcor_target_cells)
    {
        completed_cells = uart_commands_mcor_target_cells;
    }

    while ((uint32_t)uart_commands_mcor_last_reported_cell < completed_cells)
    {
        uint8_t next_cell = (uint8_t)(uart_commands_mcor_last_reported_cell + 1U);

        UartCommands_CaptureMcorCell(next_cell);
        uart_commands_mcor_last_reported_cell = next_cell;
    }

    if (Motion_IsBusy(uart_commands_motion) == 0U)
    {
        if ((Motion_HasError(uart_commands_motion) == 0U) &&
            (target_cells > 0U) &&
            (target_cells <= UART_MCOR_CELL_REPORT_MAX))
        {
            while ((uint32_t)uart_commands_mcor_last_reported_cell < target_cells)
            {
                uint8_t next_cell = (uint8_t)(uart_commands_mcor_last_reported_cell + 1U);

                UartCommands_CaptureMcorCell(next_cell);
                uart_commands_mcor_last_reported_cell = next_cell;
            }
        }

        uart_commands_mcor_completed_cells = uart_commands_mcor_last_reported_cell;
        uart_commands_mcor_error_flags = Motion_GetErrorFlags(uart_commands_motion);
        uart_commands_mcor_flush_enabled = 1U;
        uart_commands_mcor_flush_index = 0U;
        uart_commands_mcor_final_sent = 0U;
        UartCommands_FlushMcorCellReport();
    }
}

static void UartCommands_StartCalMcor(uint8_t cells)
{
    if ((uart_commands_motion == 0) || ((cells != 1U) && (cells != 3U) && (cells != 5U)))
    {
        UartCommands_Send("CAL MCOR no disponible\r\n");
        return;
    }

    uart_commands_cal_mcor_enabled = 1U;
    uart_commands_cal_mcor_cells = cells;
    Motion_StartCorridorCells(uart_commands_motion, cells);
    if (Motion_IsBusy(uart_commands_motion) != 0U)
    {
        UartCommands_Send("CAL MCOR iniciado\r\n");
    }
    else
    {
        UartCommands_StopCalMcor();
        UartCommands_Send("CAL MCOR no inicio\r\n");
    }
}

static void UartCommands_UpdateCalMcor(void)
{
    EncoderSnapshot_t snapshot;
    int32_t average;
    int32_t calculated_per_cell;
    CalibrationStorageStatus_t status = CAL_STORAGE_STATUS_INVALID;
    uint8_t error_flags;
    int length;

    if ((uart_commands_cal_mcor_enabled == 0U) || (uart_commands_motion == 0) ||
        (Motion_IsBusy(uart_commands_motion) != 0U))
    {
        return;
    }

    snapshot = Encoder_GetSnapshot();
    average = (int32_t)(((int64_t)snapshot.left + (int64_t)snapshot.right) / 2);
    calculated_per_cell = UartCommands_Abs32(average) / (int32_t)uart_commands_cal_mcor_cells;
    error_flags = Motion_GetErrorFlags(uart_commands_motion);

    if ((Motion_HasError(uart_commands_motion) == 0U) && (calculated_per_cell > 0))
    {
        status = CalibrationStorage_SetEncoderCalibration((uint32_t)calculated_per_cell,
                                                          EncoderCalibration_GetPwm(),
                                                          uart_commands_cal_mcor_cells);
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "CAL MCOR N:%u PWM:%d L:%ld R:%ld AVG:%ld DIF:%ld CELL:%ld ERR:%u SAVE:%u\r\n",
                      (unsigned int)uart_commands_cal_mcor_cells,
                      (int)EncoderCalibration_GetPwm(),
                      (long)snapshot.left,
                      (long)snapshot.right,
                      (long)average,
                      (long)Encoder_GetDifference(),
                      (long)calculated_per_cell,
                      (unsigned int)error_flags,
                      (unsigned int)status);
    UartCommands_StopCalMcor();
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintMotionConfig(void)
{
    Motion_ProfileConfig profile;
    int length;

    if (uart_commands_motion == 0)
    {
        UartCommands_Send("Motion no registrado\r\n");
        return;
    }

    profile = Motion_GetProfile(uart_commands_motion);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "MCFG ST:%d CR:%d EN:%d AC:%d DE:%d BR:%ld MN:%d MX:%d KP:%d KI:%d KD:%d CO:%d WKP:%d WKI:%d WKD:%d WC:%d TC:%d WI:%u TL:%ld TR:%ld T180:%ld SD90:%ld SD180:%ld SP90:%u SP180:%u SET:%u\r\n",
                      (int)profile.start_pwm,
                      (int)profile.cruise_pwm,
                      (int)profile.end_pwm,
                      (int)profile.accel_pwm_per_s,
                      (int)profile.decel_pwm_per_s,
                      (long)profile.brake_distance_counts,
                      (int)profile.min_pwm,
                      (int)profile.max_pwm,
                      (int)profile.straight_kp,
                      (int)profile.straight_ki,
                      (int)profile.straight_kd,
                      (int)profile.correction_max,
                      (int)profile.wall_kp,
                      (int)profile.wall_ki,
                      (int)profile.wall_kd,
                      (int)profile.wall_correction_max,
                      (int)profile.total_correction_max,
                      (unsigned int)profile.wall_invert,
                      (long)UartCommands_FloatToCenti(profile.turn_left_90_target_deg),
                      (long)UartCommands_FloatToCenti(profile.turn_right_90_target_deg),
                      (long)UartCommands_FloatToCenti(profile.turn_180_target_deg),
                      (long)UartCommands_FloatToCenti(profile.turn_90_slowdown_deg),
                      (long)UartCommands_FloatToCenti(profile.turn_180_slowdown_deg),
                      (unsigned int)profile.turn_90_slow_percent,
                      (unsigned int)profile.turn_180_slow_percent,
                      (unsigned int)profile.turn_settle_ms);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintFrontAlignmentProgress(const char *prefix)
{
    FrontAlignment_Progress progress;
    int length;

    if (uart_commands_front_alignment == 0)
    {
        UartCommands_Send("Front alignment no registrado\r\n");
        return;
    }

    progress = FrontAlignment_GetProgress(uart_commands_front_alignment);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "%s S:%u E:%u FL:%u FR:%u TFL:%u TFR:%u RAW:%d FE:%d C:%d L:%d R:%d ST:%u\r\n",
                      prefix,
                      (unsigned int)progress.state,
                      (unsigned int)progress.error_flags,
                      (unsigned int)progress.front_left,
                      (unsigned int)progress.front_right,
                      (unsigned int)progress.target_left,
                      (unsigned int)progress.target_right,
                      (int)(((int32_t)progress.front_right - (int32_t)progress.front_left)),
                      (int)progress.front_error,
                      (int)progress.correction,
                      (int)progress.left_pwm,
                      (int)progress.right_pwm,
                      (unsigned int)progress.stable_count);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintFrontAlignmentConfig(void)
{
    FrontAlignment_Config config;
    int length;

    if (uart_commands_front_alignment == 0)
    {
        UartCommands_Send("Front alignment no registrado\r\n");
        return;
    }

    config = FrontAlignment_GetConfig(uart_commands_front_alignment);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "FCFG APP:%d ALN:%d REV:%d CO:%d BAND:%u AB:%d\r\n",
                      (int)config.approach_pwm,
                      (int)config.align_pwm,
                      (int)config.reverse_pwm,
                      (int)config.max_correction,
                      (unsigned int)config.target_band,
                      (int)config.angle_band);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintAutodriveProgress(const char *prefix)
{
    Autodrive_Progress progress;
    int length;

    if (uart_commands_autodrive == 0)
    {
        UartCommands_Send("Autodrive no registrado\r\n");
        return;
    }

    progress = Autodrive_GetProgress(uart_commands_autodrive);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "%s S:%u A:%u L:%u F:%u R:%u N:%u E:%u\r\n",
                      prefix,
                      (unsigned int)progress.state,
                      (unsigned int)progress.action,
                      (unsigned int)progress.left_wall,
                      (unsigned int)progress.front_wall,
                      (unsigned int)progress.right_wall,
                      (unsigned int)progress.action_count,
                      (unsigned int)progress.error_flags);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static uint8_t UartCommands_SetFrontAlignmentValue(const char *name, const char *value_text)
{
    FrontAlignment_Config config;
    uint32_t value = 0U;
    int32_t signed_value = 0L;

    if (uart_commands_front_alignment == 0)
    {
        return 0U;
    }

    config = FrontAlignment_GetConfig(uart_commands_front_alignment);

    if ((UartCommands_TextEquals(name, "APP") != 0U) ||
        (UartCommands_TextEquals(name, "APPROACH") != 0U) ||
        (UartCommands_TextEquals(name, "APPROACH_PWM") != 0U))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > MM_MOTOR_COMMAND_MAX) { value = MM_MOTOR_COMMAND_MAX; }
        config.approach_pwm = (int16_t)value;
    }
    else if ((UartCommands_TextEquals(name, "ALN") != 0U) ||
             (UartCommands_TextEquals(name, "ALIGN") != 0U) ||
             (UartCommands_TextEquals(name, "ALIGN_PWM") != 0U) ||
             (UartCommands_TextEquals(name, "PWM") != 0U) ||
             (UartCommands_TextEquals(name, "FPWM") != 0U))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > MM_MOTOR_COMMAND_MAX) { value = MM_MOTOR_COMMAND_MAX; }
        config.align_pwm = (int16_t)value;
    }
    else if ((UartCommands_TextEquals(name, "REV") != 0U) ||
             (UartCommands_TextEquals(name, "REVERSE") != 0U) ||
             (UartCommands_TextEquals(name, "REVERSE_PWM") != 0U))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > MM_MOTOR_COMMAND_MAX) { value = MM_MOTOR_COMMAND_MAX; }
        config.reverse_pwm = (int16_t)value;
    }
    else if ((UartCommands_TextEquals(name, "CORR") != 0U) || (UartCommands_TextEquals(name, "CO") != 0U))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > MM_MOTOR_COMMAND_MAX) { value = MM_MOTOR_COMMAND_MAX; }
        config.max_correction = (int16_t)value;
    }
    else if (UartCommands_TextEquals(name, "BAND") != 0U)
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value == 0U) { return 0U; }
        if (value > 4095U) { value = 4095U; }
        config.target_band = (uint16_t)value;
    }
    else if ((UartCommands_TextEquals(name, "ABAND") != 0U) ||
             (UartCommands_TextEquals(name, "ANGLE") != 0U) ||
             (UartCommands_TextEquals(name, "AB") != 0U))
    {
        if (UartCommands_ParseSigned(value_text, &signed_value) == 0U) { return 0U; }
        if (signed_value > 4095L) { signed_value = 4095L; }
        if (signed_value < -4095L) { signed_value = -4095L; }
        config.angle_band = (int16_t)signed_value;
    }
    else
    {
        return 0U;
    }

    FrontAlignment_SetConfig(uart_commands_front_alignment, &config);
    return 1U;
}

static void UartCommands_PrintSlalomConfig(void)
{
    Slalom_Config config;
    Slalom_Progress progress;
    int length;

    if (uart_commands_slalom == 0)
    {
        UartCommands_Send("Slalom no registrado\r\n");
        return;
    }

    config = Slalom_GetConfig(uart_commands_slalom);
    progress = Slalom_GetProgress(uart_commands_slalom);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "SLCFG P:%d UP:%d K:%d L:%ld R:%ld EN:%ld EX:%ld CH:%ld UN:%ld UX:%ld CM:%ld MN:%d MX:%d M:%u N:%u U:%u S:%u D:%ld TG:%ld AP:%ld AD:%d TL:%ld TR:%ld TM:%ld E:%u\r\n",
                      (int)config.base_pwm,
                      (int)config.u_pwm,
                      (int)config.kp,
                      (long)UartCommands_FloatToCenti(config.left_target_deg),
                      (long)UartCommands_FloatToCenti(config.right_target_deg),
                      (long)config.entry_counts,
                      (long)config.exit_counts,
                      (long)config.chain_counts,
                      (long)config.u_counts,
                      (long)config.u_exit_counts,
                      (long)UartCommands_FloatToCenti(config.chain_corridor_min_deg),
                      (int)config.min_correction_pwm,
                      (int)config.max_correction_pwm,
                      (unsigned int)progress.mode,
                      (unsigned int)progress.turn_count,
                      (unsigned int)progress.u_turn,
                      (unsigned int)progress.state,
                      (long)progress.traveled_counts,
                      (long)progress.target_counts,
                      (long)progress.auto_probe_counts,
                      (int)progress.auto_decision,
                      (long)progress.turn_left_counts,
                      (long)progress.turn_right_counts,
                      (long)progress.turn_max_counts,
                      (unsigned int)progress.error_flags);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static uint8_t UartCommands_SetSlalomValue(const char *name, const char *value_text)
{
    Slalom_Config config;
    uint32_t value = 0U;
    uint32_t centi_value = 0U;

    if (uart_commands_slalom == 0)
    {
        return 0U;
    }

    config = Slalom_GetConfig(uart_commands_slalom);

    if ((name[0] == 'S') && (name[1] == 'P') && (name[2] == 'W') && (name[3] == 'M'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > MM_MOTOR_COMMAND_MAX) { value = MM_MOTOR_COMMAND_MAX; }
        config.base_pwm = (int16_t)value;
    }
    else if ((name[0] == 'U') && (name[1] == 'P') && (name[2] == 'W') && (name[3] == 'M'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > MM_MOTOR_COMMAND_MAX) { value = MM_MOTOR_COMMAND_MAX; }
        config.u_pwm = (int16_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'K') && (name[2] == 'P'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        config.kp = (int16_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'L'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        config.left_target_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'S') && (name[1] == 'R'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        config.right_target_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'S') && (name[1] == 'E') && (name[2] == 'N') &&
             (name[3] == 'T') && (name[4] == 'R') && (name[5] == 'Y'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        config.entry_counts = (int32_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'E') && (name[2] == 'X') &&
             (name[3] == 'U') && (name[4] == 'T'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > 255U) { value = 255U; }
        config.u_exit_counts = (int32_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'E') && (name[2] == 'X') &&
             (name[3] == 'I') && (name[4] == 'T'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        config.exit_counts = (int32_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'C') && (name[2] == 'H') &&
             (name[3] == 'A') && (name[4] == 'I') && (name[5] == 'N'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > 255U) { value = 255U; }
        config.chain_counts = (int32_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'C') && (name[2] == 'H') &&
             (name[3] == 'A') && (name[4] == 'U') && (name[5] == 'N'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > 255U) { value = 255U; }
        config.u_counts = (int32_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'C') && (name[2] == 'M') &&
             (name[3] == 'I') && (name[4] == 'N'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        if (centi_value > 12750U) { centi_value = 12750U; }
        config.chain_corridor_min_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'S') && (name[1] == 'M') && (name[2] == 'I') && (name[3] == 'N'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        config.min_correction_pwm = (int16_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'M') && (name[2] == 'A') && (name[3] == 'X'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        config.max_correction_pwm = (int16_t)value;
    }
    else if ((name[0] == 'S') && (name[1] == 'T') && (name[2] == 'I') &&
             (name[3] == 'M') && (name[4] == 'E'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        if (value > 60000U) { value = 60000U; }
        config.timeout_ms = (uint16_t)value;
    }
    else
    {
        return 0U;
    }

    Slalom_SetConfig(uart_commands_slalom, &config);
    return 1U;
}

static const char *UartCommands_GyroModelName(Gyro_Model model)
{
    if (model == GYRO_MODEL_MPU6000)
    {
        return "MPU6000";
    }
    if (model == GYRO_MODEL_MPU6500)
    {
        return "MPU6500";
    }
    if (model == GYRO_MODEL_MPU9250)
    {
        return "MPU9250";
    }
    if (model == GYRO_MODEL_ICM206XX)
    {
        return "ICM206XX";
    }

    return "UNKNOWN";
}

static void UartCommands_PrintGyroTelemetry(const char *prefix)
{
    int length;

    if (uart_commands_gyro == 0)
    {
        UartCommands_Send("Gyro no registrado\r\n");
        return;
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "%s S:%u ID:0x%02X M:%s RAW:%d RATE:%ld BIAS:%ld ANG:%ld ERR:%u CAL:%u/%u\r\n",
                      prefix,
                      (unsigned int)Gyro_GetState(uart_commands_gyro),
                      (unsigned int)Gyro_GetWhoAmI(uart_commands_gyro),
                      UartCommands_GyroModelName(Gyro_GetModel(uart_commands_gyro)),
                      (int)Gyro_GetRawZ(uart_commands_gyro),
                      (long)UartCommands_FloatToCenti(Gyro_GetRateZ(uart_commands_gyro)),
                      (long)UartCommands_FloatToCenti(Gyro_GetBiasZ(uart_commands_gyro)),
                      (long)UartCommands_FloatToCenti(Gyro_GetAngleZ(uart_commands_gyro)),
                      (unsigned int)Gyro_GetErrorFlags(uart_commands_gyro),
                      (unsigned int)uart_commands_gyro->calibration_samples,
                      (unsigned int)uart_commands_gyro->calibration_target_samples);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static uint8_t UartCommands_SetMotionValue(const char *name, const char *value_text)
{
    Motion_ProfileConfig profile;
    uint32_t value = 0U;
    uint32_t centi_value = 0U;

    if (uart_commands_motion == 0)
    {
        return 0U;
    }

    profile = Motion_GetProfile(uart_commands_motion);

    if ((name[0] == 'S') && (name[1] == 'T') && (name[2] == 'A') && (name[3] == 'R') && (name[4] == 'T'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.start_pwm = (int16_t)value;
    }
    else if ((name[0] == 'C') && (name[1] == 'R') && (name[2] == 'U') && (name[3] == 'I') &&
             (name[4] == 'S') && (name[5] == 'E'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        (void)UartCommands_ApplyCommonMovementPwm(value, 0U);
        return 1U;
    }
    else if ((name[0] == 'E') && (name[1] == 'N') && (name[2] == 'D'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.end_pwm = (int16_t)value;
    }
    else if ((name[0] == 'A') && (name[1] == 'C') && (name[2] == 'C') && (name[3] == 'E') && (name[4] == 'L'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.accel_pwm_per_s = (int16_t)value;
    }
    else if ((name[0] == 'D') && (name[1] == 'E') && (name[2] == 'C') && (name[3] == 'E') && (name[4] == 'L'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.decel_pwm_per_s = (int16_t)value;
    }
    else if ((name[0] == 'B') && (name[1] == 'R') && (name[2] == 'A') && (name[3] == 'K') && (name[4] == 'E'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.brake_distance_counts = (int32_t)value;
    }
    else if ((name[0] == 'M') && (name[1] == 'I') && (name[2] == 'N'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.min_pwm = (int16_t)value;
    }
    else if ((name[0] == 'M') && (name[1] == 'A') && (name[2] == 'X'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.max_pwm = (int16_t)value;
    }
    else if ((name[0] == 'K') && (name[1] == 'P'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.straight_kp = (int16_t)value;
    }
    else if ((name[0] == 'K') && (name[1] == 'I'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.straight_ki = (int16_t)value;
    }
    else if ((name[0] == 'K') && (name[1] == 'D'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.straight_kd = (int16_t)value;
    }
    else if ((name[0] == 'C') && (name[1] == 'O') && (name[2] == 'R') && (name[3] == 'R'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.correction_max = (int16_t)value;
    }
    else if ((name[0] == 'W') && (name[1] == 'K') && (name[2] == 'P'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.wall_kp = (int16_t)value;
    }
    else if ((name[0] == 'W') && (name[1] == 'K') && (name[2] == 'I'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.wall_ki = (int16_t)value;
    }
    else if ((name[0] == 'W') && (name[1] == 'K') && (name[2] == 'D'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.wall_kd = (int16_t)value;
    }
    else if ((name[0] == 'W') && (name[1] == 'C') && (name[2] == 'O') && (name[3] == 'R'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.wall_correction_max = (int16_t)value;
    }
    else if ((name[0] == 'T') && (name[1] == 'C') && (name[2] == 'O') && (name[3] == 'R'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.total_correction_max = (int16_t)value;
    }
    else if ((name[0] == 'W') && (name[1] == 'I') && (name[2] == 'N') && (name[3] == 'V'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.wall_invert = (value != 0U) ? 1U : 0U;
    }
    else if ((name[0] == 'T') && (name[1] == 'L') && (name[2] == '9') && (name[3] == '0'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        profile.turn_left_90_target_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'T') && (name[1] == 'R') && (name[2] == '9') && (name[3] == '0'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        profile.turn_right_90_target_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'T') && (name[1] == '9') && (name[2] == '0') && (name[3] == 'S') &&
             (name[4] == 'D'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        profile.turn_90_slowdown_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'T') && (name[1] == '1') && (name[2] == '8') && (name[3] == '0') &&
             (name[4] == 'S') && (name[5] == 'D'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        profile.turn_180_slowdown_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'T') && (name[1] == '9') && (name[2] == '0') && (name[3] == 'S') &&
             (name[4] == 'P'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.turn_90_slow_percent = (uint16_t)value;
    }
    else if ((name[0] == 'T') && (name[1] == '1') && (name[2] == '8') && (name[3] == '0') &&
             (name[4] == 'S') && (name[5] == 'P'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.turn_180_slow_percent = (uint16_t)value;
    }
    else if ((name[0] == 'T') && (name[1] == '1') && (name[2] == '8') && (name[3] == '0'))
    {
        if (UartCommands_ParseUnsignedCenti(value_text, &centi_value) == 0U) { return 0U; }
        profile.turn_180_target_deg = ((float)centi_value) / 100.0f;
    }
    else if ((name[0] == 'T') && (name[1] == 'S') && (name[2] == 'E') && (name[3] == 'T') &&
             (name[4] == 'T') && (name[5] == 'L') && (name[6] == 'E'))
    {
        if (UartCommands_ParseUnsigned(value_text, &value) == 0U) { return 0U; }
        profile.turn_settle_ms = (uint16_t)value;
    }
    else
    {
        return 0U;
    }

    Motion_SetProfile(uart_commands_motion, &profile);
    return 1U;
}

static void UartCommands_WallCalClearAccumulator(UartWallCalAccumulator *accumulator)
{
    if (accumulator == 0)
    {
        return;
    }

    accumulator->fl_sum = 0U;
    accumulator->fr_sum = 0U;
    accumulator->sl_sum = 0U;
    accumulator->sr_sum = 0U;
    accumulator->samples = 0U;
}

static uint16_t UartCommands_WallCalAverage(uint32_t sum, uint16_t samples)
{
    return (samples > 0U) ? (uint16_t)(sum / samples) : 0U;
}

static uint16_t UartCommands_WallCalThreshold(uint16_t no_wall, uint16_t wall, uint8_t percent)
{
    uint32_t threshold;

    if (wall <= no_wall)
    {
        return (uint16_t)(no_wall + 50U);
    }

    threshold = (uint32_t)no_wall + ((((uint32_t)wall - (uint32_t)no_wall) * percent) / 100U);
    return (threshold > 4095U) ? 4095U : (uint16_t)threshold;
}

static uint16_t UartCommands_WallCalStrongThreshold(uint16_t no_wall, uint16_t wall)
{
    uint32_t threshold;

    if (wall <= no_wall)
    {
        return (uint16_t)(no_wall + 300U);
    }

    threshold = (uint32_t)wall + ((((uint32_t)wall - (uint32_t)no_wall) * 25U) / 100U);
    return (threshold > 4095U) ? 4095U : (uint16_t)threshold;
}

static UartWallCalAccumulator *UartCommands_WallCalGetAccumulator(UartWallCalMode mode)
{
    if (mode == UART_WCAL_MODE_NONE)
    {
        return &uart_wall_cal.no_wall;
    }
    if (mode == UART_WCAL_MODE_FRONT)
    {
        return &uart_wall_cal.front_wall;
    }
    if (mode == UART_WCAL_MODE_LEFT)
    {
        return &uart_wall_cal.left_wall;
    }
    if (mode == UART_WCAL_MODE_RIGHT)
    {
        return &uart_wall_cal.right_wall;
    }

    return 0;
}

static void UartCommands_WallCalMarkReady(UartWallCalMode mode);

static void UartCommands_WallCalReset(void)
{
    UartCommands_WallCalClearAccumulator(&uart_wall_cal.no_wall);
    UartCommands_WallCalClearAccumulator(&uart_wall_cal.front_wall);
    UartCommands_WallCalClearAccumulator(&uart_wall_cal.left_wall);
    UartCommands_WallCalClearAccumulator(&uart_wall_cal.right_wall);
    uart_wall_cal.mode = UART_WCAL_MODE_IDLE;
    uart_wall_cal.start_ms = 0U;
    uart_wall_cal.has_no_wall = 0U;
    uart_wall_cal.has_front_wall = 0U;
    uart_wall_cal.has_left_wall = 0U;
    uart_wall_cal.has_right_wall = 0U;
    uart_wall_cal.has_calculated = 0U;
}

static void UartCommands_WallCalStart(UartWallCalMode mode)
{
    UartWallCalAccumulator *accumulator = UartCommands_WallCalGetAccumulator(mode);

    if (accumulator == 0)
    {
        return;
    }

    UartCommands_WallCalClearAccumulator(accumulator);
    uart_wall_cal.mode = mode;
    uart_wall_cal.start_ms = HAL_GetTick();
    uart_commands_ir_test_enabled = 1U;
    uart_commands_ir_test_single = 0U;
}

static void UartCommands_WallCalFinishCurrent(void)
{
    UartWallCalMode finished_mode = uart_wall_cal.mode;

    if (finished_mode == UART_WCAL_MODE_IDLE)
    {
        return;
    }

    UartCommands_WallCalMarkReady(finished_mode);
    uart_wall_cal.mode = UART_WCAL_MODE_IDLE;
    uart_wall_cal.start_ms = 0U;
    uart_commands_ir_test_enabled = 0U;
    uart_commands_ir_test_single = 0U;
    if (uart_commands_ir != 0)
    {
        IrSensors_Stop(uart_commands_ir);
    }
}

static void UartCommands_WallCalAccumulate(void)
{
    UartWallCalAccumulator *accumulator;
    IRSensorData_t fl;
    IRSensorData_t fr;
    IRSensorData_t sl;
    IRSensorData_t sr;

    if ((uart_commands_ir == 0) || (uart_wall_cal.mode == UART_WCAL_MODE_IDLE))
    {
        return;
    }

    accumulator = UartCommands_WallCalGetAccumulator(uart_wall_cal.mode);
    if ((accumulator == 0) || (accumulator->samples == 65535U))
    {
        return;
    }

    fl = IrSensors_GetData(uart_commands_ir, IR_FRONT_LEFT);
    fr = IrSensors_GetData(uart_commands_ir, IR_FRONT_RIGHT);
    sl = IrSensors_GetData(uart_commands_ir, IR_SIDE_LEFT);
    sr = IrSensors_GetData(uart_commands_ir, IR_SIDE_RIGHT);

    accumulator->fl_sum += fl.corrected;
    accumulator->fr_sum += fr.corrected;
    accumulator->sl_sum += sl.corrected;
    accumulator->sr_sum += sr.corrected;
    accumulator->samples++;
}

static void UartCommands_WallCalMarkReady(UartWallCalMode mode)
{
    if (mode == UART_WCAL_MODE_NONE)
    {
        uart_wall_cal.has_no_wall = 1U;
    }
    else if (mode == UART_WCAL_MODE_FRONT)
    {
        uart_wall_cal.has_front_wall = 1U;
    }
    else if (mode == UART_WCAL_MODE_LEFT)
    {
        uart_wall_cal.has_left_wall = 1U;
    }
    else if (mode == UART_WCAL_MODE_RIGHT)
    {
        uart_wall_cal.has_right_wall = 1U;
    }
}

static uint8_t UartCommands_WallCalCompute(void)
{
    uint16_t no_fl;
    uint16_t no_fr;
    uint16_t no_sl;
    uint16_t no_sr;
    uint16_t wall_fl;
    uint16_t wall_fr;
    uint16_t wall_sl;
    uint16_t wall_sr;

    if ((uart_wall_cal.has_no_wall == 0U) ||
        (uart_wall_cal.has_front_wall == 0U) ||
        (uart_wall_cal.has_left_wall == 0U) ||
        (uart_wall_cal.has_right_wall == 0U))
    {
        return 0U;
    }

    no_fl = UartCommands_WallCalAverage(uart_wall_cal.no_wall.fl_sum, uart_wall_cal.no_wall.samples);
    no_fr = UartCommands_WallCalAverage(uart_wall_cal.no_wall.fr_sum, uart_wall_cal.no_wall.samples);
    no_sl = UartCommands_WallCalAverage(uart_wall_cal.no_wall.sl_sum, uart_wall_cal.no_wall.samples);
    no_sr = UartCommands_WallCalAverage(uart_wall_cal.no_wall.sr_sum, uart_wall_cal.no_wall.samples);
    wall_fl = UartCommands_WallCalAverage(uart_wall_cal.front_wall.fl_sum, uart_wall_cal.front_wall.samples);
    wall_fr = UartCommands_WallCalAverage(uart_wall_cal.front_wall.fr_sum, uart_wall_cal.front_wall.samples);
    wall_sl = UartCommands_WallCalAverage(uart_wall_cal.left_wall.sl_sum, uart_wall_cal.left_wall.samples);
    wall_sr = UartCommands_WallCalAverage(uart_wall_cal.right_wall.sr_sum, uart_wall_cal.right_wall.samples);

    uart_wall_cal.calculated.front_left.off = UartCommands_WallCalThreshold(no_fl, wall_fl, 40U);
    uart_wall_cal.calculated.front_left.on = UartCommands_WallCalThreshold(no_fl, wall_fl, 60U);
    uart_wall_cal.calculated.front_right.off = UartCommands_WallCalThreshold(no_fr, wall_fr, 40U);
    uart_wall_cal.calculated.front_right.on = UartCommands_WallCalThreshold(no_fr, wall_fr, 60U);
    uart_wall_cal.calculated.side_left.off = UartCommands_WallCalThreshold(no_sl, wall_sl, 40U);
    uart_wall_cal.calculated.side_left.on = UartCommands_WallCalThreshold(no_sl, wall_sl, 60U);
    uart_wall_cal.calculated.side_right.off = UartCommands_WallCalThreshold(no_sr, wall_sr, 40U);
    uart_wall_cal.calculated.side_right.on = UartCommands_WallCalThreshold(no_sr, wall_sr, 60U);
    uart_wall_cal.calculated.front_left_strong_on = UartCommands_WallCalStrongThreshold(no_fl, wall_fl);
    uart_wall_cal.calculated.front_right_strong_on = UartCommands_WallCalStrongThreshold(no_fr, wall_fr);
    uart_wall_cal.calculated.side_left_reference = wall_sl;
    uart_wall_cal.calculated.side_right_reference = wall_sr;
    uart_wall_cal.calculated.min_votes = MM_WALL_MIN_VOTES;
    uart_wall_cal.calculated.side_valid_progress_min = MM_WALL_SIDE_VALID_PROGRESS_MIN;
    uart_wall_cal.calculated.side_valid_progress_max = MM_WALL_SIDE_VALID_PROGRESS_MAX;
    uart_wall_cal.has_calculated = 1U;

    return 1U;
}

static void UartCommands_WallCalPrintRaw(void)
{
    int length;

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "WCALRAW N:%u F:%u L:%u R:%u\r\n",
                      (unsigned int)uart_wall_cal.no_wall.samples,
                      (unsigned int)uart_wall_cal.front_wall.samples,
                      (unsigned int)uart_wall_cal.left_wall.samples,
                      (unsigned int)uart_wall_cal.right_wall.samples);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_WallCalPrintThresholds(void)
{
    int length;

    if (uart_wall_cal.has_calculated == 0U)
    {
        UartCommands_Send("WCAL sin calculo. Ejecuta WCAL CALC\r\n");
        return;
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "WTH FL:%u/%u/%u FR:%u/%u/%u SL:%u/%u/%u SR:%u/%u/%u V:%u\r\n",
                      (unsigned int)uart_wall_cal.calculated.front_left.on,
                      (unsigned int)uart_wall_cal.calculated.front_left.off,
                      (unsigned int)uart_wall_cal.calculated.front_left_strong_on,
                      (unsigned int)uart_wall_cal.calculated.front_right.on,
                      (unsigned int)uart_wall_cal.calculated.front_right.off,
                      (unsigned int)uart_wall_cal.calculated.front_right_strong_on,
                      (unsigned int)uart_wall_cal.calculated.side_left.on,
                      (unsigned int)uart_wall_cal.calculated.side_left.off,
                      (unsigned int)uart_wall_cal.calculated.side_left_reference,
                      (unsigned int)uart_wall_cal.calculated.side_right.on,
                      (unsigned int)uart_wall_cal.calculated.side_right.off,
                      (unsigned int)uart_wall_cal.calculated.side_right_reference,
                      (unsigned int)uart_wall_cal.calculated.min_votes);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_WallCalPrintThresholdsWithStatus(CalibrationStorageStatus_t status)
{
    int length;

    if (uart_wall_cal.has_calculated == 0U)
    {
        UartCommands_Send("WCAL sin calculo. Ejecuta WCAL CALC\r\n");
        return;
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "WTH FL:%u/%u/%u FR:%u/%u/%u SL:%u/%u/%u SR:%u/%u/%u V:%u SAVE:%u\r\n",
                      (unsigned int)uart_wall_cal.calculated.front_left.on,
                      (unsigned int)uart_wall_cal.calculated.front_left.off,
                      (unsigned int)uart_wall_cal.calculated.front_left_strong_on,
                      (unsigned int)uart_wall_cal.calculated.front_right.on,
                      (unsigned int)uart_wall_cal.calculated.front_right.off,
                      (unsigned int)uart_wall_cal.calculated.front_right_strong_on,
                      (unsigned int)uart_wall_cal.calculated.side_left.on,
                      (unsigned int)uart_wall_cal.calculated.side_left.off,
                      (unsigned int)uart_wall_cal.calculated.side_left_reference,
                      (unsigned int)uart_wall_cal.calculated.side_right.on,
                      (unsigned int)uart_wall_cal.calculated.side_right.off,
                      (unsigned int)uart_wall_cal.calculated.side_right_reference,
                      (unsigned int)uart_wall_cal.calculated.min_votes,
                      (unsigned int)status);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintIrConfig(void)
{
    int length;

    if (uart_commands_ir == 0)
    {
        UartCommands_Send("Sensores IR no registrados\r\n");
        return;
    }

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "SCFG N:%u SETTLE_A:%u SETTLE_ON:%u SAMPLES:%u ALPHA:%u/%u TEL:%u\r\n",
                      (unsigned int)MM_IR_SENSOR_COUNT,
                      (unsigned int)MM_IR_AMBIENT_SETTLE_US,
                      (unsigned int)MM_IR_EMITTER_SETTLE_US,
                      (unsigned int)MM_IR_SAMPLES_PER_READING,
                      (unsigned int)MM_IR_FILTER_ALPHA_NUM,
                      (unsigned int)MM_IR_FILTER_ALPHA_DEN,
                      (unsigned int)MM_IR_TELEMETRY_PERIOD_MS);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }

    UartCommands_Send("MAP FL:PB1/ADC9/PB12 FR:PA0/ADC0/PB9 SL:PB0/ADC8/PB5 SR:PA3/ADC3/PB8\r\n");
}

static void UartCommands_PrintIrReadings(const char *prefix)
{
    IRSensorData_t fl;
    IRSensorData_t fr;
    IRSensorData_t sl;
    IRSensorData_t sr;
    int length;

    if (uart_commands_ir == 0)
    {
        UartCommands_Send("Sensores IR no registrados\r\n");
        return;
    }

    fl = IrSensors_GetData(uart_commands_ir, IR_FRONT_LEFT);
    fr = IrSensors_GetData(uart_commands_ir, IR_FRONT_RIGHT);
    sl = IrSensors_GetData(uart_commands_ir, IR_SIDE_LEFT);
    sr = IrSensors_GetData(uart_commands_ir, IR_SIDE_RIGHT);

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "%s FL A:%u ON:%u RAW:%u F:%u | FR A:%u ON:%u RAW:%u F:%u | SL A:%u ON:%u RAW:%u F:%u | SR A:%u ON:%u RAW:%u F:%u\r\n",
                      prefix,
                      (unsigned int)fl.ambient,
                      (unsigned int)fl.active,
                      (unsigned int)fl.corrected,
                      (unsigned int)fl.filtered,
                      (unsigned int)fr.ambient,
                      (unsigned int)fr.active,
                      (unsigned int)fr.corrected,
                      (unsigned int)fr.filtered,
                      (unsigned int)sl.ambient,
                      (unsigned int)sl.active,
                      (unsigned int)sl.corrected,
                      (unsigned int)sl.filtered,
                      (unsigned int)sr.ambient,
                      (unsigned int)sr.active,
                      (unsigned int)sr.corrected,
                      (unsigned int)sr.filtered);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintIrReadingOne(const char *prefix, IrSensor_Id sensor, const char *name)
{
    IRSensorData_t data;
    int length;

    if (uart_commands_ir == 0)
    {
        UartCommands_Send("Sensores IR no registrados\r\n");
        return;
    }

    data = IrSensors_GetData(uart_commands_ir, sensor);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "%s %s A:%u ON:%u RAW:%u F:%u\r\n",
                      prefix,
                      name,
                      (unsigned int)data.ambient,
                      (unsigned int)data.active,
                      (unsigned int)data.corrected,
                      (unsigned int)data.filtered);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintIrAdcRaw(void)
{
    uint16_t fl = 0U;
    uint16_t fr = 0U;
    uint16_t sl = 0U;
    uint16_t sr = 0U;
    uint8_t ok_fl;
    uint8_t ok_fr;
    uint8_t ok_sl;
    uint8_t ok_sr;
    int length;

    if (uart_commands_ir == 0)
    {
        UartCommands_Send("Sensores IR no registrados\r\n");
        return;
    }

    ok_fl = IrSensors_ReadReceiverNow(uart_commands_ir, IR_FRONT_LEFT, &fl);
    ok_fr = IrSensors_ReadReceiverNow(uart_commands_ir, IR_FRONT_RIGHT, &fr);
    ok_sl = IrSensors_ReadReceiverNow(uart_commands_ir, IR_SIDE_LEFT, &sl);
    ok_sr = IrSensors_ReadReceiverNow(uart_commands_ir, IR_SIDE_RIGHT, &sr);

    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "SADC FL:%u/%u FR:%u/%u SL:%u/%u SR:%u/%u\r\n",
                      (unsigned int)fl,
                      (unsigned int)ok_fl,
                      (unsigned int)fr,
                      (unsigned int)ok_fr,
                      (unsigned int)sl,
                      (unsigned int)ok_sl,
                      (unsigned int)sr,
                      (unsigned int)ok_sr);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static void UartCommands_PrintWallTelemetry(const char *prefix)
{
    WallObservation_t observation;
    int length;

    if (uart_commands_wall_detection == 0)
    {
        UartCommands_Send("Wall detection no registrado\r\n");
        return;
    }

    observation = WallDetection_GetObservation(uart_commands_wall_detection);
    length = snprintf(uart_commands_tx_buffer,
                      sizeof(uart_commands_tx_buffer),
                      "%s FL:%u FR:%u SL:%u SR:%u V L:%u F:%u R:%u N:%u VS:%u RES L:%u F:%u R:%u FE:%d\r\n",
                      prefix,
                      (unsigned int)observation.front_left,
                      (unsigned int)observation.front_right,
                      (unsigned int)observation.side_left,
                      (unsigned int)observation.side_right,
                      (unsigned int)observation.left_votes,
                      (unsigned int)observation.front_votes,
                      (unsigned int)observation.right_votes,
                      (unsigned int)observation.total_samples,
                      (unsigned int)observation.valid_side_samples,
                      (unsigned int)WallDetection_HasLeft(uart_commands_wall_detection),
                      (unsigned int)WallDetection_HasFront(uart_commands_wall_detection),
                      (unsigned int)WallDetection_HasRight(uart_commands_wall_detection),
                      (int)observation.front_error);
    if (length > 0)
    {
        UartCommands_Send(uart_commands_tx_buffer);
    }
}

static uint8_t UartCommands_ParseIrSensorName(const char *text, IrSensor_Id *sensor, const char **name)
{
    if ((text[0] == 'F') && (text[1] == 'L') && (text[2] == '\0'))
    {
        *sensor = IR_FRONT_LEFT;
        *name = "FL";
        return 1U;
    }
    if ((text[0] == 'F') && (text[1] == 'R') && (text[2] == '\0'))
    {
        *sensor = IR_FRONT_RIGHT;
        *name = "FR";
        return 1U;
    }
    if ((text[0] == 'S') && (text[1] == 'L') && (text[2] == '\0'))
    {
        *sensor = IR_SIDE_LEFT;
        *name = "SL";
        return 1U;
    }
    if ((text[0] == 'S') && (text[1] == 'R') && (text[2] == '\0'))
    {
        *sensor = IR_SIDE_RIGHT;
        *name = "SR";
        return 1U;
    }

    return 0U;
}

static void UartCommands_ProcessLine(const char *line)
{
    EncoderSnapshot_t snapshot;
    Motion_Progress progress;
    uint8_t cells;
    uint8_t has_pwm;
    int16_t pwm;
    int length;

    if ((line[0] == 'H') || ((line[0] == '?') && (line[1] == '\0')))
    {
        UartCommands_Send("H: ADHELP MHELP SHELP WHELP GHELP SLHELP SAVE\r\n");
    }
    else if ((line[0] == 'A') && (line[1] == 'D') && (line[2] == 'H') &&
             (line[3] == 'E') && (line[4] == 'L') && (line[5] == 'P'))
    {
        UartCommands_Send("Auto raw: AD ADSTOP ADPROG. Regla derecha, sin mapa.\r\n");
    }
    else if ((line[0] == 'A') && (line[1] == 'D') && (line[2] == '\0'))
    {
        if (uart_commands_autodrive != 0)
        {
            UartCommands_PrepareAutodriveTest();
            Autodrive_Start(uart_commands_autodrive, HAL_GetTick());
            if (Autodrive_IsBusy(uart_commands_autodrive) != 0U)
            {
                UartCommands_Send("AD iniciado\r\n");
            }
            else
            {
                UartCommands_PrintAutodriveProgress("AD ERROR START");
            }
        }
        else
        {
            UartCommands_Send("Autodrive no registrado\r\n");
        }
    }
    else if ((line[0] == 'A') && (line[1] == 'D') && (line[2] == 'S') &&
             (line[3] == 'T') && (line[4] == 'O') && (line[5] == 'P'))
    {
        if (uart_commands_autodrive != 0)
        {
            Autodrive_Abort(uart_commands_autodrive);
        }
        UartCommands_Send("ADSTOP\r\n");
    }
    else if ((line[0] == 'A') && (line[1] == 'D') && (line[2] == 'P') &&
             (line[3] == 'R') && (line[4] == 'O') && (line[5] == 'G'))
    {
        UartCommands_PrintAutodriveProgress("ADPROG");
    }
    else if ((line[0] == 'S') && (line[1] == 'A') && (line[2] == 'V') &&
             (line[3] == 'E') && (line[4] == '\0'))
    {
        UartCommands_SaveAll();
    }
    else if ((line[0] == 'G') && (line[1] == 'H') && (line[2] == 'E') && (line[3] == 'L') && (line[4] == 'P'))
    {
        UartCommands_Send("Gyro: GREAD GCAL GZERO GTEST 1|0. RATE/BIAS/ANG x100\r\n");
    }
    else if ((line[0] == 'G') && (line[1] == 'R') && (line[2] == 'E') && (line[3] == 'A') && (line[4] == 'D'))
    {
        UartCommands_PrintGyroTelemetry("GREAD");
    }
    else if ((line[0] == 'G') && (line[1] == 'C') && (line[2] == 'A') && (line[3] == 'L'))
    {
        if (uart_commands_gyro != 0)
        {
            if (Gyro_GetState(uart_commands_gyro) == GYRO_STATE_READY)
            {
                Gyro_CalibrateBias(uart_commands_gyro);
                UartCommands_Send("GCAL iniciado. Mantener inmovil\r\n");
            }
            else
            {
                UartCommands_Send("GCAL espera GYRO READY\r\n");
            }
        }
        else
        {
            UartCommands_Send("Gyro no registrado\r\n");
        }
    }
    else if ((line[0] == 'G') && (line[1] == 'Z') && (line[2] == 'E') && (line[3] == 'R') && (line[4] == 'O'))
    {
        if (uart_commands_gyro != 0)
        {
            Gyro_ResetAngle(uart_commands_gyro);
            UartCommands_Send("GZERO\r\n");
        }
        else
        {
            UartCommands_Send("Gyro no registrado\r\n");
        }
    }
    else if ((line[0] == 'G') && (line[1] == 'T') && (line[2] == 'E') && (line[3] == 'S') &&
             (line[4] == 'T') && (line[5] == ' '))
    {
        if (line[6] == '1')
        {
            uart_commands_gyro_test_enabled = 1U;
            uart_commands_last_gyro_telemetry_ms = 0U;
            UartCommands_Send("GTEST ON\r\n");
        }
        else
        {
            uart_commands_gyro_test_enabled = 0U;
            UartCommands_Send("GTEST OFF\r\n");
        }
    }
    else if ((line[0] == 'W') && (line[1] == 'H') && (line[2] == 'E') && (line[3] == 'L') && (line[4] == 'P'))
    {
        UartCommands_Send("Wall: WCAL CLEAR|NONE|FRONT|LEFT|RIGHT|CALC|APPLY|SHOW WBEGIN WSAMPLE WEND WOBS SAVE\r\n");
    }
    else if ((line[0] == 'W') && (line[1] == 'C') && (line[2] == 'A') && (line[3] == 'L') && (line[4] == ' '))
    {
        if ((line[5] == 'C') && (line[6] == 'L') && (line[7] == 'E') && (line[8] == 'A') && (line[9] == 'R'))
        {
            UartCommands_WallCalReset();
            UartCommands_Send("WCAL CLEAR\r\n");
        }
        else if ((line[5] == 'N') && (line[6] == 'O') && (line[7] == 'N') && (line[8] == 'E'))
        {
            UartCommands_WallCalStart(UART_WCAL_MODE_NONE);
            UartCommands_Send("WCAL NONE midiendo 5s sin paredes\r\n");
        }
        else if ((line[5] == 'F') && (line[6] == 'R') && (line[7] == 'O') && (line[8] == 'N') && (line[9] == 'T'))
        {
            UartCommands_WallCalStart(UART_WCAL_MODE_FRONT);
            UartCommands_Send("WCAL FRONT midiendo 5s pared frontal\r\n");
        }
        else if ((line[5] == 'L') && (line[6] == 'E') && (line[7] == 'F') && (line[8] == 'T'))
        {
            UartCommands_WallCalStart(UART_WCAL_MODE_LEFT);
            UartCommands_Send("WCAL LEFT midiendo 5s pared izquierda\r\n");
        }
        else if ((line[5] == 'R') && (line[6] == 'I') && (line[7] == 'G') && (line[8] == 'H') && (line[9] == 'T'))
        {
            UartCommands_WallCalStart(UART_WCAL_MODE_RIGHT);
            UartCommands_Send("WCAL RIGHT midiendo 5s pared derecha\r\n");
        }
        else if ((line[5] == 'C') && (line[6] == 'A') && (line[7] == 'L') && (line[8] == 'C'))
        {
            if (UartCommands_WallCalCompute() != 0U)
            {
                if (uart_commands_wall_detection != 0)
                {
                    WallDetection_SetThresholds(uart_commands_wall_detection, &uart_wall_cal.calculated);
                }
                UartCommands_WallCalPrintThresholdsWithStatus(CAL_STORAGE_STATUS_OK);
            }
            else
            {
                UartCommands_Send("WCAL faltan NONE FRONT LEFT RIGHT\r\n");
            }
        }
        else if ((line[5] == 'A') && (line[6] == 'P') && (line[7] == 'P') && (line[8] == 'L') && (line[9] == 'Y'))
        {
            if ((uart_commands_wall_detection != 0) && (uart_wall_cal.has_calculated != 0U))
            {
                WallDetection_SetThresholds(uart_commands_wall_detection, &uart_wall_cal.calculated);
                length = snprintf(uart_commands_tx_buffer,
                                  sizeof(uart_commands_tx_buffer),
                                  "WCAL APPLY SAVE:0\r\n");
                if (length > 0)
                {
                    UartCommands_Send(uart_commands_tx_buffer);
                }
            }
            else
            {
                UartCommands_Send("WCAL APPLY requiere CALC\r\n");
            }
        }
        else if ((line[5] == 'S') && (line[6] == 'H') && (line[7] == 'O') && (line[8] == 'W'))
        {
            if (uart_wall_cal.has_calculated != 0U)
            {
                UartCommands_WallCalPrintThresholds();
            }
            else
            {
                UartCommands_WallCalPrintRaw();
            }
        }
        else
        {
            UartCommands_Send("Uso: WCAL CLEAR|NONE|FRONT|LEFT|RIGHT|CALC|APPLY|SHOW\r\n");
        }
    }
    else if ((line[0] == 'W') && (line[1] == 'B') && (line[2] == 'E') && (line[3] == 'G') &&
             (line[4] == 'I') && (line[5] == 'N'))
    {
        if (uart_commands_wall_detection != 0)
        {
            WallDetection_BeginCellObservation(uart_commands_wall_detection);
            uart_commands_wall_observation_enabled = 1U;
            UartCommands_Send("WBEGIN\r\n");
        }
        else
        {
            UartCommands_Send("Wall detection no registrado\r\n");
        }
    }
    else if ((line[0] == 'W') && (line[1] == 'S') && (line[2] == 'A') && (line[3] == 'M') &&
             (line[4] == 'P') && (line[5] == 'L') && (line[6] == 'E') && (line[7] == ' '))
    {
        uint32_t progress_percent;

        if ((uart_commands_wall_detection != 0) &&
            (UartCommands_ParseUnsigned(&line[8], &progress_percent) != 0U))
        {
            if (progress_percent > 100U)
            {
                progress_percent = 100U;
            }
            if (uart_commands_ir != 0)
            {
                WallDetection_Update(uart_commands_wall_detection, uart_commands_ir);
            }
            WallDetection_AddSample(uart_commands_wall_detection, ((float)progress_percent) / 100.0f);
            UartCommands_PrintWallTelemetry("WSAMPLE");
        }
        else
        {
            UartCommands_Send("Uso: WSAMPLE <0-100>\r\n");
        }
    }
    else if ((line[0] == 'W') && (line[1] == 'E') && (line[2] == 'N') && (line[3] == 'D'))
    {
        if (uart_commands_wall_detection != 0)
        {
            (void)WallDetection_EndCellObservation(uart_commands_wall_detection);
            uart_commands_wall_observation_enabled = 0U;
            if ((uart_commands_ir_test_enabled == 0U) && (uart_wall_cal.mode == UART_WCAL_MODE_IDLE) &&
                (uart_commands_ir != 0))
            {
                IrSensors_Stop(uart_commands_ir);
            }
            UartCommands_PrintWallTelemetry("WEND");
        }
        else
        {
            UartCommands_Send("Wall detection no registrado\r\n");
        }
    }
    else if ((line[0] == 'W') && (line[1] == 'O') && (line[2] == 'B') && (line[3] == 'S'))
    {
        UartCommands_PrintWallTelemetry("WOBS");
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'H') &&
             (line[3] == 'E') && (line[4] == 'L') && (line[5] == 'P'))
    {
        UartCommands_Send("Slalom: SLAUTO [L|R] SLCHAIN [L|R] AUTO detecta S/U. SLSET SPWM|UPWM|... SAVE\r\n");
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'C') &&
             (line[3] == 'F') && (line[4] == 'G'))
    {
        UartCommands_PrintSlalomConfig();
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'S') &&
             (line[3] == 'E') && (line[4] == 'T') && (line[5] == ' '))
    {
        char name[8];
        uint8_t index = 0U;
        uint8_t source = 6U;

        while ((line[source] != ' ') && (line[source] != '\0') && (index < (sizeof(name) - 1U)))
        {
            name[index] = line[source];
            index++;
            source++;
        }
        name[index] = '\0';

        if ((line[source] == ' ') && (UartCommands_SetSlalomValue(name, &line[source + 1U]) != 0U))
        {
            UartCommands_PrintSlalomConfig();
        }
        else
        {
            UartCommands_Send("Uso: SLSET SPWM|UPWM|SKP|SL|SR|SENTRY|SEXIT|SCHAIN|SCHAUN|SEXUT|SCMIN|SMIN|SMAX|STIME <valor>\r\n");
        }
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'C') &&
             (line[3] == 'H') && (line[4] == 'A') && (line[5] == 'I') &&
             (line[6] == 'N'))
    {
        Slalom_Direction preference = SLALOM_DIR_LEFT;

        if ((line[7] == ' ') && (line[8] == 'R'))
        {
            preference = SLALOM_DIR_RIGHT;
        }
        else if ((line[7] == ' ') && (line[8] == 'L'))
        {
            preference = SLALOM_DIR_LEFT;
        }

        if (uart_commands_slalom != 0)
        {
            UartCommands_PrepareSlalomTest();
            Slalom_StartChain(uart_commands_slalom, preference);
            if (Slalom_IsBusy(uart_commands_slalom) != 0U)
            {
                UartCommands_Send((preference == SLALOM_DIR_RIGHT) ?
                                  "SLCHAIN PREF:R\r\n" :
                                  "SLCHAIN PREF:L\r\n");
            }
            else
            {
                UartCommands_PrintSlalomConfig();
            }
        }
        else
        {
            UartCommands_Send("Slalom no registrado\r\n");
        }
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'A') &&
             (line[3] == 'U') && (line[4] == 'T') && (line[5] == 'O'))
    {
        Slalom_Direction preference = SLALOM_DIR_LEFT;

        if ((line[6] == ' ') && (line[7] == 'R'))
        {
            preference = SLALOM_DIR_RIGHT;
        }
        else if ((line[6] == ' ') && (line[7] == 'L'))
        {
            preference = SLALOM_DIR_LEFT;
        }

        if (uart_commands_slalom != 0)
        {
            UartCommands_PrepareSlalomTest();
            Slalom_StartAuto(uart_commands_slalom, preference);
            if (Slalom_IsBusy(uart_commands_slalom) != 0U)
            {
                UartCommands_Send((preference == SLALOM_DIR_RIGHT) ?
                                  "SLAUTO iniciado PREF:R\r\n" :
                                  "SLAUTO iniciado PREF:L\r\n");
            }
            else
            {
                UartCommands_PrintSlalomConfig();
            }
        }
        else
        {
            UartCommands_Send("Slalom no registrado\r\n");
        }
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'S') &&
             (line[3] == 'A') && (line[4] == 'V') && (line[5] == 'E'))
    {
        UartCommands_SaveAll();
    }
    else if ((line[0] == 'S') && (line[1] == 'L') && (line[2] == 'S') &&
             (line[3] == 'T') && (line[4] == 'O') && (line[5] == 'P'))
    {
        if (uart_commands_slalom != 0)
        {
            Slalom_Abort(uart_commands_slalom);
        }
        UartCommands_Send("SLSTOP\r\n");
    }
    else if ((line[0] == 'S') && (line[1] == 'H') && (line[2] == 'E') && (line[3] == 'L') && (line[4] == 'P'))
    {
        UartCommands_Send("IR: SCFG SADC SREAD [FL|FR|SL|SR] STEST 1|0|FL|FR|SL|SR SSTOP\r\n");
    }
    else if ((line[0] == 'S') && (line[1] == 'C') && (line[2] == 'F') && (line[3] == 'G'))
    {
        UartCommands_PrintIrConfig();
    }
    else if ((line[0] == 'S') && (line[1] == 'A') && (line[2] == 'D') && (line[3] == 'C'))
    {
        UartCommands_PrintIrAdcRaw();
    }
    else if ((line[0] == 'S') && (line[1] == 'R') && (line[2] == 'E') && (line[3] == 'A') && (line[4] == 'D'))
    {
        IrSensor_Id sensor;
        const char *name;

        if ((line[5] == ' ') && (UartCommands_ParseIrSensorName(&line[6], &sensor, &name) != 0U))
        {
            UartCommands_PrintIrReadingOne("SREAD", sensor, name);
        }
        else
        {
            UartCommands_PrintIrReadings("SREAD");
        }
    }
    else if ((line[0] == 'S') && (line[1] == 'T') && (line[2] == 'E') && (line[3] == 'S') &&
             (line[4] == 'T') && (line[5] == ' '))
    {
        if (line[6] == '1')
        {
            uart_commands_ir_test_enabled = 1U;
            uart_commands_ir_test_single = 0U;
            if (uart_commands_wall_detection != 0)
            {
                WallDetection_BeginCellObservation(uart_commands_wall_detection);
            }
            UartCommands_Send("STEST ON\r\n");
        }
        else if (UartCommands_ParseIrSensorName(&line[6], &uart_commands_ir_test_sensor, &(const char *){0}) != 0U)
        {
            uart_commands_ir_test_enabled = 1U;
            uart_commands_ir_test_single = 1U;
            if (uart_commands_wall_detection != 0)
            {
                WallDetection_BeginCellObservation(uart_commands_wall_detection);
            }
            UartCommands_Send("STEST SENSOR ON\r\n");
        }
        else
        {
            uart_commands_ir_test_enabled = 0U;
            uart_commands_ir_test_single = 0U;
            if ((uart_commands_wall_observation_enabled == 0U) &&
                (uart_wall_cal.mode == UART_WCAL_MODE_IDLE) &&
                (uart_commands_ir != 0))
            {
                IrSensors_Stop(uart_commands_ir);
            }
            UartCommands_Send("STEST OFF\r\n");
        }
    }
      else if ((line[0] == 'S') && (line[1] == 'S') && (line[2] == 'T') && (line[3] == 'O') && (line[4] == 'P'))
      {
          uart_commands_gyro_test_enabled = 0U;
          uart_commands_ir_test_enabled = 0U;
        uart_commands_ir_test_single = 0U;
        uart_commands_wall_observation_enabled = 0U;
        uart_wall_cal.mode = UART_WCAL_MODE_IDLE;
        if (uart_commands_ir != 0)
        {
            IrSensors_Stop(uart_commands_ir);
          }
          UartCommands_Send("SSTOP\r\n");
      }
      else if ((line[0] == 'F') && (line[1] == 'H') && (line[2] == 'E') && (line[3] == 'L') && (line[4] == 'P'))
      {
          UartCommands_Send("Front: FCFG FSET APP|ALN|REV|CORR|BAND|ABAND(+/-) FCOR FPROG SAVE STOP\r\n");
      }
      else if ((line[0] == 'F') && (line[1] == 'C') && (line[2] == 'F') && (line[3] == 'G'))
      {
          UartCommands_PrintFrontAlignmentConfig();
      }
      else if ((line[0] == 'F') && (line[1] == 'S') && (line[2] == 'E') && (line[3] == 'T') && (line[4] == ' '))
      {
          char name[12];
          uint8_t index = 0U;
          uint8_t source = 5U;

          while ((line[source] != ' ') && (line[source] != '\0') && (index < (sizeof(name) - 1U)))
          {
              name[index] = line[source];
              index++;
              source++;
          }
          name[index] = '\0';

          if ((line[source] == ' ') && (UartCommands_SetFrontAlignmentValue(name, &line[source + 1U]) != 0U))
          {
              UartCommands_PrintFrontAlignmentConfig();
          }
          else
          {
              UartCommands_Send("FSET invalido\r\n");
          }
      }
      else if ((line[0] == 'F') && (line[1] == 'C') && (line[2] == 'O') && (line[3] == 'R'))
      {
          if (uart_commands_front_alignment != 0)
          {
              UartCommands_PrepareFrontAlignmentTest();
              FrontAlignment_Start(uart_commands_front_alignment);
              if (FrontAlignment_IsBusy(uart_commands_front_alignment) != 0U)
              {
                  UartCommands_Send("FCOR iniciado\r\n");
              }
              else
              {
                  UartCommands_PrintFrontAlignmentProgress("FCOR ERROR START");
              }
          }
          else
          {
              UartCommands_Send("Front alignment no registrado\r\n");
          }
      }
      else if ((line[0] == 'F') && (line[1] == 'P') && (line[2] == 'R') && (line[3] == 'O') && (line[4] == 'G'))
      {
          UartCommands_PrintFrontAlignmentProgress("FPROG");
      }
      else if ((line[0] == 'M') && (line[1] == 'H') && (line[2] == 'E') && (line[3] == 'L') && (line[4] == 'P'))
      {
          UartCommands_Send("Motion: PWM MCFG MSET MMOVE MCOR FCOR FCFG FSET MCOUNTS MTURN MPROG SAVE\r\n");
      }
    else if ((line[0] == 'M') && (line[1] == 'C') && (line[2] == 'F') && (line[3] == 'G'))
    {
        UartCommands_PrintMotionConfig();
    }
    else if ((line[0] == 'M') && (line[1] == 'S') && (line[2] == 'E') && (line[3] == 'T') && (line[4] == ' '))
    {
        char name[8];
        uint8_t index = 0U;
        uint8_t source = 5U;

        while ((line[source] != ' ') && (line[source] != '\0') && (index < (sizeof(name) - 1U)))
        {
            name[index] = line[source];
            index++;
            source++;
        }
        name[index] = '\0';

        if ((line[source] == ' ') && (UartCommands_SetMotionValue(name, &line[source + 1U]) != 0U))
        {
            UartCommands_PrintMotionConfig();
        }
        else
        {
            UartCommands_Send("Uso: MSET START|CRUISE|END|ACCEL|DECEL|BRAKE|MIN|MAX|KP|KI|KD|CORR|WKP|WKI|WKD|WCOR|TCOR|WINV|TL90|TR90|T180|T90SD|T180SD|T90SP|T180SP|TSETTLE v\r\n");
        }
    }
    else if ((line[0] == 'M') && (line[1] == 'C') && (line[2] == 'O') && (line[3] == 'U') &&
             (line[4] == 'N') && (line[5] == 'T') && (line[6] == 'S') && (line[7] == ' '))
    {
        uint32_t target_counts;

        if ((uart_commands_motion != 0) && (UartCommands_ParseUnsigned(&line[8], &target_counts) != 0U))
        {
            UartCommands_PrepareMotionTest();
            Motion_EnableWallControl(uart_commands_motion, 0U);
            Motion_StartStraightCounts(uart_commands_motion, (int32_t)target_counts);
            UartCommands_Send("MCOUNTS iniciado\r\n");
        }
        else
        {
            UartCommands_Send("Uso: MCOUNTS <pulsos>\r\n");
        }
    }
    else if ((line[0] == 'M') && (line[1] == 'T') && (line[2] == 'U') && (line[3] == 'R') &&
             (line[4] == 'N') && (line[5] == ' '))
    {
        int32_t degrees;

        if ((uart_commands_motion != 0) && (UartCommands_ParseSigned(&line[6], &degrees) != 0U))
        {
            UartCommands_PrepareMotionTest();
            Motion_StartTurnDegrees(uart_commands_motion, (float)degrees, MM_DEFAULT_ANGULAR_SPEED_DPS);
            UartCommands_Send("MTURN iniciado\r\n");
        }
        else
        {
            UartCommands_Send("Uso: MTURN <-360..360>\r\n");
        }
    }
    else if (UartCommands_ParseMotionCells(line, &cells) != 0U)
    {
        if (uart_commands_motion != 0)
        {
            UartCommands_PrepareMotionTest();
            Motion_StartMoveCells(uart_commands_motion, cells);
            UartCommands_Send("MMOVE iniciado\r\n");
        }
        else
        {
            UartCommands_Send("Motion no registrado\r\n");
        }
    }
    else if (UartCommands_ParseCorridorCells(line, &cells) != 0U)
    {
        if (uart_commands_motion != 0)
        {
            Motion_Progress start_progress;
            uint32_t counts_per_cell;

            UartCommands_PrepareMotionTest();
            UartCommands_StartMcorCellReport(cells);
            Motion_StartCorridorCells(uart_commands_motion, cells);

            if (Motion_IsBusy(uart_commands_motion) != 0U)
            {
                UartCommands_Send("MCOR iniciado\r\n");
            }
            else
            {
                start_progress = Motion_GetProgress(uart_commands_motion);
                counts_per_cell = CalibrationStorage_GetEncoderCountsPerCell();
                UartCommands_StopMcorCellReport();
                length = snprintf(uart_commands_tx_buffer,
                                  sizeof(uart_commands_tx_buffer),
                                  "MCOR ERROR START S:%u ERR:%u CELL:%lu T:%ld PWM:%d\r\n",
                                  (unsigned int)Motion_GetState(uart_commands_motion),
                                  (unsigned int)Motion_GetErrorFlags(uart_commands_motion),
                                  (unsigned long)counts_per_cell,
                                  (long)start_progress.target_counts,
                                  (int)EncoderCalibration_GetPwm());
                if (length > 0)
                {
                    UartCommands_Send(uart_commands_tx_buffer);
                }
            }
        }
        else
        {
            UartCommands_Send("Motion no registrado\r\n");
        }
    }
    else if ((line[0] == 'M') && (line[1] == 'P') && (line[2] == 'R') && (line[3] == 'O') && (line[4] == 'G'))
    {
        if (uart_commands_motion != 0)
        {
            progress = Motion_GetProgress(uart_commands_motion);
            length = snprintf(uart_commands_tx_buffer,
                              sizeof(uart_commands_tx_buffer),
                              "MPROG S:%u T:%ld A:%ld R:%ld EE:%ld EI:%ld ED:%ld LE:%ld LI:%ld LD:%ld EC:%d WC:%d TC:%d L:%d R:%d PWM:%d P:%u WM:%u E:%u\r\n",
                              (unsigned int)Motion_GetState(uart_commands_motion),
                              (long)progress.target_counts,
                              (long)progress.traveled_counts,
                              (long)progress.remaining_counts,
                              (long)progress.encoder_error,
                              (long)progress.encoder_integral,
                              (long)progress.encoder_derivative,
                              (long)progress.lateral_error,
                              (long)progress.lateral_integral,
                              (long)progress.lateral_derivative,
                              (int)progress.encoder_correction,
                              (int)progress.wall_correction,
                              (int)progress.correction,
                              (int)progress.left_pwm,
                              (int)progress.right_pwm,
                              (int)progress.current_pwm,
                              (unsigned int)progress.percent,
                              (unsigned int)progress.wall_mode,
                              (unsigned int)Motion_GetErrorFlags(uart_commands_motion));
            if (length > 0)
            {
                UartCommands_Send(uart_commands_tx_buffer);
            }
        }
        else
        {
            UartCommands_Send("Motion no registrado\r\n");
        }
    }
    else if ((line[0] == 'M') && (line[1] == 'S') && (line[2] == 'A') && (line[3] == 'V') && (line[4] == 'E'))
    {
        UartCommands_SaveAll();
    }
    else if ((line[0] == 'E') && (line[1] == 'N') && (line[2] == 'C'))
    {
        snapshot = Encoder_GetSnapshot();
        length = snprintf(uart_commands_tx_buffer,
                          sizeof(uart_commands_tx_buffer),
                          "ENC L:%ld R:%ld AVG:%ld DIF:%ld\r\n",
                          (long)snapshot.left,
                          (long)snapshot.right,
                          (long)Encoder_GetAverage(),
                          (long)Encoder_GetDifference());
        if (length > 0)
        {
            UartCommands_Send(uart_commands_tx_buffer);
        }
    }
    else if ((line[0] == 'C') && (line[1] == 'F') && (line[2] == 'G'))
    {
        length = snprintf(uart_commands_tx_buffer,
                          sizeof(uart_commands_tx_buffer),
                          "CFG CELL:%lu PWM:%d N:%u VALID:%u\r\n",
                          (unsigned long)CalibrationStorage_GetEncoderCountsPerCell(),
                          (int)CalibrationStorage_GetEncoderCalibrationPwm(),
                          (unsigned int)CalibrationStorage_GetEncoderCalibrationCells(),
                          (unsigned int)CalibrationStorage_HasValidData());
        if (length > 0)
        {
            UartCommands_Send(uart_commands_tx_buffer);
        }
    }
    else if ((line[0] == 'S') && (line[1] == 'E') && (line[2] == 'T') && (line[3] == 'C') &&
             (line[4] == 'E') && (line[5] == 'L') && (line[6] == 'L') && (line[7] == ' '))
    {
        uint32_t counts_per_cell;
        CalibrationStorageStatus_t status;

        if (UartCommands_ParseUnsigned(&line[8], &counts_per_cell) != 0U)
        {
            UartCommands_PrepareEncoderCalibration();
            status = CalibrationStorage_SetEncoderCalibration(counts_per_cell,
                                                              EncoderCalibration_GetPwm(),
                                                              CalibrationStorage_GetEncoderCalibrationCells());
            length = snprintf(uart_commands_tx_buffer,
                              sizeof(uart_commands_tx_buffer),
                              "SETCELL CELL:%lu PWM:%d SAVE:%u\r\n",
                              (unsigned long)CalibrationStorage_GetEncoderCountsPerCell(),
                              (int)CalibrationStorage_GetEncoderCalibrationPwm(),
                              (unsigned int)status);
            if (length > 0)
            {
                UartCommands_Send(uart_commands_tx_buffer);
            }
        }
        else
        {
            UartCommands_Send("Uso: SETCELL <pulsos_por_celda>\r\n");
        }
    }
    else if ((line[0] == 'P') && (line[1] == 'W') && (line[2] == 'M') && (line[3] == ' '))
    {
        uint32_t parsed_pwm;
        CalibrationStorageStatus_t status;

        if (UartCommands_ParseUnsigned(&line[4], &parsed_pwm) != 0U)
        {
            status = UartCommands_ApplyCommonMovementPwm(parsed_pwm, 0U);
            length = snprintf(uart_commands_tx_buffer,
                              sizeof(uart_commands_tx_buffer),
                              "PWM MOV:%d CRUISE:%d SAVE:%u\r\n",
                              (int)EncoderCalibration_GetPwm(),
                              (int)CalibrationStorage_GetMotionCruisePwm(),
                              (unsigned int)status);
            if (length > 0)
            {
                UartCommands_Send(uart_commands_tx_buffer);
            }
        }
        else
        {
            UartCommands_Send("Uso: PWM <100-1000>\r\n");
        }
    }
    else if (UartCommands_ParseCal(line, &cells, &pwm, &has_pwm) != 0U)
    {
        UartCommands_PrepareEncoderCalibration();
        if (has_pwm != 0U)
        {
            (void)UartCommands_ApplyCommonMovementPwm((uint32_t)pwm, 0U);
        }
        UartCommands_StartCalMcor(cells);
    }
    else if ((line[0] == 'S') && (line[1] == 'T') && (line[2] == 'O') && (line[3] == 'P'))
    {
        uart_commands_gyro_test_enabled = 0U;
        if (uart_commands_motion != 0)
        {
            Motion_Abort(uart_commands_motion);
        }
        if (uart_commands_slalom != 0)
        {
            Slalom_Abort(uart_commands_slalom);
        }
        if (uart_commands_autodrive != 0)
        {
            Autodrive_Abort(uart_commands_autodrive);
            uart_commands_autodrive_final_sent = 0U;
        }
        if (uart_commands_front_alignment != 0)
        {
            FrontAlignment_Abort(uart_commands_front_alignment);
            uart_commands_front_alignment_final_sent = 0U;
        }
        Motors_Set(0, 0);
        Motors_Disable();
        EncoderCalibration_Abort();
        UartCommands_StopCalMcor();
        UartCommands_StopMcorCellReport();
        UartCommands_Send("STOP\r\n");
    }
    else if ((line[0] == 'B') && (line[1] == 'R') && (line[2] == 'A') && (line[3] == 'K') && (line[4] == 'E'))
    {
        Motors_Brake();
        UartCommands_Send("BRAKE\r\n");
    }
    else
    {
        UartCommands_Send("Comando invalido. H ayuda.\r\n");
    }
}
#endif

void UartCommands_Init(UART_HandleTypeDef *uart)
{
#if MM_UART_COMMANDS_ENABLE
    CalibrationStorage_Init();
    uart_commands_uart = uart;
    uart_commands_line_index = 0U;
    uart_commands_line_ready = 0U;
    uart_commands_tx_busy = 0U;
    uart_commands_last_motion_ms = 0U;
    uart_commands_last_slalom_ms = 0U;
    uart_commands_last_front_alignment_ms = 0U;
    uart_commands_last_gyro_update_ms = 0U;
    uart_commands_slalom_final_sent = 0U;
    uart_commands_front_alignment_final_sent = 0U;
    uart_commands_autodrive_last_action_count = 0U;
    uart_commands_autodrive_final_sent = 0U;
    UartCommands_StopMcorCellReport();
    UartCommands_WallCalReset();
    UartCommands_StartRx();
    UartCommands_Send("\r\nUART listo. H ayuda.\r\n");
#else
    (void)uart;
#endif
}

void UartCommands_SetGyro(Gyro_HandleTypeDef *gyro)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_gyro = gyro;
#else
    (void)gyro;
#endif
}

void UartCommands_SetMotion(Motion_HandleTypeDef *motion)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_motion = motion;
#else
    (void)motion;
#endif
}

void UartCommands_SetSlalom(Slalom_HandleTypeDef *slalom)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_slalom = slalom;
#else
    (void)slalom;
#endif
}

void UartCommands_SetAutodrive(Autodrive_HandleTypeDef *autodrive)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_autodrive = autodrive;
#else
    (void)autodrive;
#endif
}

void UartCommands_SetFrontAlignment(FrontAlignment_HandleTypeDef *front_alignment)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_front_alignment = front_alignment;
#else
    (void)front_alignment;
#endif
}

void UartCommands_SetIrSensors(IrSensors_HandleTypeDef *ir)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_ir = ir;
#else
    (void)ir;
#endif
}

void UartCommands_SetWallDetection(WallDetection_HandleTypeDef *wall_detection)
{
#if MM_UART_COMMANDS_ENABLE
    uart_commands_wall_detection = wall_detection;
#else
    (void)wall_detection;
#endif
}

void UartCommands_Update(uint32_t now_ms)
{
#if MM_UART_COMMANDS_ENABLE
    uint8_t motion_busy = ((uart_commands_motion != 0) &&
                           (Motion_IsBusy(uart_commands_motion) != 0U)) ? 1U : 0U;
    uint8_t slalom_busy = ((uart_commands_slalom != 0) &&
                           (Slalom_IsBusy(uart_commands_slalom) != 0U)) ? 1U : 0U;
    uint8_t autodrive_busy = ((uart_commands_autodrive != 0) &&
                              (Autodrive_IsBusy(uart_commands_autodrive) != 0U)) ? 1U : 0U;
    uint8_t front_alignment_busy = ((uart_commands_front_alignment != 0) &&
                                    (FrontAlignment_IsBusy(uart_commands_front_alignment) != 0U)) ? 1U : 0U;

    if (uart_commands_gyro != 0)
    {
        uint32_t gyro_dt_ms = now_ms - uart_commands_last_gyro_update_ms;

        if (uart_commands_last_gyro_update_ms == 0U)
        {
            gyro_dt_ms = MM_CONTROL_PERIOD_MS;
        }

        if (gyro_dt_ms > 0U)
        {
            uart_commands_last_gyro_update_ms = now_ms;
            Gyro_Update(uart_commands_gyro, ((float)gyro_dt_ms) / 1000.0f);
        }
    }

    if ((uart_commands_gyro_test_enabled != 0U) &&
        ((uint32_t)(now_ms - uart_commands_last_gyro_telemetry_ms) >= MM_GYRO_TELEMETRY_PERIOD_MS))
    {
        uart_commands_last_gyro_telemetry_ms = now_ms;
        UartCommands_PrintGyroTelemetry("GTEL");
    }

    if ((uart_commands_ir != 0) &&
        ((uart_commands_ir_test_enabled != 0U) ||
         (uart_commands_wall_observation_enabled != 0U) ||
         (motion_busy != 0U) ||
         (slalom_busy != 0U) ||
         (autodrive_busy != 0U) ||
         (front_alignment_busy != 0U) ||
         (uart_wall_cal.mode != UART_WCAL_MODE_IDLE)))
    {
        IrSensors_Update(uart_commands_ir);
        if ((uart_wall_cal.mode != UART_WCAL_MODE_IDLE) &&
            (IrSensors_IsCycleComplete(uart_commands_ir) != 0U))
        {
            UartCommands_WallCalAccumulate();
        }
        if ((uart_wall_cal.mode != UART_WCAL_MODE_IDLE) &&
            ((uint32_t)(now_ms - uart_wall_cal.start_ms) >= MM_WALL_CALIBRATION_DURATION_MS))
        {
            UartCommands_WallCalFinishCurrent();
            UartCommands_WallCalPrintRaw();
        }
        if (uart_commands_wall_detection != 0)
        {
            WallDetection_Update(uart_commands_wall_detection, uart_commands_ir);
            if ((uart_commands_ir_test_enabled != 0U) && (uart_commands_wall_observation_enabled == 0U))
            {
                WallDetection_AddSample(uart_commands_wall_detection, 0.50f);
            }
        }
        if ((uart_commands_ir_test_enabled != 0U) &&
            (uart_wall_cal.mode == UART_WCAL_MODE_IDLE) &&
            ((now_ms - uart_commands_last_ir_telemetry_ms) >= MM_IR_TELEMETRY_PERIOD_MS))
        {
            const char *name = "FL";

            uart_commands_last_ir_telemetry_ms = now_ms;
            if (uart_commands_ir_test_single != 0U)
            {
                if (uart_commands_ir_test_sensor == IR_FRONT_RIGHT)
                {
                    name = "FR";
                }
                else if (uart_commands_ir_test_sensor == IR_SIDE_LEFT)
                {
                    name = "SL";
                }
                else if (uart_commands_ir_test_sensor == IR_SIDE_RIGHT)
                {
                    name = "SR";
                }
                UartCommands_PrintIrReadingOne("STEL", uart_commands_ir_test_sensor, name);
            }
            else
            {
                UartCommands_PrintIrReadings("STEL");
            }
        }
    }

    if ((uart_commands_slalom != 0) && (EncoderCalibration_IsBusy() == 0U))
    {
        uint32_t dt_ms = now_ms - uart_commands_last_slalom_ms;
        if (uart_commands_last_slalom_ms == 0U)
        {
            dt_ms = MM_CONTROL_PERIOD_MS;
        }
        uart_commands_last_slalom_ms = now_ms;
        Slalom_Update(uart_commands_slalom, ((float)dt_ms) / 1000.0f);

        if ((autodrive_busy == 0U) &&
            (uart_commands_slalom_final_sent == 0U) &&
            ((Slalom_IsFinished(uart_commands_slalom) != 0U) ||
             (Slalom_HasError(uart_commands_slalom) != 0U)))
        {
            Slalom_Progress slalom_progress = Slalom_GetProgress(uart_commands_slalom);
            int length = snprintf(uart_commands_tx_buffer,
                                  sizeof(uart_commands_tx_buffer),
                                  "SLEND M:%u N:%u U:%u S:%u E:%u D:%ld TG:%ld AP:%ld AD:%d TL:%ld TR:%ld TM:%ld A:%ld AT:%ld\r\n",
                                  (unsigned int)slalom_progress.mode,
                                  (unsigned int)slalom_progress.turn_count,
                                  (unsigned int)slalom_progress.u_turn,
                                  (unsigned int)slalom_progress.state,
                                  (unsigned int)slalom_progress.error_flags,
                                  (long)slalom_progress.traveled_counts,
                                  (long)slalom_progress.target_counts,
                                  (long)slalom_progress.auto_probe_counts,
                                  (int)slalom_progress.auto_decision,
                                  (long)slalom_progress.turn_left_counts,
                                  (long)slalom_progress.turn_right_counts,
                                  (long)slalom_progress.turn_max_counts,
                                  (long)UartCommands_FloatToCenti(slalom_progress.angle_deg),
                                  (long)UartCommands_FloatToCenti(slalom_progress.target_deg));
            uart_commands_slalom_final_sent = 1U;
            if (length > 0)
            {
                UartCommands_Send(uart_commands_tx_buffer);
            }
        }
    }

    slalom_busy = ((uart_commands_slalom != 0) &&
                   (Slalom_IsBusy(uart_commands_slalom) != 0U)) ? 1U : 0U;

    autodrive_busy = ((uart_commands_autodrive != 0) &&
                      (Autodrive_IsBusy(uart_commands_autodrive) != 0U)) ? 1U : 0U;

    if ((uart_commands_front_alignment != 0) && (EncoderCalibration_IsBusy() == 0U) &&
        (slalom_busy == 0U) && (autodrive_busy == 0U))
    {
        uint32_t dt_ms = now_ms - uart_commands_last_front_alignment_ms;
        if (uart_commands_last_front_alignment_ms == 0U)
        {
            dt_ms = MM_CONTROL_PERIOD_MS;
        }
        uart_commands_last_front_alignment_ms = now_ms;
        FrontAlignment_Update(uart_commands_front_alignment, ((float)dt_ms) / 1000.0f, now_ms);

        if ((uart_commands_front_alignment_final_sent == 0U) &&
            ((FrontAlignment_IsFinished(uart_commands_front_alignment) != 0U) ||
             (FrontAlignment_HasError(uart_commands_front_alignment) != 0U)))
        {
            uart_commands_front_alignment_final_sent = 1U;
            UartCommands_PrintFrontAlignmentProgress("FCOR END");
        }
    }

    front_alignment_busy = ((uart_commands_front_alignment != 0) &&
                            (FrontAlignment_IsBusy(uart_commands_front_alignment) != 0U)) ? 1U : 0U;

    if ((uart_commands_motion != 0) && (EncoderCalibration_IsBusy() == 0U) &&
        (slalom_busy == 0U) && (front_alignment_busy == 0U))
    {
        uint32_t dt_ms = now_ms - uart_commands_last_motion_ms;
        if (uart_commands_last_motion_ms == 0U)
        {
            dt_ms = MM_CONTROL_PERIOD_MS;
        }
        uart_commands_last_motion_ms = now_ms;
        Motion_Update(uart_commands_motion, ((float)dt_ms) / 1000.0f);
        UartCommands_UpdateCalMcor();
        UartCommands_UpdateMcorCellReport();

    }

    if ((uart_commands_autodrive != 0) && (EncoderCalibration_IsBusy() == 0U))
    {
        Autodrive_Progress ad_progress;

        Autodrive_Update(uart_commands_autodrive, now_ms);
        ad_progress = Autodrive_GetProgress(uart_commands_autodrive);

        if (ad_progress.action_count != uart_commands_autodrive_last_action_count)
        {
            uart_commands_autodrive_last_action_count = ad_progress.action_count;
            UartCommands_PrintAutodriveProgress("AD");
        }

        if ((uart_commands_autodrive_final_sent == 0U) &&
            ((ad_progress.state == AUTODRIVE_STATE_FINISHED) ||
             (ad_progress.state == AUTODRIVE_STATE_ERROR)))
        {
            uart_commands_autodrive_final_sent = 1U;
            UartCommands_PrintAutodriveProgress("ADEND");
        }
    }

    if (uart_commands_line_ready != 0U)
    {
        uart_commands_line_ready = 0U;
        UartCommands_ProcessLine(uart_commands_line);
    }
#else
    (void)now_ms;
#endif
}

void UartCommands_RxCpltCallback(UART_HandleTypeDef *uart)
{
#if MM_UART_COMMANDS_ENABLE
    if ((uart_commands_uart != 0) && (uart == uart_commands_uart))
    {
        if ((uart_commands_rx_byte == '\r') || (uart_commands_rx_byte == '\n'))
        {
            if (uart_commands_line_index > 0U)
            {
                uart_commands_line[uart_commands_line_index] = '\0';
                uart_commands_line_ready = 1U;
                uart_commands_line_index = 0U;
            }
        }
        else if (uart_commands_line_index < (MM_UART_COMMAND_LINE_SIZE - 1U))
        {
            uart_commands_line[uart_commands_line_index] = (char)uart_commands_rx_byte;
            uart_commands_line_index++;
        }
        else
        {
            uart_commands_line_index = 0U;
        }

        UartCommands_StartRx();
    }
#else
    (void)uart;
#endif
}

void UartCommands_TxCpltCallback(UART_HandleTypeDef *uart)
{
#if MM_UART_COMMANDS_ENABLE
    if ((uart_commands_uart != 0) && (uart == uart_commands_uart))
    {
        uart_commands_tx_busy = 0U;
    }
#else
    (void)uart;
#endif
}

void UartCommands_PrintPrompt(void)
{
#if MM_UART_COMMANDS_ENABLE
    UartCommands_Send("> ");
#endif
}
