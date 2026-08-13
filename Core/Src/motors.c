#pragma GCC optimize ("Os")

#include "motors.h"
#include "main.h"
#include "micromouse_config.h"
#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

static Motors_State motors_state = MOTORS_STATE_DISABLED;
static Motors_TestState motors_test_state = MOTORS_TEST_IDLE;
static uint32_t motors_test_state_start_ms = 0U;

static int16_t Motors_LimitCommand(int16_t command)
{
    if (command > MM_MOTOR_COMMAND_MAX)
    {
        return MM_MOTOR_COMMAND_MAX;
    }
    if (command < -MM_MOTOR_COMMAND_MAX)
    {
        return -MM_MOTOR_COMMAND_MAX;
    }
    return command;
}

static uint32_t Motors_CommandToPwm(int16_t command, uint32_t period)
{
    int32_t magnitude = command;

    if (magnitude < 0)
    {
        magnitude = -magnitude;
    }

    return ((uint32_t)magnitude * period) / (uint32_t)MM_MOTOR_COMMAND_MAX;
}

static void Motors_WriteDirection(GPIO_TypeDef *in1_port,
                                  uint16_t in1_pin,
                                  GPIO_TypeDef *in2_port,
                                  uint16_t in2_pin,
                                  int16_t command)
{
    if (command > 0)
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
    }
    else if (command < 0)
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
    }
}

static int16_t Motors_ApplyInversion(int16_t command, uint8_t invert)
{
    return (invert != 0U) ? (int16_t)(-command) : command;
}

void Motors_Init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

    Motors_StopCoast();

#if MM_MOTORS_HAS_STBY
    HAL_GPIO_WritePin(MM_MOTORS_STBY_GPIO_PORT, MM_MOTORS_STBY_PIN, GPIO_PIN_RESET);
#endif

    motors_state = MOTORS_STATE_DISABLED;
    motors_test_state = MOTORS_TEST_IDLE;
}

void Motors_Enable(void)
{
#if MM_MOTORS_HAS_STBY
    HAL_GPIO_WritePin(MM_MOTORS_STBY_GPIO_PORT, MM_MOTORS_STBY_PIN, GPIO_PIN_SET);
#endif
    motors_state = MOTORS_STATE_ENABLED;
}

void Motors_Disable(void)
{
    Motors_StopCoast();
#if MM_MOTORS_HAS_STBY
    HAL_GPIO_WritePin(MM_MOTORS_STBY_GPIO_PORT, MM_MOTORS_STBY_PIN, GPIO_PIN_RESET);
#endif
    motors_state = MOTORS_STATE_DISABLED;
}

void Motors_SetLeft(int16_t command)
{
    uint32_t period;
    uint32_t pwm;

    command = Motors_LimitCommand(command);
    command = Motors_ApplyInversion(command, MM_MOTOR_LEFT_INVERT);
    period = __HAL_TIM_GET_AUTORELOAD(&htim1);
    pwm = Motors_CommandToPwm(command, period);

    if (motors_state != MOTORS_STATE_ENABLED)
    {
        pwm = 0U;
        command = 0;
    }

    Motors_WriteDirection(MTL_I1_GPIO_Port, MTL_I1_Pin, MTL_L2_GPIO_Port, MTL_L2_Pin, command);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm);
}

void Motors_SetRight(int16_t command)
{
    uint32_t period;
    uint32_t pwm;

    command = Motors_LimitCommand(command);
    command = Motors_ApplyInversion(command, MM_MOTOR_RIGHT_INVERT);
    period = __HAL_TIM_GET_AUTORELOAD(&htim2);
    pwm = Motors_CommandToPwm(command, period);

    if (motors_state != MOTORS_STATE_ENABLED)
    {
        pwm = 0U;
        command = 0;
    }

    Motors_WriteDirection(MTR_I1_GPIO_Port, MTR_I1_Pin, MTR_I2_GPIO_Port, MTR_I2_Pin, command);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pwm);
}

void Motors_Set(int16_t left, int16_t right)
{
    Motors_SetLeft(left);
    Motors_SetRight(right);
}

void Motors_StopCoast(void)
{
    HAL_GPIO_WritePin(MTL_I1_GPIO_Port, MTL_I1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MTL_L2_GPIO_Port, MTL_L2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MTR_I1_GPIO_Port, MTR_I1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MTR_I2_GPIO_Port, MTR_I2_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0U);
}

void Motors_Brake(void)
{
    HAL_GPIO_WritePin(MTL_I1_GPIO_Port, MTL_I1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MTL_L2_GPIO_Port, MTL_L2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MTR_I1_GPIO_Port, MTR_I1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MTR_I2_GPIO_Port, MTR_I2_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0U);
}

Motors_State Motors_GetState(void)
{
    return motors_state;
}

void Motors_ManualTestStart(void)
{
    motors_test_state = MOTORS_TEST_FORWARD;
    motors_test_state_start_ms = HAL_GetTick();
    Motors_Enable();
}

void Motors_ManualTestUpdate(uint32_t now_ms)
{
#if MM_MOTORS_MANUAL_TEST_ENABLE
    uint32_t elapsed_ms;

    if ((motors_test_state == MOTORS_TEST_IDLE) || (motors_test_state == MOTORS_TEST_DONE))
    {
        return;
    }

    elapsed_ms = now_ms - motors_test_state_start_ms;

    switch (motors_test_state)
    {
    case MOTORS_TEST_FORWARD:
        Motors_Set(MM_MOTORS_TEST_COMMAND, MM_MOTORS_TEST_COMMAND);
        if (elapsed_ms >= MM_MOTORS_TEST_STEP_MS)
        {
            motors_test_state = MOTORS_TEST_STOP;
            motors_test_state_start_ms = now_ms;
        }
        break;
    case MOTORS_TEST_STOP:
        Motors_StopCoast();
        if (elapsed_ms >= MM_MOTORS_TEST_STEP_MS)
        {
            motors_test_state = MOTORS_TEST_REVERSE;
            motors_test_state_start_ms = now_ms;
        }
        break;
    case MOTORS_TEST_REVERSE:
        Motors_Set(-MM_MOTORS_TEST_COMMAND, -MM_MOTORS_TEST_COMMAND);
        if (elapsed_ms >= MM_MOTORS_TEST_STEP_MS)
        {
            motors_test_state = MOTORS_TEST_TURN;
            motors_test_state_start_ms = now_ms;
        }
        break;
    case MOTORS_TEST_TURN:
        Motors_Set(MM_MOTORS_TEST_COMMAND, -MM_MOTORS_TEST_COMMAND);
        if (elapsed_ms >= MM_MOTORS_TEST_STEP_MS)
        {
            motors_test_state = MOTORS_TEST_BRAKE;
            motors_test_state_start_ms = now_ms;
        }
        break;
    case MOTORS_TEST_BRAKE:
        Motors_Brake();
        if (elapsed_ms >= MM_MOTORS_TEST_STEP_MS)
        {
            Motors_Disable();
            motors_test_state = MOTORS_TEST_DONE;
        }
        break;
    case MOTORS_TEST_IDLE:
    case MOTORS_TEST_DONE:
    default:
        break;
    }
#else
    (void)now_ms;
#endif
}

Motors_TestState Motors_ManualTestGetState(void)
{
    return motors_test_state;
}
