#pragma GCC optimize ("Os")

#include "encoder.h"
#include "main.h"
#include "micromouse_config.h"
#include "stm32f1xx_hal.h"
#include <limits.h>
#if MM_ENCODER_UART_TEST_ENABLE
#include <stdio.h>

extern UART_HandleTypeDef huart1;
#endif

/*
 * Contadores compartidos entre el lazo principal y las interrupciones EXTI.
 * volatile evita que el compilador optimice lecturas/escrituras necesarias.
 */
static volatile int32_t encoder_left_count = 0;
static volatile int32_t encoder_right_count = 0;
static uint32_t encoder_debug_last_ms = 0U;
#if MM_ENCODER_UART_TEST_ENABLE
static uint8_t encoder_debug_tx_buffer[MM_ENCODER_DEBUG_TX_BUFFER_SIZE];
#endif

static uint32_t Encoder_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void Encoder_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static int32_t Encoder_SaturatingAdd(int32_t value, int32_t step)
{
    if ((step > 0) && (value > (INT32_MAX - step)))
    {
        return INT32_MAX;
    }
    if ((step < 0) && (value < (INT32_MIN - step)))
    {
        return INT32_MIN;
    }
    return value + step;
}

void Encoder_Init(void)
{
    Encoder_Reset();
    encoder_debug_last_ms = 0U;
}

void Encoder_Reset(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_left_count = 0;
    encoder_right_count = 0;
    Encoder_ExitCritical(primask);
}

void Encoder_ResetLeft(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_left_count = 0;
    Encoder_ExitCritical(primask);
}

void Encoder_ResetRight(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_right_count = 0;
    Encoder_ExitCritical(primask);
}

int32_t Encoder_GetLeft(void)
{
    int32_t count;
    uint32_t primask = Encoder_EnterCritical();
    count = encoder_left_count;
    Encoder_ExitCritical(primask);
    return count;
}

int32_t Encoder_GetRight(void)
{
    int32_t count;
    uint32_t primask = Encoder_EnterCritical();
    count = encoder_right_count;
    Encoder_ExitCritical(primask);
    return count;
}

EncoderSnapshot_t Encoder_GetSnapshot(void)
{
    EncoderSnapshot_t snapshot;
    uint32_t primask = Encoder_EnterCritical();

    /*
     * Lectura atomica de ambos contadores: evita que una interrupcion actualice
     * una rueda entre la lectura de izquierda y derecha.
     */
    snapshot.left = encoder_left_count;
    snapshot.right = encoder_right_count;

    Encoder_ExitCritical(primask);
    return snapshot;
}

int32_t Encoder_GetAverage(void)
{
    EncoderSnapshot_t snapshot = Encoder_GetSnapshot();
    return (int32_t)(((int64_t)snapshot.left + (int64_t)snapshot.right) / 2);
}

int32_t Encoder_GetDifference(void)
{
    int64_t difference;
    EncoderSnapshot_t snapshot = Encoder_GetSnapshot();

    difference = (int64_t)snapshot.left - (int64_t)snapshot.right;
    if (difference > INT32_MAX)
    {
        return INT32_MAX;
    }
    if (difference < INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)difference;
}

void Encoder_LeftIncrement(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_left_count = Encoder_SaturatingAdd(encoder_left_count, 1);
    Encoder_ExitCritical(primask);
}

void Encoder_LeftDecrement(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_left_count = Encoder_SaturatingAdd(encoder_left_count, -1);
    Encoder_ExitCritical(primask);
}

void Encoder_RightIncrement(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_right_count = Encoder_SaturatingAdd(encoder_right_count, 1);
    Encoder_ExitCritical(primask);
}

void Encoder_RightDecrement(void)
{
    uint32_t primask = Encoder_EnterCritical();
    encoder_right_count = Encoder_SaturatingAdd(encoder_right_count, -1);
    Encoder_ExitCritical(primask);
}

void Encoder_DebugUpdate(uint32_t now_ms)
{
#if MM_ENCODER_UART_TEST_ENABLE
    EncoderSnapshot_t snapshot;
    int32_t average;
    int32_t difference;
    int length;

    if ((now_ms - encoder_debug_last_ms) < MM_ENCODER_DEBUG_PERIOD_MS)
    {
        return;
    }

    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    encoder_debug_last_ms = now_ms;
    snapshot = Encoder_GetSnapshot();
    average = Encoder_GetAverage();
    difference = Encoder_GetDifference();

    length = snprintf((char *)encoder_debug_tx_buffer,
                      sizeof(encoder_debug_tx_buffer),
                      "ENC L:%ld R:%ld AVG:%ld DIF:%ld\r\n",
                      (long)snapshot.left,
                      (long)snapshot.right,
                      (long)average,
                      (long)difference);

    if ((length > 0) && ((uint32_t)length < sizeof(encoder_debug_tx_buffer)))
    {
        (void)HAL_UART_Transmit_IT(&huart1, encoder_debug_tx_buffer, (uint16_t)length);
    }
#else
    (void)now_ms;
#endif
}

int32_t Encoder_GetLeftCount(void)
{
    return Encoder_GetLeft();
}

int32_t Encoder_GetRightCount(void)
{
    return Encoder_GetRight();
}

void Encoder_ResetAll(void)
{
    Encoder_Reset();
}
