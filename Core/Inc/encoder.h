#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Encoders del Micromouse.
 *
 * Configuracion encontrada en CubeMX:
 *   - Encoder izquierdo: PA1 / ENC_IZQ_Pin / EXTI1, flanco de subida.
 *   - Encoder derecho:   PB4 / ENC_DER_Pin / EXTI4, flanco de subida.
 *
 * No hay temporizadores configurados en modo encoder. Por eso el conteo se
 * mantiene en software desde HAL_GPIO_EXTI_Callback().
 */

typedef struct
{
    int32_t left;
    int32_t right;
} EncoderSnapshot_t;

/* Alias conservado para modulos creados previamente. */
typedef EncoderSnapshot_t Encoder_Snapshot;

typedef struct
{
    EncoderSnapshot_t last_snapshot;
} Encoder_HandleTypeDef;

void Encoder_Init(void);

void Encoder_Reset(void);
void Encoder_ResetLeft(void);
void Encoder_ResetRight(void);

int32_t Encoder_GetLeft(void);
int32_t Encoder_GetRight(void);
int32_t Encoder_GetAverage(void);
int32_t Encoder_GetDifference(void);
EncoderSnapshot_t Encoder_GetSnapshot(void);

void Encoder_LeftIncrement(void);
void Encoder_LeftDecrement(void);
void Encoder_RightIncrement(void);
void Encoder_RightDecrement(void);

void Encoder_DebugUpdate(uint32_t now_ms);

/* Alias de compatibilidad con nombres anteriores. */
int32_t Encoder_GetLeftCount(void);
int32_t Encoder_GetRightCount(void);
void Encoder_ResetAll(void);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
