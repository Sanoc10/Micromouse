#ifndef MOTORS_H
#define MOTORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Control de dos motores DC mediante TB6612FNG.
 *
 * Hardware usado segun CubeMX:
 *   - Motor izquierdo PWM: PA8 / TIM1_CH1
 *   - Motor derecho PWM:   PA2 / TIM2_CH3
 *   - Direccion izquierda: PB10 (MTL_I1), PB11 (MTL_L2)
 *   - Direccion derecha:   PB7  (MTR_I1), PB6  (MTR_I2)
 *
 * No hay pin STBY identificado con ese nombre en el proyecto. Si se agrega
 * luego, se habilita desde micromouse_config.h sin cambiar esta interfaz.
 */

typedef enum
{
    MOTORS_STATE_DISABLED = 0,
    MOTORS_STATE_ENABLED
} Motors_State;

typedef enum
{
    MOTORS_TEST_IDLE = 0,
    MOTORS_TEST_FORWARD,
    MOTORS_TEST_STOP,
    MOTORS_TEST_REVERSE,
    MOTORS_TEST_TURN,
    MOTORS_TEST_BRAKE,
    MOTORS_TEST_DONE
} Motors_TestState;

void Motors_Init(void);
void Motors_Enable(void);
void Motors_Disable(void);

void Motors_SetLeft(int16_t command);
void Motors_SetRight(int16_t command);
void Motors_Set(int16_t left, int16_t right);

void Motors_StopCoast(void);
void Motors_Brake(void);

Motors_State Motors_GetState(void);

void Motors_ManualTestStart(void);
void Motors_ManualTestUpdate(uint32_t now_ms);
Motors_TestState Motors_ManualTestGetState(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORS_H */
