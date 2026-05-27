#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

// == Напрямки ==============
#define MOTOR_FORWARD   1
#define MOTOR_BACKWARD  2
#define MOTOR_STOP      0

// == Максимальне значення PWM (Period TIM15) ====
#define MOTOR_PWM_MAX   65535

// == Публічний API ==============

/**
 * @brief Ініціалізація моторів — запуск TIM15 PWM каналів
 * Викликати після MX_TIM15_Init()
 */
void Motor_Init(TIM_HandleTypeDef *htim15);


void Motor1_Set(int32_t speed);


void Motor2_Set(int32_t speed);


void Motor_StopAll(void);


void Motor_Forward(uint32_t speed);


void Motor_Backward(uint32_t speed);


void Motor_TurnLeft(uint32_t speed);


void Motor_TurnRight(uint32_t speed);

/**
 * @brief Керування через джойстик
 * @param joy_x: -255..+255 (ліво/право)
 * @param joy_y: -255..+255 (вперед/назад)
 */
void Motor_JoystickControl(int16_t joy_x, int16_t joy_y);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CONTROL_H */