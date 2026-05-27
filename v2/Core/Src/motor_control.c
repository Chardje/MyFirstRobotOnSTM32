#include "motor_control.h"

// ── Внутрішній вказівник на TIM15 ─────────────────────
static TIM_HandleTypeDef *_htim15 = NULL;

// ── Допоміжна: обмежити значення ──────────────────────
static int32_t clamp(int32_t val, int32_t min, int32_t max) {
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

// ─────────────────────────────────────────────────────────
void Motor_Init(TIM_HandleTypeDef *htim15) {
    _htim15 = htim15;

    // Запуск PWM каналів TIM15
    HAL_TIM_PWM_Start(_htim15, TIM_CHANNEL_1);  // PWM1 → PB14 → мотор 1
    HAL_TIM_PWM_Start(_htim15, TIM_CHANNEL_2);  // PWM2 → PB15 → мотор 2

    Motor_StopAll();
}

// ─────────────────────────────────────────────────────────
void Motor1_Set(int32_t speed) {
    speed = clamp(speed, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

    if (speed > 0) {
        // ВПЕРЕД: A1=1, A2=0
        HAL_GPIO_WritePin(A1_GPIO_Port, A1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(A2_GPIO_Port, A2_Pin, GPIO_PIN_RESET);
    } else if (speed < 0) {
        // НАЗАД: A1=0, A2=1
        HAL_GPIO_WritePin(A1_GPIO_Port, A1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(A2_GPIO_Port, A2_Pin, GPIO_PIN_SET);
        speed = -speed;
    } else {
        // СТОП: A1=0, A2=0
        HAL_GPIO_WritePin(A1_GPIO_Port, A1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(A2_GPIO_Port, A2_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(_htim15, TIM_CHANNEL_1, (uint32_t)speed);
}

// ─────────────────────────────────────────────────────────
void Motor2_Set(int32_t speed) {
    speed = clamp(speed, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

    if (speed > 0) {
        // ВПЕРЕД: A3=1, A4=0
        HAL_GPIO_WritePin(A3_GPIO_Port, A3_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(A4_GPIO_Port, A4_Pin, GPIO_PIN_RESET);
    } else if (speed < 0) {
        // НАЗАД: A3=0, A4=1
        HAL_GPIO_WritePin(A3_GPIO_Port, A3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(A4_GPIO_Port, A4_Pin, GPIO_PIN_SET);
        speed = -speed;
    } else {
        // СТОП: A3=0, A4=0
        HAL_GPIO_WritePin(A3_GPIO_Port, A3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(A4_GPIO_Port, A4_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(_htim15, TIM_CHANNEL_2, (uint32_t)speed);
}

// ─────────────────────────────────────────────────────────
void Motor_StopAll(void) {
    Motor1_Set(0);
    Motor2_Set(0);
}

// ─────────────────────────────────────────────────────────
void Motor_Forward(uint32_t speed) {
    speed = (uint32_t)clamp((int32_t)speed, 0, MOTOR_PWM_MAX);
    Motor1_Set((int32_t)speed);
    Motor2_Set((int32_t)speed);
}

// ─────────────────────────────────────────────────────────
void Motor_Backward(uint32_t speed) {
    speed = (uint32_t)clamp((int32_t)speed, 0, MOTOR_PWM_MAX);
    Motor1_Set(-(int32_t)speed);
    Motor2_Set(-(int32_t)speed);
}

// ─────────────────────────────────────────────────────────
void Motor_TurnLeft(uint32_t speed) {
    speed = (uint32_t)clamp((int32_t)speed, 0, MOTOR_PWM_MAX);
    Motor1_Set(-(int32_t)speed);   
    Motor2_Set((int32_t)speed);    
}

// ─────────────────────────────────────────────────────────
void Motor_TurnRight(uint32_t speed) {
    speed = (uint32_t)clamp((int32_t)speed, 0, MOTOR_PWM_MAX);
    Motor1_Set((int32_t)speed);    
    Motor2_Set(-(int32_t)speed);   
}

// ─────────────────────────────────────────────────────────
void Motor_JoystickControl(int16_t joy_x, int16_t joy_y) {
    int32_t speedL = (joy_y - joy_x);  
    int32_t speedR = (joy_y + joy_x);  

    // Масштабуємо з 255 до MOTOR_PWM_MAX
    speedL = speedL * MOTOR_PWM_MAX / 255;
    speedR = speedR * MOTOR_PWM_MAX / 255;

    // Обмежуємо
    speedL = clamp(speedL, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
    speedR = clamp(speedR, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

    Motor1_Set(speedL);
    Motor2_Set(speedR);
}