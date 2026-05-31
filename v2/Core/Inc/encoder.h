#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ENCODER_CPR         334
#define WHEEL_DIAMETER_MM   65.0f
#define ENCODER_UPDATE_MS   10

typedef struct {
    int32_t  count;
    int32_t  last_count;
    int32_t  delta;
    float    speed_ticks;
    float    speed_rpm;
    float    speed_mms;
    int8_t   direction;
} EncoderData_t;

/**
 * @brief Ініціалізація — запуск обох енкодерних таймерів
 * @param htim1: TIM1 (ENCODER1, PC0/PC1) — мотор 1
 * @param htim2: TIM2 (ENCODER2, PA0/PA1) — мотор 2
 */
void Encoder_Init(TIM_HandleTypeDef *htim1, TIM_HandleTypeDef *htim2);

/**
 * @brief Оновлення швидкостей — викликати кожні ENCODER_UPDATE_MS мс
 * Найкраще в HAL_TIM_PeriodElapsedCallback від TIM6
 */
void Encoder_Update(void);

/**
 * @brief Отримати повну структуру даних енкодера мотора 1
 */
EncoderData_t Encoder1_GetData(void);

/**
 * @brief Отримати повну структуру даних енкодера мотора 2
 */
EncoderData_t Encoder2_GetData(void);

/**
 * @brief Отримати швидкість мотора 1 в тіках/сек (для PID)
 */
float Encoder1_GetSpeed(void);

/**
 * @brief Отримати швидкість мотора 2 в тіках/сек (для PID)
 */
float Encoder2_GetSpeed(void);

/**
 * @brief Отримати швидкість мотора 1 в RPM
 */
float Encoder1_GetRPM(void);

/**
 * @brief Отримати швидкість мотора 2 в RPM
 */
float Encoder2_GetRPM(void);

/**
 * @brief Скинути лічильники обох енкодерів
 */
void Encoder_ResetAll(void);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
