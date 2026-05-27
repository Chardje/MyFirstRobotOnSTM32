#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── Константи ─────────────────────────────────────────
// Кількість тіків енкодера за один оборот колеса
// (залежить від вашого енкодера — змініть під свій)
#define ENCODER_CPR         334     // counts per revolution (тіків/оборот)

// Діаметр колеса в мм (для розрахунку швидкості в мм/с)
#define WHEEL_DIAMETER_MM   65.0f

// Період оновлення швидкості в мс (як часто викликаєте Encoder_Update)
#define ENCODER_UPDATE_MS   10

// ── Структура стану одного енкодера ───────────────────
typedef struct {
    int32_t  count;         // поточний лічильник (накопичений)
    int32_t  last_count;    // лічильник на попередньому кроці
    int32_t  delta;         // різниця тіків за період
    float    speed_ticks;   // швидкість у тіках/сек
    float    speed_rpm;     // швидкість в обертах/хв
    float    speed_mms;     // швидкість в мм/с
    int8_t   direction;     // +1 вперед, -1 назад, 0 стоп
} EncoderData_t;

// ── Публічний API ──────────────────────────────────────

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
