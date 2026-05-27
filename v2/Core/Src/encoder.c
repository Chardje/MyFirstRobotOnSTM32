#include "encoder.h"
#include <math.h>

// ── Внутрішні змінні ──────────────────────────────────
static TIM_HandleTypeDef *_htim1 = NULL;
static TIM_HandleTypeDef *_htim2 = NULL;

static EncoderData_t enc1 = {0};
static EncoderData_t enc2 = {0};

// TIM1 і TIM2 мають Period = 65535 (16-біт лічильник)
// Щоб правильно рахувати переповнення, використовуємо знаковий трюк
#define TIMER_PERIOD    65536
#define TIMER_HALF      32768

// ── Допоміжна: читання лічильника зі знаком ───────────
// Перетворює 16-біт беззнакове значення таймера
// у знакове відносне зміщення (враховує переповнення)
static int16_t read_encoder_delta(TIM_HandleTypeDef *htim, int32_t *last_raw) {
    int32_t current_raw = (int32_t)__HAL_TIM_GET_COUNTER(htim);
    int32_t diff = current_raw - *last_raw;

    // Корекція переповнення
    if (diff > TIMER_HALF)  diff -= TIMER_PERIOD;
    if (diff < -TIMER_HALF) diff += TIMER_PERIOD;

    *last_raw = current_raw;
    return (int16_t)diff;
}

// ── Внутрішні сирі лічильники для корекції переповнення
static int32_t raw1_last = 0;
static int32_t raw2_last = 0;

// ─────────────────────────────────────────────────────────
void Encoder_Init(TIM_HandleTypeDef *htim1, TIM_HandleTypeDef *htim2) {
    _htim1 = htim1;
    _htim2 = htim2;

    HAL_TIM_Encoder_Start(_htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(_htim2, TIM_CHANNEL_ALL);

    // Запам'ятовуємо початкові значення
    raw1_last = (int32_t)__HAL_TIM_GET_COUNTER(_htim1);
    raw2_last = (int32_t)__HAL_TIM_GET_COUNTER(_htim2);
}

// ─────────────────────────────────────────────────────────
// Викликати кожні ENCODER_UPDATE_MS мс — наприклад з TIM6 callback
void Encoder_Update(void) {
    // ── Енкодер 1 ──
    int16_t delta1 = read_encoder_delta(_htim1, &raw1_last);
    enc1.delta       = delta1;
    enc1.count      += delta1;

    // Швидкість: тіків/сек
    enc1.speed_ticks = (float)delta1 * (1000.0f / ENCODER_UPDATE_MS);

    // RPM = (тіків/сек) / CPR * 60
    enc1.speed_rpm   = enc1.speed_ticks / ENCODER_CPR * 60.0f;

    // мм/с = RPM * π * діаметр / 60
    enc1.speed_mms   = enc1.speed_rpm * (float)M_PI * WHEEL_DIAMETER_MM / 60.0f;

    // Напрямок
    if      (delta1 > 0)  enc1.direction =  1;
    else if (delta1 < 0)  enc1.direction = -1;
    else                  enc1.direction =  0;

    // ── Енкодер 2 ──
    int16_t delta2 = read_encoder_delta(_htim2, &raw2_last);
    enc2.delta       = delta2;
    enc2.count      += delta2;

    enc2.speed_ticks = (float)delta2 * (1000.0f / ENCODER_UPDATE_MS);
    enc2.speed_rpm   = enc2.speed_ticks / ENCODER_CPR * 60.0f;
    enc2.speed_mms   = enc2.speed_rpm * (float)M_PI * WHEEL_DIAMETER_MM / 60.0f;

    if      (delta2 > 0)  enc2.direction =  1;
    else if (delta2 < 0)  enc2.direction = -1;
    else                  enc2.direction =  0;
}

// ─────────────────────────────────────────────────────────
EncoderData_t Encoder1_GetData(void) { return enc1; }
EncoderData_t Encoder2_GetData(void) { return enc2; }

float Encoder1_GetSpeed(void) { return enc1.speed_ticks; }
float Encoder2_GetSpeed(void) { return enc2.speed_ticks; }

float Encoder1_GetRPM(void)   { return enc1.speed_rpm; }
float Encoder2_GetRPM(void)   { return enc2.speed_rpm; }

// ─────────────────────────────────────────────────────────
void Encoder_ResetAll(void) {
    __HAL_TIM_SET_COUNTER(_htim1, 0);
    __HAL_TIM_SET_COUNTER(_htim2, 0);
    raw1_last = 0;
    raw2_last = 0;
    enc1 = (EncoderData_t){0};
    enc2 = (EncoderData_t){0};
}
