#include "esp8266.h"

uint8_t esp_buf[ESP_BUF_SIZE];
uint8_t esp_ready = 0;
static UART_HandleTypeDef *esp_uart;
extern "C" {
// ── Ініціалізація ──────────────────────────────
void ESP_Init(UART_HandleTypeDef *huart) {
    esp_uart = huart;
    // запускаємо прийом через DMA
    HAL_UARTEx_ReceiveToIdle_DMA(esp_uart, esp_buf, ESP_BUF_SIZE);
    //if (status != HAL_OK) {
    //    printf("DMA init failed: %d\r\n", status);  // 0=OK, 1=ERROR, 2=BUSY, 3=TIMEOUT
    //}
}

// ── Відправка команди ──────────────────────────
void ESP_SendCommand(const char *cmd) {
    esp_ready = 0;  // скидаємо прапорець перед командою
    memset(esp_buf, 0, ESP_BUF_SIZE);  // очищаємо буфер
    HAL_UART_Transmit(esp_uart, (uint8_t*)cmd, strlen(cmd), 1000);
}

// ── Очікування відповіді ───────────────────────
uint8_t ESP_WaitResponse(const char *expected, uint32_t timeout) {
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeout) {
        if (esp_ready) {  // прийшла відповідь від ESP
            esp_ready = 0;
            if (strstr((char*)esp_buf, expected) != NULL) {
                return 1;  // знайшли що шукали
            }
            return 0;  // відповідь є але не та
        }
    }
    return 0;  // таймаут
}

// ── Переривання — спрацює коли ESP замовкне ────
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART3) {
        esp_buf[Size] = '\0';  // завершуємо рядок
        esp_ready = 1;         // піднімаємо прапорець

        // одразу перезапускаємо прийом
        HAL_UARTEx_ReceiveToIdle_DMA(esp_uart, esp_buf, ESP_BUF_SIZE);
    }
}
}
