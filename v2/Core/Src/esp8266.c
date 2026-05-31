#include "esp8266.h"
#include <stdio.h>

uint8_t esp_buf[ESP_BUF_SIZE];
uint8_t esp_ready = 0;
static UART_HandleTypeDef *esp_uart;

void ESP_Init(UART_HandleTypeDef *huart) {
    esp_uart = huart;
    esp_ready = 0;
    // запускаємо прийом через DMA
    HAL_UARTEx_ReceiveToIdle_DMA(esp_uart, esp_buf, ESP_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(esp_uart->hdmarx, DMA_IT_HT);
}

void ESP_SendCommand(const char *cmd) {
    esp_ready = 0;
    HAL_UART_Transmit(esp_uart, (uint8_t*)cmd, strlen(cmd), 1000);
}

uint8_t ESP_WaitResponse(const char *expected, uint32_t timeout) {
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeout) {
        if (esp_ready) {  // прийшла відповідь від ESP
            esp_ready = 0;
            if (strstr((char*)esp_buf, expected) != NULL) {
                return 1;  // знайшли що шукали
            }
            printf("responce: %s",esp_buf);
            return 0;  // відповідь є але не та
        }
    }
    return 0;  // таймаут
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart == esp_uart)
    {
        if (Size >= ESP_BUF_SIZE)
            Size = ESP_BUF_SIZE - 1;

        esp_buf[Size] = '\0';
        esp_ready = 1;

        //HAL_UART_DMAStop(esp_uart);

        HAL_UARTEx_ReceiveToIdle_DMA(
            esp_uart,
            esp_buf,
            ESP_BUF_SIZE
        );

        __HAL_DMA_DISABLE_IT(
            esp_uart->hdmarx,
            DMA_IT_HT
        );
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uint32_t err = HAL_UART_GetError(huart);
    if (huart == esp_uart)
    {
        HAL_UART_DMAStop(esp_uart);

        HAL_UARTEx_ReceiveToIdle_DMA(
            esp_uart,
            esp_buf,
            ESP_BUF_SIZE
        );

        __HAL_DMA_DISABLE_IT(
            esp_uart->hdmarx,
            DMA_IT_HT
        );
    }
}