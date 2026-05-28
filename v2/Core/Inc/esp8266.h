#ifndef ESP8266_H
#define ESP8266_H

#include "stm32f3xx_hal.h"
#include <string.h>
#include <stdio.h>

#define ESP_BUF_SIZE  512
#define ESP_TIMEOUT   2000   // мс за замовчуванням

extern uint8_t  esp_buf[ESP_BUF_SIZE];
extern uint8_t  esp_ready;
extern uint16_t esp_data_size;

void    ESP_Init(UART_HandleTypeDef *huart);
void    ESP_SendCommand(const char *cmd);
uint8_t ESP_WaitResponse(const char *expected, uint32_t timeout);

#endif /* ESP8266_H */