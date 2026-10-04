#include "main.h"
#include "cpp_main.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_uart.h"

extern SPI_HandleTypeDef hspi1;

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

extern PCD_HandleTypeDef hpcd_USB_FS;

void cpp_main(void) {
    // Your C++ code here
    // ...
    // TODO: Note physcially the board has NRST setup wrong it needs a pull up lol (in order to work with depowered stlink)

    uint16_t n = 0;

    while (1) {
        // ...
        uint8_t data[8] = {0x41,0x54,0x2B,0x56,0x45,0x52,0x0D,0x0A};
        uint8_t data_back[14] = {0x00};
        HAL_UART_Transmit(&huart2, data, 8, 100);
        HAL_UART_Receive(&huart2, data_back, 14, 100);
        if (data_back[1] == '+' || data_back[0] == '+'/* && data_back[1] == '+' && data_back[2] == 'V'*/) {
            HAL_Delay(100);
            n = 0;
        } else {
            n++;
        }
        HAL_Delay(100);
    }
}