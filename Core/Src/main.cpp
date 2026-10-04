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

    while (1) {
        // ...
        uint8_t data[6] = {0x48, 0x65, 0x6C, 0x6C, 0x6F, 0x21};
        HAL_UART_Transmit(&huart2, data, 6, 1000);
        HAL_UART_Receive(&huart2, data, 6, 10000);
        HAL_Delay(1000);
    }
}