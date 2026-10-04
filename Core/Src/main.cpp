#include "cpp_main.h"
#include "main.h"
#include "usbd_cdc_if.h"
#include <cstring>

extern USBD_HandleTypeDef hUsbDeviceFS;
extern UART_HandleTypeDef huart2;

static uint8_t* received_data = nullptr;
static uint16_t received_length = 0;
static volatile bool echo_pending = false;
static bool echo_sending = false;
static bool uart_forwarded = false;

static uint8_t uart_tx[CDC_DATA_FS_MAX_PACKET_SIZE];
static uint8_t uart_rx_byte;
static uint8_t uart_rx[256];
static volatile uint16_t uart_rx_length = 0;
static uint8_t usb_tx[sizeof(uart_rx)];

void usb_echo_reset(void) {
    echo_pending = false;
    echo_sending = false;
    uart_forwarded = false;
}

void usb_echo_receive(uint8_t* data, uint32_t length) {
    received_data = data;
    received_length = static_cast<uint16_t>(length);
    echo_pending = true;
    // Keep this USB packet until it has been echoed and copied to UART2.
}

extern "C" void USART2_IRQHandler(void) {
    HAL_UART_IRQHandler(&huart2);
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* uart) {
    if (uart != &huart2) {
        return;
    }

    // If USB stops reading and the buffer fills, discard new UART bytes.
    if (uart_rx_length < sizeof(uart_rx)) {
        uart_rx[uart_rx_length++] = uart_rx_byte;
    }
    HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
}

void cpp_main(void) {
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    while (1) {
        // Keep USB and UART callbacks from changing buffers mid-step.
        __disable_irq();

        // Start reception, or restart it after a UART error such as overrun.
        if (huart2.RxState == HAL_UART_STATE_READY) {
            HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
        }

        auto* cdc = static_cast<USBD_CDC_HandleTypeDef*>(hUsbDeviceFS.pClassData);
        if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc) {
            if (echo_pending) {
                if (!uart_forwarded && huart2.gState == HAL_UART_STATE_READY) {
                    // UART needs its own copy: USB may reconnect during transmission.
                    std::memcpy(uart_tx, received_data, received_length);
                    uart_forwarded = (received_length == 0 ||
                        HAL_UART_Transmit_IT(&huart2, uart_tx, received_length) == HAL_OK);
                }

                if (!echo_sending) {
                    echo_sending = (CDC_Transmit_FS(received_data, received_length) == USBD_OK);
                } else if (cdc->TxState == 0 && uart_forwarded) {
                    echo_pending = false;
                    echo_sending = false;
                    uart_forwarded = false;
                    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
                }
            }

            // Share USB output between the local echo and UART2 replies.
            if (!echo_pending && cdc->TxState == 0 && uart_rx_length > 0) {
                std::memcpy(usb_tx, uart_rx, uart_rx_length);
                if (CDC_Transmit_FS(usb_tx, uart_rx_length) == USBD_OK) {
                    uart_rx_length = 0;
                }
            }
        }

        __enable_irq();
    }
}
