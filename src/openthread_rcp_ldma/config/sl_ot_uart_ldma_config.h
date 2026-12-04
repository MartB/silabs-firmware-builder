/*
 * Configuration for ot_uart_ldma.c (OpenThread UART on series 2 USART + LDMA).
 *
 * Uses the same macro names as the iostream USART "vcom" instance so existing
 * firmware-builder manifests apply unchanged (tools/build_project.py patches the
 * #define lines below from the manifest's c_defines).
 */
#ifndef SL_OT_UART_LDMA_CONFIG_H
#define SL_OT_UART_LDMA_CONFIG_H

#ifndef uartFlowControlNone
#define uartFlowControlNone 0
#endif
#ifndef uartFlowControlSoftware
#define uartFlowControlSoftware 0xFFFF
#endif

// Baud rate
#define SL_IOSTREAM_USART_VCOM_BAUDRATE              460800

// usartNoParity / usartEvenParity / usartOddParity
#define SL_IOSTREAM_USART_VCOM_PARITY                usartNoParity

// usartStopbits1 / usartStopbits2 ...
#define SL_IOSTREAM_USART_VCOM_STOP_BITS             usartStopbits1

// uartFlowControlNone / usartHwFlowControlCtsAndRts / usartHwFlowControlCts / usartHwFlowControlRts.
// uartFlowControlSoftware is accepted but runs without flow control.
#define SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE     uartFlowControlNone

// RX ring size in bytes: power of two, each half at most 2048 (one LDMA descriptor).
#define SL_IOSTREAM_USART_VCOM_RX_BUFFER_SIZE        4096

#define SL_IOSTREAM_USART_VCOM_PERIPHERAL            USART0
#define SL_IOSTREAM_USART_VCOM_PERIPHERAL_NO         0

#define SL_IOSTREAM_USART_VCOM_TX_PORT               SL_GPIO_PORT_A
#define SL_IOSTREAM_USART_VCOM_TX_PIN                5

#define SL_IOSTREAM_USART_VCOM_RX_PORT               SL_GPIO_PORT_A
#define SL_IOSTREAM_USART_VCOM_RX_PIN                6

#define SL_IOSTREAM_USART_VCOM_CTS_PORT              0
#define SL_IOSTREAM_USART_VCOM_CTS_PIN               0

#define SL_IOSTREAM_USART_VCOM_RTS_PORT              0
#define SL_IOSTREAM_USART_VCOM_RTS_PIN               0

#endif // SL_OT_UART_LDMA_CONFIG_H
