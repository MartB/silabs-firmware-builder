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

// uartFlowControlNone / usartHwFlowControlCtsAndRts / usartHwFlowControlCts / usartHwFlowControlRts /
// uartFlowControlSoftware (XON/XOFF; only for hosts that strip XON/XOFF themselves, e.g. Linux
// termios IXON | IXOFF. OTBR does not, see ot_uart_ldma.c).
// RTS is driven by the driver as a GPIO from the RX ring fill level, CTS by the USART.
#define SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE     uartFlowControlNone

// RX ring size in bytes: power of two. Each ring segment (half of it without RTS / XON/XOFF,
// otherwise 1/SL_OT_UART_LDMA_RX_SEGMENTS) is one LDMA descriptor, at most 2048 bytes.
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

// RX flow control, used with RTS and XON/XOFF only.
//
// Number of ring segments (power of two, 2 .. 16). The "stop" decision is made in the LDMA
// interrupt at the end of each segment, so up to one segment is received before it takes effect.
#ifndef SL_OT_UART_LDMA_RX_SEGMENTS
#define SL_OT_UART_LDMA_RX_SEGMENTS                  8
#endif

// High watermark: deassert RTS / send XOFF when less than this many bytes are free in the ring.
// At least two segments. The peer may send (this - one segment) more bytes before data is lost;
// with the defaults and a 4096 byte ring: stop below 1536 free, 1024 bytes of room for a
// USB-serial bridge that keeps sending for a while.
#ifndef SL_OT_UART_LDMA_RX_FLOW_STOP_FREE
#define SL_OT_UART_LDMA_RX_FLOW_STOP_FREE            ((SL_IOSTREAM_USART_VCOM_RX_BUFFER_SIZE * 3) / 8)
#endif

// Low watermark: assert RTS / send XON again when fewer than this many bytes are unread.
#ifndef SL_OT_UART_LDMA_RX_FLOW_RESUME_FILL
#define SL_OT_UART_LDMA_RX_FLOW_RESUME_FILL          (SL_IOSTREAM_USART_VCOM_RX_BUFFER_SIZE / 4)
#endif

// XON/XOFF only: TX paused by an XOFF from the peer continues on its own after this many
// milliseconds without an XON (lost XON, or a noise byte that looked like XOFF). 0 = wait for the
// XON forever. Checked by the main loop, counted and logged.
#ifndef SL_OT_UART_LDMA_XOFF_TIMEOUT_MS
#define SL_OT_UART_LDMA_XOFF_TIMEOUT_MS              1000
#endif

#endif // SL_OT_UART_LDMA_CONFIG_H
