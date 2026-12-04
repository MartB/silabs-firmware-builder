/*
 * OpenThread UART platform for EFR32 series 2 USART on LDMA.
 *
 * Drop-in replacement for openthread/platform-abstraction/efr32/iostream_uart.c
 * together with the iostream USART driver.
 *
 * RX: the LDMA fills a ring buffer forever through two descriptors that link to
 *     each other. The channel is never paused or reprogrammed; the write position
 *     is read from LDMA CH[n].DST and a per-half completion interrupt counts laps.
 *     Received bytes are handed to OpenThread straight from the ring (no copy).
 *     The iostream driver instead paused the RX channel on every read with
 *     interrupts enabled, which lets the 2-3 frame USART FIFO overflow at 460800
 *     whenever an ISR lands in that window.
 * TX: LDMA memory-to-peripheral transfers, completion from the DMA channel IRQ.
 *
 * Bare metal only (no kernel, no power manager). Software flow control is not
 * implemented; hardware flow control (CTS/RTS) is supported.
 *
 * Background: https://github.com/SiliconLabs/simplicity_sdk/issues/76
 *
 * The USART pin/clock setup follows Silicon Labs' sl_iostream_usart.c
 * (Copyright Silicon Laboratories Inc., SPDX-License-Identifier: Zlib).
 * The OpenThread platform API it implements is BSD-3-Clause (OpenThread).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sl_component_catalog.h"

#include "em_cmu.h"
#include "em_device.h"
#include "em_gpio.h"
#include "em_usart.h"
#include "sl_core.h"
#include "sl_dma_manager.h"
#include "sl_gpio.h"
#include "sl_hal_ldma.h"
#include "sl_status.h"

#include <openthread-system.h>
#include <openthread/logging.h>
#include "utils/code_utils.h"
#include "utils/uart.h"

#include "uart.h"

#include "sl_ot_uart_ldma_config.h"

#if defined(SL_CATALOG_KERNEL_PRESENT) || defined(SL_CATALOG_POWER_MANAGER_PRESENT)
#error "ot_uart_ldma: kernel / power manager builds are not supported"
#endif

#if !defined(_SILICON_LABS_32B_SERIES_2) || !defined(GPIO_USART_ROUTEEN_TXPEN)
#error "ot_uart_ldma: only series 2 USART is supported"
#endif

#define OTU_CAT3_(a, b, c) a##b##c
#define OTU_CAT3(a, b, c) OTU_CAT3_(a, b, c)

#define OTU_USART SL_IOSTREAM_USART_VCOM_PERIPHERAL
#define OTU_USART_NO SL_IOSTREAM_USART_VCOM_PERIPHERAL_NO
#define OTU_USART_CLOCK OTU_CAT3(cmuClock_, USART, OTU_USART_NO)
#define OTU_RX_SIGNAL OTU_CAT3(SL_HAL_LDMA_PERIPHERAL_SIGNAL_USART, OTU_USART_NO, _RXDATAV)
#define OTU_TX_SIGNAL OTU_CAT3(SL_HAL_LDMA_PERIPHERAL_SIGNAL_USART, OTU_USART_NO, _TXBL)

#define OTU_RX_RING_SIZE ((uint32_t)SL_IOSTREAM_USART_VCOM_RX_BUFFER_SIZE)
#define OTU_RX_HALF (OTU_RX_RING_SIZE / 2u)
#define OTU_TX_MAX_CHUNK ((uint16_t)SL_HAL_LDMA_DESCRIPTOR_MAX_XFER_SIZE)

// Power of two so the 32-bit byte counters stay consistent with ring offsets when they wrap.
_Static_assert((OTU_RX_RING_SIZE & (OTU_RX_RING_SIZE - 1u)) == 0u, "RX ring size must be a power of two");
_Static_assert(OTU_RX_RING_SIZE >= 128u, "RX ring too small");
_Static_assert(OTU_RX_HALF <= SL_HAL_LDMA_DESCRIPTOR_MAX_XFER_SIZE, "RX ring half exceeds one LDMA descriptor");

// Software flow control (XON/XOFF) is not implemented; such configs run without flow control.
// Plain C on purpose: the usartHwFlowControl* values are enums, not macros.
static const USART_HwFlowControl_TypeDef sHwFlow =
    (SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE != uartFlowControlSoftware)
        ? (USART_HwFlowControl_TypeDef)SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE
        : usartHwFlowControlNone;

static const sl_hal_ldma_transfer_config_t sRxCfg = SL_HAL_LDMA_TRANSFER_CFG_PERIPHERAL(OTU_RX_SIGNAL);
static const sl_hal_ldma_transfer_config_t sTxCfg = SL_HAL_LDMA_TRANSFER_CFG_PERIPHERAL(OTU_TX_SIGNAL);

static uint8_t                  sRxRing[OTU_RX_RING_SIZE] __attribute__((aligned(4)));
static sl_hal_ldma_descriptor_t sRxDesc[2];
static sl_hal_ldma_descriptor_t sTxDesc;

static uint8_t sRxChannel;
static uint8_t sTxChannel;
static bool    sEnabled = false;

static volatile uint32_t sRxHalvesDone; // completed ring halves, from the LDMA IRQ
static uint32_t          sRxReadTotal;  // bytes handed to OpenThread (wraps)

static const uint8_t *sTxNext;
static uint16_t       sTxRemaining;
static volatile bool  sTxBusy = false;
static volatile bool  sTxDone = false;

static uint32_t sRxHwOverflows;
static uint32_t sRxFramingErrors;
static uint32_t sRxRingOverruns;

/* ------------------------------------------------------------------------- */
/* Diagnostics                                                               */

static void logRxErrors(void)
{
    otLogCritPlat("UART RX errors: overflow %lu, framing %lu, ring overrun %lu", (unsigned long)sRxHwOverflows,
                  (unsigned long)sRxFramingErrors, (unsigned long)sRxRingOverruns);
}

static void checkRxErrors(void)
{
    uint32_t flags = OTU_USART->IF & (USART_IF_RXOF | USART_IF_FERR);

    if (flags != 0u)
    {
        OTU_USART->IF_CLR = flags;
        if (flags & USART_IF_RXOF)
        {
            sRxHwOverflows++;
        }
        if (flags & USART_IF_FERR)
        {
            sRxFramingErrors++;
        }
        logRxErrors();
    }
}

/* ------------------------------------------------------------------------- */
/* DMA interrupt callbacks (DMA Manager dispatches from LDMA_IRQHandler)      */

static void rxDmaIrq(void)
{
    sRxHalvesDone++;
    otSysEventSignalPending();
}

static void startTxChunk(void)
{
    uint16_t len = (sTxRemaining > OTU_TX_MAX_CHUNK) ? OTU_TX_MAX_CHUNK : sTxRemaining;

    sTxDesc = (sl_hal_ldma_descriptor_t)SL_HAL_LDMA_DESCRIPTOR_SINGLE_M2P(SL_HAL_LDMA_CTRL_SIZE_BYTE, sTxNext,
                                                                          &OTU_USART->TXDATA, len);
    sTxNext += len;
    sTxRemaining -= len;

    sl_hal_ldma_init_transfer(LDMA0, sTxChannel, &sTxCfg, &sTxDesc);
    sl_hal_ldma_enable_interrupts(LDMA0, 1UL << sTxChannel);
    sl_hal_ldma_start_transfer(LDMA0, sTxChannel);
}

static void txDmaIrq(void)
{
    if (sTxRemaining > 0u)
    {
        startTxChunk();
        return;
    }

    sTxBusy = false;
    sTxDone = true;
    otSysEventSignalPending();
}

/* ------------------------------------------------------------------------- */
/* RX ring                                                                   */

// Total bytes the LDMA has written into the ring (wraps at 2^32).
static uint32_t rxWriteTotal(void)
{
    uint32_t halves;
    uint32_t dst;
    uint32_t idx;

    do
    {
        halves = sRxHalvesDone;
        dst    = LDMA0->CH[sRxChannel].DST;
    } while (halves != sRxHalvesDone);

    __DMB();

    idx = dst - (uint32_t)(uintptr_t)sRxRing; // 0 .. ring size
    if (idx >= OTU_RX_RING_SIZE)
    {
        idx = 0u; // end of the second half, before the descriptor reload
    }

    // The half being filled must match the lap count. If not, the done IRQ for
    // the half that just finished has not run yet.
    if ((idx / OTU_RX_HALF) != (halves & 1u))
    {
        halves++;
    }

    return (halves * OTU_RX_HALF) + (idx % OTU_RX_HALF);
}

static bool rxPending(void)
{
    return sEnabled && (rxWriteTotal() != sRxReadTotal);
}

static void processReceive(void)
{
    uint32_t start = sRxReadTotal;
    uint32_t avail = rxWriteTotal() - start;

    if (avail == 0u)
    {
        return;
    }

    if (avail > OTU_RX_RING_SIZE)
    {
        // More than a full ring behind: the oldest bytes are gone. Drop the
        // backlog; the HDLC decoder resynchronises on the next flag.
        sRxRingOverruns++;
        sRxReadTotal += avail;
        logRxErrors();
        return;
    }

    while (avail > 0u)
    {
        uint32_t offset = sRxReadTotal % OTU_RX_RING_SIZE;
        uint32_t len    = OTU_RX_RING_SIZE - offset;

        if (len > avail)
        {
            len = avail;
        }

        otPlatUartReceived(&sRxRing[offset], (uint16_t)len);
        sRxReadTotal += len;
        avail -= len;
    }

    // If the DMA lapped the start position while OpenThread was decoding, some
    // of the bytes passed above may have been overwritten underneath it.
    if ((rxWriteTotal() - start) > OTU_RX_RING_SIZE)
    {
        sRxRingOverruns++;
        logRxErrors();
    }

    otSysEventSignalPending();
}

/* ------------------------------------------------------------------------- */
/* TX                                                                        */

static void processTransmit(void)
{
    if (sTxDone)
    {
        sTxDone = false;
        otPlatUartSendDone();
    }
}

/* ------------------------------------------------------------------------- */
/* Hardware setup                                                            */

static void usartInit(void)
{
    USART_InitAsync_TypeDef init = USART_INITASYNC_DEFAULT;

    CMU_ClockEnable(cmuClock_GPIO, true);
    GPIO_PinModeSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_TX_PORT, SL_IOSTREAM_USART_VCOM_TX_PIN, gpioModePushPull,
                    1);
    GPIO_PinModeSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RX_PORT, SL_IOSTREAM_USART_VCOM_RX_PIN, gpioModeInputPull,
                    1);

    CMU_ClockEnable(OTU_USART_CLOCK, true);

    init.enable        = usartDisable;
    init.baudrate      = SL_IOSTREAM_USART_VCOM_BAUDRATE;
    init.parity        = SL_IOSTREAM_USART_VCOM_PARITY;
    init.stopbits      = SL_IOSTREAM_USART_VCOM_STOP_BITS;
    init.hwFlowControl = sHwFlow;
    USART_InitAsync(OTU_USART, &init);

    GPIO->USARTROUTE[OTU_USART_NO].ROUTEEN = GPIO_USART_ROUTEEN_TXPEN | GPIO_USART_ROUTEEN_RXPEN;
    GPIO->USARTROUTE[OTU_USART_NO].TXROUTE =
        ((uint32_t)SL_IOSTREAM_USART_VCOM_TX_PORT << _GPIO_USART_TXROUTE_PORT_SHIFT) |
        ((uint32_t)SL_IOSTREAM_USART_VCOM_TX_PIN << _GPIO_USART_TXROUTE_PIN_SHIFT);
    GPIO->USARTROUTE[OTU_USART_NO].RXROUTE =
        ((uint32_t)SL_IOSTREAM_USART_VCOM_RX_PORT << _GPIO_USART_RXROUTE_PORT_SHIFT) |
        ((uint32_t)SL_IOSTREAM_USART_VCOM_RX_PIN << _GPIO_USART_RXROUTE_PIN_SHIFT);

    if ((sHwFlow == usartHwFlowControlCts) || (sHwFlow == usartHwFlowControlCtsAndRts))
    {
        GPIO_PinModeSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_CTS_PORT, SL_IOSTREAM_USART_VCOM_CTS_PIN,
                        gpioModeInputPull, 0);
        GPIO->USARTROUTE_SET[OTU_USART_NO].CTSROUTE =
            ((uint32_t)SL_IOSTREAM_USART_VCOM_CTS_PORT << _GPIO_USART_CTSROUTE_PORT_SHIFT) |
            ((uint32_t)SL_IOSTREAM_USART_VCOM_CTS_PIN << _GPIO_USART_CTSROUTE_PIN_SHIFT);
        OTU_USART->CTRLX_SET = USART_CTRLX_CTSEN;
    }
    if ((sHwFlow == usartHwFlowControlRts) || (sHwFlow == usartHwFlowControlCtsAndRts))
    {
        GPIO_PinModeSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN,
                        gpioModePushPull, 0);
        GPIO->USARTROUTE_SET[OTU_USART_NO].ROUTEEN = GPIO_USART_ROUTEEN_RTSPEN;
        GPIO->USARTROUTE_SET[OTU_USART_NO].RTSROUTE =
            ((uint32_t)SL_IOSTREAM_USART_VCOM_RTS_PORT << _GPIO_USART_RTSROUTE_PORT_SHIFT) |
            ((uint32_t)SL_IOSTREAM_USART_VCOM_RTS_PIN << _GPIO_USART_RTSROUTE_PIN_SHIFT);
    }

    OTU_USART->CMD = USART_CMD_CLEARRX | USART_CMD_CLEARTX;
    USART_IntClear(OTU_USART, _USART_IF_MASK);
}

static otError dmaInit(void)
{
    otError error = OT_ERROR_FAILED;

    // NULL = default handle, set up by dma_manager_init (LDMA clocks, IRQ, enable).
    otEXPECT(sl_dma_manager_allocate_channel(NULL, &sRxChannel) == SL_STATUS_OK);
    otEXPECT(sl_dma_manager_allocate_channel(NULL, &sTxChannel) == SL_STATUS_OK);
    otEXPECT(sl_dma_manager_register_channel_irq_callback(NULL, sRxChannel, rxDmaIrq) == SL_STATUS_OK);
    otEXPECT(sl_dma_manager_register_channel_irq_callback(NULL, sTxChannel, txDmaIrq) == SL_STATUS_OK);

    for (uint32_t i = 0; i < 2u; i++)
    {
        sRxDesc[i] = (sl_hal_ldma_descriptor_t)SL_HAL_LDMA_DESCRIPTOR_LINKABS_P2M(
            SL_HAL_LDMA_CTRL_SIZE_BYTE, &OTU_USART->RXDATA, &sRxRing[i * OTU_RX_HALF], OTU_RX_HALF);
        sRxDesc[i].xfer.done_ifs  = 1;
        sRxDesc[i].xfer.link_addr = SL_HAL_LDMA_DESCRIPTOR_LINKABS_ADDR_TO_LINKADDR(&sRxDesc[i ^ 1u]);
    }

    sRxHalvesDone = 0;
    sRxReadTotal  = 0;

    sl_hal_ldma_init_transfer(LDMA0, sRxChannel, &sRxCfg, &sRxDesc[0]);
    sl_hal_ldma_enable_interrupts(LDMA0, 1UL << sRxChannel);
    sl_hal_ldma_start_transfer(LDMA0, sRxChannel);

    error = OT_ERROR_NONE;

exit:
    return error;
}

/* ------------------------------------------------------------------------- */
/* EFR32 platform hooks                                                      */

void efr32UartInit(void)
{
}

bool efr32UartIsDataReady(void)
{
    return sTxDone || rxPending();
}

void efr32UartProcess(void)
{
    otEXPECT(sEnabled);

    checkRxErrors();
    processReceive();
    processTransmit();

exit:
    return;
}

/* ------------------------------------------------------------------------- */
/* OpenThread UART platform API                                              */

otError otPlatUartEnable(void)
{
    otError error = OT_ERROR_NONE;

    otEXPECT(!sEnabled);

    usartInit();
    error = dmaInit();
    otEXPECT(error == OT_ERROR_NONE);
    USART_Enable(OTU_USART, usartEnable);
    sEnabled = true;

exit:
    return error;
}

otError otPlatUartDisable(void)
{
    otEXPECT(sEnabled);

    USART_Enable(OTU_USART, usartDisable);
    sl_hal_ldma_stop_transfer(LDMA0, sRxChannel);
    sl_hal_ldma_stop_transfer(LDMA0, sTxChannel);
    (void)sl_dma_manager_free_channel(NULL, sRxChannel);
    (void)sl_dma_manager_free_channel(NULL, sTxChannel);
    sTxBusy      = false;
    sTxDone      = false;
    sTxRemaining = 0;
    sEnabled     = false;

exit:
    return OT_ERROR_NONE;
}

otError otPlatUartSend(const uint8_t *aBuf, uint16_t aBufLength)
{
    otError error = OT_ERROR_NONE;

    otEXPECT_ACTION(sEnabled, error = OT_ERROR_INVALID_STATE);
    otEXPECT_ACTION(aBuf != NULL && aBufLength > 0u, error = OT_ERROR_INVALID_ARGS);
    otEXPECT_ACTION(!sTxBusy, error = OT_ERROR_BUSY);

    sTxNext      = aBuf;
    sTxRemaining = aBufLength;
    sTxBusy      = true;
    startTxChunk();

exit:
    return error;
}

otError otPlatUartFlush(void)
{
    // Wait for the DMA to hand the last byte to the USART, then for the shift
    // register to drain. Bounded so a stuck peripheral cannot hang the stack.
    for (uint32_t i = 0; sTxBusy && i < 2000000u; i++)
    {
    }
    for (uint32_t i = 0; !(OTU_USART->STATUS & USART_STATUS_TXC) && i < 200000u; i++)
    {
    }

    return sTxBusy ? OT_ERROR_FAILED : OT_ERROR_NONE;
}

OT_TOOL_WEAK void otPlatUartReceived(const uint8_t *aBuf, uint16_t aBufLength)
{
    OT_UNUSED_VARIABLE(aBuf);
    OT_UNUSED_VARIABLE(aBufLength);
}

OT_TOOL_WEAK void otPlatUartSendDone(void)
{
}
