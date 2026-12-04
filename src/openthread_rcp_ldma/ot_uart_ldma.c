/*
 * OpenThread UART platform for EFR32 series 2 USART on LDMA.
 *
 * Drop-in replacement for openthread/platform-abstraction/efr32/iostream_uart.c
 * together with the iostream USART driver.
 *
 * RX: the LDMA fills a ring buffer forever through two descriptors that link to
 *     each other. The channel is never paused or reprogrammed; the write position
 *     is read from LDMA CH[n].DST. Received bytes are handed to OpenThread
 *     straight from the ring (no copy).
 *     The iostream driver instead paused the RX channel on every read with
 *     interrupts enabled, which lets the 2-3 frame USART FIFO overflow at 460800
 *     whenever an ISR lands in that window.
 * TX: LDMA memory-to-peripheral transfers, completion from the DMA channel IRQ.
 *
 * Limits:
 *  - Bare metal only (no kernel, no power manager).
 *  - No software flow control (XON/XOFF).
 *  - CTS is supported, RTS is not: the RX DMA never stalls, so the USART would
 *    never deassert RTS. Boards that rely on RTS back-pressure should stay on
 *    the iostream driver.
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

#include <openthread-core-config.h>
#include <openthread-system.h>
#include <openthread/logging.h>
#include <openthread/platform/alarm-milli.h>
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

// Everything is derived from the peripheral number so register block, clock,
// pin route and DMA signals cannot disagree. SL_IOSTREAM_USART_VCOM_PERIPHERAL
// is only checked against it at runtime.
#define OTU_USART_NO SL_IOSTREAM_USART_VCOM_PERIPHERAL_NO
#define OTU_USART OTU_CAT3(USART, OTU_USART_NO, )
#define OTU_USART_CLOCK OTU_CAT3(cmuClock_, USART, OTU_USART_NO)
#define OTU_RX_SIGNAL OTU_CAT3(SL_HAL_LDMA_PERIPHERAL_SIGNAL_USART, OTU_USART_NO, _RXDATAV)
#define OTU_TX_SIGNAL OTU_CAT3(SL_HAL_LDMA_PERIPHERAL_SIGNAL_USART, OTU_USART_NO, _TXBL)

#define OTU_RX_RING_SIZE ((uint32_t)SL_IOSTREAM_USART_VCOM_RX_BUFFER_SIZE)
#define OTU_RX_MASK (OTU_RX_RING_SIZE - 1u)
#define OTU_RX_HALF (OTU_RX_RING_SIZE / 2u)
#define OTU_TX_MAX_CHUNK ((uint16_t)SL_HAL_LDMA_DESCRIPTOR_MAX_XFER_SIZE)

#define OTU_HDLC_FLAG 0x7E
#define OTU_LOG_INTERVAL_MS 1000u

#ifdef OPENTHREAD_CONFIG_EFR32_UART_TX_FLUSH_TIMEOUT_MS
#define OTU_FLUSH_TIMEOUT_MS OPENTHREAD_CONFIG_EFR32_UART_TX_FLUSH_TIMEOUT_MS
#else
#define OTU_FLUSH_TIMEOUT_MS 500u
#endif

_Static_assert((OTU_RX_RING_SIZE & OTU_RX_MASK) == 0u, "RX ring size must be a power of two");
_Static_assert(OTU_RX_RING_SIZE >= 1024u, "RX ring too small (min 1024 bytes)");
_Static_assert(OTU_RX_HALF <= SL_HAL_LDMA_DESCRIPTOR_MAX_XFER_SIZE, "RX ring half exceeds one LDMA descriptor");

_Static_assert(SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE != uartFlowControlSoftware,
               "ot_uart_ldma: XON/XOFF is not supported, use uartFlowControlNone or usartHwFlowControlCts");
_Static_assert((SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE != usartHwFlowControlRts) &&
                   (SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE != usartHwFlowControlCtsAndRts),
               "ot_uart_ldma: RTS gives no back-pressure with an always-running RX DMA; use the iostream driver");

static const USART_HwFlowControl_TypeDef sHwFlow =
    (USART_HwFlowControl_TypeDef)SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE;

static const sl_hal_ldma_transfer_config_t sRxCfg = SL_HAL_LDMA_TRANSFER_CFG_PERIPHERAL(OTU_RX_SIGNAL);
static const sl_hal_ldma_transfer_config_t sTxCfg = SL_HAL_LDMA_TRANSFER_CFG_PERIPHERAL(OTU_TX_SIGNAL);

static uint8_t                  sRxRing[OTU_RX_RING_SIZE] __attribute__((aligned(4)));
static sl_hal_ldma_descriptor_t sRxDesc[2];
static sl_hal_ldma_descriptor_t sTxDesc;

static uint8_t sRxChannel;
static uint8_t sTxChannel;
static bool    sRxChannelAllocated = false;
static bool    sTxChannelAllocated = false;
static bool    sEnabled            = false;

// RX position comes from the DMA destination register alone. The lap counter is
// only used for overrun detection; it may undercount if the LDMA IRQ is held off
// for longer than half a ring, which can only make detection late, never wrong.
static volatile uint32_t sRxHalvesDone;
static uint32_t          sRxReadIdx;   // 0 .. ring size - 1
static uint32_t          sRxReadTotal; // bytes consumed or skipped (wraps), same scale as sRxHalvesDone * half

static const uint8_t *sTxNext;
static uint16_t       sTxRemaining;
static volatile bool  sTxBusy = false;
static volatile bool  sTxDone = false;

static uint32_t sRxHwOverflows;
static uint32_t sRxFramingErrors;
static uint32_t sRxRingOverruns;
static bool     sRxLogPending = false;
static uint32_t sRxLastLogMs;

/* ------------------------------------------------------------------------- */
/* Diagnostics                                                               */

static void rxErrorLogTick(void)
{
    uint32_t now = otPlatAlarmMilliGetNow();

    // At most one log line per interval; every counter change is reported eventually.
    if (sRxLogPending && ((now - sRxLastLogMs) >= OTU_LOG_INTERVAL_MS))
    {
        sRxLogPending = false;
        sRxLastLogMs  = now;
        otLogCritPlat("UART RX errors: overflow %lu, framing %lu, ring overrun %lu", (unsigned long)sRxHwOverflows,
                      (unsigned long)sRxFramingErrors, (unsigned long)sRxRingOverruns);
    }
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
        sRxLogPending = true;
    }
}

/* ------------------------------------------------------------------------- */
/* DMA interrupt callbacks (DMA Manager dispatches from LDMA_IRQHandler,      */
/* after clearing the channel flag)                                          */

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
    // init_transfer clears CHDONE but not IF; a stale flag would signal completion early.
    sl_hal_ldma_clear_interrupts(LDMA0, 1UL << sTxChannel);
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

static uint32_t rxWriteIdx(void)
{
    // DST is ring + 0 .. ring + size (end of the second half before the reload).
    return (LDMA0->CH[sRxChannel].DST - (uint32_t)(uintptr_t)sRxRing) & OTU_RX_MASK;
}

// True only if the DMA has certainly overwritten unread data: completed halves
// alone are already more than a ring ahead of the reader.
static bool rxOverrun(void)
{
    return (int32_t)((sRxHalvesDone * OTU_RX_HALF) - sRxReadTotal) > (int32_t)OTU_RX_RING_SIZE;
}

// Skip to the current write position after an overrun and make the HDLC
// decoder drop whatever partial frame it holds.
static void rxResync(void)
{
    static const uint8_t flag = OTU_HDLC_FLAG;
    uint32_t             wr   = rxWriteIdx();

    sRxReadTotal += (wr - sRxReadIdx) & OTU_RX_MASK;
    sRxReadIdx = wr;
    while (rxOverrun())
    {
        sRxReadTotal += OTU_RX_RING_SIZE; // the reader was whole laps behind
    }

    sRxRingOverruns++;
    sRxLogPending = true;
    otPlatUartReceived(&flag, 1);
}

static bool rxPending(void)
{
    return sEnabled && (rxWriteIdx() != sRxReadIdx);
}

static void processReceive(void)
{
    uint32_t avail;

    if (rxOverrun())
    {
        rxResync();
        return;
    }

    avail = (rxWriteIdx() - sRxReadIdx) & OTU_RX_MASK;

    while (avail > 0u)
    {
        uint32_t len = OTU_RX_RING_SIZE - sRxReadIdx;

        if (len > avail)
        {
            len = avail;
        }

        otPlatUartReceived(&sRxRing[sRxReadIdx], (uint16_t)len);
        sRxReadIdx = (sRxReadIdx + len) & OTU_RX_MASK;
        sRxReadTotal += len;
        avail -= len;
    }

    // The DMA may have lapped the reader while OpenThread was decoding; the
    // bytes passed above could then have been overwritten underneath it.
    if (rxOverrun())
    {
        rxResync();
        return;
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

    if (sHwFlow == usartHwFlowControlCts)
    {
        GPIO_PinModeSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_CTS_PORT, SL_IOSTREAM_USART_VCOM_CTS_PIN,
                        gpioModeInputPull, 0);
        GPIO->USARTROUTE_SET[OTU_USART_NO].CTSROUTE =
            ((uint32_t)SL_IOSTREAM_USART_VCOM_CTS_PORT << _GPIO_USART_CTSROUTE_PORT_SHIFT) |
            ((uint32_t)SL_IOSTREAM_USART_VCOM_CTS_PIN << _GPIO_USART_CTSROUTE_PIN_SHIFT);
        OTU_USART->CTRLX_SET = USART_CTRLX_CTSEN;
    }

    OTU_USART->CMD = USART_CMD_CLEARRX | USART_CMD_CLEARTX;
    USART_IntClear(OTU_USART, _USART_IF_MASK);
}

static void dmaRelease(void)
{
    if (sRxChannelAllocated)
    {
        sl_hal_ldma_stop_transfer(LDMA0, sRxChannel);
        (void)sl_dma_manager_free_channel(NULL, sRxChannel);
        sRxChannelAllocated = false;
    }
    if (sTxChannelAllocated)
    {
        sl_hal_ldma_stop_transfer(LDMA0, sTxChannel);
        (void)sl_dma_manager_free_channel(NULL, sTxChannel);
        sTxChannelAllocated = false;
    }
}

static otError dmaInit(void)
{
    otError error = OT_ERROR_FAILED;

    // NULL = default handle, set up by dma_manager_init (LDMA clocks, IRQ, enable).
    otEXPECT(sl_dma_manager_allocate_channel(NULL, &sRxChannel) == SL_STATUS_OK);
    sRxChannelAllocated = true;
    otEXPECT(sl_dma_manager_allocate_channel(NULL, &sTxChannel) == SL_STATUS_OK);
    sTxChannelAllocated = true;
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
    sRxReadIdx    = 0;
    sRxReadTotal  = 0;

    sl_hal_ldma_init_transfer(LDMA0, sRxChannel, &sRxCfg, &sRxDesc[0]);
    sl_hal_ldma_clear_interrupts(LDMA0, 1UL << sRxChannel);
    sl_hal_ldma_clear_interrupts(LDMA0, 1UL << sTxChannel);
    sl_hal_ldma_enable_interrupts(LDMA0, 1UL << sRxChannel);
    sl_hal_ldma_start_transfer(LDMA0, sRxChannel);

    error = OT_ERROR_NONE;

exit:
    if (error != OT_ERROR_NONE)
    {
        dmaRelease();
    }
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
    rxErrorLogTick();

exit:
    return;
}

/* ------------------------------------------------------------------------- */
/* OpenThread UART platform API                                              */

otError otPlatUartEnable(void)
{
    otError error = OT_ERROR_NONE;

    otEXPECT(!sEnabled);
    otEXPECT_ACTION(SL_IOSTREAM_USART_VCOM_PERIPHERAL == OTU_USART, error = OT_ERROR_INVALID_ARGS);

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

    (void)otPlatUartFlush();
    USART_Enable(OTU_USART, usartDisable);
    dmaRelease();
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
    otError  error = OT_ERROR_NONE;
    uint32_t start = otPlatAlarmMilliGetNow();

    otEXPECT_ACTION(sEnabled, error = OT_ERROR_INVALID_STATE);

    // DMA has handed every byte to the USART ...
    while (sTxBusy && ((otPlatAlarmMilliGetNow() - start) < OTU_FLUSH_TIMEOUT_MS))
    {
    }
    otEXPECT_ACTION(!sTxBusy, error = OT_ERROR_FAILED);

    // ... and the shift register is empty.
    while (!(OTU_USART->STATUS & USART_STATUS_TXIDLE) && ((otPlatAlarmMilliGetNow() - start) < OTU_FLUSH_TIMEOUT_MS))
    {
    }

    // Same contract as the iostream glue: a flush completes the pending send.
    if (sTxDone)
    {
        sTxDone = false;
        otPlatUartSendDone();
    }

exit:
    return error;
}

OT_TOOL_WEAK void otPlatUartReceived(const uint8_t *aBuf, uint16_t aBufLength)
{
    OT_UNUSED_VARIABLE(aBuf);
    OT_UNUSED_VARIABLE(aBufLength);
}

OT_TOOL_WEAK void otPlatUartSendDone(void)
{
}
