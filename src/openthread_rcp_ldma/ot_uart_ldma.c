/*
 * OpenThread UART platform for EFR32 series 2 USART on LDMA.
 *
 * Drop-in replacement for openthread/platform-abstraction/efr32/iostream_uart.c
 * together with the iostream USART driver.
 *
 * RX: the LDMA fills a ring buffer forever through a loop of linked descriptors
 *     (two without RX flow control, SL_OT_UART_LDMA_RX_SEGMENTS with it). The
 *     channel is never paused or reprogrammed; the write position is read from
 *     LDMA CH[n].DST. Received bytes are handed to OpenThread straight from the
 *     ring (no copy).
 *     The iostream driver instead paused the RX channel on every read with
 *     interrupts enabled, which lets the 2-3 frame USART FIFO overflow at 460800
 *     whenever an ISR lands in that window.
 * TX: LDMA memory-to-peripheral transfers, completion from the DMA channel IRQ.
 *
 * Flow control (SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE):
 *  - CTS (usartHwFlowControlCts, ...CtsAndRts): USART hardware.
 *  - RTS (usartHwFlowControlRts, ...CtsAndRts): driven by this driver as a plain
 *    GPIO, active low. The USART's own RTS only watches its 2 frame RX buffer,
 *    which the always-running DMA keeps empty, so it would never deassert. RTS
 *    goes high when the free space in the ring drops below
 *    SL_OT_UART_LDMA_RX_FLOW_STOP_FREE and low again once the fill is below
 *    SL_OT_UART_LDMA_RX_FLOW_RESUME_FILL.
 *  - XON/XOFF (uartFlowControlSoftware): XOFF/XON are sent at the same two
 *    watermarks, inserted into the running TX stream. Every raw 0x11/0x13 that
 *    is received is flow control (OpenThread's HDLC encoder escapes both values
 *    in data): it is removed from the stream and pauses/resumes TX, the last
 *    one wins.
 *    The host has to do the same, i.e. act on and strip XON/XOFF before its
 *    HDLC decoder sees them (Linux termios IXON | IXOFF). OpenThread's decoder
 *    does not drop raw 0x11/0x13, and OTBR / the POSIX spinel HDLC interface do
 *    not set IXON/IXOFF today, so this mode is only for hosts that do. An XON
 *    is sent when the UART is enabled, in case the host still holds an XOFF
 *    from before a reset.
 *  The "stop" decision runs in the LDMA interrupt at the end of every ring
 *  segment, so it also works while the main loop is stalled; "resume" runs in
 *  the main loop after data has been consumed. Received XON/XOFF are only acted
 *  on in the main loop.
 *
 * Limits:
 *  - Bare metal only (no kernel, no power manager).
 *  - XON/XOFF: a lost XON (line error, ring overrun) would leave TX paused; a
 *    ring overrun is therefore treated as XON, anything else needs the host to
 *    send another XON or reset the RCP.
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
#define OTU_TX_MAX_CHUNK ((uint16_t)SL_HAL_LDMA_DESCRIPTOR_MAX_XFER_SIZE)

// Flow control selection. The USART_HwFlowControl_TypeDef values are enum
// constants, so these cannot be used in #if; they are constant expressions and
// every branch on them is resolved at compile time.
#define OTU_FLOW_TYPE SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE
#define OTU_FLOW_CTS ((OTU_FLOW_TYPE == usartHwFlowControlCts) || (OTU_FLOW_TYPE == usartHwFlowControlCtsAndRts))
#define OTU_FLOW_RTS ((OTU_FLOW_TYPE == usartHwFlowControlRts) || (OTU_FLOW_TYPE == usartHwFlowControlCtsAndRts))
#define OTU_FLOW_XONXOFF (OTU_FLOW_TYPE == uartFlowControlSoftware)
#define OTU_RX_FLOW (OTU_FLOW_RTS || OTU_FLOW_XONXOFF)

// The ring is one loop of equally sized descriptors with a done interrupt each.
// Without RX flow control two are enough (overrun detection only). With it the
// interrupt also makes the "stop" decision, which must not lag far behind the
// fill level.
#define OTU_RX_SEGS (OTU_RX_FLOW ? (uint32_t)SL_OT_UART_LDMA_RX_SEGMENTS : 2u)
#define OTU_RX_SEG_SIZE (OTU_RX_RING_SIZE / OTU_RX_SEGS)

// Stop the peer above this fill level, let it continue below the other one.
#define OTU_RX_STOP_FILL (OTU_RX_RING_SIZE - (uint32_t)SL_OT_UART_LDMA_RX_FLOW_STOP_FREE)
#define OTU_RX_RESUME_FILL ((uint32_t)SL_OT_UART_LDMA_RX_FLOW_RESUME_FILL)

#define OTU_XON 0x11u
#define OTU_XOFF 0x13u
#define OTU_IS_XON_XOFF(aByte) (((aByte) | 0x02u) == OTU_XOFF)

// Upper bound for waiting on room in the USART TX buffer before a flow control
// byte is written. Room appears within one frame time unless the transmitter
// is blocked. One pass of the wait loop takes roughly 75 .. 200 ns (80 .. 38.4
// MHz core clock), so this is at least 3 and at most about 8 frame times.
#define OTU_TXBL_SPIN_MAX ((400000000u / (uint32_t)SL_IOSTREAM_USART_VCOM_BAUDRATE) + 16u)
// A DMA request accepted just before the channel request was disabled is done
// within a few clock cycles.
#define OTU_DMA_BUSY_SPIN_MAX 16u

#define OTU_HDLC_FLAG 0x7E
#define OTU_LOG_INTERVAL_MS 1000u

#ifdef OPENTHREAD_CONFIG_EFR32_UART_TX_FLUSH_TIMEOUT_MS
#define OTU_FLUSH_TIMEOUT_MS OPENTHREAD_CONFIG_EFR32_UART_TX_FLUSH_TIMEOUT_MS
#else
#define OTU_FLUSH_TIMEOUT_MS 500u
#endif

_Static_assert((OTU_RX_RING_SIZE & OTU_RX_MASK) == 0u, "RX ring size must be a power of two");
_Static_assert(OTU_RX_RING_SIZE >= 1024u, "RX ring too small (min 1024 bytes)");
_Static_assert((OTU_RX_SEGS >= 2u) && (OTU_RX_SEGS <= 16u) && ((OTU_RX_SEGS & (OTU_RX_SEGS - 1u)) == 0u),
               "RX segment count must be a power of two, 2 .. 16");
_Static_assert(OTU_RX_SEG_SIZE <= SL_HAL_LDMA_DESCRIPTOR_MAX_XFER_SIZE, "RX ring segment exceeds one LDMA descriptor");

// The stop decision is made once per segment: up to one segment arrives before
// it is taken, and the peer needs room for what it still sends afterwards.
_Static_assert(!OTU_RX_FLOW || (((uint32_t)SL_OT_UART_LDMA_RX_FLOW_STOP_FREE >= (2u * OTU_RX_SEG_SIZE)) &&
                                ((uint32_t)SL_OT_UART_LDMA_RX_FLOW_STOP_FREE < OTU_RX_RING_SIZE)),
               "SL_OT_UART_LDMA_RX_FLOW_STOP_FREE must be at least two RX segments and less than the ring");
_Static_assert(!OTU_RX_FLOW || ((OTU_RX_RESUME_FILL >= 1u) && (OTU_RX_RESUME_FILL <= OTU_RX_STOP_FILL)),
               "SL_OT_UART_LDMA_RX_FLOW_RESUME_FILL must be 1 .. ring size - SL_OT_UART_LDMA_RX_FLOW_STOP_FREE");

// What the USART itself handles: CTS. RTS is a GPIO (see header comment) and
// must not reach USART_InitAsync, which would route the pin to the USART.
static const USART_HwFlowControl_TypeDef sHwFlow = OTU_FLOW_CTS ? usartHwFlowControlCts : usartHwFlowControlNone;

static const sl_hal_ldma_transfer_config_t sRxCfg = SL_HAL_LDMA_TRANSFER_CFG_PERIPHERAL(OTU_RX_SIGNAL);
static const sl_hal_ldma_transfer_config_t sTxCfg = SL_HAL_LDMA_TRANSFER_CFG_PERIPHERAL(OTU_TX_SIGNAL);

static uint8_t                  sRxRing[OTU_RX_RING_SIZE] __attribute__((aligned(4)));
static sl_hal_ldma_descriptor_t sRxDesc[OTU_RX_SEGS];
static sl_hal_ldma_descriptor_t sTxDesc;

static uint8_t sRxChannel;
static uint8_t sTxChannel;
static bool    sRxChannelAllocated = false;
static bool    sTxChannelAllocated = false;
static bool    sEnabled            = false;

// RX position comes from the DMA destination register alone. The segment counter
// is only used for overrun detection; it may undercount if the LDMA IRQ is held
// off for longer than one segment, which can only make detection late, never wrong.
// sRxReadIdx is written by the main loop only and read by the LDMA interrupt
// (flow control); a single aligned word, so no lock is needed.
static volatile uint32_t sRxSegsDone;
static volatile uint32_t sRxReadIdx;   // 0 .. ring size - 1
static uint32_t          sRxReadTotal; // bytes consumed or skipped (wraps), same scale as sRxSegsDone * segment

// RX flow control state: true while the peer is told to stop (RTS high / XOFF
// sent). Set by the LDMA interrupt, cleared by the main loop with interrupts off.
static volatile bool sRxFlowStopped = false;
// XON/XOFF: the peer sent XOFF, the TX DMA request is disabled. Main loop only;
// the interrupt reads it to leave the request disabled after sending XOFF.
static volatile bool sTxPeerXoff = false;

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
/* RX ring position                                                          */

static uint32_t rxWriteIdx(void)
{
    // DST is ring + 0 .. ring + size (end of the last segment before the reload).
    return (LDMA0->CH[sRxChannel].DST - (uint32_t)(uintptr_t)sRxRing) & OTU_RX_MASK;
}

// Bytes between reader and writer. Bytes handed to OpenThread but not yet
// acknowledged by advancing sRxReadIdx still count, they are decoded in place.
// Usable from the LDMA interrupt.
static uint32_t rxFill(void)
{
    return (rxWriteIdx() - sRxReadIdx) & OTU_RX_MASK;
}

/* ------------------------------------------------------------------------- */
/* Flow control (compiled out unless RTS or XON/XOFF is configured)          */

// Stop the TX DMA from feeding the USART without losing its transfer, then wait
// (bounded) until the USART can take a byte. The request is level triggered
// (TXBL), so the transfer continues where it was once the request is enabled
// again.
static void txHold(void)
{
    uint32_t mask = 1UL << sTxChannel;
    uint32_t spin;

    LDMA0->REQDIS_SET = mask;

    // Let a transfer that was already under way land in TXDATA first. Should one
    // still slip past this, the 2 frame TX buffer takes both bytes.
    for (spin = OTU_DMA_BUSY_SPIN_MAX; (spin > 0u) && ((LDMA0->CHBUSY & mask) != 0u); spin--)
    {
    }
    for (spin = OTU_TXBL_SPIN_MAX; (spin > 0u) && ((OTU_USART->STATUS & USART_STATUS_TXBL) == 0u); spin--)
    {
    }
}

// Write a flow control byte while the TX DMA is held. Interrupts must be off.
static bool txPutHeld(uint8_t aByte)
{
    bool sent = false;

    if ((OTU_USART->STATUS & USART_STATUS_TXBL) != 0u)
    {
        OTU_USART->TXDATA = aByte;
        sent              = true;
    }
    return sent;
}

static void txRelease(void)
{
    if (!sTxPeerXoff)
    {
        LDMA0->REQDIS_CLR = 1UL << sTxChannel;
    }
}

// Send one flow control byte between two bytes of whatever the TX DMA is
// sending. Interrupts must be off (LDMA interrupt, or a critical section).
// Takes one frame time at most unless the transmitter is blocked.
static bool txInjectLocked(uint8_t aByte)
{
    bool sent;

    txHold();
    sent = txPutHeld(aByte);
    txRelease();
    return sent;
}

// XOFF / XON received from the peer.
static void txSetPeerXoff(bool aXoff)
{
    // Flag first: the LDMA interrupt may send an XOFF of its own in between and
    // restores the request according to the flag.
    sTxPeerXoff = aXoff;
    if (aXoff)
    {
        LDMA0->REQDIS_SET = 1UL << sTxChannel;
    }
    else
    {
        LDMA0->REQDIS_CLR = 1UL << sTxChannel;
    }
}

// Apply the most recent XON/XOFF among the next aAvail unread bytes before any
// of them is decoded, so a long frame in front of it does not delay it.
static void rxApplyPeerFlow(uint32_t aAvail)
{
    for (uint32_t n = aAvail; n > 0u; n--)
    {
        uint8_t byte = sRxRing[(sRxReadIdx + n - 1u) & OTU_RX_MASK];

        if (OTU_IS_XON_XOFF(byte))
        {
            txSetPeerXoff(byte == OTU_XOFF);
            break;
        }
    }
}

// LDMA interrupt, once per ring segment: tell the peer to stop when the ring
// gets full. Runs with interrupts off (DMA Manager).
static void rxFlowCheckStop(void)
{
    if (!sRxFlowStopped && (rxFill() > OTU_RX_STOP_FILL))
    {
        if (OTU_FLOW_RTS)
        {
            GPIO_PinOutSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN);
            sRxFlowStopped = true;
        }
        else
        {
            // Not sent (transmitter blocked): tried again at the next segment.
            sRxFlowStopped = txInjectLocked(OTU_XOFF);
        }
    }
}

static bool rxFlowResumeDue(void)
{
    return sRxFlowStopped && (rxFill() < OTU_RX_RESUME_FILL);
}

// Main loop, after data has been consumed: let the peer continue. The decision
// and the pin / XON write are one critical section against rxFlowCheckStop().
static void rxFlowCheckResume(void)
{
    CORE_DECLARE_IRQ_STATE;

    if (!rxFlowResumeDue())
    {
        return;
    }

    if (OTU_FLOW_RTS)
    {
        CORE_ENTER_ATOMIC();
        if (rxFlowResumeDue())
        {
            GPIO_PinOutClear((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN);
            sRxFlowStopped = false;
        }
        CORE_EXIT_ATOMIC();
    }
    else
    {
        // Wait for room in the TX buffer with interrupts enabled. The interrupt
        // does not touch the TX DMA request meanwhile: it only sends XOFF while
        // sRxFlowStopped is false.
        txHold();
        CORE_ENTER_ATOMIC();
        if (rxFlowResumeDue() && txPutHeld(OTU_XON))
        {
            sRxFlowStopped = false;
        }
        txRelease();
        CORE_EXIT_ATOMIC();
        // Not sent: still due, efr32UartProcess() tries again.
    }
}

// Hand received bytes to OpenThread. With XON/XOFF the flow control bytes are
// left out (already applied by rxApplyPeerFlow) and the stretches between them
// are passed on in place.
static void rxDeliver(const uint8_t *aBuf, uint32_t aLength)
{
    if (OTU_FLOW_XONXOFF)
    {
        uint32_t start = 0;

        for (uint32_t i = 0; i < aLength; i++)
        {
            if (OTU_IS_XON_XOFF(aBuf[i]))
            {
                if (i > start)
                {
                    otPlatUartReceived(&aBuf[start], (uint16_t)(i - start));
                }
                start = i + 1u;
            }
        }
        if (aLength > start)
        {
            otPlatUartReceived(&aBuf[start], (uint16_t)(aLength - start));
        }
    }
    else
    {
        otPlatUartReceived(aBuf, (uint16_t)aLength);
    }
}

/* ------------------------------------------------------------------------- */
/* DMA interrupt callbacks (DMA Manager dispatches from LDMA_IRQHandler,      */
/* after clearing the channel flag)                                          */

static void rxDmaIrq(void)
{
    sRxSegsDone++;
    if (OTU_RX_FLOW)
    {
        rxFlowCheckStop();
    }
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

// True only if the DMA has certainly overwritten unread data: completed segments
// alone are already more than a ring ahead of the reader.
static bool rxOverrun(void)
{
    return (int32_t)((sRxSegsDone * OTU_RX_SEG_SIZE) - sRxReadTotal) > (int32_t)OTU_RX_RING_SIZE;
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

    if (OTU_FLOW_XONXOFF)
    {
        // The skipped bytes were not scanned. A missed XOFF costs little, a
        // missed XON would leave TX paused for good.
        txSetPeerXoff(false);
    }
    if (OTU_RX_FLOW)
    {
        rxFlowCheckResume();
    }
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

    avail = rxFill();

    if (OTU_FLOW_XONXOFF)
    {
        rxApplyPeerFlow(avail);
    }

    while (avail > 0u)
    {
        uint32_t idx = sRxReadIdx;
        uint32_t len = OTU_RX_RING_SIZE - idx;

        if (len > avail)
        {
            len = avail;
        }

        rxDeliver(&sRxRing[idx], len);
        sRxReadIdx = (idx + len) & OTU_RX_MASK;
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

    if (OTU_RX_FLOW)
    {
        rxFlowCheckResume();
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

    if (OTU_FLOW_RTS)
    {
        // GPIO, not routed to the USART. High = not ready until the UART is enabled.
        GPIO_PinModeSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN,
                        gpioModePushPull, 1);
    }

    if (OTU_FLOW_CTS)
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
        if (OTU_FLOW_XONXOFF)
        {
            // Do not hand the channel back with its request disabled.
            sTxPeerXoff       = false;
            LDMA0->REQDIS_CLR = 1UL << sTxChannel;
        }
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

    for (uint32_t i = 0; i < OTU_RX_SEGS; i++)
    {
        sRxDesc[i] = (sl_hal_ldma_descriptor_t)SL_HAL_LDMA_DESCRIPTOR_LINKABS_P2M(
            SL_HAL_LDMA_CTRL_SIZE_BYTE, &OTU_USART->RXDATA, &sRxRing[i * OTU_RX_SEG_SIZE], OTU_RX_SEG_SIZE);
        sRxDesc[i].xfer.done_ifs  = 1;
        sRxDesc[i].xfer.link_addr =
            SL_HAL_LDMA_DESCRIPTOR_LINKABS_ADDR_TO_LINKADDR(&sRxDesc[(i + 1u) & (OTU_RX_SEGS - 1u)]);
    }

    sRxSegsDone  = 0;
    sRxReadIdx   = 0;
    sRxReadTotal = 0;
    if (OTU_RX_FLOW)
    {
        sRxFlowStopped = false;
    }
    if (OTU_FLOW_XONXOFF)
    {
        sTxPeerXoff       = false;
        LDMA0->REQDIS_CLR = 1UL << sTxChannel;
    }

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
    return sTxDone || rxPending() || (OTU_RX_FLOW && sEnabled && rxFlowResumeDue());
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
    if (OTU_FLOW_RTS)
    {
        GPIO_PinOutClear((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN);
    }
    if (OTU_FLOW_XONXOFF)
    {
        // The host may still be stopped by an XOFF from before a reset.
        CORE_ATOMIC_SECTION((void)txInjectLocked(OTU_XON);)
    }
    sEnabled = true;

exit:
    return error;
}

otError otPlatUartDisable(void)
{
    otEXPECT(sEnabled);

    // Not ready to receive any more.
    if (OTU_FLOW_RTS)
    {
        CORE_ATOMIC_SECTION(
            GPIO_PinOutSet((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN);
            sRxFlowStopped = true;)
    }
    if (OTU_FLOW_XONXOFF)
    {
        CORE_ATOMIC_SECTION(if (!sRxFlowStopped) { sRxFlowStopped = txInjectLocked(OTU_XOFF); })
    }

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
