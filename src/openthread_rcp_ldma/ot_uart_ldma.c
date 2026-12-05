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
 *    watermarks, inserted into the running TX stream: the TX DMA request is
 *    held, the byte is written as soon as the USART TX buffer is empty (at once,
 *    or from the USART TX interrupt, never by waiting in a loop), then the DMA
 *    continues. Every raw 0x11/0x13 that is received is flow control
 *    (OpenThread's HDLC encoder escapes both values in data): it is removed
 *    from the stream and pauses/resumes TX, the last one wins.
 *    The host has to do the same, i.e. act on and strip XON/XOFF before its
 *    HDLC decoder sees them (Linux termios IXON | IXOFF). OpenThread's decoder
 *    does not drop raw 0x11/0x13, and OTBR / the POSIX spinel HDLC interface do
 *    not set IXON/IXOFF today, so this mode is only for hosts that do. An XON
 *    is sent when the UART is enabled, in case the host still holds an XOFF
 *    from before a reset.
 *  The "stop" decision runs in the LDMA interrupt at the end of every ring
 *  segment, so it also works while the main loop is stalled; "resume" runs in
 *  the main loop after data has been consumed. Received XON/XOFF are acted on
 *  in the main loop before the data in front of them is decoded, and already
 *  in the LDMA interrupt for the unread part of the segment that just
 *  completed, so a stalled main loop delays them by one segment at most.
 *  A peer XOFF that is not followed by an XON within
 *  SL_OT_UART_LDMA_XOFF_TIMEOUT_MS is dropped by the main loop (lost XON, or a
 *  noise byte that looked like XOFF) and counted.
 *
 * Limits:
 *  - Bare metal only (no kernel, no power manager).
 *  - The RX byte count (overrun detection, fill level) is exact as long as the
 *    LDMA interrupt runs at least once while the DMA writes one ring, i.e. is
 *    not held off for a whole segment. If it is, the count can come out one
 *    ring short and an overrun goes unnoticed (the HDLC FCS still rejects the
 *    damaged frame).
 *  - An LDMA error resets the chip. Only a bus fault causes one, which cannot
 *    happen with these buffers in RAM; the channel would stay stopped and the
 *    RCP deaf until a reset otherwise, and the host recovers from a reset.
 *  - XON/XOFF: a lost XON (line error, ring overrun) leaves TX paused until the
 *    host sends another XON, a ring overrun (treated as XON) or the XOFF
 *    timeout. The timeout is measured by the main loop from the moment it first
 *    sees the XOFF state, so it does not run while the main loop is stalled,
 *    and a host that really needs longer than the timeout is sent data it did
 *    not ask for.
 *  - XON/XOFF: XON/XOFF in a segment whose done interrupt was held off until
 *    after the next segment completed are only seen by the main loop.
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
#define OTU_TX_IRQN OTU_CAT3(USART, OTU_USART_NO, _TX_IRQn)
#define OTU_TX_IRQ_HANDLER OTU_CAT3(USART, OTU_USART_NO, _TX_IRQHandler)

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

// The one case the preprocessor can tell apart: uartFlowControlSoftware is a
// macro, the enum names evaluate to 0 in #if. Used for what must not exist in
// other builds at all (USART TX interrupt handler, its NVIC setup).
#if SL_IOSTREAM_USART_VCOM_FLOW_CONTROL_TYPE == uartFlowControlSoftware
#define OTU_XONXOFF_BUILD 1
#else
#define OTU_XONXOFF_BUILD 0
#endif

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

// Drop a peer XOFF that has paused TX for this long, 0 = never.
#define OTU_XOFF_TIMEOUT_MS ((uint32_t)SL_OT_UART_LDMA_XOFF_TIMEOUT_MS)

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
_Static_assert((OTU_XONXOFF_BUILD != 0) == OTU_FLOW_XONXOFF, "XON/XOFF build detection disagrees");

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

// RX byte counts, both wrapping at 2^32; the ring index is the count modulo the
// ring size. The DMA position comes from the destination register alone:
// sRxWritten is the number of bytes the DMA had written when the LDMA interrupt
// last ran, and rxWrittenTotal() adds what it has written since, which DST
// gives exactly while that is less than one ring.
// sRxReadTotal is written by the main loop only and read by the LDMA interrupt
// (flow control); single aligned words, so no lock is needed.
static volatile uint32_t sRxWritten;
static volatile uint32_t sRxReadTotal; // bytes consumed or skipped

// RX flow control state: true while the peer is told to stop (RTS high / XOFF
// sent or on its way out). Set by the LDMA interrupt, cleared by the main loop
// with interrupts off.
static volatile bool sRxFlowStopped = false;
// XON/XOFF: the peer sent XOFF, the TX DMA request is disabled. Changed with
// interrupts off only (main loop, LDMA interrupt); the sequence number counts
// the changes to "paused" for the timeout.
static volatile bool     sTxPeerXoff = false;
static volatile uint32_t sTxPeerXoffSeq;
static uint32_t          sTxPeerXoffSeenSeq; // main loop: the pause that is being timed
static uint32_t          sTxPeerXoffSinceMs; // main loop: when it was first seen
// XON/XOFF: own XON/XOFF that waits for the USART TX buffer, 0 = none. The TX
// DMA request stays disabled while it is set. Changed with interrupts off only.
static volatile uint8_t sTxCtrlPending;

static const uint8_t *sTxNext;
static uint16_t       sTxRemaining;
static volatile bool  sTxBusy = false;
static volatile bool  sTxDone = false;

static uint32_t sRxHwOverflows;
static uint32_t sRxFramingErrors;
static uint32_t sRxRingOverruns;
static uint32_t sTxPeerXoffTimeouts;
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
        if (OTU_FLOW_XONXOFF)
        {
            otLogCritPlat("UART TX: peer XOFF timeouts %lu", (unsigned long)sTxPeerXoffTimeouts);
        }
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

// Bytes written by the DMA so far (wraps). sRxWritten is read before DST: an
// interrupt in between can only leave the base older than DST, never newer.
// Usable from the LDMA interrupt.
static uint32_t rxWrittenTotal(void)
{
    uint32_t base = sRxWritten;

    return base + ((rxWriteIdx() - base) & OTU_RX_MASK);
}

static uint32_t rxReadIdx(void)
{
    return sRxReadTotal & OTU_RX_MASK;
}

// Bytes between reader and writer, 0 .. ring size (a full ring is not empty);
// more than the ring size after an overrun. Bytes handed to OpenThread but not
// yet acknowledged by advancing sRxReadTotal still count, they are decoded in
// place. Usable from the LDMA interrupt.
static uint32_t rxFill(void)
{
    return rxWrittenTotal() - sRxReadTotal;
}

/* ------------------------------------------------------------------------- */
/* Flow control (compiled out unless RTS or XON/XOFF is configured)          */

// Sending an own XON/XOFF between two bytes of whatever the TX DMA is sending,
// without waiting in a loop.
//
// The TX DMA request is the USART's TXBL, with TXBIL at its reset value EMPTY
// (USART_InitAsync leaves it there): TXBL is set only while the 2 frame TX
// buffer is completely empty, and the DMA moves exactly one byte per request.
// So the DMA never puts more than one byte into the buffer, and whenever TXBL
// is set both places are free.
//
//  1. The channel request is disabled (REQDIS). From here on the DMA starts no
//     new byte; its transfer is kept and continues where it was once the
//     request is enabled again (level triggered request).
//  2. One DMA byte may still be in flight (request accepted just before
//     REQDIS, CHBUSY set); it reaches TXDATA a few clock cycles later. This is
//     not waited for:
//      - TXBL set, flow control byte written: the buffer was empty, so it has
//        room for this byte and for the one in flight, in either order.
//        Nothing is lost, and the byte in flight is the last DMA byte until
//        the request is enabled again, so the flow control byte is at most one
//        frame behind "next".
//      - TXBL clear (the byte in flight or an earlier byte is still in the
//        buffer): the flow control byte stays in sTxCtrlPending and the USART
//        TXBL interrupt is armed. The DMA is held, so the buffer only drains;
//        TXBL comes back within one frame time, the handler writes the byte
//        into the then empty buffer and only then lets the DMA continue. No
//        DMA byte can get in front of it.
//  3. The request is enabled again only after the byte has been written (and
//     only if the peer has not sent XOFF), so no later DMA byte overtakes it.
//
// A new request while one is still pending replaces it: only the latest state
// matters to the peer (XON after an unsent XOFF: the XOFF is never sent).
// With TXBIL = HALFFULL the argument in 2. would not hold (one free place only).
//
// The pending byte cannot get stuck: XON/XOFF builds have no CTS, so the
// transmitter always drains the buffer while the USART is enabled.

static void txRelease(void)
{
    if (!sTxPeerXoff)
    {
        LDMA0->REQDIS_CLR = 1UL << sTxChannel;
    }
}

// Write the pending flow control byte if the TX buffer is empty, otherwise
// leave it to the USART TX interrupt. Interrupts must be off, the TX DMA
// request disabled.
static void txCtrlTrySend(void)
{
    // IF.TXBL follows the buffer level; should it be latched instead, a stale
    // flag is dropped here before the level is looked at, so that an edge after
    // the check is not lost. STATUS decides, not the flag.
    OTU_USART->IF_CLR = USART_IF_TXBL;

    if ((OTU_USART->STATUS & USART_STATUS_TXBL) != 0u)
    {
        OTU_USART->TXDATA  = sTxCtrlPending;
        sTxCtrlPending     = 0;
        OTU_USART->IEN_CLR = USART_IEN_TXBL;
        txRelease();
    }
    else
    {
        OTU_USART->IEN_SET = USART_IEN_TXBL;
    }
}

// Send one flow control byte next, see above. Interrupts must be off (LDMA
// interrupt, or a critical section). Never waits and never fails: the byte is
// written here or by the USART TX interrupt.
static void txInjectLocked(uint8_t aByte)
{
    LDMA0->REQDIS_SET = 1UL << sTxChannel;
    sTxCtrlPending    = aByte;
    txCtrlTrySend();
}

#if OTU_XONXOFF_BUILD
// USART TX interrupt: only TXBL is ever enabled, and only while a flow control
// byte waits for the TX buffer.
void OTU_TX_IRQ_HANDLER(void);
void OTU_TX_IRQ_HANDLER(void)
{
    CORE_DECLARE_IRQ_STATE;

    CORE_ENTER_ATOMIC();
    if (sTxCtrlPending != 0u)
    {
        txCtrlTrySend();
    }
    else
    {
        // Already written by a later txInjectLocked().
        OTU_USART->IEN_CLR = USART_IEN_TXBL;
    }
    CORE_EXIT_ATOMIC();
}
#endif

static void txCtrlIrqInit(void)
{
#if OTU_XONXOFF_BUILD
    sTxCtrlPending     = 0;
    OTU_USART->IEN_CLR = USART_IEN_TXBL;
    NVIC_ClearPendingIRQ(OTU_TX_IRQN);
    // Same priority as the LDMA interrupt (DMA Manager): the two share state
    // and must not preempt each other.
    NVIC_SetPriority(OTU_TX_IRQN, NVIC_GetPriority(LDMA_IRQn));
    NVIC_EnableIRQ(OTU_TX_IRQN);
#endif
}

static void txCtrlIrqDeinit(void)
{
#if OTU_XONXOFF_BUILD
    OTU_USART->IEN_CLR = USART_IEN_TXBL;
    NVIC_DisableIRQ(OTU_TX_IRQN);
    NVIC_ClearPendingIRQ(OTU_TX_IRQN);
    sTxCtrlPending = 0;
#endif
}

// XOFF / XON received from the peer. Interrupts must be off.
static void txSetPeerXoff(bool aXoff)
{
    if (aXoff)
    {
        if (!sTxPeerXoff)
        {
            sTxPeerXoffSeq++;
        }
        sTxPeerXoff       = true;
        LDMA0->REQDIS_SET = 1UL << sTxChannel;
    }
    else
    {
        sTxPeerXoff = false;
        // An own XON/XOFF that is still pending goes first; the USART TX
        // interrupt enables the request after it.
        if (sTxCtrlPending == 0u)
        {
            LDMA0->REQDIS_CLR = 1UL << sTxChannel;
        }
    }
}

// Main loop: drop a peer XOFF that has lasted too long (lost XON, noise). The
// time runs from the first call that sees the pause.
static void txPeerXoffTick(void)
{
    uint32_t seq;
    uint32_t now;
    bool     timedOut = false;

    if ((OTU_XOFF_TIMEOUT_MS == 0u) || !sTxPeerXoff)
    {
        return;
    }

    seq = sTxPeerXoffSeq;
    now = otPlatAlarmMilliGetNow();

    if (seq != sTxPeerXoffSeenSeq)
    {
        sTxPeerXoffSeenSeq = seq;
        sTxPeerXoffSinceMs = now;
    }
    else if ((now - sTxPeerXoffSinceMs) >= OTU_XOFF_TIMEOUT_MS)
    {
        // Still the same pause? The LDMA interrupt may have ended it and seen
        // a new XOFF meanwhile.
        CORE_ATOMIC_SECTION(if (sTxPeerXoff && (sTxPeerXoffSeq == seq)) {
            txSetPeerXoff(false);
            timedOut = true;
        })
        if (timedOut)
        {
            sTxPeerXoffTimeouts++;
            sRxLogPending = true;
        }
    }
}

// Apply the most recent XON/XOFF among the next aAvail unread bytes before any
// of them is decoded, so a long frame in front of it does not delay it.
//
// rxIrqApplyPeerFlow() may get in between the scan and the critical section.
// What it applies is then at least as recent as what was found here, except
// for a byte behind the aAvail bytes; in that case the older state is put back
// here, and the next pass of the main loop (due at once, that byte is unread)
// finds the newer one again. That is no later than without the interrupt scan.
static void rxApplyPeerFlow(uint32_t aAvail)
{
    uint32_t rd = sRxReadTotal;

    for (uint32_t n = aAvail; n > 0u; n--)
    {
        uint8_t byte = sRxRing[(rd + n - 1u) & OTU_RX_MASK];

        if (OTU_IS_XON_XOFF(byte))
        {
            CORE_ATOMIC_SECTION(txSetPeerXoff(byte == OTU_XOFF);)
            break;
        }
    }
}

// LDMA interrupt, once per ring segment: apply the most recent XON/XOFF among the
// unread bytes of the segment that has just completed and of what has already
// arrived in the next one, so a peer XOFF does not wait for a stalled main loop.
// Runs with interrupts off (DMA Manager).
//
// Newest byte first, at most one segment plus the bytes already in the current
// one: what the main loop has consumed it has also applied (and the timeout may
// have overruled since), and normally there is little or nothing left to scan.
// Bytes before DST are complete, so the partial segment can be included and a
// newer control byte there wins over one in the completed segment. The main
// loop sees the same bytes again in rxApplyPeerFlow(); it either finds the same
// byte (same state, no change) or a more recent one, which then wins.
static void rxIrqApplyPeerFlow(void)
{
    uint32_t written = rxWrittenTotal();
    uint32_t wr      = written & OTU_RX_MASK;
    uint32_t inSeg   = wr & (OTU_RX_SEG_SIZE - 1u); // bytes already in the segment being filled
    uint32_t unread  = written - sRxReadTotal;
    uint32_t count   = OTU_RX_SEG_SIZE + inSeg;

    if (count > unread)
    {
        count = unread;
    }

    for (uint32_t n = 1u; n <= count; n++)
    {
        uint8_t byte = sRxRing[(wr - n) & OTU_RX_MASK];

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
        }
        else
        {
            txInjectLocked(OTU_XOFF);
        }
        sRxFlowStopped = true;
    }
}

static bool rxFlowResumeDue(void)
{
    return sRxFlowStopped && (rxFill() < OTU_RX_RESUME_FILL);
}

// Main loop, after data has been consumed: let the peer continue. The decision
// and the pin change / XON request are one critical section against
// rxFlowCheckStop().
static void rxFlowCheckResume(void)
{
    CORE_DECLARE_IRQ_STATE;

    if (!rxFlowResumeDue())
    {
        return;
    }

    CORE_ENTER_ATOMIC();
    if (rxFlowResumeDue())
    {
        if (OTU_FLOW_RTS)
        {
            GPIO_PinOutClear((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN);
        }
        else
        {
            // Replaces an XOFF that has not left yet.
            txInjectLocked(OTU_XON);
        }
        sRxFlowStopped = false;
    }
    CORE_EXIT_ATOMIC();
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

// The DMA Manager calls the channel callback for an LDMA error as well. See the
// header comment: the stopped channel cannot be brought back from here.
static void dmaCheckError(uint8_t aChannel)
{
    if (sl_dma_manager_get_pending_errors(aChannel) != 0u)
    {
        NVIC_SystemReset();
    }
}

static void rxDmaIrq(void)
{
    dmaCheckError(sRxChannel);
    sRxWritten = rxWrittenTotal();
    if (OTU_FLOW_XONXOFF)
    {
        rxIrqApplyPeerFlow();
    }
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
    dmaCheckError(sTxChannel);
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

// True if the DMA has written more than a ring past aFrom, i.e. has overwritten
// the byte there. Also true if the count came out short (see the header
// comment) and the writer seems to be behind the reader.
static bool rxLappedSince(uint32_t aFrom)
{
    return (rxWrittenTotal() - aFrom) > OTU_RX_RING_SIZE;
}

// Skip to the current write position after an overrun and make the HDLC
// decoder drop whatever partial frame it holds.
static void rxResync(void)
{
    static const uint8_t flag = OTU_HDLC_FLAG;

    sRxReadTotal = rxWrittenTotal();

    sRxRingOverruns++;
    sRxLogPending = true;
    otPlatUartReceived(&flag, 1);

    if (OTU_FLOW_XONXOFF)
    {
        // The skipped bytes were not scanned. A missed XOFF costs little, a
        // missed XON would leave TX paused until the timeout.
        CORE_ATOMIC_SECTION(txSetPeerXoff(false);)
    }
    if (OTU_RX_FLOW)
    {
        rxFlowCheckResume();
    }
}

static bool rxPending(void)
{
    return sEnabled && (rxWrittenTotal() != sRxReadTotal);
}

static void processReceive(void)
{
    uint32_t start = sRxReadTotal;
    uint32_t avail;

    if (rxLappedSince(start))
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
        uint32_t idx = rxReadIdx();
        uint32_t len = OTU_RX_RING_SIZE - idx;

        if (len > avail)
        {
            len = avail;
        }

        rxDeliver(&sRxRing[idx], len);
        sRxReadTotal += len;
        avail -= len;
    }

    // Decoding is in place: if the DMA got more than a ring past the first byte
    // passed above while OpenThread was decoding, bytes may have been
    // overwritten underneath it (and with a lap past the last one, unread data
    // is lost as well).
    if (rxLappedSince(start))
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
            // Do not hand the channel back with its request disabled. The USART
            // TX interrupt is off by now (txCtrlIrqDeinit).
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

    sRxWritten   = 0;
    sRxReadTotal = 0;
    if (OTU_RX_FLOW)
    {
        sRxFlowStopped = false;
    }
    if (OTU_FLOW_XONXOFF)
    {
        sTxPeerXoff       = false;
        sTxCtrlPending    = 0;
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
    return sTxDone || rxPending() || (OTU_RX_FLOW && sEnabled && rxFlowResumeDue()) ||
           (OTU_FLOW_XONXOFF && (OTU_XOFF_TIMEOUT_MS != 0u) && sEnabled && sTxPeerXoff);
}

void efr32UartProcess(void)
{
    otEXPECT(sEnabled);

    checkRxErrors();
    processReceive();
    processTransmit();
    if (OTU_FLOW_XONXOFF)
    {
        txPeerXoffTick();
    }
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
    if (OTU_FLOW_XONXOFF)
    {
        txCtrlIrqInit();
    }
    USART_Enable(OTU_USART, usartEnable);
    if (OTU_FLOW_RTS)
    {
        GPIO_PinOutClear((GPIO_Port_TypeDef)SL_IOSTREAM_USART_VCOM_RTS_PORT, SL_IOSTREAM_USART_VCOM_RTS_PIN);
    }
    if (OTU_FLOW_XONXOFF)
    {
        // The host may still be stopped by an XOFF from before a reset.
        CORE_ATOMIC_SECTION(txInjectLocked(OTU_XON);)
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
        CORE_ATOMIC_SECTION(if (!sRxFlowStopped) {
            txInjectLocked(OTU_XOFF);
            sRxFlowStopped = true;
        })
    }

    (void)otPlatUartFlush();
    USART_Enable(OTU_USART, usartDisable);
    if (OTU_FLOW_XONXOFF)
    {
        txCtrlIrqDeinit();
    }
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

    // DMA has handed every byte to the USART ... Bounded by the flush timeout
    // also while the peer holds TX with XOFF; an XOFF that runs into its own
    // timeout meanwhile is dropped here as in the main loop.
    while (sTxBusy && ((otPlatAlarmMilliGetNow() - start) < OTU_FLUSH_TIMEOUT_MS))
    {
        if (OTU_FLOW_XONXOFF)
        {
            txPeerXoffTick();
        }
    }
    otEXPECT_ACTION(!sTxBusy, error = OT_ERROR_FAILED);

    // ... and the shift register is empty (and no own XON/XOFF is left waiting
    // for the TX buffer).
    while (((OTU_FLOW_XONXOFF && (sTxCtrlPending != 0u)) || !(OTU_USART->STATUS & USART_STATUS_TXIDLE)) &&
           ((otPlatAlarmMilliGetNow() - start) < OTU_FLUSH_TIMEOUT_MS))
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
