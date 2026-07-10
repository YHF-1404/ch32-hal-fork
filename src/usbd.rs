//! Universal Serial Bus Device(USBD)
//!
//! This peripheral is almost the same as usb_v1 in embassy-stm32.

#![macro_use]

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver as driver;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointError, EndpointInfo, EndpointType, Event, Unsupported,
};

use crate::gpio::Speed;
use crate::interrupt::typelevel::Interrupt;
use crate::pac::usbd::regs;
use crate::pac::usbd::vals::{EpType, Stat};
use crate::pac::{EXTEND, USBRAM};
use crate::peripheral::RccPeripheral;
use crate::{interrupt, Peri, PeripheralType};

/// Interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

// DEBUG (sd-adc-v2 USB-wedge forensics, NOT for upstream): event counters read
// out-of-band via `wlink dump` at the symbol addresses (no RTT on the node).
// PMAOVR≫0 ⇒ internal PMA starvation (the CH32V208-D8W WFI/ETH-DMA bug family);
// ERR≫0 with PMAOVR≈0 ⇒ wire-level corruption (external RF coupling).
#[no_mangle]
pub static USBD_PMAOVR_COUNT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[no_mangle]
pub static USBD_ERR_COUNT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[no_mangle]
pub static USBD_CTR_COUNT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let regs = T::regs();

        let istr = regs.istr().read();

        if istr.sof() && sof_capture::requested() {
            // SOF timestamp (opt-in, sd-adc-v2 feature 8): stamp FIRST — ahead of
            // every other arm, so the only latency on the stamp is ISR entry
            // itself, not the CTR/stream work below.
            //
            // Do NOT read FNR here. Bench-measured D8W erratum (2026-07-10,
            // 82k-SOF capture): an FNR read phase-locked to the SOF event
            // returns an 11-bit UNIFORMLY RANDOM value 42.6% of the time (every
            // bit flips at 50%) — the read collides with the SIE's internal
            // update window. Random-phase reads (the FNR-freeze deadman) are
            // fine. So the frame number is a software counter here, gently
            // re-phased from thread mode at a random phase (sof_capture::
            // resync_frame_to), where a stable double-read is possible.
            let cnt = sof_capture::now64();
            sof_capture::on_sof(cnt);
            let mut clear = regs::Istr(!0);
            clear.set_sof(false);
            regs.istr().write_value(clear);
        }

        if istr.pmaovr() {
            USBD_PMAOVR_COUNT.fetch_add(1, Ordering::Relaxed);
            let mut clear = regs::Istr(!0);
            clear.set_pmaovr(false);
            regs.istr().write_value(clear);
        }
        if istr.err() {
            USBD_ERR_COUNT.fetch_add(1, Ordering::Relaxed);
            let mut clear = regs::Istr(!0);
            clear.set_err(false);
            regs.istr().write_value(clear);
        }

        if istr.susp() {
            // FALSE-SUSPEND TRAP (CH32V208-D8W, sd-adc-v2): a nearby-RF glitch can make
            // the SIE miss SOFs for >3 ms and raise SUSP even though the host never
            // stopped the bus. Entering FSUSP+LPMODE then turns the transceiver half
            // off; since the host never suspended, no resume-K ever comes, WKUP never
            // fires, and the device is deaf until a chip reset (host sees an EPROTO
            // storm and kills the slot). This gateway is bus/probe-powered and does
            // not need suspend power savings, so: do NOT enter suspend at all — just
            // clear the flag. Real suspends simply leave the device running.
            let mut clear = regs::Istr(!0);
            clear.set_susp(false);
            regs.istr().write_value(clear);
        }

        if istr.wkup() {
            IRQ_RESUME.store(true, Ordering::Relaxed);
            regs.cntr().modify(|w| {
                w.set_fsusp(false);
                w.set_lpmode(false);
            });

            // Write 0 to clear.
            let mut clear = regs::Istr(!0);
            clear.set_wkup(false);
            regs.istr().write_value(clear);

            // Wake main thread.
            BUS_WAKER.wake();
        }

        if istr.reset() {
            IRQ_RESET.store(true, Ordering::Relaxed);

            // Write 0 to clear.
            let mut clear = regs::Istr(!0);
            clear.set_reset(false);
            regs.istr().write_value(clear);

            // Wake main thread.
            BUS_WAKER.wake();
        }

        if istr.ctr() {
            USBD_CTR_COUNT.fetch_add(1, Ordering::Relaxed); // DEBUG: transaction baseline
            let index = istr.ep_id() as usize;
            let mut epr = regs.epr(index).read();
            let mut stream_refill = false;
            if epr.ctr_rx() {
                // Host-clock ping (B2): stamp this OUT completion first if the
                // endpoint is gated for it (no-op otherwise — one load+compare).
                sof_capture::maybe_stamp_rx(index);
                // CH32 quirk: cache the received byte count from COUNT_RX, then restore
                // COUNT_RX's buffer-size field (HW overwrote it) so the next RX is armed
                // with a valid buffer instead of PMAOVR.
                EP_OUT_RX_COUNT[index].store(btable::read_out_len::<T>(index) & 0x3ff, Ordering::Relaxed);
                btable::restore_out_count::<T>(index);
                if index == 0 && epr.setup() {
                    EP0_SETUP.store(true, Ordering::Relaxed);
                }
                EP_OUT_WAKERS[index].wake();
            }
            if epr.ctr_tx() {
                // Streaming fast path: this endpoint just finished a packet — refill
                // it right here (after the CTR-clear epilogue below) instead of
                // round-tripping through the executor. The wake still fires: it is
                // the ring-space signal for a producer parked in stream_write.
                stream_refill = stream_tx::STATE.ep.load(Ordering::Relaxed) as usize == index;
                EP_IN_WAKERS[index].wake();
            }
            epr.set_dtog_rx(false);
            epr.set_dtog_tx(false);
            epr.set_stat_rx(Stat::from_bits(0));
            epr.set_stat_tx(Stat::from_bits(0));
            epr.set_ctr_rx(!epr.ctr_rx());
            epr.set_ctr_tx(!epr.ctr_tx());
            regs.epr(index).write_value(epr);
            if stream_refill {
                // Endpoint state is NAK here (hardware sets it on completion, the
                // epilogue cleared only CTR). Loads the next packet and re-arms;
                // on an empty ring it disarms and the next stream_write kicks.
                stream_tx::fill_and_arm::<T>(index);
            }
        }
    }
}

const EP_COUNT: usize = 8;

// for usbram_16x1_512
const USBRAM_SIZE: usize = 512;
const USBRAM_ALIGN: usize = 2;

const NEW_AW: AtomicWaker = AtomicWaker::new();
static BUS_WAKER: AtomicWaker = NEW_AW;
static EP0_SETUP: AtomicBool = AtomicBool::new(false);
// CH32 USBD quirk: on RX the hardware overwrites the WHOLE COUNT_RX (including the
// BL_SIZE/NUM_BLOCK buffer-size field) with the received byte count, unlike STM32
// which preserves the size bits. So we cache the per-EP size encoding and the last
// received count, restore the size field after every reception, and read the length
// from the cache. Without this, COUNT_RX decays to 0 and every later RX → PMAOVR.
const NEW_AU16: AtomicU16 = AtomicU16::new(0);
static EP_OUT_LEN_BITS: [AtomicU16; EP_COUNT] = [NEW_AU16; EP_COUNT];
static EP_OUT_RX_COUNT: [AtomicU16; EP_COUNT] = [NEW_AU16; EP_COUNT];
static EP_IN_WAKERS: [AtomicWaker; EP_COUNT] = [NEW_AW; EP_COUNT];
static EP_OUT_WAKERS: [AtomicWaker; EP_COUNT] = [NEW_AW; EP_COUNT];
static IRQ_RESET: AtomicBool = AtomicBool::new(false);
static IRQ_SUSPEND: AtomicBool = AtomicBool::new(false);
static IRQ_RESUME: AtomicBool = AtomicBool::new(false);

/// STREAMING TX FAST PATH (sd-adc-v2 LOCAL PATCH, opt-in per endpoint).
///
/// The trait-level `EndpointIn::write` path costs TWO executor round-trips per
/// 64 B packet (CTR ISR → waker → executor poll → PMA copy → arm). On the
/// CH32V208 gateway that turnaround measured ≈65 µs, capping a bulk IN stream
/// at ~550-600 KB/s regardless of read size — far below the 12 Mb/s bus. This
/// module refills the endpoint's PMA buffer directly INSIDE the CTR_TX
/// interrupt from a lock-free SPSC byte ring, removing the executor from the
/// per-packet path entirely; the expected gap between packets drops to the ISR
/// latency (~2 µs), i.e. a ~1.3 MB/s ceiling on a full-speed bus.
///
/// Semantics differ deliberately from `EndpointIn::write`:
///   - [`Endpoint::stream_write`] pushes BYTES; packetisation is decoupled from
///     call granularity. While the ring holds ≥ MPS bytes the wire carries
///     max-size packets back-to-back; when the ring drains below MPS the tail
///     goes out as a SHORT packet (flush) so a host bulk read terminates
///     promptly instead of waiting for a buffer-full. Consumers must treat the
///     pipe as a byte STREAM (frame boundaries are NOT packet boundaries).
///   - One streaming endpoint per device (single global state; EP0 never
///     streams, so index 0 doubles as "off").
///   - The ring resets on `endpoint_set_enabled(true)` — a new host session
///     never sees the tail of a frame cut by the previous one.
mod stream_tx {
    use core::cell::UnsafeCell;
    use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU8, AtomicUsize, Ordering};

    use super::EP_COUNT;

    /// Power of two; 4 KiB ≈ 5 ms of buffering at the 792 KB/s design load.
    pub(super) const RING_SIZE: usize = 4096;
    const MASK: usize = RING_SIZE - 1;

    pub(super) struct State {
        ring: UnsafeCell<[u8; RING_SIZE]>,
        /// Producer index (masked). Written only by `stream_write`.
        head: AtomicUsize,
        /// Consumer index (masked). Written only by the CTR ISR / armed kick.
        tail: AtomicUsize,
        /// Streaming endpoint index; 0 = fast path off.
        pub(super) ep: AtomicU8,
        pma_addr: AtomicU16,
        mps: AtomicU16,
        /// A packet is loaded in the PMA with STAT_TX armed (VALID). Guards the
        /// producer kick; only mutated inside a critical section or the ISR
        /// (which cannot nest — INTSYSCR.INESTEN is off in this firmware).
        armed: AtomicBool,
    }
    // SAFETY: the ring is a strict SPSC — `head` guards producer writes,
    // `tail` guards consumer reads, both single-writer with acquire/release
    // pairing; the UnsafeCell regions the two sides touch never overlap.
    unsafe impl Sync for State {}

    pub(super) static STATE: State = State {
        ring: UnsafeCell::new([0; RING_SIZE]),
        head: AtomicUsize::new(0),
        tail: AtomicUsize::new(0),
        ep: AtomicU8::new(0),
        pma_addr: AtomicU16::new(0),
        mps: AtomicU16::new(64),
        armed: AtomicBool::new(false),
    };

    #[inline]
    pub(super) fn avail() -> usize {
        (STATE.head.load(Ordering::Acquire).wrapping_sub(STATE.tail.load(Ordering::Relaxed))) & MASK
    }

    #[inline]
    pub(super) fn free() -> usize {
        RING_SIZE - 1 - ((STATE.head.load(Ordering::Relaxed).wrapping_sub(STATE.tail.load(Ordering::Acquire))) & MASK)
    }

    #[inline]
    pub(super) fn armed() -> bool {
        STATE.armed.load(Ordering::Relaxed)
    }

    /// (Re)register endpoint `index` as the streaming endpoint and reset the ring.
    pub(super) fn configure(index: usize, pma_addr: u16, mps: u16) {
        critical_section::with(|_| {
            STATE.ep.store(0, Ordering::Relaxed); // fence the ISR out during reset
            STATE.head.store(0, Ordering::Relaxed);
            STATE.tail.store(0, Ordering::Relaxed);
            STATE.armed.store(false, Ordering::Relaxed);
            STATE.pma_addr.store(pma_addr, Ordering::Relaxed);
            STATE.mps.store(mps, Ordering::Relaxed);
            STATE.ep.store(index as u8, Ordering::Release);
        });
    }

    /// Reset the ring (endpoint re-enable / bus reset): drop queued bytes so a
    /// fresh host session starts on a frame boundary, and disarm.
    pub(super) fn reset_ring() {
        STATE.head.store(0, Ordering::Relaxed);
        STATE.tail.store(0, Ordering::Relaxed);
        STATE.armed.store(false, Ordering::Relaxed);
    }

    /// Copy `buf` into the ring at `head`. Caller must have checked `free()`.
    pub(super) fn push(buf: &[u8]) {
        let head = STATE.head.load(Ordering::Relaxed);
        let ring = unsafe { &mut *STATE.ring.get() };
        for (i, &b) in buf.iter().enumerate() {
            ring[(head + i) & MASK] = b;
        }
        STATE.head.store((head + buf.len()) & MASK, Ordering::Release);
    }

    /// Pop ≤ MPS bytes into the endpoint's PMA buffer, set COUNT_TX and arm
    /// STAT_TX=VALID. Returns false (and disarms) when the ring is empty.
    ///
    /// Caller context: the CTR_TX interrupt (endpoint just completed → NAK), or
    /// a producer kick inside a critical section with `armed == false`. Both
    /// guarantee the endpoint is NOT mid-transmission.
    pub(super) fn fill_and_arm<T: super::Instance>(index: usize) -> bool {
        debug_assert!(index != 0 && index < EP_COUNT);
        let n = avail().min(STATE.mps.load(Ordering::Relaxed) as usize);
        if n == 0 {
            STATE.armed.store(false, Ordering::Relaxed);
            return false;
        }
        let tail = STATE.tail.load(Ordering::Relaxed);
        let cell0 = STATE.pma_addr.load(Ordering::Relaxed) as usize / super::USBRAM_ALIGN;
        let ring = unsafe { &*STATE.ring.get() };
        let mut i = 0;
        while i < n {
            let b0 = ring[(tail + i) & MASK];
            let b1 = if i + 1 < n { ring[(tail + i + 1) & MASK] } else { 0 };
            crate::pac::USBRAM.mem(cell0 + i / 2).write_value(u16::from_le_bytes([b0, b1]));
            i += 2;
        }
        STATE.tail.store((tail + n) & MASK, Ordering::Release);
        super::btable::write_in_len::<T>(index, 0, n as u16);

        // Arm: read-XOR to reach VALID from the current state (write-1-to-toggle).
        let regs = T::regs();
        let r = regs.epr(index).read();
        let mut w = super::invariant(r);
        w.set_stat_tx(super::Stat::from_bits(r.stat_tx().to_bits() ^ super::Stat::VALID.to_bits()));
        regs.epr(index).write_value(w);
        STATE.armed.store(true, Ordering::Relaxed);
        true
    }
}

/// USB SOF TIMESTAMP CAPTURE (sd-adc-v2 LOCAL PATCH, opt-in) — feature 8,
/// design: sd-adc-v2 `doc/ch32v208-usb-sof-timesync.md`.
///
/// The host (or the hub's transaction translator) broadcasts a SOF token every
/// 1.000 ms; it is the one bus-wide physical event both ends observe, so it
/// carries the shared timebase. This module latches — at the USB ISR HEAD,
/// before any CTR/stream work — the 64-bit QingKe SysTick count plus `FNR.FN`
/// (11-bit frame number) into a lock-free SPSC ring; a firmware task drains it
/// into `SofTimestampReport(0x2A)` batches and the host fits the affine
/// node-clock ↔ SOF-grid map. The ISR-entry latency distribution is "clean
/// floor + one-sided tail", so consumers must lower-envelope/min-filter the
/// pairs, never average them.
///
/// Off by default: until [`sof_capture::enable`] runs, CNTR.SOFM stays masked
/// and the ISR arm short-circuits — firmware not using the feature (e.g. the
/// pen) keeps a byte-identical ISR hot path.
///
/// Assumes the QingKe-V4 64-bit SysTick (CNTL/CNTH pair; HCLK/8 under the
/// embassy time driver). The RAW count is reported so the consumer applies the
/// divisor itself — keeping SOF stamps on the exact same timeline as
/// `embassy_time::Instant` (and `t_node_ns`), sub-µs fraction included.
///
/// FRAME NUMBER: a software counter (+1 per SOF interrupt), NOT a per-SOF FNR
/// read. D8W erratum, bench-measured on an 82k-SOF capture (2026-07-10): FNR
/// reads phase-locked to the SOF event return uniformly random garbage 42.6%
/// of the time (per-bit flip rate exactly 50% — the read collides with the
/// SIE's update window; same bus-arbitration fragility family as the PCLK1/
/// PMAOVR and COUNT_RX-clobber quirks). Random-phase reads are sane, so the
/// consumer re-phases the counter via [`resync_frame_to`] from thread mode
/// using a stable double-read. The counter can lag by SOFs the SIE never
/// received (RF glitches) until the next resync — the host's time-delta
/// cross-check bridges those.
pub mod sof_capture {
    use core::cell::UnsafeCell;
    use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering};

    /// One raw SOF observation: SysTick CNT latched at the ISR head + the
    /// software frame counter (low 11 bits, mod-2048 like the wire format).
    #[derive(Debug, Clone, Copy)]
    pub struct SofRaw {
        pub cnt: u64,
        pub frame_n: u16,
    }

    /// Power of two. 64 slots = 64 ms of buffering at the 1 kHz SOF rate
    /// (1 KiB); the consumer drains every ~32 ms.
    const CAP: usize = 64;
    const MASK: usize = CAP - 1;

    /// Bit 31 of `pending_adj` = "an adjustment is queued"; low 12 bits = the
    /// signed (two's-complement, mod-2048) frame-counter delta to apply.
    const ADJ_FLAG: u32 = 1 << 31;

    struct State {
        ring: UnsafeCell<[SofRaw; CAP]>,
        /// Producer index (masked). Written only by the USB ISR.
        head: AtomicUsize,
        /// Consumer index (masked). Written only by [`drain`].
        tail: AtomicUsize,
        /// Gate for the ISR arm and CNTR.SOFM (see [`enable`]).
        requested: AtomicBool,
        /// Samples dropped on a full ring (consumer stalled). Single writer
        /// (the ISR) — plain load/store, no RMW (QingKe AMO caution).
        overflow: AtomicU32,
        /// Software frame counter (free-running u32; low 11 bits reported).
        /// Written only by the ISR (single writer, load/store — no RMW).
        fn_sw: AtomicU32,
        /// Phase correction queued by [`resync_frame_to`] (thread) for the ISR
        /// to fold in at the next SOF. Latest-writer-wins by design.
        pending_adj: AtomicU32,
        /// How many resync corrections have been applied (diagnostics).
        resyncs: AtomicU32,
        /// Bulk-OUT arrival stamping for the host-clock ping (B2): endpoint
        /// index whose CTR_RX completions get stamped (0 = off; EP0 never
        /// carries pings).
        rx_ep: AtomicU8,
        /// Seqlock generation for `rx_cnt` (odd = ISR mid-write). Single
        /// writer = the USB ISR.
        rx_gen: AtomicU32,
        /// Latest gated OUT-completion SysTick count (seqlock-protected).
        rx_cnt: UnsafeCell<u64>,
    }
    // SAFETY: strict SPSC — `head` guards producer writes, `tail` guards
    // consumer reads, acquire/release paired; the slot regions the two sides
    // touch never overlap.
    unsafe impl Sync for State {}

    static STATE: State = State {
        ring: UnsafeCell::new([SofRaw { cnt: 0, frame_n: 0 }; CAP]),
        head: AtomicUsize::new(0),
        tail: AtomicUsize::new(0),
        requested: AtomicBool::new(false),
        overflow: AtomicU32::new(0),
        fn_sw: AtomicU32::new(0),
        pending_adj: AtomicU32::new(0),
        resyncs: AtomicU32::new(0),
        rx_ep: AtomicU8::new(0),
        rx_gen: AtomicU32::new(0),
        rx_cnt: UnsafeCell::new(0),
    };

    /// Whether [`enable`] has run (checked by the ISR arm and by
    /// `Driver::start`'s CNTR mask write).
    #[inline]
    pub(super) fn requested() -> bool {
        STATE.requested.load(Ordering::Relaxed)
    }

    /// Read the 64-bit QingKe SysTick counter: two 32-bit bus reads with the
    /// classic hi-lo-hi retry rejecting a low-word wrap landing in between
    /// (every ~358 s at 12 MHz — rare, but a torn read here would inject a
    /// ~6-minute-period glitch into the clock fit).
    #[inline(always)]
    pub(super) fn now64() -> u64 {
        let stk = crate::pac::SYSTICK;
        loop {
            let hi = stk.cnth().read();
            let lo = stk.cntl().read();
            if stk.cnth().read() == hi {
                return ((hi as u64) << 32) | lo as u64;
            }
        }
    }

    /// ISR-context producer: advance the software frame counter (folding in a
    /// queued resync correction) and publish one (count, frame) pair. On a
    /// full ring the sample is dropped and counted — fresh contiguous history
    /// beats blocking the USB ISR.
    #[inline]
    pub(super) fn on_sof(cnt: u64) {
        let mut fn_sw = STATE.fn_sw.load(Ordering::Relaxed).wrapping_add(1);
        let adj = STATE.pending_adj.load(Ordering::Relaxed);
        if adj & ADJ_FLAG != 0 {
            // sign-extend the 12-bit two's-complement delta
            let d = ((adj & 0x0FFF) as i32) << 20 >> 20;
            fn_sw = fn_sw.wrapping_add(d as u32);
            STATE.pending_adj.store(0, Ordering::Relaxed);
            let n = STATE.resyncs.load(Ordering::Relaxed);
            STATE.resyncs.store(n.wrapping_add(1), Ordering::Relaxed);
        }
        STATE.fn_sw.store(fn_sw, Ordering::Relaxed);

        let head = STATE.head.load(Ordering::Relaxed);
        let tail = STATE.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) & MASK == MASK {
            let n = STATE.overflow.load(Ordering::Relaxed);
            STATE.overflow.store(n.wrapping_add(1), Ordering::Relaxed);
            return;
        }
        let frame_n = (fn_sw & 0x7FF) as u16;
        unsafe { (*STATE.ring.get())[head & MASK] = SofRaw { cnt, frame_n } };
        STATE.head.store((head + 1) & MASK, Ordering::Release);
    }

    /// The software frame counter's current mod-2048 value (thread context).
    pub fn current_frame() -> u16 {
        (STATE.fn_sw.load(Ordering::Relaxed) & 0x7FF) as u16
    }

    /// Resync counters applied so far (diagnostics).
    pub fn resync_count() -> u32 {
        STATE.resyncs.load(Ordering::Relaxed)
    }

    /// Queue a phase correction so the software counter converges on
    /// `fn_true11` (a *trustworthy* FNR.FN reading taken at a RANDOM phase
    /// with a stable double-read — never inside the SOF window, see the
    /// module docs). The delta is folded in by the ISR at the next SOF;
    /// calling again before that overwrites the queued value (latest wins).
    /// No-op when already in phase.
    pub fn resync_frame_to(fn_true11: u16) {
        let cur = current_frame();
        let d = (fn_true11.wrapping_sub(cur) & 0x7FF) as i32;
        let sd = if d > 1024 { d - 2048 } else { d };
        if sd != 0 {
            STATE
                .pending_adj
                .store(ADJ_FLAG | ((sd as u32) & 0x0FFF), Ordering::Relaxed);
        }
    }

    /// Pop up to `out.len()` samples; returns how many were written. Single
    /// consumer: call from ONE task only.
    pub fn drain(out: &mut [SofRaw]) -> usize {
        let head = STATE.head.load(Ordering::Acquire);
        let mut tail = STATE.tail.load(Ordering::Relaxed);
        let mut n = 0;
        while n < out.len() && tail != head {
            out[n] = unsafe { (*STATE.ring.get())[tail & MASK] };
            tail = (tail + 1) & MASK;
            n += 1;
        }
        STATE.tail.store(tail, Ordering::Release);
        n
    }

    /// Samples dropped on ring overflow since boot.
    pub fn overflow_count() -> u32 {
        STATE.overflow.load(Ordering::Relaxed)
    }

    /// ISR-context: stamp a bulk-OUT completion on the gated endpoint —
    /// the shared physical event of the host-clock ping (B2). Seqlock write
    /// (single writer = this ISR; odd generation = mid-write).
    #[inline]
    pub(super) fn maybe_stamp_rx(ep_index: usize) {
        if STATE.rx_ep.load(Ordering::Relaxed) as usize != ep_index {
            return;
        }
        let cnt = now64();
        let g = STATE.rx_gen.load(Ordering::Relaxed);
        STATE.rx_gen.store(g.wrapping_add(1), Ordering::Relaxed);
        unsafe { *STATE.rx_cnt.get() = cnt };
        STATE.rx_gen.store(g.wrapping_add(2), Ordering::Release);
    }

    /// Latest gated bulk-OUT arrival stamp (raw SysTick CNT; 0 before the
    /// first stamp). Seqlock read — safe from thread context.
    pub fn last_rx_stamp() -> u64 {
        loop {
            let g1 = STATE.rx_gen.load(Ordering::Acquire);
            if g1 & 1 != 0 {
                continue;
            }
            let v = unsafe { *STATE.rx_cnt.get() };
            if STATE.rx_gen.load(Ordering::Acquire) == g1 {
                return v;
            }
        }
    }

    /// Gate RX stamping to one endpoint (see `Endpoint::<Out>::enable_rx_stamp`).
    pub(super) fn set_rx_ep(index: usize) {
        STATE.rx_ep.store(index as u8, Ordering::Relaxed);
    }

    /// Opt in: clear the stale SOF flag and unmask CNTR.SOFM. Call once after
    /// `Builder::build()` (same place as `enable_stream_tx`); idempotent. The
    /// critical section excludes the USB ISR's own CNTR modify (wkup arm) so
    /// this read-modify-write cannot lose bits.
    pub fn enable<T: super::Instance>() {
        STATE.requested.store(true, Ordering::Relaxed);
        critical_section::with(|_| {
            let regs = T::regs();
            // ISTR.SOF has been pending since the bus came up; a stamp paired
            // with it would be arbitrarily stale. Clear before unmasking.
            let mut clear = super::regs::Istr(!0);
            clear.set_sof(false);
            regs.istr().write_value(clear);
            regs.cntr().modify(|w| w.set_sofm(true));
        });
    }
}

fn convert_type(t: EndpointType) -> EpType {
    match t {
        EndpointType::Bulk => EpType::BULK,
        EndpointType::Control => EpType::CONTROL,
        EndpointType::Interrupt => EpType::INTERRUPT,
        EndpointType::Isochronous => EpType::ISO,
    }
}

fn invariant(mut r: regs::Epr) -> regs::Epr {
    r.set_ctr_rx(true); // don't clear
    r.set_ctr_tx(true); // don't clear
    r.set_dtog_rx(false); // don't toggle
    r.set_dtog_tx(false); // don't toggle
    r.set_stat_rx(Stat::from_bits(0));
    r.set_stat_tx(Stat::from_bits(0));
    r
}

fn align_len_up(len: u16) -> u16 {
    ((len as usize + USBRAM_ALIGN - 1) / USBRAM_ALIGN * USBRAM_ALIGN) as u16
}

// Returns (actual_len, len_bits)
fn calc_out_len(len: u16) -> (u16, u16) {
    match len {
        // NOTE: this could be 2..=62 with 16bit USBRAM, but not with 32bit. Limit it to 60 for simplicity.
        2..=60 => (align_len_up(len), align_len_up(len) / 2 << 10),
        61..=1024 => ((len + 31) / 32 * 32, (((len + 31) / 32 - 1) << 10) | 0x8000),
        _ => panic!("invalid OUT length {}", len),
    }
}

mod btable {
    use super::*;

    // Format: [ADDR0_TX, COUNT0_TX, ADDR0_RX, COUNT0_RX]

    pub(super) fn write_in<T: Instance>(index: usize, addr: u16) {
        USBRAM.mem(index * 4 + 0).write_value(addr);
    }

    pub(super) fn write_in_len<T: Instance>(index: usize, _addr: u16, len: u16) {
        USBRAM.mem(index * 4 + 1).write_value(len);
    }

    pub(super) fn write_out<T: Instance>(index: usize, addr: u16, max_len_bits: u16) {
        USBRAM.mem(index * 4 + 2).write_value(addr);
        USBRAM.mem(index * 4 + 3).write_value(max_len_bits);
        super::EP_OUT_LEN_BITS[index].store(max_len_bits, core::sync::atomic::Ordering::Relaxed);
    }

    /// CH32 quirk: restore COUNT_RX's buffer-size field (clobbered by the hardware on
    /// each reception) so the next RX has a valid buffer instead of asserting PMAOVR.
    pub(super) fn restore_out_count<T: Instance>(index: usize) {
        let bits = super::EP_OUT_LEN_BITS[index].load(core::sync::atomic::Ordering::Relaxed);
        USBRAM.mem(index * 4 + 3).write_value(bits);
    }

    pub(super) fn read_out_len<T: Instance>(index: usize) -> u16 {
        USBRAM.mem(index * 4 + 3).read()
    }
}

struct EndpointBuffer<T: Instance> {
    addr: u16,
    len: u16,
    _phantom: PhantomData<T>,
}

impl<T: Instance> EndpointBuffer<T> {
    fn read(&mut self, buf: &mut [u8]) {
        assert!(buf.len() <= self.len as usize);
        for i in 0..(buf.len() + USBRAM_ALIGN - 1) / USBRAM_ALIGN {
            let val = USBRAM.mem(self.addr as usize / USBRAM_ALIGN + i).read();
            let n = USBRAM_ALIGN.min(buf.len() - i * USBRAM_ALIGN);
            buf[i * USBRAM_ALIGN..][..n].copy_from_slice(&val.to_le_bytes()[..n]);
        }
    }

    fn write(&mut self, buf: &[u8]) {
        assert!(buf.len() <= self.len as usize);
        for i in 0..(buf.len() + USBRAM_ALIGN - 1) / USBRAM_ALIGN {
            let mut val = [0u8; USBRAM_ALIGN];
            let n = USBRAM_ALIGN.min(buf.len() - i * USBRAM_ALIGN);
            val[..n].copy_from_slice(&buf[i * USBRAM_ALIGN..][..n]);

            let val = u16::from_le_bytes(val);
            USBRAM.mem(self.addr as usize / USBRAM_ALIGN + i).write_value(val);
        }
    }
}

#[derive(Debug, Clone, Copy)]
// #[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct EndpointData {
    ep_type: EndpointType, // only valid if used_in || used_out
    used_in: bool,
    used_out: bool,
}

/// USB driver.
pub struct Driver<'d, T: Instance> {
    phantom: PhantomData<&'d mut T>,
    alloc: [EndpointData; EP_COUNT],
    ep_mem_free: u16, // first free address in EP mem, in bytes.
}

impl<'d, T: Instance> Driver<'d, T> {
    /// Create a new USB driver.
    pub fn new(
        _usb: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dp: Peri<'d, impl DpPin<T, 0>>,
        dm: Peri<'d, impl DmPin<T, 0>>,
    ) -> Self {
        {
            //dp.set_as_af_output(crate::gpio::AFType::OutputPushPull, Speed::High);
            //dm.set_as_af_output(crate::gpio::AFType::OutputPushPull, Speed::High);
            // 一旦使能了 USBD 模块，作为 UDP 和 UPM 的 GPIO 口会自动连接到内部 USB 收发器，而断开其 GPIO 外设的端口设置。
            // 所以推荐 GPIO 口配置为推挽方式输出低电平，防止在未开启 USBD 功能前，出现 端口不确定状态或连接 PC 主机时，提前通知有 USB 设备接入。
            dp.set_as_output(Speed::High);
            dp.set_low();
            dm.set_as_output(Speed::High);
            dm.set_low();
        }

        // init
        {
            // FV2x_V3x
            EXTEND.ctr().modify(|w| {
                w.set_usbdpu(true);
                w.set_usbdls(false); // full speed
            });

            T::enable_and_reset();
        }

        let regs = T::regs();

        regs.cntr().write(|w| {
            w.set_pdwn(false);
            w.set_fres(true);
        });

        embassy_time::block_for(embassy_time::Duration::from_millis(100));

        regs.btable().write(|w| w.set_btable(0));

        // Initialize the bus so that it signals that power is available
        BUS_WAKER.wake();

        Self {
            phantom: PhantomData,
            alloc: [EndpointData {
                ep_type: EndpointType::Bulk,
                used_in: false,
                used_out: false,
            }; EP_COUNT],
            ep_mem_free: EP_COUNT as u16 * 8, // for each EP, 4 regs, so 8 bytes
        }
    }

    fn alloc_ep_mem(&mut self, len: u16) -> u16 {
        assert!(len as usize % USBRAM_ALIGN == 0);
        let addr = self.ep_mem_free;
        if addr + len > USBRAM_SIZE as _ {
            panic!("Endpoint memory full");
        }
        self.ep_mem_free += len;
        addr
    }

    fn is_endpoint_available<D: Dir>(&self, index: usize, ep_type: EndpointType) -> bool {
        if index == 0 && ep_type != EndpointType::Control {
            return false; // EP0 is reserved for control
        }

        let ep = match self.alloc.get(index) {
            Some(ep) => ep,
            None => return false,
        };

        let used = ep.used_out || ep.used_in;

        if used && ep.ep_type == EndpointType::Isochronous {
            // Isochronous endpoints are always double-buffered.
            // Their corresponding endpoint/channel registers are forced to be unidirectional.
            // Do not reuse this index.
            // FIXME: Bulk endpoints can be double buffered, but are not in the current implementation.
            return false;
        }

        let used_dir = match D::dir() {
            Direction::Out => ep.used_out,
            Direction::In => ep.used_in,
        };

        !used || (ep.ep_type == ep_type && !used_dir)
    }

    fn alloc_endpoint<D: Dir>(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Endpoint<'d, T, D>, driver::EndpointAllocError> {
        let index = if let Some(addr) = ep_addr {
            // Use the specified endpoint address
            self.is_endpoint_available::<D>(addr.index(), ep_type)
                .then_some(addr.index())
        } else {
            // Find any available endpoint
            (0..self.alloc.len()).find(|&i| self.is_endpoint_available::<D>(i, ep_type))
        };

        let (index, ep) = match index {
            Some(i) => (i, &mut self.alloc[i]),
            None => return Err(EndpointAllocError),
        };

        ep.ep_type = ep_type;

        let buf = match D::dir() {
            Direction::Out => {
                assert!(!ep.used_out);
                ep.used_out = true;

                let (len, len_bits) = calc_out_len(max_packet_size);
                let addr = self.alloc_ep_mem(len);

                btable::write_out::<T>(index, addr, len_bits);

                EndpointBuffer {
                    addr,
                    len,
                    _phantom: PhantomData,
                }
            }
            Direction::In => {
                assert!(!ep.used_in);
                ep.used_in = true;

                let len = align_len_up(max_packet_size);
                let addr = self.alloc_ep_mem(len);

                // ep_in_len is written when actually TXing packets.
                btable::write_in::<T>(index, addr);

                EndpointBuffer {
                    addr,
                    len,
                    _phantom: PhantomData,
                }
            }
        };

        Ok(Endpoint {
            _phantom: PhantomData,
            info: EndpointInfo {
                addr: EndpointAddress::from_parts(index, D::dir()),
                ep_type,
                max_packet_size,
                interval_ms,
            },
            buf,
        })
    }
}

impl<'d, T: Instance> driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T, Out>;
    type EndpointIn = Endpoint<'d, T, In>;
    type ControlPipe = ControlPipe<'d, T>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, driver::EndpointAllocError> {
        self.alloc_endpoint(ep_type, ep_addr, max_packet_size, interval_ms)
    }

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, driver::EndpointAllocError> {
        self.alloc_endpoint(ep_type, ep_addr, max_packet_size, interval_ms)
    }

    fn start(mut self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        let ep_out = self
            .alloc_endpoint(EndpointType::Control, None, control_max_packet_size, 0)
            .unwrap();
        let ep_in = self
            .alloc_endpoint(EndpointType::Control, None, control_max_packet_size, 0)
            .unwrap();
        assert_eq!(ep_out.info.addr.index(), 0);
        assert_eq!(ep_in.info.addr.index(), 0);

        let regs = T::regs();

        regs.cntr().write(|w| {
            w.set_pdwn(false);
            w.set_fres(false);
            w.set_resetm(true);
            w.set_suspm(true);
            w.set_wkupm(true);
            w.set_ctrm(true);
            w.set_pmaovrm(true); // DEBUG: interrupt on packet-memory overrun
            w.set_errm(true); // DEBUG: interrupt on bus error
            // Keep SOF capture armed if enable() ran before this full CNTR
            // rewrite (nothing else ever full-writes CNTR after start —
            // bus resets don't touch it).
            w.set_sofm(sof_capture::requested());
        });

        unsafe {
            T::Interrupt::unpend();
            T::Interrupt::enable();
        }

        let mut ep_types = [EpType::BULK; EP_COUNT - 1];
        for i in 1..EP_COUNT {
            ep_types[i - 1] = convert_type(self.alloc[i].ep_type);
        }

        (
            Bus {
                phantom: PhantomData,
                ep_types,
                inited: false,
            },
            ControlPipe {
                _phantom: PhantomData,
                max_packet_size: control_max_packet_size,
                ep_out,
                ep_in,
            },
        )
    }
}

/// USB bus.
pub struct Bus<'d, T: Instance> {
    phantom: PhantomData<&'d mut T>,
    ep_types: [EpType; EP_COUNT - 1],
    inited: bool,
}

impl<'d, T: Instance> driver::Bus for Bus<'d, T> {
    async fn poll(&mut self) -> Event {
        poll_fn(move |cx| {
            BUS_WAKER.register(cx.waker());

            // TODO: implement VBUS detection.
            if !self.inited {
                self.inited = true;
                return Poll::Ready(Event::PowerDetected);
            }

            let regs = T::regs();

            if IRQ_RESUME.load(Ordering::Acquire) {
                IRQ_RESUME.store(false, Ordering::Relaxed);
                return Poll::Ready(Event::Resume);
            }

            if IRQ_RESET.load(Ordering::Acquire) {
                IRQ_RESET.store(false, Ordering::Relaxed);

                regs.daddr().write(|w| {
                    w.set_ef(true);
                    w.set_add(0);
                });

                // CH32 fix: arm EP0 RX = VALID (and TX = NAK) after reset so the first
                // SETUP is received into USBRAM. STAT_RX/STAT_TX are write-1-to-TOGGLE,
                // so a blind `write(VALID)` lands on the wrong state from a non-DISABLED
                // base (observed: NAK -> STALL). Use the read-XOR dance to reach VALID
                // reliably. COUNT_RX must already be restored (above) or the SETUP PMAOVRs.
                btable::restore_out_count::<T>(0);
                {
                    let r = regs.epr(0).read();
                    let mut w = invariant(r);
                    w.set_ep_type(EpType::CONTROL);
                    w.set_stat_rx(Stat::from_bits(r.stat_rx().to_bits() ^ Stat::VALID.to_bits()));
                    w.set_stat_tx(Stat::from_bits(r.stat_tx().to_bits() ^ Stat::NAK.to_bits()));
                    regs.epr(0).write_value(w);
                }

                for i in 1..EP_COUNT {
                    regs.epr(i).write(|w| {
                        w.set_ea(i as _);
                        w.set_ep_type(self.ep_types[i - 1]);
                    })
                }

                for w in &EP_IN_WAKERS {
                    w.wake()
                }
                for w in &EP_OUT_WAKERS {
                    w.wake()
                }

                return Poll::Ready(Event::Reset);
            }

            if IRQ_SUSPEND.load(Ordering::Acquire) {
                IRQ_SUSPEND.store(false, Ordering::Relaxed);
                return Poll::Ready(Event::Suspend);
            }

            Poll::Pending
        })
        .await
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        // This can race, so do a retry loop.
        let reg = T::regs().epr(ep_addr.index() as _);
        match ep_addr.direction() {
            Direction::In => {
                loop {
                    let r = reg.read();
                    match r.stat_tx() {
                        Stat::DISABLED => break, // if disabled, stall does nothing.
                        Stat::STALL => break,    // done!
                        _ => {
                            let want_stat = match stalled {
                                false => Stat::NAK,
                                true => Stat::STALL,
                            };
                            let mut w = invariant(r);
                            w.set_stat_tx(Stat::from_bits(r.stat_tx().to_bits() ^ want_stat.to_bits()));
                            reg.write_value(w);
                        }
                    }
                }
                EP_IN_WAKERS[ep_addr.index()].wake();
            }
            Direction::Out => {
                loop {
                    let r = reg.read();
                    match r.stat_rx() {
                        Stat::DISABLED => break, // if disabled, stall does nothing.
                        Stat::STALL => break,    // done!
                        _ => {
                            let want_stat = match stalled {
                                false => Stat::VALID,
                                true => Stat::STALL,
                            };
                            let mut w = invariant(r);
                            w.set_stat_rx(Stat::from_bits(r.stat_rx().to_bits() ^ want_stat.to_bits()));
                            reg.write_value(w);
                        }
                    }
                }
                EP_OUT_WAKERS[ep_addr.index()].wake();
            }
        }
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        let regs = T::regs();
        let epr = regs.epr(ep_addr.index() as _).read();
        match ep_addr.direction() {
            Direction::In => epr.stat_tx() == Stat::STALL,
            Direction::Out => epr.stat_rx() == Stat::STALL,
        }
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        // This can race, so do a retry loop.
        let reg = T::regs().epr(ep_addr.index() as _);
        // Force DATA0 on (re)enable. DTOG is toggle-on-write-1, so writing back the
        // CURRENT bit value clears it (1^1=0, 0 stays 0). Without this, a host
        // re-SET_CONFIGURATION resets the host's data toggle while ours keeps the
        // previous session's parity — every subsequent transfer on the endpoint is
        // then ACKed by the SIE but silently discarded as a "duplicate" per the USB
        // spec. Observed on-board as: only the FIRST host session per power-cycle
        // could deliver bulk OUT data; later sessions' writes "succeeded" host-side
        // and never reached the firmware.
        if enabled {
            let r = reg.read();
            let mut w = invariant(r);
            match ep_addr.direction() {
                Direction::In => w.set_dtog_tx(r.dtog_tx()),
                Direction::Out => w.set_dtog_rx(r.dtog_rx()),
            }
            reg.write_value(w);
        }
        match ep_addr.direction() {
            Direction::In => {
                // Streaming endpoint: a (re)enable is a session boundary — drop any
                // queued bytes (the tail of a frame cut by the old session would
                // desync the new reader) and disarm so the next stream_write kicks
                // a fresh packet.
                if enabled && stream_tx::STATE.ep.load(Ordering::Relaxed) as usize == ep_addr.index() {
                    critical_section::with(|_| stream_tx::reset_ring());
                }
                loop {
                    let want_stat = match enabled {
                        false => Stat::DISABLED,
                        true => Stat::NAK,
                    };
                    let r = reg.read();
                    if r.stat_tx() == want_stat {
                        break;
                    }
                    let mut w = invariant(r);
                    w.set_stat_tx(Stat::from_bits(r.stat_tx().to_bits() ^ want_stat.to_bits()));
                    reg.write_value(w);
                }
                EP_IN_WAKERS[ep_addr.index()].wake();
            }
            Direction::Out => {
                loop {
                    let want_stat = match enabled {
                        false => Stat::DISABLED,
                        true => Stat::VALID,
                    };
                    let r = reg.read();
                    if r.stat_rx() == want_stat {
                        break;
                    }
                    let mut w = invariant(r);
                    w.set_stat_rx(Stat::from_bits(r.stat_rx().to_bits() ^ want_stat.to_bits()));
                    reg.write_value(w);
                }
                EP_OUT_WAKERS[ep_addr.index()].wake();
            }
        }
    }

    async fn enable(&mut self) {}
    async fn disable(&mut self) {}

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

trait Dir {
    fn dir() -> Direction;
}

/// Marker type for the "IN" direction.
pub enum In {}
impl Dir for In {
    fn dir() -> Direction {
        Direction::In
    }
}

/// Marker type for the "OUT" direction.
pub enum Out {}
impl Dir for Out {
    fn dir() -> Direction {
        Direction::Out
    }
}

/// USB endpoint.
pub struct Endpoint<'d, T: Instance, D> {
    _phantom: PhantomData<(&'d mut T, D)>,
    info: EndpointInfo,
    buf: EndpointBuffer<T>,
}

impl<'d, T: Instance, D> Endpoint<'d, T, D> {
    fn write_data(&mut self, buf: &[u8]) {
        let index = self.info.addr.index();
        self.buf.write(buf);
        btable::write_in_len::<T>(index, self.buf.addr, buf.len() as _);
    }

    fn read_data(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        // The received count is cached by the ISR before COUNT_RX is restored (CH32 quirk).
        let rx_len = EP_OUT_RX_COUNT[index].load(Ordering::Relaxed) as usize & 0x3FF;
        if rx_len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        self.buf.read(&mut buf[..rx_len]);
        Ok(rx_len)
    }
}

impl<'d, T: Instance> driver::Endpoint for Endpoint<'d, T, In> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let index = self.info.addr.index();
        poll_fn(|cx| {
            EP_IN_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            if regs.epr(index).read().stat_tx() == Stat::DISABLED {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await;
    }
}

impl<'d, T: Instance> Endpoint<'d, T, In> {
    /// Register this endpoint as the device's ONE streaming-TX endpoint (see
    /// [`stream_tx`]). Call once after `Builder::build()`; from then on feed it
    /// with [`Self::stream_write`] instead of `EndpointIn::write`. EP0 cannot
    /// stream.
    pub fn enable_stream_tx(&mut self) {
        let index = self.info.addr.index();
        assert!(index != 0, "EP0 cannot be the streaming endpoint");
        stream_tx::configure(index, self.buf.addr, self.info.max_packet_size);
    }

    /// Queue `buf` into the streaming TX ring, awaiting ring space as needed;
    /// the CTR_TX interrupt drains the ring onto the wire packet-by-packet with
    /// no executor involvement. Returns `Disabled` if the endpoint goes down
    /// (bus reset / host gone) — pending ring bytes are dropped at the next
    /// session's enable.
    pub async fn stream_write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        let index = self.info.addr.index();
        debug_assert_eq!(stream_tx::STATE.ep.load(Ordering::Relaxed) as usize, index);
        let mut off = 0;
        loop {
            // Push as much as fits right now (woken per completed packet).
            let pushed = poll_fn(|cx| {
                EP_IN_WAKERS[index].register(cx.waker());
                if T::regs().epr(index).read().stat_tx() == Stat::DISABLED {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                let free = stream_tx::free();
                if free == 0 {
                    return Poll::Pending;
                }
                let n = free.min(buf.len() - off);
                stream_tx::push(&buf[off..off + n]);
                Poll::Ready(Ok(n))
            })
            .await?;
            off += pushed;

            // Kick the pump if it is idle (ring was empty when the ISR last ran).
            // The critical section excludes the CTR ISR, so `armed` cannot change
            // underneath the check-then-fill.
            critical_section::with(|_| {
                if !stream_tx::armed() && T::regs().epr(index).read().stat_tx() == Stat::NAK {
                    stream_tx::fill_and_arm::<T>(index);
                }
            });

            if off == buf.len() {
                return Ok(());
            }
        }
    }
}

impl<'d, T: Instance> Endpoint<'d, T, Out> {
    /// Stamp this endpoint's OUT completions (raw SysTick CNT, USB ISR head)
    /// for the host-clock ping exchange (sd-adc-v2 feature 8 / B2); read the
    /// latest stamp via [`sof_capture::last_rx_stamp`]. One endpoint per
    /// device; call after `Builder::build()`.
    pub fn enable_rx_stamp(&mut self) {
        let index = self.info.addr.index();
        assert!(index != 0, "EP0 cannot be the ping endpoint");
        sof_capture::set_rx_ep(index);
    }
}

impl<'d, T: Instance> driver::Endpoint for Endpoint<'d, T, Out> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let index = self.info.addr.index();
        poll_fn(|cx| {
            EP_OUT_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            if regs.epr(index).read().stat_rx() == Stat::DISABLED {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await;
    }
}

impl<'d, T: Instance> driver::EndpointOut for Endpoint<'d, T, Out> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        let stat = poll_fn(|cx| {
            EP_OUT_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            let stat = regs.epr(index).read().stat_rx();
            if matches!(stat, Stat::NAK | Stat::DISABLED) {
                Poll::Ready(stat)
            } else {
                Poll::Pending
            }
        })
        .await;

        if stat == Stat::DISABLED {
            return Err(EndpointError::Disabled);
        }

        let rx_len = self.read_data(buf)?;

        let regs = T::regs();
        regs.epr(index).write(|w| {
            w.set_ep_type(convert_type(self.info.ep_type));
            w.set_ea(self.info.addr.index() as _);
            w.set_stat_rx(Stat::from_bits(Stat::NAK.to_bits() ^ Stat::VALID.to_bits()));
            w.set_stat_tx(Stat::from_bits(0));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(rx_len)
    }
}

impl<'d, T: Instance> driver::EndpointIn for Endpoint<'d, T, In> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if buf.len() > self.info.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }

        let index = self.info.addr.index();

        let stat = poll_fn(|cx| {
            EP_IN_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            let stat = regs.epr(index).read().stat_tx();
            if matches!(stat, Stat::NAK | Stat::DISABLED) {
                Poll::Ready(stat)
            } else {
                Poll::Pending
            }
        })
        .await;

        if stat == Stat::DISABLED {
            return Err(EndpointError::Disabled);
        }

        self.write_data(buf);

        let regs = T::regs();
        regs.epr(index).write(|w| {
            w.set_ep_type(convert_type(self.info.ep_type));
            w.set_ea(self.info.addr.index() as _);
            w.set_stat_tx(Stat::from_bits(Stat::NAK.to_bits() ^ Stat::VALID.to_bits()));
            w.set_stat_rx(Stat::from_bits(0));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(())
    }
}

/// USB control pipe.
pub struct ControlPipe<'d, T: Instance> {
    _phantom: PhantomData<&'d mut T>,
    max_packet_size: u16,
    ep_in: Endpoint<'d, T, In>,
    ep_out: Endpoint<'d, T, Out>,
}

impl<'d, T: Instance> driver::ControlPipe for ControlPipe<'d, T> {
    fn max_packet_size(&self) -> usize {
        usize::from(self.max_packet_size)
    }

    async fn setup(&mut self) -> [u8; 8] {
        loop {
            poll_fn(|cx| {
                EP_OUT_WAKERS[0].register(cx.waker());
                if EP0_SETUP.load(Ordering::Relaxed) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await;

            let mut buf = [0; 8];
            let rx_len = self.ep_out.read_data(&mut buf);
            if rx_len != Ok(8) {
                continue;
            }

            EP0_SETUP.store(false, Ordering::Relaxed);

            return buf;
        }
    }

    async fn data_out(&mut self, buf: &mut [u8], first: bool, last: bool) -> Result<usize, EndpointError> {
        let regs = T::regs();

        // When a SETUP is received, Stat/Stat is set to NAK.
        // On first transfer, we must set Stat=VALID, to get the OUT data stage.
        // We want Stat=STALL so that the host gets a STALL if it switches to the status
        // stage too soon, except in the last transfer we set Stat=NAK so that it waits
        // for the status stage, which we will ACK or STALL later.
        if first || last {
            let mut stat_rx = 0;
            let mut stat_tx = 0;
            if first {
                // change NAK -> VALID
                stat_rx ^= Stat::NAK.to_bits() ^ Stat::VALID.to_bits();
                stat_tx ^= Stat::NAK.to_bits() ^ Stat::STALL.to_bits();
            }
            if last {
                // change STALL -> VALID
                stat_tx ^= Stat::STALL.to_bits() ^ Stat::NAK.to_bits();
            }
            // Note: if this is the first AND last transfer, the above effectively
            // changes stat_tx like NAK -> NAK, so noop.
            regs.epr(0).write(|w| {
                w.set_ep_type(EpType::CONTROL);
                w.set_stat_rx(Stat::from_bits(stat_rx));
                w.set_stat_tx(Stat::from_bits(stat_tx));
                w.set_ctr_rx(true); // don't clear
                w.set_ctr_tx(true); // don't clear
            });
        }

        poll_fn(|cx| {
            EP_OUT_WAKERS[0].register(cx.waker());
            let regs = T::regs();
            if regs.epr(0).read().stat_rx() == Stat::NAK {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        if EP0_SETUP.load(Ordering::Relaxed) {
            return Err(EndpointError::Disabled);
        }

        let rx_len = self.ep_out.read_data(buf)?;

        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_rx(Stat::from_bits(match last {
                // If last, set STAT_RX=STALL.
                true => Stat::NAK.to_bits() ^ Stat::STALL.to_bits(),
                // Otherwise, set STAT_RX=VALID, to allow the host to send the next packet.
                false => Stat::NAK.to_bits() ^ Stat::VALID.to_bits(),
            }));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(rx_len)
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > self.ep_in.info.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }

        let regs = T::regs();

        // When a SETUP is received, Stat is set to NAK.
        // We want it to be STALL in non-last transfers.
        // We want it to be VALID in last transfer, so the HW does the status stage.
        if first || last {
            let mut stat_rx = 0;
            if first {
                // change NAK -> STALL
                stat_rx ^= Stat::NAK.to_bits() ^ Stat::STALL.to_bits();
            }
            if last {
                // change STALL -> VALID
                stat_rx ^= Stat::STALL.to_bits() ^ Stat::VALID.to_bits();
            }
            // Note: if this is the first AND last transfer, the above effectively
            // does a change of NAK -> VALID.
            regs.epr(0).write(|w| {
                w.set_ep_type(EpType::CONTROL);
                w.set_stat_rx(Stat::from_bits(stat_rx));
                w.set_ep_kind(last); // set OUT_STATUS if last.
                w.set_ctr_rx(true); // don't clear
                w.set_ctr_tx(true); // don't clear
            });
        }

        poll_fn(|cx| {
            EP_IN_WAKERS[0].register(cx.waker());
            EP_OUT_WAKERS[0].register(cx.waker());
            let regs = T::regs();
            if regs.epr(0).read().stat_tx() == Stat::NAK {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        if EP0_SETUP.load(Ordering::Relaxed) {
            return Err(EndpointError::Disabled);
        }

        self.ep_in.write_data(data);

        let regs = T::regs();
        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_tx(Stat::from_bits(Stat::NAK.to_bits() ^ Stat::VALID.to_bits()));
            w.set_ep_kind(last); // set OUT_STATUS if last.
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(())
    }

    async fn accept(&mut self) {
        let regs = T::regs();

        self.ep_in.write_data(&[]);

        // Set OUT=stall, IN=accept
        let epr = regs.epr(0).read();
        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_rx(Stat::from_bits(epr.stat_rx().to_bits() ^ Stat::STALL.to_bits()));
            w.set_stat_tx(Stat::from_bits(epr.stat_tx().to_bits() ^ Stat::VALID.to_bits()));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        // Wait is needed, so that we don't set the address too soon, breaking the status stage.
        // (embassy-usb sets the address after accept() returns)
        poll_fn(|cx| {
            EP_IN_WAKERS[0].register(cx.waker());
            let regs = T::regs();
            if regs.epr(0).read().stat_tx() == Stat::NAK {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    async fn reject(&mut self) {
        let regs = T::regs();

        // Set IN+OUT to stall
        let epr = regs.epr(0).read();
        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_rx(Stat::from_bits(epr.stat_rx().to_bits() ^ Stat::STALL.to_bits()));
            w.set_stat_tx(Stat::from_bits(epr.stat_tx().to_bits() ^ Stat::STALL.to_bits()));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });
    }

    async fn accept_set_address(&mut self, addr: u8) {
        self.accept().await;

        let regs = T::regs();
        regs.daddr().write(|w| {
            w.set_ef(true);
            w.set_add(addr);
        });
    }
}

trait SealedInstance {
    fn regs() -> crate::pac::usbd::Usb;
}

/// USB instance trait.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + RccPeripheral + PeripheralType + 'static {
    /// Interrupt for this USB instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

// Internal PHY pins
pin_trait!(DpPin, Instance);
pin_trait!(DmPin, Instance);

foreach_interrupt!(
    ($inst:ident, usbd, $block:ident, LP, $irq:ident) => {
        impl SealedInstance for crate::peripherals::$inst {
            fn regs() -> crate::pac::usbd::Usb {
                crate::pac::$inst
            }
        }

        impl Instance for crate::peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }
    };
);
