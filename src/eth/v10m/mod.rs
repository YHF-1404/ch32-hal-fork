//! Ethernet MAC+PHY driver for CH32V208 (10M PHY).
//!
//! This module provides an embassy-net compatible driver for the built-in 10M Ethernet MAC+PHY
//! found on CH32V208 microcontrollers. The CH32V208 uses an ENC28J60-inspired register set
//! with register-based buffer management (no DMA descriptors).
//!
//! Uses `embassy-net-driver-channel` to provide multi-buffer RX/TX queues,
//! so packets are not lost while the CPU is processing.

use core::marker::PhantomData;
use core::sync::atomic::{fence, Ordering};

use embassy_net_driver::LinkState;
use embassy_net_driver_channel as ch;
use embassy_sync::channel::Channel;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Timer;

use crate::eth::{Instance, StationManagement, PHY};
use crate::interrupt;

const MTU: usize = 1514;

/// `MAMXFL` / max frame (ETH_HEADER + VLAN + payload + CRC), per WCH EVT.
const ETH_MAX_PACKET_SIZE: u16 = 1536;

/// The `embassy-net` device type for the CH32V208 10M Ethernet driver.
pub type Device<'d> = ch::Device<'d, MTU>;

/// Buffer state for the channel driver.
///
/// `N_RX` and `N_TX` set the number of RX/TX packet buffers.
/// More buffers improve throughput at the cost of RAM.
pub struct State<const N_RX: usize, const N_TX: usize> {
    ch_state: ch::State<MTU, N_RX, N_TX>,
}

impl<const N_RX: usize, const N_TX: usize> State<N_RX, N_TX> {
    /// Create a new buffer state.
    pub const fn new() -> Self {
        Self {
            ch_state: ch::State::new(),
        }
    }
}

/// ISR → Runner communication channels.
///
/// Using embassy_sync Channels instead of bare flags so the Runner
/// can `.recv().await` without busy-polling.
static RX_CH: Channel<CriticalSectionRawMutex, u16, 1> = Channel::new();
static TX_CH: Channel<CriticalSectionRawMutex, (), 2> = Channel::new();
static LINK_CH: Channel<CriticalSectionRawMutex, (), 2> = Channel::new();

#[interrupt]
unsafe fn ETH() {
    let mac = crate::pac::ETH;

    // Disable global interrupt while processing
    mac.eie().modify(|w| w.set_intie(false));
    fence(Ordering::SeqCst);

    let flags = mac.eir().read();
    // Clear handled flags (write-1-to-clear)
    mac.eir().write_value(flags);

    if flags.rxif() {
        let len = mac.erxln().read().erxln();
        // Try to send; if full, packet is dropped (better than blocking in ISR)
        let _ = RX_CH.try_send(len);
    }

    if flags.txif() {
        let _ = TX_CH.try_send(());
    }

    if flags.linkif() {
        let _ = LINK_CH.try_send(());
    }

    fence(Ordering::SeqCst);
    mac.eie().modify(|w| w.set_intie(true));
}

/// Error type for ethernet initialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitError {
    /// The core frequency must be 60MHz or 120MHz.
    CoreFrequencyInvalid,
}

/// The async runner that drives the ethernet hardware.
///
/// Must be spawned as a separate embassy task via [`Runner::run()`].
pub struct Runner<'d, P: PHY> {
    mac: crate::pac::eth::Eth,
    phy: P,
    ch: ch::Runner<'d, MTU>,
    station_management: EthernetStationManagement<crate::peripherals::ETH>,
}

impl<'d, P: PHY> Runner<'d, P> {
    /// Run the ethernet driver forever.
    ///
    /// This handles RX, TX, and link state monitoring concurrently.
    pub async fn run(self) -> ! {
        let mac = self.mac;
        let mut phy = self.phy;
        let mut station_management = self.station_management;
        let (state_chan, mut rx_chan, mut tx_chan) = self.ch.split();

        // Drain any stale signals
        while RX_CH.try_receive().is_ok() {}
        while TX_CH.try_receive().is_ok() {}
        while LINK_CH.try_receive().is_ok() {}

        let rx_fut = async {
            loop {
                // Get a buffer from the channel to receive into
                let buf = rx_chan.rx_buf().await;

                // Point hardware at this buffer and enable reception
                mac.mamxfl().write(|w| w.set_mamxfl(buf.len() as u16));
                mac.erxst().write(|w| w.set_erxst(buf.as_ptr() as u16));
                mac.macon1().write(|w| w.set_marxen(true));
                mac.econ1().modify(|w| {
                    w.set_rx_en(true);
                });

                // Wait for RX interrupt - len comes from the ISR
                let len = RX_CH.receive().await as usize;
                let len = len.min(buf.len());

                // Tell the channel we received `len` bytes
                rx_chan.rx_done(len);
            }
        };

        let tx_fut = async {
            loop {
                // Get a buffer with data to transmit
                let buf = tx_chan.tx_buf().await;
                let len = buf.len();

                // Length first, then source address (WCH EVT order), then trigger.
                mac.etxln().write(|w| w.set_etxln(len as u16));
                mac.etxst().write(|w| w.set_etxst(buf.as_ptr() as u16));
                mac.econ1().modify(|w| w.set_tx_rts(true));

                // BUSY-POLL TX completion instead of awaiting the TXIF interrupt: on
                // this silicon the TX DMA underruns if the core sleeps (WFI) during
                // the transfer — when idle the embassy executor WFIs, which starves
                // the DMA so only the first word(s) of the frame reach the wire. A
                // busy poll keeps the core active for the (≤~1.2 ms) transmit window.
                // TXRTS self-clears on completion.
                while mac.econ1().read().tx_rts() {}

                // Tell the channel we're done with this buffer
                tx_chan.tx_done();
            }
        };

        let link_fut = async {
            loop {
                let up = phy.link_up(&mut station_management);
                state_chan.set_link_state(if up {
                    LinkState::Up
                } else {
                    LinkState::Down
                });

                // Wait for link change interrupt or poll periodically
                embassy_futures::select::select(
                    LINK_CH.receive(),
                    Timer::after_millis(500),
                )
                .await;
            }
        };

        embassy_futures::join::join3(rx_fut, tx_fut, link_fut).await;
        unreachable!()
    }
}

/// Get the factory-programmed MAC address from chip UID.
///
/// Each CH32 comes with a unique ID that can be used as MAC address.
/// This reads the 6 bytes from flash and returns them in wire order.
pub fn get_mac() -> [u8; 6] {
    const ADDRESS: *const u8 = (0x1FFFF7E8 + 5) as *const u8;
    let mut mac = [0u8; 6];
    unsafe {
        let mac_bytes: &[u8] = core::slice::from_raw_parts(ADDRESS, 6);
        mac.copy_from_slice(mac_bytes);
        mac.reverse();
    };
    // Clear multicast bit (LSB of first octet) for unicast
    mac[0] &= 0xFE;
    mac
}

/// Create a CH32V208 10M MAC+PHY driver for [`embassy-net`](https://crates.io/crates/embassy-net).
///
/// Returns a `(Runner, Device)` pair. The `Device` is passed to `embassy_net::new()`,
/// and the `Runner` must be spawned as a separate embassy task.
///
/// # Arguments
/// * `mac_addr` - The MAC address for this device (6 bytes)
/// * `core_freq` - Core clock frequency in Hz (must be 60MHz or 120MHz)
/// * `phy` - A PHY driver instance (e.g. `GenericSMI::new(0)`)
/// * `state` - A `&'static mut State<N_RX, N_TX>` providing packet buffers
pub async fn new<'d, P: PHY, const N_RX: usize, const N_TX: usize>(
    mac_addr: [u8; 6],
    core_freq: u32,
    phy: P,
    state: &'d mut State<N_RX, N_TX>,
) -> Result<(Runner<'d, P>, Device<'d>), InitError> {
    let mac = crate::pac::ETH;
    let extend = crate::pac::EXTEND;
    let rcc = crate::pac::RCC;

    // Configure ETH clock prescaler
    if core_freq == 60_000_000 {
        rcc.cfgr0()
            .modify(|w| w.set_ethpre(crate::pac::rcc::vals::Ethpre::DIV1));
    } else if core_freq == 120_000_000 {
        rcc.cfgr0()
            .modify(|w| w.set_ethpre(crate::pac::rcc::vals::Ethpre::DIV2));
    } else {
        return Err(InitError::CoreFrequencyInvalid);
    }

    // CH32V208 (D8W): the internal 10M ETH requires the PLL in its "VCO = HSE/2 ×
    // mul = 240 MHz" mode, which on this silicon is selected by USBPRE = DIV5
    // (RCC_CFGR0[23:22]) — the same value WCH's EVT `SetSysClockTo120_HSE` sets in
    // its `#if CH32V20x_D8W` branch. Without it the ETH clock mode is wrong: the
    // link flaps and the TX DMA streams only the first word(s) of each buffer.
    // `ch32_hal::rcc` doesn't express USBPRE for the ETH regime, and USBPRE can only
    // change while the PLL is stopped, so do the minimal HSI bounce here (the rest
    // of the PLL config from `init()` is already correct). Only when SYSCLK is PLL.
    {
        use crate::pac::rcc::vals::{Sw, Usbpre};
        if rcc.cfgr0().read().sws() == Sw::PLL && rcc.cfgr0().read().usbpre() != Usbpre::DIV5 {
            rcc.ctlr().modify(|w| w.set_hsion(true));
            while !rcc.ctlr().read().hsirdy() {}
            rcc.cfgr0().modify(|w| w.set_sw(Sw::HSI));
            while rcc.cfgr0().read().sws() != Sw::HSI {}
            rcc.ctlr().modify(|w| w.set_pllon(false));
            rcc.cfgr0().modify(|w| w.set_usbpre(Usbpre::DIV5));
            rcc.ctlr().modify(|w| w.set_pllon(true));
            while !rcc.ctlr().read().pllrdy() {}
            rcc.cfgr0().modify(|w| w.set_sw(Sw::PLL));
            while rcc.cfgr0().read().sws() != Sw::PLL {}
        }
    }

    // ---- Faithful port of WCH EVT `ETH_Configuration` (MAC_RAW/NetLib) ----
    // Order and register values mirror the vendor driver exactly. Deviating from
    // it (full-register writes that clobber PHY-analog reset bits, enabling the
    // 10M PHY before configuring the MAC, rx_must=6 instead of 5) leaves the TX
    // DMA fetching only the first 8 bytes of each buffer. Use RMW everywhere the
    // vendor does, and enable EXTEN_ETH_10M_EN LAST.

    // Interrupts: all sources + 50 Ohm RX termination.
    mac.eie().write(|w| {
        w.set_intie(true);
        w.set_rxie(true);
        w.set_linkie(true);
        w.set_txie(true);
        w.set_txerie(true);
        w.set_rxerie(true);
        w.set_r_en50(true);
    });

    // Clear interrupt flags + latched status (INT|BUFER are write-1-to-clear).
    mac.eir().write(|w| w.0 = 0xff);
    mac.estat().modify(|w| {
        w.set_int(true);
        w.set_bufer(true);
    });

    // Reset the transceiver datapath, then release.
    mac.econ1().modify(|w| {
        w.set_tx_rst(true);
        w.set_rx_rst(true);
    });
    mac.econ1().modify(|w| {
        w.set_tx_rst(false);
        w.set_rx_rst(false);
    });

    // Receive filtering off (accept everything; the channel/host filters).
    mac.erxfcon().write(|w| w.0 = 0);

    // MAC address (register order: maadr0 = byte 5 … maadr5 = byte 0).
    mac.maadr0().write(|w| w.set_maadr(mac_addr[5]));
    mac.maadr1().write(|w| w.set_maadr(mac_addr[4]));
    mac.maadr2().write(|w| w.set_maadr(mac_addr[3]));
    mac.maadr3().write(|w| w.set_maadr(mac_addr[2]));
    mac.maadr4().write(|w| w.set_maadr(mac_addr[1]));
    mac.maadr5().write(|w| w.set_maadr(mac_addr[0]));

    // MAC layer: RX enable, pad short frames to 60B (PADCFG_AUTO_3 = 1<<5),
    // append CRC, no jumbo, full duplex. RMW to preserve reset bits.
    mac.macon1().modify(|w| w.set_marxen(true));
    mac.macon2().modify(|w| {
        w.set_padcfg(0b001);
        w.set_txcrcen(true);
        w.set_hfrmen(false);
        w.set_fuldpx(true);
    });
    mac.mamxfl().write(|w| w.set_mamxfl(ETH_MAX_PACKET_SIZE));

    // ECON2 PHY-analog: rx_must = 0b101 (vendor value). RMW — a full write would
    // zero the PHY-analog reset bits and break the TX datapath.
    mac.econ2().modify(|w| w.set_rx_must(0b101));

    // Enable the built-in 10M PHY clock LAST (after the MAC is fully configured).
    extend.ctr().modify(|w| w.set_eth_10m_en(true));

    fence(Ordering::SeqCst);

    // Enable ETH interrupt in PFIC
    unsafe {
        qingke::pfic::enable_interrupt(crate::pac::Interrupt::ETH as u8);
    };

    let station_management = EthernetStationManagement::<crate::peripherals::ETH>::new();

    // Create the channel-based driver
    let (runner, device) = ch::new(
        &mut state.ch_state,
        embassy_net_driver::HardwareAddress::Ethernet(mac_addr),
    );

    Ok((
        Runner {
            mac,
            phy,
            ch: runner,
            station_management,
        },
        device,
    ))
}

/// Ethernet station management (SMI/MDIO) driver.
struct EthernetStationManagement<T: Instance> {
    _peri: PhantomData<T>,
}

impl<T: Instance> EthernetStationManagement<T> {
    pub fn new() -> Self {
        Self { _peri: PhantomData }
    }
}

unsafe impl<T: Instance> StationManagement for EthernetStationManagement<T> {
    fn smi_read(&mut self, _phy_addr: u8, reg: u8) -> u16 {
        let mac = T::regs();

        mac.miregadr().write(|w| {
            w.set_miregadr(reg & 0x1F);
        });
        mac.mird().read().rd()
    }

    fn smi_write(&mut self, _phy_addr: u8, reg: u8, val: u16) {
        let mac = T::regs();

        mac.miwr().write(|w| {
            w.set_write(true);
            w.set_mirdl(reg & 0x1F);
            w.set_wr(val);
        });
    }
}
