//! Driver for the SPBTLE-RF module (ST BlueNRG-MS) over SPI.
//!
//! The module is a *network processor*: it runs the whole BLE stack, including
//! the GATT server and its attribute table. The MCU only sends HCI packets and
//! ST vendor (ACI) commands, and reads back HCI events.
//!
//! Protocol sources: ST's STM32CubeL4 B-L475E-IOT01A BLE examples
//! (`hw_spi.c`, `ble_core`), X-CUBE-BLE1's BlueNRG-MS library
//! (`hci_tl_interface.c`, `bluenrg_gap_aci.c`, `bluenrg_gatt_aci.c`,
//! `bluenrg_hal_aci.c`), cross-checked against the `bluenrg` Rust crate,
//! Zephyr's `hci_spi_st.c` and Mbed's BlueNRG-MS driver.
//!
//! SPI transport, one CS frame per packet:
//! * CS low, exchange a 5-byte header. Host sends `0A 00 00 00 00` to write or
//!   `0B 00 00 00 00` to read. The module answers `02` (ready) in byte 0, its
//!   write-buffer size in bytes 1–2 and pending read size in bytes 3–4 (LE).
//! * Write only if ready and the whole packet fits (no partial writes);
//!   otherwise raise CS and retry: the module may still be waking up.
//! * Read only while IRQ is high; clock out `0xFF` dummies.
//!
//! Generic over embedded-hal traits: any `SpiBus<u8>`, output pins for CS and
//! RESET, and an IRQ input that can be awaited.

use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::SpiBus;
use embedded_hal_async::digital::Wait;
use heapless::{Deque, Vec};

const READY: u8 = 0x02;
const HDR_WRITE: [u8; 5] = [0x0A, 0, 0, 0, 0];
const HDR_READ: [u8; 5] = [0x0B, 0, 0, 0, 0];

/// Largest packet we read. ST's library uses 128-byte buffers.
const RX_CAP: usize = 128;
/// Largest command we send: 1 type + 2 opcode + 1 length + 255 params.
const TX_CAP: usize = 259;

const HCI_COMMAND_PKT: u8 = 0x01;
const HCI_EVENT_PKT: u8 = 0x04;

const EVT_DISCONN_COMPLETE: u8 = 0x05;
const EVT_CMD_COMPLETE: u8 = 0x0E;
const EVT_CMD_STATUS: u8 = 0x0F;
const EVT_LE_META: u8 = 0x3E;
const EVT_VENDOR: u8 = 0xFF;
const LE_CONN_COMPLETE: u8 = 0x01;
const ECODE_HAL_INITIALIZED: u16 = 0x0001;
const ECODE_GATT_ATTRIBUTE_MODIFIED: u16 = 0x0C01;
const ECODE_GATT_TX_POOL_AVAILABLE: u16 = 0x0C16;

/// `BLE_STATUS_INSUFFICIENT_RESOURCES`: the notification TX pool is full.
pub const STATUS_INSUFFICIENT_RESOURCES: u8 = 0x64;

mod op {
    pub const READ_LOCAL_VERSION: u16 = 0x1001;
    pub const LE_SET_SCAN_RESP_DATA: u16 = 0x2009;
    pub const HAL_WRITE_CONFIG_DATA: u16 = 0xFC0C;
    pub const HAL_SET_TX_POWER_LEVEL: u16 = 0xFC0F;
    pub const GAP_SET_DISCOVERABLE: u16 = 0xFC83;
    pub const GAP_INIT: u16 = 0xFC8A; // BlueNRG-MS (IDB05A1) variant
    pub const GATT_INIT: u16 = 0xFD01;
    pub const GATT_ADD_SERV: u16 = 0xFD02;
    pub const GATT_ADD_CHAR: u16 = 0xFD04;
    pub const GATT_UPDATE_CHAR_VALUE: u16 = 0xFD06;
}

/// Characteristic properties (`CHAR_PROP_*`).
pub mod prop {
    pub const READ: u8 = 0x02;
    pub const WRITE_WITHOUT_RESP: u8 = 0x04;
    pub const WRITE: u8 = 0x08;
    pub const NOTIFY: u8 = 0x10;
}

/// `gatt_evt_mask` for `add_char`.
pub mod evt_mask {
    pub const NONE: u8 = 0x00;
    /// Report client writes with a GATT_ATTRIBUTE_MODIFIED event.
    pub const ATTRIBUTE_WRITE: u8 = 0x01;
}

const UUID_TYPE_128: u8 = 0x02;
const PRIMARY_SERVICE: u8 = 0x01;
const GAP_ROLE_PERIPHERAL: u8 = 0x01;
const CONFIG_PUBADDR_OFFSET: u8 = 0x00;
const AD_TYPE_COMPLETE_LOCAL_NAME: u8 = 0x09;
const ADV_IND: u8 = 0x00;
const PUBLIC_ADDR: u8 = 0x00;

const CMD_TIMEOUT: Duration = Duration::from_secs(1);
const WRITE_RETRY_WINDOW: Duration = Duration::from_millis(50);

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    Spi,
    Pin,
    /// No answer in time (IRQ never rose, or the module never became ready).
    Timeout,
    /// No `HAL_INITIALIZED` event after reset.
    NoBootEvent,
    /// A command completed with a non-zero status (see the BlueNRG status codes).
    Status {
        opcode: u16,
        status: u8,
    },
    /// A reply was shorter than its documented layout.
    Malformed,
    TooLong,
}

/// Events the application cares about. Command Complete/Status are consumed
/// inside [`BlueNrg::command`] and never surface here.
#[derive(Debug, Clone, PartialEq, Eq, defmt::Format)]
pub enum Event {
    /// The module finished booting; `reason` 1 means a normal start.
    HalInitialized {
        reason: u8,
    },
    Connected {
        handle: u16,
        status: u8,
    },
    Disconnected {
        handle: u16,
        reason: u8,
    },
    /// The client wrote an attribute: a characteristic value or a CCCD.
    AttributeModified {
        conn: u16,
        attr: u16,
        data: Vec<u8, 32>,
    },
    /// The notification TX pool has room again after a 0x64 status.
    TxPoolAvailable,
    Other {
        code: u8,
    },
}

/// What a received packet turned out to be.
enum Packet {
    Event(Event),
    CommandComplete { opcode: u16, params: Vec<u8, 32> },
    CommandStatus { opcode: u16, status: u8 },
}

/// Module firmware version, decoded like ST's `getBlueNRGVersion`.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct Version {
    pub hw: u8,
    pub major: u8,
    pub minor: u8,
    /// Shown as a letter by ST: 7.2c = major 7, minor 2, patch 0xC.
    pub patch: u8,
}

impl Version {
    /// From stack 7.2 on, `aci_gatt_add_char` takes a 2-byte value length.
    pub fn has_u16_char_len(&self) -> bool {
        self.major > 7 || (self.major == 7 && self.minor >= 2)
    }
}

pub struct BlueNrg<SPI, CS, RST, IRQ> {
    spi: SPI,
    cs: CS,
    rst: RST,
    irq: IRQ,
    rx: [u8; RX_CAP],
    /// Events that arrived while a command was waiting for its completion.
    pending: Deque<Event, 8>,
    last_read: Instant,
    char_len_u16: bool,
}

impl<SPI, CS, RST, IRQ> BlueNrg<SPI, CS, RST, IRQ>
where
    SPI: SpiBus<u8>,
    CS: OutputPin,
    RST: OutputPin,
    IRQ: InputPin + Wait,
{
    pub fn new(spi: SPI, cs: CS, rst: RST, irq: IRQ) -> Self {
        Self {
            spi,
            cs,
            rst,
            irq,
            rx: [0; RX_CAP],
            pending: Deque::new(),
            last_read: Instant::MIN,
            char_len_u16: false,
        }
    }

    // ------------------------------------------------------------ transport

    /// Hardware reset, then wait for the module's boot event.
    pub async fn reset(&mut self) -> Result<u8, Error> {
        self.pending.clear();
        self.cs.set_high().map_err(|_| Error::Pin)?;
        self.rst.set_low().map_err(|_| Error::Pin)?;
        Timer::after_millis(5).await; // ST requires >= 1.5 ms
        self.rst.set_high().map_err(|_| Error::Pin)?;

        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match with_timeout(left, self.next_event()).await {
                Ok(Ok(Event::HalInitialized { reason })) => return Ok(reason),
                Ok(Ok(_)) => {}
                Ok(Err(e)) => return Err(e),
                Err(_) => return Err(Error::NoBootEvent),
            }
        }
    }

    /// Next event from the module. Cancel-safe: the only await points come
    /// before any byte is read, so dropping this future never loses a packet.
    pub async fn next_event(&mut self) -> Result<Event, Error> {
        loop {
            if let Some(ev) = self.pending.pop_front() {
                return Ok(ev);
            }
            match self.receive().await? {
                Packet::Event(ev) => return Ok(ev),
                // A completion nobody waits for (should not happen): ignore it.
                Packet::CommandComplete { .. } | Packet::CommandStatus { .. } => {}
            }
        }
    }

    /// Wait for IRQ, then read and parse one packet.
    async fn receive(&mut self) -> Result<Packet, Error> {
        loop {
            // After a read, IRQ may still look high for a moment (ST's
            // "SPI_END_RECEIVE_FIX"); let it settle before trusting it.
            let settle = self.last_read + Duration::from_micros(100);
            if Instant::now() < settle {
                Timer::at(settle).await;
            }
            self.irq.wait_for_high().await.map_err(|_| Error::Pin)?;
            // From here on: no await until the packet is fully parsed.
            let n = self.read_frame()?;
            self.last_read = Instant::now();
            if n > 0
                && let Some(p) = parse(&self.rx[..n])
            {
                return Ok(p);
            }
        }
    }

    /// One read frame into `self.rx`. Returns the byte count (0 if not ready).
    fn read_frame(&mut self) -> Result<usize, Error> {
        self.cs.set_low().map_err(|_| Error::Pin)?;
        let result = self.read_frame_selected();
        self.cs.set_high().map_err(|_| Error::Pin)?;
        result
    }

    fn read_frame_selected(&mut self) -> Result<usize, Error> {
        let mut hdr = HDR_READ;
        self.spi
            .transfer_in_place(&mut hdr)
            .map_err(|_| Error::Spi)?;
        let len = usize::from(u16::from_le_bytes([hdr[3], hdr[4]]));
        if hdr[0] != READY || len == 0 {
            return Ok(0);
        }
        let n = len.min(RX_CAP);
        self.rx[..n].fill(0xFF);
        self.spi
            .transfer_in_place(&mut self.rx[..n])
            .map_err(|_| Error::Spi)?;
        // Drain anything that did not fit so the module's buffer empties.
        for _ in n..len {
            let mut b = [0xFF];
            self.spi.transfer_in_place(&mut b).map_err(|_| Error::Spi)?;
        }
        self.spi.flush().map_err(|_| Error::Spi)?;
        Ok(n)
    }

    /// Send one packet, retrying while the module wakes up or its buffer is short.
    async fn write_packet(&mut self, pkt: &[u8]) -> Result<(), Error> {
        let deadline = Instant::now() + WRITE_RETRY_WINDOW;
        loop {
            self.cs.set_low().map_err(|_| Error::Pin)?;
            let sent = self.try_write_selected(pkt);
            self.cs.set_high().map_err(|_| Error::Pin)?;
            if sent? {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(Error::Timeout);
            }
            // CS must stay high >= 625 ns between attempts; one timer tick is plenty.
            Timer::after_micros(60).await;
        }
    }

    fn try_write_selected(&mut self, pkt: &[u8]) -> Result<bool, Error> {
        let mut hdr = HDR_WRITE;
        self.spi
            .transfer_in_place(&mut hdr)
            .map_err(|_| Error::Spi)?;
        let room = usize::from(u16::from_le_bytes([hdr[1], hdr[2]]));
        if hdr[0] != READY || room < pkt.len() {
            return Ok(false);
        }
        self.spi.write(pkt).map_err(|_| Error::Spi)?;
        self.spi.flush().map_err(|_| Error::Spi)?;
        Ok(true)
    }

    /// Send an HCI command and wait for its Command Complete. Returns the
    /// return parameters after the status byte. Unrelated events that arrive
    /// meanwhile are queued for [`Self::next_event`].
    async fn command(&mut self, opcode: u16, params: &[u8]) -> Result<Vec<u8, 32>, Error> {
        let plen = u8::try_from(params.len()).map_err(|_| Error::TooLong)?;
        let mut pkt: Vec<u8, TX_CAP> = Vec::new();
        let [lo, hi] = opcode.to_le_bytes();
        pkt.extend_from_slice(&[HCI_COMMAND_PKT, lo, hi, plen])
            .map_err(|_| Error::TooLong)?;
        pkt.extend_from_slice(params).map_err(|_| Error::TooLong)?;
        self.write_packet(&pkt).await?;

        let deadline = Instant::now() + CMD_TIMEOUT;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let packet = with_timeout(left, self.receive())
                .await
                .map_err(|_| Error::Timeout)??;
            match packet {
                Packet::CommandComplete { opcode: op, params } if op == opcode => {
                    let status = *params.first().ok_or(Error::Malformed)?;
                    if status != 0 {
                        return Err(Error::Status { opcode, status });
                    }
                    let mut rest = Vec::new();
                    let _ = rest.extend_from_slice(&params[1..]);
                    return Ok(rest);
                }
                Packet::CommandStatus { opcode: op, status } if op == opcode && status != 0 => {
                    return Err(Error::Status { opcode, status });
                }
                Packet::Event(ev) => {
                    if self.pending.push_back(ev).is_err() {
                        defmt::warn!("BlueNRG event queue full, dropping an event");
                    }
                }
                _ => {} // completion of something else, or a zero Command Status
            }
        }
    }

    // ------------------------------------------------------------ HAL / HCI

    /// `aci_hal_write_config_data(PUBADDR)`. Must be the first command after reset.
    /// `addr` is given most-significant byte first, as it is usually written.
    pub async fn set_public_address(&mut self, addr: [u8; 6]) -> Result<(), Error> {
        let mut p = [0u8; 8];
        p[0] = CONFIG_PUBADDR_OFFSET;
        p[1] = 6;
        for (i, b) in addr.iter().rev().enumerate() {
            p[2 + i] = *b; // on the wire: least significant byte first
        }
        self.command(op::HAL_WRITE_CONFIG_DATA, &p).await.map(drop)
    }

    /// `hci_read_local_version_information`, decoded like ST's `getBlueNRGVersion`.
    /// Also selects the `add_char` length encoding for this firmware.
    pub async fn read_version(&mut self) -> Result<Version, Error> {
        // Return params after status: hci_version u8, hci_revision u16,
        // lmp_pal_version u8, manufacturer u16, lmp_pal_subversion u16.
        let r = self.command(op::READ_LOCAL_VERSION, &[]).await?;
        if r.len() < 8 {
            return Err(Error::Malformed);
        }
        let rev = u16::from_le_bytes([r[1], r[2]]);
        let sub = u16::from_le_bytes([r[6], r[7]]);
        let v = Version {
            hw: (rev >> 8) as u8,
            major: (rev & 0xFF) as u8,
            minor: ((sub >> 4) & 0xF) as u8,
            patch: (sub & 0xF) as u8,
        };
        self.char_len_u16 = v.has_u16_char_len();
        Ok(v)
    }

    /// `aci_hal_set_tx_power_level(high_power, level 0..=7)`.
    pub async fn set_tx_power(&mut self, high_power: bool, level: u8) -> Result<(), Error> {
        self.command(
            op::HAL_SET_TX_POWER_LEVEL,
            &[u8::from(high_power), level.min(7)],
        )
        .await
        .map(drop)
    }

    // ------------------------------------------------------------ GATT / GAP

    pub async fn gatt_init(&mut self) -> Result<(), Error> {
        self.command(op::GATT_INIT, &[]).await.map(drop)
    }

    /// `aci_gap_init` (MS variant) as a peripheral. Returns the GAP service
    /// handle and its Device Name characteristic handle.
    pub async fn gap_init_peripheral(&mut self, name_len: u8) -> Result<(u16, u16), Error> {
        let r = self
            .command(op::GAP_INIT, &[GAP_ROLE_PERIPHERAL, 0, name_len])
            .await?;
        if r.len() < 6 {
            return Err(Error::Malformed);
        }
        Ok((
            u16::from_le_bytes([r[0], r[1]]),
            u16::from_le_bytes([r[2], r[3]]),
        ))
    }

    /// `aci_gatt_add_serv` with a 128-bit UUID. Returns the service handle.
    pub async fn add_service_128(
        &mut self,
        uuid: u128,
        max_attr_records: u8,
    ) -> Result<u16, Error> {
        let mut p: Vec<u8, 20> = Vec::new();
        let _ = p.push(UUID_TYPE_128);
        let _ = p.extend_from_slice(&uuid.to_le_bytes()); // UUIDs travel LSB first
        let _ = p.extend_from_slice(&[PRIMARY_SERVICE, max_attr_records]);
        let r = self.command(op::GATT_ADD_SERV, &p).await?;
        handle(&r)
    }

    /// `aci_gatt_add_char` with a 128-bit UUID. Returns the characteristic
    /// *declaration* handle: its value is at `+1`, its CCCD (if any) at `+2`.
    pub async fn add_char_128(
        &mut self,
        service: u16,
        uuid: u128,
        value_len: u8,
        props: u8,
        evt_mask: u8,
    ) -> Result<u16, Error> {
        let mut p: Vec<u8, 32> = Vec::new();
        let _ = p.extend_from_slice(&service.to_le_bytes());
        let _ = p.push(UUID_TYPE_128);
        let _ = p.extend_from_slice(&uuid.to_le_bytes());
        if self.char_len_u16 {
            let _ = p.extend_from_slice(&u16::from(value_len).to_le_bytes());
        } else {
            let _ = p.push(value_len);
        }
        // permissions none, event mask, encryption key size 16, fixed length
        let _ = p.extend_from_slice(&[props, 0x00, evt_mask, 16, 0]);
        let r = self.command(op::GATT_ADD_CHAR, &p).await?;
        handle(&r)
    }

    /// `aci_gatt_update_char_value`. If the client enabled notifications on
    /// this characteristic, the module sends the notification itself.
    pub async fn update_char_value(
        &mut self,
        service: u16,
        chr: u16,
        value: &[u8],
    ) -> Result<(), Error> {
        let len = u8::try_from(value.len()).map_err(|_| Error::TooLong)?;
        let mut p: Vec<u8, 64> = Vec::new();
        let _ = p.extend_from_slice(&service.to_le_bytes());
        let _ = p.extend_from_slice(&chr.to_le_bytes());
        let _ = p.extend_from_slice(&[0, len]); // offset 0
        p.extend_from_slice(value).map_err(|_| Error::TooLong)?;
        self.command(op::GATT_UPDATE_CHAR_VALUE, &p).await.map(drop)
    }

    /// Start connectable undirected advertising with a complete local name.
    /// Interval unit is 0.625 ms. Clears scan-response data first, as every
    /// ST and Mbed BlueNRG-MS example does.
    pub async fn start_advertising(
        &mut self,
        name: &str,
        interval_min: u16,
        interval_max: u16,
    ) -> Result<(), Error> {
        let mut scan_resp = [0u8; 32]; // length 0 + 31 bytes of zero data
        scan_resp[0] = 0;
        self.command(op::LE_SET_SCAN_RESP_DATA, &scan_resp).await?;

        let name = name.as_bytes();
        let name_field_len = u8::try_from(name.len() + 1).map_err(|_| Error::TooLong)?;
        let mut p: Vec<u8, 64> = Vec::new();
        let _ = p.push(ADV_IND);
        let _ = p.extend_from_slice(&interval_min.to_le_bytes());
        let _ = p.extend_from_slice(&interval_max.to_le_bytes());
        let _ = p.extend_from_slice(&[
            PUBLIC_ADDR,
            0x00,
            name_field_len,
            AD_TYPE_COMPLETE_LOCAL_NAME,
        ]);
        p.extend_from_slice(name).map_err(|_| Error::TooLong)?;
        // no service UUID list; slave connection interval range 0/0 = not advertised
        let _ = p.extend_from_slice(&[0, 0, 0, 0, 0]);
        self.command(op::GAP_SET_DISCOVERABLE, &p).await.map(drop)
    }
}

fn handle(r: &[u8]) -> Result<u16, Error> {
    match r {
        [lo, hi, ..] => Ok(u16::from_le_bytes([*lo, *hi])),
        _ => Err(Error::Malformed),
    }
}

/// Decode one HCI event packet (`04 code len data`).
fn parse(buf: &[u8]) -> Option<Packet> {
    let (&ty, rest) = buf.split_first()?;
    if ty != HCI_EVENT_PKT || rest.len() < 2 {
        return None;
    }
    let code = rest[0];
    let len = usize::from(rest[1]);
    let d = rest.get(2..2 + len)?;
    let u16_at = |i: usize| Some(u16::from_le_bytes([*d.get(i)?, *d.get(i + 1)?]));

    let packet = match code {
        EVT_CMD_COMPLETE => {
            let mut params = Vec::new();
            let _ = params.extend_from_slice(d.get(3..)?);
            Packet::CommandComplete {
                opcode: u16_at(1)?,
                params,
            }
        }
        EVT_CMD_STATUS => Packet::CommandStatus {
            opcode: u16_at(2)?,
            status: *d.first()?,
        },
        EVT_DISCONN_COMPLETE => Packet::Event(Event::Disconnected {
            handle: u16_at(1)?,
            reason: *d.get(3)?,
        }),
        EVT_LE_META if d.first() == Some(&LE_CONN_COMPLETE) => Packet::Event(Event::Connected {
            status: *d.get(1)?,
            handle: u16_at(2)?,
        }),
        EVT_VENDOR => match u16_at(0)? {
            ECODE_HAL_INITIALIZED => Packet::Event(Event::HalInitialized { reason: *d.get(2)? }),
            // MS layout: conn u16, attr u16, data_length u8, offset u16, data
            ECODE_GATT_ATTRIBUTE_MODIFIED => {
                let n = usize::from(*d.get(6)?);
                let mut data = Vec::new();
                let _ = data.extend_from_slice(d.get(9..9 + n)?);
                Packet::Event(Event::AttributeModified {
                    conn: u16_at(2)?,
                    attr: u16_at(4)?,
                    data,
                })
            }
            ECODE_GATT_TX_POOL_AVAILABLE => Packet::Event(Event::TxPoolAvailable),
            _ => Packet::Event(Event::Other { code }),
        },
        _ => Packet::Event(Event::Other { code }),
    };
    Some(packet)
}
