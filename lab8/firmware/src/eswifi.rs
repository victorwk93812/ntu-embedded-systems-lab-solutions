//! Driver for the Inventek ISM43362 ("eS-WiFi") module over SPI.
//!
//! The module runs its own TCP/IP stack and speaks a text AT-command protocol.
//! Transport and command sequences follow ST's reference C driver
//! (`es_wifi_io.c` / `es_wifi.c` in STM32CubeL4, B-L475E-IOT01A WiFi examples),
//! cross-checked against Zephyr's `eswifi_bus_spi.c`.
//!
//! SPI transport rules:
//! * 16-bit frames, mode 0, MSB first. A byte pair `[b0, b1]` travels as the word
//!   `u16::from_le_bytes([b0, b1])`, which is exactly what ST's C code produces when
//!   it hands a `uint8_t*` buffer to a 16-bit SPI transmit on a little-endian MCU.
//! * Host → module data is padded to an even length with `\n`.
//!   Module → host data is padded with 0x15 (NAK).
//! * CMD/DATA READY (DRDY) high means "I will accept a command" before a command,
//!   and "I have response bytes" after one.
//!
//! Generic over embedded-hal traits: any `SpiBus<u16>`, any output pins, and a
//! ready input that can be awaited (`Wait`).

use core::fmt::Write as _;

use defmt::warn;

use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::SpiBus;
use embedded_hal_async::digital::Wait;
use heapless::String;

/// Response buffer. ST's driver treats more than 2000 bytes as a runaway module.
const RESP_CAP: usize = 2048;
/// Hard cap on words read in one response, so a stuck DRDY cannot hang us.
const MAX_RESP_WORDS: usize = RESP_CAP;
/// ST's `ES_WIFI_PAYLOAD_SIZE`: the most bytes one `S3` may carry.
pub const MAX_PAYLOAD: usize = 1200;

const OK: &[u8] = b"\r\nOK\r\n> ";
const PROMPT: &[u8] = b"\r\n> ";
const NAK_PAD: u8 = 0x15;

/// Default time the module may take to answer an ordinary command.
const CMD_TIMEOUT: Duration = Duration::from_secs(5);
/// Joining an access point includes the WPA handshake and DHCP.
const JOIN_TIMEOUT: Duration = Duration::from_secs(30);
const SCAN_TIMEOUT: Duration = Duration::from_secs(15);

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    /// SPI peripheral reported an error.
    Spi,
    /// A GPIO operation failed (infallible on STM32, kept for trait generality).
    Pin,
    /// DRDY did not reach the expected level in time.
    Timeout,
    /// The boot prompt after reset was not `\r\n> `.
    BadPrompt,
    /// The module answered `ERROR` or `-1` (for sends: usually the peer closed).
    Module,
    /// The reply ended without `OK`.
    Unexpected,
    /// A reply did not have the expected shape.
    Parse,
    /// A command or response did not fit its buffer.
    TooLong,
}

pub struct EsWifi<SPI, CS, RST, DRDY> {
    spi: SPI,
    cs: CS,
    rst: RST,
    drdy: DRDY,
    resp: [u8; RESP_CAP],
    resp_len: usize,
}

impl<SPI, CS, RST, DRDY> EsWifi<SPI, CS, RST, DRDY>
where
    SPI: SpiBus<u16>,
    CS: OutputPin,
    RST: OutputPin,
    DRDY: InputPin + Wait,
{
    pub const fn new(spi: SPI, cs: CS, rst: RST, drdy: DRDY) -> Self {
        Self {
            spi,
            cs,
            rst,
            drdy,
            resp: [0; RESP_CAP],
            resp_len: 0,
        }
    }

    // ---------------------------------------------------------------- transport

    /// Hardware reset, then read and check the boot prompt (`15 15 \r \n > ␠`).
    pub async fn reset(&mut self) -> Result<(), Error> {
        self.cs_high()?;
        self.rst.set_low().map_err(|_| Error::Pin)?;
        Timer::after_millis(10).await;
        self.rst.set_high().map_err(|_| Error::Pin)?;
        Timer::after_millis(500).await;

        self.wait_drdy_high(Duration::from_secs(2)).await?;
        self.cs_low()?;
        Timer::after_micros(15).await;
        let read = self.read_while_ready();
        self.cs_high()?;
        read?;

        let prompt = trim_nak(&self.resp[..self.resp_len]);
        if prompt == PROMPT {
            Ok(())
        } else {
            Err(Error::BadPrompt)
        }
    }

    /// One command/response exchange. `parts` are sent back to back in a single
    /// chip-select window (a command, optionally followed by a data payload).
    /// Returns the raw reply, trailing NAK padding removed, `OK` still attached.
    async fn exchange(&mut self, parts: &[&[u8]], timeout: Duration) -> Result<&[u8], Error> {
        // Command phase: module must be ready to listen.
        self.wait_drdy_high(CMD_TIMEOUT).await?;
        self.cs_low()?;
        Timer::after_micros(15).await;
        let sent = self.write_padded(parts);
        self.cs_high()?;
        sent?;

        // Releasing CS hands the command over; the module drops DRDY while it works.
        // Wait for that drop first, or we would mistake the old "ready to listen"
        // level for "response ready". It happens within microseconds, so a short
        // spin is cheaper than arming an interrupt.
        let t0 = Instant::now();
        while self.drdy_is_high() && t0.elapsed() < Duration::from_millis(2) {}

        // Response phase: DRDY rises when the reply is buffered.
        self.wait_drdy_high(timeout).await?;
        self.cs_low()?;
        Timer::after_micros(15).await;
        let read = self.read_while_ready();
        self.cs_high()?;
        read?;

        Ok(&self.resp[..self.resp_len])
    }

    /// `exchange` + classify the reply.
    /// On failure, logs which command failed and (unless it may contain
    /// credentials) what the module answered.
    async fn cmd(&mut self, parts: &[&[u8]], timeout: Duration) -> Result<&[u8], Error> {
        let name = command_name(parts.first().copied().unwrap_or_default());
        let verdict = match self.exchange(parts, timeout).await {
            Err(e) => {
                warn!("eS-WiFi `{}`: {}", name, e);
                return Err(e);
            }
            Ok(reply) if contains(reply, OK) => Ok(()),
            Ok(reply) if contains(reply, b"ERROR") => Err(Error::Module),
            Ok(_) => Err(Error::Unexpected),
        };
        let reply = &self.resp[..self.resp_len];
        match verdict {
            Ok(()) => Ok(reply),
            Err(e) => {
                if matches!(name, "C1" | "C2" | "C?") {
                    warn!(
                        "eS-WiFi `{}` failed: {} (reply hidden, may echo credentials)",
                        name, e
                    );
                } else {
                    warn!("eS-WiFi `{}` failed: {}, reply: {=[u8]:a}", name, e, reply);
                }
                Err(e)
            }
        }
    }

    fn write_padded(&mut self, parts: &[&[u8]]) -> Result<(), Error> {
        let mut words = [0u16; 32];
        let mut n = 0;
        let mut odd: Option<u8> = None;
        for &b in parts.iter().flat_map(|p| p.iter()) {
            match odd.take() {
                None => odd = Some(b),
                Some(first) => {
                    words[n] = u16::from_le_bytes([first, b]);
                    n += 1;
                    if n == words.len() {
                        self.spi.write(&words).map_err(|_| Error::Spi)?;
                        n = 0;
                    }
                }
            }
        }
        if let Some(first) = odd {
            words[n] = u16::from_le_bytes([first, b'\n']);
            n += 1;
        }
        self.spi.write(&words[..n]).map_err(|_| Error::Spi)?;
        self.spi.flush().map_err(|_| Error::Spi)
    }

    /// Clock words out while DRDY stays high. The module lowers DRDY after the
    /// last word. Bytes beyond the buffer are drained but dropped, so the
    /// protocol stays in sync; the caller then gets `TooLong`.
    fn read_while_ready(&mut self) -> Result<(), Error> {
        let mut len = 0;
        let mut overflow = false;
        let mut words = 0;
        while self.drdy_is_high() {
            words += 1;
            if words > MAX_RESP_WORDS * 2 {
                return Err(Error::Timeout);
            }
            let mut w = [0x0A0Au16]; // dummy "\n\n" on MOSI while reading
            self.spi.transfer_in_place(&mut w).map_err(|_| Error::Spi)?;
            for b in w[0].to_le_bytes() {
                if len < RESP_CAP {
                    self.resp[len] = b;
                    len += 1;
                } else {
                    overflow = true;
                }
            }
        }
        while len > 0 && self.resp[len - 1] == NAK_PAD {
            len -= 1;
        }
        self.resp_len = len;
        if overflow {
            Err(Error::TooLong)
        } else {
            Ok(())
        }
    }

    async fn wait_drdy_high(&mut self, timeout: Duration) -> Result<(), Error> {
        with_timeout(timeout, self.drdy.wait_for_high())
            .await
            .map_err(|_| Error::Timeout)?
            .map_err(|_| Error::Pin)
    }

    fn drdy_is_high(&mut self) -> bool {
        self.drdy.is_high().unwrap_or(false)
    }

    fn cs_low(&mut self) -> Result<(), Error> {
        self.cs.set_low().map_err(|_| Error::Pin)
    }

    fn cs_high(&mut self) -> Result<(), Error> {
        self.cs.set_high().map_err(|_| Error::Pin)
    }

    // ---------------------------------------------------------------- commands

    /// `I?`: product name and firmware version, e.g.
    /// `ISM43362-M3G-L44-SPI,C3.5.2.5.STM,...`.
    pub async fn firmware_info(&mut self) -> Result<&str, Error> {
        let reply = self.cmd(&[b"I?\r\n"], CMD_TIMEOUT).await?;
        Ok(first_line(reply))
    }

    /// `F0`: scan for access points. Diagnostic only; the reply format differs
    /// between module firmware versions, so it is returned raw.
    pub async fn scan(&mut self) -> Result<&str, Error> {
        let reply = self.cmd(&[b"F0\r"], SCAN_TIMEOUT).await?;
        Ok(strip_ok(reply))
    }

    /// Join an access point: `C1=ssid`, `C2=password`, `C3=security`, `C0`.
    /// Security: 0 open, 1 WEP, 2 WPA, 3 WPA2, 4 WPA/WPA2 mixed.
    /// Nothing here is logged: C2 and the replies echo the password.
    pub async fn join(&mut self, ssid: &str, password: &str, security: u8) -> Result<(), Error> {
        let mut c: String<100> = String::new();
        write!(c, "C1={ssid}\r").map_err(|_| Error::TooLong)?;
        self.cmd(&[c.as_bytes()], CMD_TIMEOUT).await?;

        c.clear();
        write!(c, "C2={password}\r").map_err(|_| Error::TooLong)?;
        self.cmd(&[c.as_bytes()], CMD_TIMEOUT).await?;

        c.clear();
        write!(c, "C3={security}\r").map_err(|_| Error::TooLong)?;
        self.cmd(&[c.as_bytes()], CMD_TIMEOUT).await?;

        self.cmd(&[b"C0\r"], JOIN_TIMEOUT).await?;
        Ok(())
    }

    /// `C?`: connection settings; comma field 5 is our IPv4 address.
    /// Field 1 is the password, so the reply itself must never be logged.
    pub async fn ip_address(&mut self) -> Result<[u8; 4], Error> {
        let reply = self.cmd(&[b"C?\r"], CMD_TIMEOUT).await?;
        let body =
            core::str::from_utf8(reply.get(2..).ok_or(Error::Parse)?).map_err(|_| Error::Parse)?;
        body.split(',')
            .nth(5)
            .and_then(parse_ipv4)
            .ok_or(Error::Parse)
    }

    /// Start a TCP server on socket 0, exactly ST's `ES_WIFI_StartServerSingleConn`:
    /// socket, TCP keep-alive, protocol TCP, backlog 1, local port, start listening.
    pub async fn start_server(&mut self, port: u16) -> Result<(), Error> {
        self.cmd(&[b"P0=0\r"], CMD_TIMEOUT).await?;
        self.cmd(&[b"PK=1,3000\r"], CMD_TIMEOUT).await?;
        self.cmd(&[b"P1=0\r"], CMD_TIMEOUT).await?;
        self.cmd(&[b"P8=1\r"], CMD_TIMEOUT).await?;
        let mut c: String<16> = String::new();
        write!(c, "P2={port}\r").map_err(|_| Error::TooLong)?;
        self.cmd(&[c.as_bytes()], CMD_TIMEOUT).await?;
        self.cmd(&[b"P5=11\r"], CMD_TIMEOUT).await?;
        // Write timeout for S3, in ms. Set once; ST re-sends it before every write.
        self.cmd(&[b"S2=1000\r"], CMD_TIMEOUT).await?;
        Ok(())
    }

    /// Is a client connected? Same method as ST's `ES_WIFI_WaitServerConnection`
    /// over SPI: flush the async message queue (`MR`, mandatory on SPI), then
    /// read the transport status (`P?`). `0,0.0.0.0,...` means nobody.
    pub async fn connected_client(&mut self) -> Result<Option<([u8; 4], u16)>, Error> {
        // MR's content (async notices such as "Accepted ...") is not needed; only a
        // transport failure matters here, so the reply is not classified.
        self.exchange(&[b"MR\r"], CMD_TIMEOUT).await?;
        let reply = self.cmd(&[b"P?\r"], CMD_TIMEOUT).await?;
        let body =
            core::str::from_utf8(reply.get(2..).ok_or(Error::Parse)?).map_err(|_| Error::Parse)?;
        if body.starts_with("0,0.0.0.0,") {
            return Ok(None);
        }
        let mut fields = body.split(',');
        let ip = fields.nth(1).and_then(parse_ipv4).ok_or(Error::Parse)?;
        let port = fields
            .nth(2)
            .and_then(|p| p.trim().parse().ok())
            .unwrap_or(0);
        Ok(Some((ip, port)))
    }

    /// Send `payload` to the connected client: `S3=<len>\r` + data, one CS window.
    pub async fn send(&mut self, payload: &[u8]) -> Result<(), Error> {
        if payload.len() > MAX_PAYLOAD {
            return Err(Error::TooLong);
        }
        let mut c: String<12> = String::new();
        write!(c, "S3={:04}\r", payload.len()).map_err(|_| Error::TooLong)?;
        let reply = self.cmd(&[c.as_bytes(), payload], CMD_TIMEOUT).await?;
        // ST treats "-1" in an otherwise OK reply as a failed send.
        if contains(reply, b"-1\r\n") {
            Err(Error::Module)
        } else {
            Ok(())
        }
    }

    /// Drop the current client and go back to accepting (`P5=10`).
    pub async fn close_client(&mut self) -> Result<(), Error> {
        self.cmd(&[b"P0=0\r"], CMD_TIMEOUT).await?;
        self.cmd(&[b"P5=10\r"], CMD_TIMEOUT).await?;
        Ok(())
    }
}

// ------------------------------------------------------------------ parsing

fn contains(haystack: &[u8], needle: &[u8]) -> bool {
    haystack.windows(needle.len()).any(|w| w == needle)
}

fn trim_nak(b: &[u8]) -> &[u8] {
    let start = b.iter().position(|&x| x != NAK_PAD).unwrap_or(b.len());
    &b[start..]
}

/// The reply without its leading `\r\n` and trailing `\r\nOK\r\n> `.
fn strip_ok(reply: &[u8]) -> &str {
    let body = reply.strip_prefix(b"\r\n").unwrap_or(reply);
    let end = body
        .windows(OK.len())
        .position(|w| w == OK)
        .unwrap_or(body.len());
    core::str::from_utf8(&body[..end]).unwrap_or("<non-utf8>")
}

fn first_line(reply: &[u8]) -> &str {
    strip_ok(reply).lines().next().unwrap_or("")
}

fn parse_ipv4(s: &str) -> Option<[u8; 4]> {
    let mut out = [0u8; 4];
    let mut parts = s.trim().split('.');
    for o in &mut out {
        *o = parts.next()?.parse().ok()?;
    }
    if parts.next().is_some() {
        None
    } else {
        Some(out)
    }
}

/// `C1=secret\r` → `C1`, `I?\r\n` → `I?`: enough to identify a command
/// without ever printing its argument.
fn command_name(cmd: &[u8]) -> &str {
    let end = cmd
        .iter()
        .position(|&b| b == b'=' || b == b'\r')
        .unwrap_or(cmd.len());
    core::str::from_utf8(&cmd[..end]).unwrap_or("?")
}
