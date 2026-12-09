//! Byte transports to the servo bus.
//!
//! Every Feetech exchange is "send one frame, then read a reply of known
//! length" (or no reply for broadcast and SYNC WRITE). [`Transport::transfer`]
//! captures exactly that, which lets the same bus code run over:
//!
//! * [`SerialTransport`]: a USB serial adapter wired to the servo bus (Seeed Bus
//!   Servo Driver Board in USB mode, Waveshare bus servo adapter, Feetech
//!   URT-1 / TTLinker). Works on Windows (`COM5`), Linux (`/dev/ttyUSB0`,
//!   `/dev/ttyACM0`) and macOS (`/dev/cu.usbserial-*`).
//! * [`NrfTransport`]: the nRF54L15 firmware's `ah xfer` shell command, so the
//!   PC drives servos wired to the XIAO nRF54L15 Sense.
//! * [`crate::sim::SimBus`]: simulated servos for tests and dry runs.

use std::io::{Read, Write};
use std::time::{Duration, Instant};

use crate::{Error, Result};

/// Something that can exchange Feetech frames with the servo bus.
pub trait Transport: Send {
    /// Send `tx`, then return exactly `rx_len` reply bytes (none if `rx_len` is 0).
    ///
    /// A missing or short reply is [`Error::Timeout`]; the caller decodes the bytes.
    fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>>;

    /// Short human-readable description (port name, "simulator", ...).
    fn describe(&self) -> String;

    /// Send `tx` (may be empty) and return every byte that arrives, raw.
    ///
    /// Unlike [`Transport::transfer`] nothing is assumed about the reply: the
    /// read stops when `window` has passed, or, once bytes have started to
    /// arrive after a non-empty `tx`, when the line has been quiet for
    /// [`SNIFF_IDLE`]. Echoed request bytes, overlapping replies from servos
    /// that share an ID, and noise at the wrong baud rate all come back as they
    /// are, which is what `ahand sniff` and `ahand scan` show when debugging a
    /// bus that does not answer.
    fn sniff(&mut self, tx: &[u8], window: Duration) -> Result<Vec<u8>> {
        let _ = (tx, window);
        Err(Error::Invalid(format!(
            "{} cannot capture raw bytes",
            self.describe()
        )))
    }

    /// The servo bus baud rate in use right now, if the transport knows it.
    fn baud(&mut self) -> Result<Option<u32>> {
        Ok(None)
    }

    /// Change the servo bus baud rate without closing the link.
    fn set_baud(&mut self, baud: u32) -> Result<()> {
        Err(Error::Invalid(format!(
            "{} cannot change the bus baud rate to {baud}",
            self.describe()
        )))
    }
}

/// Quiet time that ends a [`Transport::sniff`] once bytes have arrived.
///
/// Long enough for USB adapters that hold bytes back for up to 16 ms (FTDI's
/// default latency timer), short enough that a scan does not crawl.
pub const SNIFF_IDLE: Duration = Duration::from_millis(20);

/// Default time to wait for a servo reply over a direct serial link.
pub const DEFAULT_TIMEOUT: Duration = Duration::from_millis(50);

/// List serial ports on this machine (name and a short description).
pub fn list_ports() -> Result<Vec<(String, String)>> {
    let ports = serialport::available_ports()?;
    Ok(ports
        .into_iter()
        .map(|p| {
            let info = match p.port_type {
                serialport::SerialPortType::UsbPort(u) => format!(
                    "USB {:04x}:{:04x} {}",
                    u.vid,
                    u.pid,
                    u.product.or(u.manufacturer).unwrap_or_default()
                ),
                serialport::SerialPortType::BluetoothPort => "Bluetooth".into(),
                serialport::SerialPortType::PciPort => "PCI".into(),
                serialport::SerialPortType::Unknown => String::new(),
            };
            (p.port_name, info.trim().to_string())
        })
        .collect())
}

/// Direct connection to the servo bus through a USB serial adapter.
pub struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
    name: String,
    timeout: Duration,
    echo: bool,
}

impl SerialTransport {
    /// Open `port` at `baud` (Feetech factory default is 1 000 000).
    pub fn open(port: &str, baud: u32) -> Result<Self> {
        let handle = serialport::new(port, baud)
            .timeout(Duration::from_millis(5))
            .open()?;
        Ok(Self {
            port: handle,
            name: port.to_string(),
            timeout: DEFAULT_TIMEOUT,
            echo: false,
        })
    }

    /// Change how long to wait for a reply.
    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Set when TX and RX share one wire without a direction buffer, so every
    /// byte sent is read back before the reply. Adapters with a buffer (the
    /// Seeed and Waveshare boards) do not echo.
    pub fn with_echo(mut self, echo: bool) -> Self {
        self.echo = echo;
        self
    }

    fn read_n(&mut self, n: usize, deadline: Instant) -> Result<Option<Vec<u8>>> {
        let mut buf = vec![0u8; n];
        let mut got = 0;
        while got < n {
            if Instant::now() >= deadline {
                return Ok(None);
            }
            match self.port.read(&mut buf[got..]) {
                Ok(0) => {}
                Ok(k) => got += k,
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
        }
        Ok(Some(buf))
    }
}

impl Transport for SerialTransport {
    fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>> {
        // Drop stale bytes (late replies, line noise) before a new request.
        self.port.clear(serialport::ClearBuffer::Input)?;
        self.port.write_all(tx)?;
        self.port.flush()?;
        let deadline = Instant::now() + self.timeout;
        if self.echo && self.read_n(tx.len(), deadline)?.is_none() {
            return Err(Error::Timeout {
                id: tx.get(2).copied().unwrap_or(0),
            });
        }
        if rx_len == 0 {
            return Ok(Vec::new());
        }
        self.read_n(rx_len, deadline)?.ok_or(Error::Timeout {
            id: tx.get(2).copied().unwrap_or(0),
        })
    }

    fn describe(&self) -> String {
        self.name.clone()
    }

    fn sniff(&mut self, tx: &[u8], window: Duration) -> Result<Vec<u8>> {
        self.port.clear(serialport::ClearBuffer::Input)?;
        if !tx.is_empty() {
            self.port.write_all(tx)?;
            self.port.flush()?;
        }
        let deadline = Instant::now() + window;
        let mut out = Vec::new();
        let mut last: Option<Instant> = None;
        loop {
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            if let Some(t) = last {
                if !tx.is_empty() && now.duration_since(t) >= SNIFF_IDLE {
                    break;
                }
            }
            let mut buf = [0u8; 256];
            match self.port.read(&mut buf) {
                Ok(0) => {}
                Ok(n) => {
                    out.extend_from_slice(&buf[..n]);
                    last = Some(Instant::now());
                }
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
        }
        Ok(out)
    }

    fn baud(&mut self) -> Result<Option<u32>> {
        Ok(Some(self.port.baud_rate()?))
    }

    fn set_baud(&mut self, baud: u32) -> Result<()> {
        self.port.set_baud_rate(baud)?;
        Ok(())
    }
}

/// Talks to servos through the nRF54L15 firmware over its USB console.
///
/// Each frame is sent as one shell line, `ah xfer <rx_len> <hex>`, and the
/// firmware answers with a line `#OK <hex>` or `#ERR <reason>`. The servo bus
/// itself runs at 1 Mbaud on the nRF54L15; the console link only carries
/// these short lines.
pub struct NrfTransport {
    port: Box<dyn serialport::SerialPort>,
    name: String,
    timeout: Duration,
    pending: Vec<u8>,
    /// Servo reply timeout last set in the firmware with `ah timeout`.
    bus_timeout_ms: Option<u64>,
    /// The firmware's reply timeout before [`Transport::sniff`] changed it,
    /// put back before the next [`Transport::transfer`] and on drop.
    saved_bus_timeout_ms: Option<u64>,
    /// Most bytes one `ah xfer` line can return with this firmware.
    sniff_max: usize,
}

/// Most bytes [`NrfTransport::sniff`] asks `ah xfer` for on old firmware.
///
/// Firmware before 0.2.0 prints at most 63 bytes on one `#OK` line, so ask
/// for no more; an echo plus a ping reply is 12.
pub const NRF_SNIFF_MAX: usize = 63;

/// Firmware 0.2.0 and later print a whole frame on one `#OK` line.
pub const NRF_SNIFF_MAX_FULL: usize = feetech::packet::MAX_FRAME_LEN;

/// How many bytes one `ah xfer` line can carry, from the `ah version` reply
/// (`amazing-hand-fw 0.2.0 board=...`).
fn sniff_max_for(version_reply: &str) -> usize {
    let version = version_reply
        .split_whitespace()
        .skip_while(|w| *w != "amazing-hand-fw")
        .nth(1)
        .unwrap_or("");
    let mut parts = version.split('.').map(|p| p.parse::<u32>().unwrap_or(0));
    let (major, minor) = (parts.next().unwrap_or(0), parts.next().unwrap_or(0));
    if (major, minor) >= (0, 2) {
        NRF_SNIFF_MAX_FULL
    } else {
        NRF_SNIFF_MAX
    }
}

/// Console baud rate of the XIAO nRF54L15 (set in the board's devicetree).
pub const NRF_CONSOLE_BAUD: u32 = 115_200;

impl NrfTransport {
    /// Open the XIAO nRF54L15's USB serial port.
    pub fn open(port: &str) -> Result<Self> {
        let handle = serialport::new(port, NRF_CONSOLE_BAUD)
            .timeout(Duration::from_millis(10))
            .open()?;
        let mut t = Self {
            port: handle,
            name: port.to_string(),
            timeout: Duration::from_millis(500),
            pending: Vec::new(),
            bus_timeout_ms: None,
            saved_bus_timeout_ms: None,
            sniff_max: NRF_SNIFF_MAX,
        };
        // Wake the shell and make sure the firmware is there.
        let version = t.command("ah version")?;
        t.sniff_max = sniff_max_for(&version);
        Ok(t)
    }

    /// Put back the reply timeout [`Transport::sniff`] changed, if it did.
    fn restore_bus_timeout(&mut self) -> Result<()> {
        if let Some(ms) = self.saved_bus_timeout_ms {
            if self.bus_timeout_ms != Some(ms) {
                self.command(&format!("ah timeout {ms}"))?;
                self.bus_timeout_ms = Some(ms);
            }
        }
        Ok(())
    }

    /// Run one firmware shell command and return the text after `#OK`.
    pub fn command(&mut self, line: &str) -> Result<String> {
        self.port.clear(serialport::ClearBuffer::Input)?;
        self.pending.clear();
        self.port.write_all(line.as_bytes())?;
        self.port.write_all(b"\r\n")?;
        self.port.flush()?;
        let deadline = Instant::now() + self.timeout;
        loop {
            if let Some(reply) = self.next_marker_line()? {
                return reply;
            }
            if Instant::now() >= deadline {
                return Err(Error::Firmware(format!(
                    "no answer to `{line}` (is the firmware flashed?)"
                )));
            }
            let mut buf = [0u8; 256];
            match self.port.read(&mut buf) {
                Ok(n) => self.pending.extend_from_slice(&buf[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) => return Err(e.into()),
            }
        }
    }

    /// Run a long command (a demo loop) with a custom timeout.
    pub fn command_with_timeout(&mut self, line: &str, timeout: Duration) -> Result<String> {
        let old = std::mem::replace(&mut self.timeout, timeout);
        let r = self.command(line);
        self.timeout = old;
        r
    }

    fn next_marker_line(&mut self) -> Result<Option<Result<String>>> {
        while let Some(end) = self.pending.iter().position(|b| *b == b'\n') {
            let line: Vec<u8> = self.pending.drain(..=end).collect();
            let text = String::from_utf8_lossy(&line);
            if let Some(r) = parse_marker(&text) {
                return Ok(Some(r));
            }
        }
        Ok(None)
    }
}

/// Find `#OK ...` or `#ERR ...` in one console line (prompt and escape codes may surround it).
pub(crate) fn parse_marker(line: &str) -> Option<Result<String>> {
    if let Some(i) = line.find("#OK") {
        return Some(Ok(clean(&line[i + 3..])));
    }
    line.find("#ERR")
        .map(|i| Err(Error::Firmware(clean(&line[i + 4..]))))
}

fn clean(s: &str) -> String {
    s.chars()
        .filter(|c| !c.is_control())
        .collect::<String>()
        .trim()
        .to_string()
}

/// Encode bytes as lowercase hex.
pub fn to_hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Decode a hex string (whitespace ignored).
pub fn from_hex(s: &str) -> Result<Vec<u8>> {
    let digits: Vec<u8> = s.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    if digits.len() % 2 != 0 {
        return Err(Error::Firmware(format!("odd-length hex `{s}`")));
    }
    digits
        .chunks(2)
        .map(|pair| {
            let txt = std::str::from_utf8(pair).unwrap_or("??");
            u8::from_str_radix(txt, 16).map_err(|_| Error::Firmware(format!("bad hex `{s}`")))
        })
        .collect()
}

impl Drop for NrfTransport {
    /// The reply timeout is firmware state that outlives this process.
    fn drop(&mut self) {
        let _ = self.restore_bus_timeout();
    }
}

impl Transport for NrfTransport {
    fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>> {
        // A sniff window left in place would make the firmware wait longer
        // for a missing servo than this side waits for the firmware.
        self.restore_bus_timeout()?;
        let id = tx.get(2).copied().unwrap_or(0);
        match self.command(&format!("ah xfer {rx_len} {}", to_hex(tx))) {
            Ok(hex) => {
                let bytes = from_hex(&hex)?;
                if bytes.len() < rx_len {
                    Err(Error::Timeout { id })
                } else {
                    Ok(bytes)
                }
            }
            Err(Error::Firmware(msg)) if msg.starts_with("timeout") => Err(Error::Timeout { id }),
            Err(e) => Err(e),
        }
    }

    fn describe(&self) -> String {
        format!("{} (nRF bridge)", self.name)
    }

    /// Uses `ah xfer` with the largest reply length, so the firmware returns
    /// whatever reached its servo UART before its reply timeout (`ah timeout`,
    /// set here to `window` and put back before the next transfer). The
    /// firmware cannot listen without sending.
    fn sniff(&mut self, tx: &[u8], window: Duration) -> Result<Vec<u8>> {
        if tx.is_empty() {
            return Err(Error::Invalid(
                "the nRF firmware can only capture bytes after sending a frame".into(),
            ));
        }
        if self.saved_bus_timeout_ms.is_none() {
            let current = self.command("ah timeout")?;
            let ms = current.trim().parse::<u64>().map_err(|_| {
                Error::Firmware(format!("unexpected `ah timeout` reply `{current}`"))
            })?;
            self.saved_bus_timeout_ms = Some(ms);
            self.bus_timeout_ms = Some(ms);
        }
        let ms = window.as_millis().clamp(1, 5000) as u64;
        if self.bus_timeout_ms != Some(ms) {
            self.command(&format!("ah timeout {ms}"))?;
            self.bus_timeout_ms = Some(ms);
        }
        let line = format!("ah xfer {} {}", self.sniff_max, to_hex(tx));
        let hex = self.command_with_timeout(&line, window + Duration::from_millis(500))?;
        from_hex(&hex)
    }

    fn baud(&mut self) -> Result<Option<u32>> {
        let reply = self.command("ah baud")?;
        reply
            .trim()
            .parse::<u32>()
            .map(Some)
            .map_err(|_| Error::Firmware(format!("unexpected `ah baud` reply `{reply}`")))
    }

    fn set_baud(&mut self, baud: u32) -> Result<()> {
        self.command(&format!("ah baud {baud}")).map(|_| ())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hex_roundtrip() {
        let data = [0x00, 0xff, 0x12, 0xab];
        assert_eq!(to_hex(&data), "00ff12ab");
        assert_eq!(from_hex("00ff12ab").unwrap(), data);
        assert_eq!(from_hex("00 FF 12 AB").unwrap(), data);
        assert!(from_hex("abc").is_err());
        assert!(from_hex("zz").is_err());
    }

    #[test]
    fn sniff_length_follows_firmware_version() {
        assert_eq!(
            sniff_max_for("amazing-hand-fw 0.1.0 board=xiao model=scs0009 hands=1 baud=1000000"),
            NRF_SNIFF_MAX
        );
        assert_eq!(
            sniff_max_for("amazing-hand-fw 0.2.0 board=xiao model=scs0009 hands=1 baud=1000000"),
            NRF_SNIFF_MAX_FULL
        );
        assert_eq!(
            sniff_max_for("amazing-hand-fw 1.0.3 board=x"),
            NRF_SNIFF_MAX_FULL
        );
        assert_eq!(sniff_max_for("garbage"), NRF_SNIFF_MAX);
    }

    #[test]
    fn finds_markers_around_prompt_noise() {
        assert_eq!(parse_marker("#OK fffe\r\n").unwrap().unwrap(), "fffe");
        assert_eq!(
            parse_marker("\x1b[1;32mah> \x1b[m#OK 01\r")
                .unwrap()
                .unwrap(),
            "01"
        );
        assert!(parse_marker("ah> ah xfer 6 ffff").is_none());
        match parse_marker("#ERR timeout\r\n") {
            Some(Err(Error::Firmware(m))) => assert_eq!(m, "timeout"),
            other => panic!("{other:?}"),
        }
    }
}
