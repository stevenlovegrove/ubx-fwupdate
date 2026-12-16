//! The byte link to the receiver: a serial port (the ZED-F9P's own USB, or
//! UART1 through a USB-UART), or anything else that can carry bytes and,
//! where it means something, change its baud rate.

use std::io::{Read, Write};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

pub trait Link {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()>;
    /// Up to `buf.len()` bytes, waiting at most `timeout`; 0 when none came.
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize>;
    fn set_baud(&mut self, baud: u32) -> Result<()>;
    /// After the receiver reset itself: a USB port goes away and comes back
    /// (re-enumerates); a UART stays. Reopens at `baud`, waiting up to `wait`.
    fn reconnect(&mut self, baud: u32, wait: Duration) -> Result<()>;
    /// Whether baud rates mean anything (not on USB CDC).
    fn has_baud(&self) -> bool;
}

pub struct SerialLink {
    path: String,
    port: Option<Box<dyn serialport::SerialPort>>,
    usb: bool,
}

impl SerialLink {
    pub fn open(path: &str, baud: u32) -> Result<SerialLink> {
        // macOS names a USB CDC-ACM device cu.usbmodem*; Linux ttyACM*.
        let usb = path.contains("usbmodem") || path.contains("ttyACM");
        let port = serialport::new(path, baud).timeout(Duration::from_millis(50)).open().with_context(|| format!("opening {path}"))?;
        Ok(SerialLink { path: path.to_string(), port: Some(port), usb })
    }
    fn port(&mut self) -> Result<&mut Box<dyn serialport::SerialPort>> {
        self.port.as_mut().context("port closed (the receiver went away)")
    }
}

impl Link for SerialLink {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        let p = self.port()?;
        p.write_all(bytes)?;
        p.flush()?;
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize> {
        let p = self.port()?;
        p.set_timeout(timeout.max(Duration::from_millis(1)))?;
        match p.read(buf) {
            Ok(n) => Ok(n),
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut || e.kind() == std::io::ErrorKind::WouldBlock => Ok(0),
            Err(e) => Err(e).context("reading the port"),
        }
    }

    fn set_baud(&mut self, baud: u32) -> Result<()> {
        if !self.usb {
            self.port()?.set_baud_rate(baud)?;
        }
        Ok(())
    }

    fn reconnect(&mut self, baud: u32, wait: Duration) -> Result<()> {
        if !self.usb {
            return self.set_baud(baud);
        }
        self.port = None;
        let until = Instant::now() + wait;
        // Let the old device go before looking for the new one.
        std::thread::sleep(Duration::from_millis(700));
        loop {
            match serialport::new(&self.path, baud).timeout(Duration::from_millis(50)).open() {
                Ok(p) => {
                    self.port = Some(p);
                    return Ok(());
                }
                Err(e) if Instant::now() >= until => return Err(e).with_context(|| format!("{} did not come back in {wait:?}", self.path)),
                Err(_) => std::thread::sleep(Duration::from_millis(200)),
            }
        }
    }

    fn has_baud(&self) -> bool {
        !self.usb
    }
}
