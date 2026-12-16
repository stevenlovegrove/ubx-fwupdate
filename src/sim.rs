//! A simulated ZED-F9P, answering as the protocol model in [`crate::session`]
//! says the real one does: its firmware (MON-VER, MON-HW3, UPD-07 into the
//! ROM), its ROM loader (UPD-07 01, 06, 08, 19, 0B, 0C, 16, 0D, 0E) and a
//! NOR flash (erase to FF, writes only clear bits). For the tests, and for
//! `ubx-fwupdate sim` (to drive anything that speaks the protocol).
//! It only knows what the model knows: agreeing with it proves the tool
//! follows the model, not that the model is right.

use std::collections::VecDeque;
use std::time::Duration;

use anyhow::Result;

use crate::link::Link;
use crate::session::*;
use crate::ubx::{self, frame, Framer, MonVer};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    App,
    Rom,
    Loader,
}

/// Faults to inject.
#[derive(Clone, Debug, Default)]
pub struct Faults {
    /// Drop the reply (ACK and status) to the n-th write (0-based) once.
    pub drop_write_reply: Option<usize>,
    /// NAK the FIS.
    pub nak_fis: bool,
    /// Flip a byte in flash before each verify (so it fails).
    pub corrupt: bool,
    /// Flip a byte before the first verify only.
    pub corrupt_once: bool,
    /// Faults on the n-th erase or write.
    pub on: Vec<Fault>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Erase,
    Write,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// No ACK, no status (the operation done).
    Drop,
    /// ACK-NAK and status 0, nothing done.
    Nak,
    /// ACK, then status 0, nothing done.
    Fail,
    /// The status but no ACK.
    NoAck,
    /// The ACK but no status.
    NoStatus,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    pub target: Target,
    /// Which (0-based), counting every message of the target, repeats included.
    pub n: usize,
    pub action: Action,
    /// Also for every later message to the same offset (a persistent fault).
    pub sticky: bool,
}

impl std::str::FromStr for Fault {
    type Err = String;
    /// `write:5:drop`, `erase:3:nak:sticky`
    fn from_str(s: &str) -> Result<Fault, String> {
        let parts: Vec<&str> = s.split(':').collect();
        let target = match parts.first() {
            Some(&"write") => Target::Write,
            Some(&"erase") => Target::Erase,
            _ => return Err("write|erase:N:drop|nak|fail|noack|nostatus[:sticky]".into()),
        };
        let n = parts.get(1).and_then(|n| n.parse().ok()).ok_or("N")?;
        let action = match parts.get(2) {
            Some(&"drop") => Action::Drop,
            Some(&"nak") => Action::Nak,
            Some(&"fail") => Action::Fail,
            Some(&"noack") => Action::NoAck,
            Some(&"nostatus") => Action::NoStatus,
            _ => return Err("action: drop|nak|fail|noack|nostatus".into()),
        };
        Ok(Fault { target, n, action, sticky: parts.get(3) == Some(&"sticky") })
    }
}

pub struct SimReceiver {
    pub mode: Mode,
    pub app: MonVer,
    pub rom: MonVer,
    pub man: u16,
    pub dev: u16,
    pub sector_size: usize,
    pub flash: Vec<u8>,
    pub fis: Option<Vec<u8>>,
    pub faults: Faults,
    pub writes: usize,
    pub erases: usize,
    /// Erase messages received (repeats and refused ones included).
    pub erase_msgs: usize,
    /// Offsets whose operations fail for good (sticky faults).
    sticky: Vec<(Target, usize, Action)>,
    /// What was injected, for the log.
    pub injected: Vec<String>,
    pub verifies: usize,
    /// Offsets of every write received.
    pub write_offsets: Vec<usize>,
    /// Bytes written to a non-erased place (a NOR flash would AND them).
    pub overwrites: usize,
    pub stopped_gnss: bool,
    /// The port the host is on (CFG-PRT portID: 1 UART1, 3 USB) and its baud rate.
    pub port_id: u8,
    pub baud: u32,
    pub rebooted_into: Option<MonVer>,
    pub log: Vec<String>,
    framer: Framer,
    out: VecDeque<u8>,
}

impl SimReceiver {
    /// A ZED-F9P like the owner's (HPG 1.13, ROM BASE 0x118B2060) on a
    /// Winbond W25Q16-like flash (0xEF 0x4015: 512 × 4 KiB).
    pub fn zed_f9p() -> Self {
        SimReceiver {
            mode: Mode::App,
            app: MonVer {
                sw: "EXT CORE 1.00 (f10c36)".into(),
                hw: "00190000".into(),
                ext: ["ROM BASE 0x118B2060", "FWVER=HPG 1.13", "PROTVER=27.12", "MOD=ZED-F9P", "GPS;GLO;GAL;BDS", "SBAS;QZSS"].map(String::from).to_vec(),
            },
            // The owner's unit's ROM, as it answers MON-VER (2026-12-16; byte-exact, see tests).
            rom: MonVer { sw: "ROM BOOT 1.02 (a11814)".into(), hw: "00190000".into(), ext: vec!["PROTVER=26.00".into(), "MOD=ZED-F9P".into()] },
            man: 0xEF,
            dev: 0x4015,
            sector_size: 4096,
            flash: vec![0x5A; 512 * 4096], // the old firmware
            fis: None,
            faults: Faults::default(),
            writes: 0,
            erases: 0,
            erase_msgs: 0,
            sticky: vec![],
            injected: vec![],
            verifies: 0,
            write_offsets: vec![],
            overwrites: 0,
            stopped_gnss: false,
            port_id: 1,
            baud: 9600,
            rebooted_into: None,
            log: vec![],
            framer: Framer::new(),
            out: VecDeque::new(),
        }
    }

    /// The fault for the n-th message of `target` at `off`, if any.
    fn fault(&mut self, target: Target, n: usize, off: usize) -> Option<Action> {
        if let Some(&(_, _, a)) = self.sticky.iter().find(|(t, o, _)| *t == target && *o == off) {
            self.injected.push(format!("{target:?} #{n} at 0x{off:06X}: {a:?} (sticky)"));
            return Some(a);
        }
        let f = self.faults.on.iter().find(|f| f.target == target && f.n == n).copied()?;
        if f.sticky {
            self.sticky.push((target, off, f.action));
        }
        self.injected.push(format!("{target:?} #{n} at 0x{off:06X}: {:?}", f.action));
        Some(f.action)
    }

    /// Answers an erase or write as `fault` says: ACK and status `ok`, or the fault.
    fn answer(&mut self, id: u8, off: &[u8], ok: bool, fault: Option<Action>) {
        let (ack, status) = match fault {
            None => (Some(ok), Some(ok)),
            Some(Action::Drop) => (None, None),
            Some(Action::Nak) => (Some(false), Some(false)),
            Some(Action::Fail) => (Some(true), Some(false)),
            Some(Action::NoAck) => (None, Some(ok)),
            Some(Action::NoStatus) => (Some(ok), None),
        };
        if let Some(a) = ack {
            self.ack(id, a);
        }
        if let Some(st) = status {
            let mut r = off[..4].to_vec();
            r.push(st as u8);
            self.reply(ubx::CLS_UPD, id, &r);
        }
    }

    fn reply(&mut self, class: u8, id: u8, p: &[u8]) {
        self.out.extend(frame(class, id, p));
    }
    fn ack(&mut self, id: u8, ok: bool) {
        self.reply(ubx::CLS_ACK, if ok { ubx::ACK_ACK } else { ubx::ACK_NAK }, &[ubx::CLS_UPD, id]);
    }

    /// Takes bytes from the host.
    pub fn input(&mut self, bytes: &[u8]) {
        for f in self.framer.push(bytes) {
            self.log.push(format!("{:?} {:02X}-{:02X} [{}]", self.mode, f.class, f.id, f.payload.len()));
            self.handle(f.class, f.id, &f.payload);
        }
    }

    /// Bytes for the host.
    pub fn output(&mut self, max: usize) -> Vec<u8> {
        let n = max.min(self.out.len());
        self.out.drain(..n).collect()
    }

    fn handle(&mut self, class: u8, id: u8, p: &[u8]) {
        // ubxfwupdate.exe sends the loader's commands to the ROM directly
        // (traced); Sunray starts a loader task first. Both are answered.
        let mode = if self.mode == Mode::Rom && !(class == ubx::CLS_UPD && id == UPD_SAFEBOOT) { Mode::Loader } else { self.mode };
        let le = |b: &[u8]| u32::from_le_bytes(b[..4].try_into().unwrap()) as usize;
        match (mode, class, id) {
            (_, ubx::CLS_MON, ubx::MON_VER) if p.is_empty() => {
                let v = if self.mode == Mode::App { self.app.clone() } else { self.rom.clone() };
                self.reply(class, id, &v.to_payload());
            }
            (Mode::Rom | Mode::Loader, ubx::CLS_MON, 0x28) if p.is_empty() => {
                // MON-GNSS, as the owner's ROM answers it.
                self.reply(class, id, &[0x00, 0x0f, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00]);
            }
            (Mode::App, ubx::CLS_MON, ubx::MON_HW3) if p.is_empty() => {
                let mut hw3 = vec![0u8; 22];
                hw3[1] = 34;
                hw3[2] = 0x01; // rtcCalib, not safeBoot
                self.reply(class, id, &hw3);
            }
            (_, ubx::CLS_UPD, UPD_ROM_CRC) if p.is_empty() => {
                // The owner's unit's answer (2026-12-16): 0, a CRC of the ROM, the ROM BASE.
                let mut r = 0u32.to_le_bytes().to_vec();
                r.extend(0x2AC0_B152u32.to_le_bytes());
                r.extend(0x118B_2060u32.to_le_bytes());
                self.reply(class, id, &r);
                self.ack(id, true);
            }
            (_, ubx::CLS_CFG, ubx::CFG_PRT) if p.is_empty() || p == [self.port_id] => {
                // As the owner's unit answers (UART1: mode 0x8C0, UBX+NMEA+RTCM3 in and out).
                let mut r = vec![self.port_id, 0, 0, 0];
                if self.port_id == 3 {
                    r.extend([0u8; 8]);
                } else {
                    r.extend(0x08C0u32.to_le_bytes());
                    r.extend(self.baud.to_le_bytes());
                }
                // The ROM's protocols (owner's unit): USB UBX+NMEA+RTCM in, UBX+NMEA out; UART1 UBX only once set.
                let rom = self.mode != Mode::App;
                r.extend(match (rom, self.port_id) {
                    (true, 3) => [0x07, 0, 0x03, 0, 0, 0, 0, 0],
                    (true, _) => [0x01, 0, 0x01, 0, 0, 0, 0, 0],
                    _ => [0x23, 0, 0x23, 0, 0, 0, 0, 0],
                });
                self.reply(class, id, &r);
                self.reply(ubx::CLS_ACK, ubx::ACK_ACK, &[class, id]);
            }
            (_, ubx::CLS_CFG, ubx::CFG_PRT) if p.len() == 20 => {
                self.reply(ubx::CLS_ACK, ubx::ACK_ACK, &[class, id]);
                if p[0] == self.port_id && self.port_id != 3 {
                    self.baud = u32::from_le_bytes(p[8..12].try_into().unwrap());
                }
            }
            (Mode::App, ubx::CLS_UPD, UPD_SAFEBOOT) if p.is_empty() => {
                // Resets into the ROM: nothing answered.
                self.mode = Mode::Rom;
            }
            (Mode::Rom, ubx::CLS_UPD, UPD_SAFEBOOT) if p == [1] => {
                self.mode = Mode::Loader;
                self.ack(id, true);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_LOADER_VERSION) if p.is_empty() => {
                self.reply(class, id, &[0x51]); // the owner's ROM 1.02
                self.ack(id, true);
            }
            (Mode::Loader, ubx::CLS_CFG, ubx::CFG_RST) if p == STOP_GNSS => self.stopped_gnss = true,
            (Mode::Loader, ubx::CLS_UPD, UPD_FLASH_ID) if p == FLASH_ID_ARG.to_le_bytes() => {
                let mut r = 0u32.to_le_bytes().to_vec();
                r.extend(self.man.to_le_bytes());
                r.extend(self.dev.to_le_bytes());
                self.reply(class, id, &r);
                self.ack(id, true);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_FIS) => {
                let ok = !self.faults.nak_fis && p.len() == 72;
                if ok {
                    self.fis = Some(p.to_vec());
                }
                self.ack(id, ok);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_CHIP_ERASE) if self.fis.is_some() => {
                self.flash.fill(0xFF);
                self.ack(id, true);
                self.reply(class, id, &[1]);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_SECTOR_ERASE) if self.fis.is_some() && p.len() == 4 => {
                let off = le(p);
                let n = self.erase_msgs;
                self.erase_msgs += 1;
                let fault = self.fault(Target::Erase, n, off);
                let ok = off % self.sector_size == 0 && off < self.flash.len();
                let done = ok && !matches!(fault, Some(Action::Nak) | Some(Action::Fail));
                if done {
                    self.flash[off..off + self.sector_size].fill(0xFF);
                    self.erases += 1;
                }
                self.answer(id, p, ok, fault);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_WRITE) if self.fis.is_some() && p.len() >= 8 => {
                let (off, len) = (le(p), le(&p[4..]));
                let data = &p[8..];
                let ok = len == data.len() && off + len <= self.flash.len();
                let n = self.writes;
                self.writes += 1;
                self.write_offsets.push(off);
                let fault = self.fault(Target::Write, n, off);
                if ok && !matches!(fault, Some(Action::Nak) | Some(Action::Fail)) {
                    for (k, &b) in data.iter().enumerate() {
                        if self.flash[off + k] != 0xFF {
                            self.overwrites += 1;
                        }
                        self.flash[off + k] &= b;
                    }
                }
                if self.faults.drop_write_reply == Some(n) {
                    self.faults.drop_write_reply = None;
                    return;
                }
                self.answer(id, p, ok, fault);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_VERIFY) if p.len() == 18 && p[..6] == VERIFY_PREFIX => {
                self.verifies += 1;
                if self.faults.corrupt || (self.faults.corrupt_once && self.verifies == 1) {
                    self.flash[100] ^= 1;
                    self.injected.push(format!("verify #{}: a flipped bit", self.verifies));
                }
                let size = le(&p[6..]);
                let want = (le(&p[10..]) as u32, le(&p[14..]) as u32);
                let ok = size <= self.flash.len() && size % 4 == 0 && crate::image::verify_sums(&self.flash[..size]) == want;
                let mut r = p[6..10].to_vec();
                r.push(ok as u8);
                self.reply(class, id, &r);
            }
            (Mode::Loader, ubx::CLS_UPD, UPD_REBOOT) => {
                self.mode = Mode::App;
                let mut v = self.app.clone();
                for e in v.ext.iter_mut() {
                    if e.starts_with("FWVER=") {
                        *e = "FWVER=HPG 1.51".into();
                    }
                }
                v.sw = "EXT CORE 1.00 (9e1716)".into();
                self.app = v.clone();
                self.rebooted_into = Some(v);
            }
            _ => {
                // Unknown in this mode: the real receiver NAKs some, ignores others.
                self.log.push("  (ignored)".into());
            }
        }
    }
}

impl Link for SimReceiver {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        self.input(bytes);
        Ok(())
    }
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize> {
        let b = self.output(buf.len());
        if b.is_empty() {
            std::thread::sleep(timeout.min(Duration::from_millis(1)));
        }
        buf[..b.len()].copy_from_slice(&b);
        Ok(b.len())
    }
    fn set_baud(&mut self, _baud: u32) -> Result<()> {
        Ok(())
    }
    fn reconnect(&mut self, _baud: u32, _wait: Duration) -> Result<()> {
        Ok(())
    }
    fn has_baud(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_roms_answers_are_the_owners_units_byte_for_byte() {
        // Captured from the Facet's ZED in safeboot, 2026-12-16 (read-only polls over USB).
        let real: &[(&[u8], &str)] = &[
            (&[0x0A, 0x04], "b5620a046400524f4d20424f4f5420312e303220286131313831342900000000000000003030313930303030000050524f545645523d32362e303000000000000000000000000000000000004d4f443d5a45442d46395000000000000000000000000000000000000000516f"),
            (&[0x09, 0x25], "b56209250c000000000052b1c02a60208b114323b5620501020009253662"),
            (&[0x06, 0x00], "b56206001400030000000000000000000000070003000000000027ceb5620501020006000e37"),
            (&[0x0A, 0x37], ""),
            (&[0x0A, 0x28], "b5620a280800000f0000040000004df9"),
            (&[0x09, 0x06], "b56209060100516199b5620501020009061743"),
        ];
        for (ci, want) in real {
            let mut sim = SimReceiver::zed_f9p();
            sim.mode = Mode::Rom;
            sim.port_id = 3;
            sim.input(&ubx::frame(ci[0], ci[1], &[]));
            let mut got = vec![0u8; 4096];
            let n = crate::link::Link::read(&mut sim, &mut got, std::time::Duration::from_millis(1)).unwrap();
            assert_eq!(crate::image::hex(&got[..n]), *want, "{:02X}-{:02X}", ci[0], ci[1]);
        }
    }
}
