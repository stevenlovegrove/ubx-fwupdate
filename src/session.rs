//! The conversation with the receiver: a read-only check, and the update.
//!
//! The update, in the order u-blox's ubxfwupdate.exe (v21.04, u-center
//! 22.02) does it, traced byte for byte against [`crate::sim`] (NOTES.md):
//!
//! | step | sends | waits for |
//! |---|---|---|
//! | identify | `55 55`, MON-VER | MON-VER |
//! | ROM CRC | UPD-25 (poll) | UPD-25 `U4 0, U4 ?, U4 ROM CRC` (= ROM BASE) and ACK |
//! | port | CFG-PRT (poll) | CFG-PRT: the port this link is |
//! | safeboot | UPD-07 (empty): the receiver resets into its ROM | the port back; `55 55`; MON-VER from the ROM |
//! | flash ID | UPD-08 `48 00 00 00` | UPD-08 `U4 status, U2 man, U2 dev` and ACK |
//! | baud | CFG-PRT of UART1 (whatever the link; at the update rate, UBX only); 1024 × FF; MON-VER | MON-VER |
//! | FIS | UPD-19 (72-byte header, [`crate::flashdb`]) | ACK |
//! | erase | UPD-0B `U4 offset` per sector, ahead of the writes (or UPD-16 chip erase) | ACK; UPD-0B `U4 offset, U1 1` |
//! | write | UPD-0C `U4 offset, U4 len, data`: the FIS then the image from offset 0, 512-byte blocks | ACK; UPD-0C `U4 offset, U1 1` |
//! | (erase) | the rest of the flash, sector by sector (`Erase all`; the old firmware's saved configuration with it) | as erase |
//! | verify | UPD-0D `01 01 00 00 00 00, U4 size, U4 s1, U4 s2` | UPD-0D, byte 4 = 1 |
//! | reboot | UPD-0E | the port back; MON-VER of the new firmware |

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use anyhow::{bail, ensure, Context, Result};

use crate::flashdb::{FlashDb, Fis};
use crate::image::{verify_sums, Image};
use crate::link::Link;
use crate::ubx::{self, Frame, Framer, MonVer};

/// A poll: `U4 0, U4 ROM CRC, U4 ROM BASE` and ACK (ubxfwupdate.exe's "ROM CRC Poll"; Sunray's "probe").
pub const UPD_ROM_CRC: u8 = 0x25;
pub const UPD_SAFEBOOT: u8 = 0x07;
pub const UPD_LOADER_VERSION: u8 = 0x06;
pub const UPD_FLASH_ID: u8 = 0x08;
pub const UPD_SECTOR_ERASE: u8 = 0x0B;
pub const UPD_WRITE: u8 = 0x0C;
pub const UPD_VERIFY: u8 = 0x0D;
pub const UPD_REBOOT: u8 = 0x0E;
pub const UPD_CHIP_ERASE: u8 = 0x16;
pub const UPD_FIS: u8 = 0x19;

pub const TRAINING: [u8; 2] = [0x55, 0x55];
pub const STOP_GNSS: [u8; 6] = [0x04, 0x00, 0x00, 0x00, 0x08, 0x00];
pub const FLASH_ID_ARG: u32 = 0x48;
pub const FS_MARKER: [u8; 4] = [0x0D, 0x05, 0x00, 0x00];
pub const VERIFY_PREFIX: [u8; 6] = [0x01, 0x01, 0x00, 0x00, 0x00, 0x00];
pub const BLOCK: usize = 512;
/// How many sectors the erases run ahead of the writes.
pub const ERASE_AHEAD: u32 = 4;

#[derive(Clone, Debug)]
pub struct Timing {
    pub reply: Duration,
    pub retries: u32,
    pub reconnect: Duration,
    /// After the receiver comes back in its ROM, before the training bytes.
    pub rom_settle: Duration,
    pub packet_feedback: Duration,
    pub chip_erase: Duration,
    /// Quiet before the verify (ubxfwupdate.exe v21.04: none; Sunray waits 14.4 s).
    pub before_verify: Duration,
    pub verify: Duration,
    pub window: usize,
}

impl Default for Timing {
    fn default() -> Self {
        Timing {
            reply: Duration::from_millis(2000),
            retries: 3,
            reconnect: Duration::from_secs(10),
            rom_settle: Duration::from_millis(1050),
            packet_feedback: Duration::from_millis(1500),
            chip_erase: Duration::from_secs(120),
            before_verify: Duration::from_millis(300),
            verify: Duration::from_secs(20),
            window: 16,
        }
    }
}

pub struct Conn<'a> {
    pub link: &'a mut dyn Link,
    framer: Framer,
    backlog: VecDeque<Frame>,
    pub verbose: u8,
    pub sent_bytes: u64,
}

impl<'a> Conn<'a> {
    pub fn new(link: &'a mut dyn Link, verbose: u8) -> Self {
        Conn { link, framer: Framer::new(), backlog: VecDeque::new(), verbose, sent_bytes: 0 }
    }

    pub fn send(&mut self, class: u8, id: u8, payload: &[u8]) -> Result<()> {
        let f = ubx::frame(class, id, payload);
        if self.verbose >= 2 {
            eprintln!("  > {class:02X}-{id:02X} [{}] {}", payload.len(), crate::image::hex(&payload[..payload.len().min(24)]));
        }
        self.sent_bytes += f.len() as u64;
        self.link.write_all(&f)
    }

    pub fn raw(&mut self, bytes: &[u8]) -> Result<()> {
        self.sent_bytes += bytes.len() as u64;
        self.link.write_all(bytes)
    }

    /// The next frame, from the backlog or the link, before `until`.
    pub fn next(&mut self, until: Instant) -> Result<Option<Frame>> {
        loop {
            if let Some(f) = self.backlog.pop_front() {
                if self.verbose >= 2 {
                    eprintln!("  < {:02X}-{:02X} [{}] {}", f.class, f.id, f.payload.len(), crate::image::hex(&f.payload[..f.payload.len().min(24)]));
                }
                return Ok(Some(f));
            }
            let now = Instant::now();
            if now >= until {
                return Ok(None);
            }
            let mut buf = [0u8; 4096];
            let n = self.link.read(&mut buf, (until - now).min(Duration::from_millis(50)))?;
            self.backlog.extend(self.framer.push(&buf[..n]));
        }
    }

    /// Reads and drops everything for `d`.
    pub fn drain(&mut self, d: Duration) -> Result<()> {
        let until = Instant::now() + d;
        while self.next(until)?.is_some() {}
        Ok(())
    }

    /// Waits for a frame `want` accepts; others are dropped (logged with -vv).
    pub fn wait<T>(&mut self, timeout: Duration, mut want: impl FnMut(&Frame) -> Option<T>) -> Result<Option<T>> {
        let until = Instant::now() + timeout;
        while let Some(f) = self.next(until)? {
            if let Some(t) = want(&f) {
                return Ok(Some(t));
            }
        }
        Ok(None)
    }

    /// Sends a poll and waits for a reply of the same class and id; `retries` times.
    pub fn poll(&mut self, class: u8, id: u8, payload: &[u8], t: &Timing) -> Result<Option<Vec<u8>>> {
        for _ in 0..t.retries {
            self.send(class, id, payload)?;
            if let Some(p) = self.wait(t.reply, |f| f.is(class, id).then(|| f.payload.clone()))? {
                return Ok(Some(p));
            }
        }
        Ok(None)
    }

    /// Sends and waits for its ACK (true) or NAK (false); `None` if neither.
    pub fn acked(&mut self, class: u8, id: u8, payload: &[u8], timeout: Duration) -> Result<Option<bool>> {
        self.send(class, id, payload)?;
        self.wait(timeout, |f| f.ack_of(class, id))
    }

    /// A poll answered by a reply of the same id and then an ACK (in either order).
    pub fn poll_then_ack(&mut self, id: u8, payload: &[u8], t: &Timing) -> Result<Option<Vec<u8>>> {
        for _ in 0..t.retries {
            self.send(ubx::CLS_UPD, id, payload)?;
            let (mut reply, mut ack) = (None, None);
            self.wait(t.reply, |f| {
                if f.is(ubx::CLS_UPD, id) {
                    reply = Some(f.payload.clone());
                }
                if let Some(a) = f.ack_of(ubx::CLS_UPD, id) {
                    ack = Some(a);
                }
                (reply.is_some() && ack.is_some()).then_some(())
            })?;
            if ack == Some(false) {
                bail!("UPD-{id:02X} NAKed");
            }
            if reply.is_some() {
                return Ok(reply);
            }
        }
        Ok(None)
    }
}

/// What the check finds.
#[derive(Clone, Debug)]
pub struct Found {
    pub ver: MonVer,
    pub safeboot: Option<bool>,
}

pub fn identify(c: &mut Conn, t: &Timing) -> Result<Found> {
    let ver = mon_ver(c, t)?;
    let safeboot = c.poll(ubx::CLS_MON, ubx::MON_HW3, &[], &Timing { retries: 1, ..t.clone() })?.and_then(|p| ubx::mon_hw3_safeboot(&p));
    Ok(Found { ver, safeboot })
}

pub fn mon_ver(c: &mut Conn, t: &Timing) -> Result<MonVer> {
    let p = c.poll(ubx::CLS_MON, ubx::MON_VER, &[], t)?.context("no MON-VER reply: wrong port or baud rate?")?;
    MonVer::parse(&p).context("MON-VER reply malformed")
}

/// What must hold before anything is written.
#[derive(Clone, Debug)]
pub struct Expect {
    pub module: String,
    pub rom_bases: Vec<u32>,
}

/// The read-only judgement of a receiver against an image; `Err` names what fails.
pub fn judge(found: &Found, image_name: &crate::image::NameInfo, expect: &Expect) -> Result<Vec<String>> {
    let mut notes = Vec::new();
    let v = &found.ver;
    if v.in_rom() {
        notes.push(format!("the receiver is running its ROM ({}): no firmware in flash, or in safeboot", v.sw));
    } else {
        let module = v.module().context("MON-VER has no MOD=")?;
        ensure!(module == expect.module, "receiver is a {module}, expected {}", expect.module);
        if let Some(p) = &image_name.product {
            ensure!(p.replace('_', "-") == module, "the image is for {p}, the receiver is a {module}");
        }
        let base = v.rom_base().context("MON-VER has no ROM BASE: cannot tell the ROM")?;
        ensure!(
            expect.rom_bases.contains(&base),
            "ROM BASE 0x{base:08X} is not one the image supports ({})",
            expect.rom_bases.iter().map(|b| format!("0x{b:08X}")).collect::<Vec<_>>().join(", ")
        );
        notes.push(format!("ROM BASE 0x{base:08X}: supported"));
        if let (Some(have), Some(new)) = (v.fwver(), &image_name.fwver) {
            notes.push(if have == new { format!("already {have}") } else { format!("{have} -> {new}") });
        }
    }
    if found.safeboot == Some(true) {
        notes.push("MON-HW3 says safeboot".into());
    }
    Ok(notes)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FisMode {
    /// The 72-byte header at flash offset 0, the image after it (Sunray's default; ubxfwupdate `-F flash.xml`).
    Merge,
    /// The header written at 0 as its own blocks, the image after it (Sunray's `--no-fis 1`).
    Separate,
}

/// What will be written, where.
#[derive(Clone, Debug)]
pub struct Plan {
    pub fis: Fis,
    pub content: Vec<u8>,
    pub blocks: Vec<(u32, Vec<u8>)>,
    pub marker_offset: u32,
    pub sectors: u32,
    pub sums: (u32, u32),
}

pub fn plan(image: &Image, fis: Fis, mode: FisMode) -> Result<Plan> {
    let mut content = fis.header.to_vec();
    let mut blocks = Vec::new();
    match mode {
        FisMode::Merge => {
            content.extend_from_slice(&image.bytes);
            for (k, b) in content.chunks(BLOCK).enumerate() {
                blocks.push(((k * BLOCK) as u32, b.to_vec()));
            }
        }
        FisMode::Separate => {
            blocks.push((0, fis.header.to_vec()));
            for (k, b) in image.bytes.chunks(BLOCK).enumerate() {
                blocks.push(((fis.header.len() + k * BLOCK) as u32, b.to_vec()));
            }
            content.extend_from_slice(&image.bytes);
        }
    }
    let ss = fis.sector_size as usize;
    let marker_offset = content.len().div_ceil(ss) * ss;
    let sectors = (marker_offset / ss + 1) as u32;
    ensure!(sectors <= fis.sector_count, "image needs {sectors} sectors, the flash has {}", fis.sector_count);
    let sums = verify_sums(&content);
    Ok(Plan { fis, content, blocks, marker_offset: marker_offset as u32, sectors, sums })
}

pub fn verify_payload(p: &Plan) -> Vec<u8> {
    let mut v = VERIFY_PREFIX.to_vec();
    v.extend((p.content.len() as u32).to_le_bytes());
    v.extend(p.sums.0.to_le_bytes());
    v.extend(p.sums.1.to_le_bytes());
    v
}

pub struct UpdateOptions {
    pub fis_mode: FisMode,
    pub chip_erase: bool,
    pub training: bool,
    /// The receiver's baud rate when running its firmware (before and after).
    pub baud_cur: u32,
    pub baud_safe: u32,
    pub baud_upd: u32,
    pub reboot: bool,
    /// Erase every sector, as ubxfwupdate.exe does (`Erase all: 1`), not only those the image needs.
    pub erase_all: bool,
    /// After the image, write Sunray's 4-byte "file-system marker" (`0D 05 00 00`) at the next sector;
    /// ubxfwupdate.exe v21.04 does not.
    pub fs_marker: bool,
    /// Go on when the ROM NAKs the FIS, as ubxfwupdate.exe does (traced); the first erase then shows whether the ROM can drive the flash.
    pub ignore_fis_nak: bool,
}

/// One erase or write in flight.
struct Pending {
    id: u8,
    offset: u32,
    frame: Vec<u8>,
    sent: Instant,
    tries: u32,
    acked: bool,
    /// Refused (an erase's NAK or status 0): to be sent again now.
    again: bool,
}

/// Erases and writes in flight, answered as ubxfwupdate.exe takes the
/// answers (traced with faults, NOTES.md): an operation is done when its
/// status `U4 offset, 01` comes, ACK or not; an ACK without a status is
/// not enough. A write refused (NAK, or status 0) ends the update; an erase
/// refused is sent again. Anything unanswered is sent again after
/// `packet_feedback`; `retries` sends at most.
struct Pipe {
    pending: VecDeque<Pending>,
    statuses: u64,
    erase_refusals: u64,
}

impl Pipe {
    /// Takes a frame's meaning for what is in flight.
    fn take(&mut self, f: &Frame) -> Result<()> {
        if f.class == ubx::CLS_ACK && f.payload.len() == 2 && f.payload[0] == ubx::CLS_UPD {
            let id = f.payload[1];
            if let Some(p) = self.pending.iter_mut().find(|p| p.id == id && !p.acked && !p.again) {
                p.acked = true;
                if f.id == ubx::ACK_NAK {
                    ensure!(id != UPD_WRITE, "the write at 0x{:06X} was refused (NAK): defect flash?", p.offset);
                    p.again = true;
                    self.erase_refusals += 1;
                }
            }
        } else if f.class == ubx::CLS_UPD && (f.id == UPD_WRITE || f.id == UPD_SECTOR_ERASE) && f.payload.len() == 5 {
            let off = u32::from_le_bytes(f.payload[..4].try_into().unwrap());
            if let Some(k) = self.pending.iter().position(|p| p.id == f.id && p.offset == off) {
                if f.payload[4] == 1 {
                    self.pending.remove(k);
                    self.statuses += 1;
                } else {
                    ensure!(f.id != UPD_WRITE, "the write at 0x{off:06X} failed (status {}): defect flash?", f.payload[4]);
                    if !self.pending[k].again {
                        self.pending[k].again = true;
                        self.erase_refusals += 1;
                    }
                }
            }
        }
        Ok(())
    }
}

fn pump(c: &mut Conn, pipe: &mut Pipe, until: Instant) -> Result<()> {
    while let Some(f) = c.next(until)? {
        pipe.take(&f)?;
    }
    Ok(())
}

/// Reads what has come, and sends again what was refused or is overdue.
fn service(c: &mut Conn, pipe: &mut Pipe, t: &Timing) -> Result<()> {
    let due = pipe.pending.iter().map(|p| p.sent + t.packet_feedback).min().unwrap_or_else(Instant::now);
    pump(c, pipe, due.min(Instant::now() + Duration::from_millis(20)))?;
    let now = Instant::now();
    for p in pipe.pending.iter_mut() {
        if p.again || now >= p.sent + t.packet_feedback {
            let what = if p.id == UPD_SECTOR_ERASE { "erase" } else { "write" };
            ensure!(p.tries < t.retries, "the {what} at 0x{:06X}: {} after {} tries", p.offset, if p.again { "refused" } else { "no answer" }, p.tries);
            p.tries += 1;
            p.sent = now;
            p.acked = false;
            p.again = false;
            if c.verbose >= 1 {
                eprintln!("  {what} at 0x{:06X}: again (try {})", p.offset, p.tries);
            }
            let f = p.frame.clone();
            c.raw(&f)?;
        }
    }
    Ok(())
}

/// Sends `id`/`payload` with at most `window` in flight.
fn pipelined(c: &mut Conn, pipe: &mut Pipe, t: &Timing, id: u8, offset: u32, payload: &[u8]) -> Result<()> {
    settle(c, pipe, t, t.window.saturating_sub(1))?;
    let frame = ubx::frame(ubx::CLS_UPD, id, payload);
    c.raw(&frame)?;
    pipe.pending.push_back(Pending { id, offset, frame, sent: Instant::now(), tries: 1, acked: false, again: false });
    pump(c, pipe, Instant::now())
}

/// Waits until at most `left` are in flight.
fn settle(c: &mut Conn, pipe: &mut Pipe, t: &Timing, left: usize) -> Result<()> {
    while pipe.pending.len() > left {
        service(c, pipe, t)?;
    }
    Ok(())
}

/// Waits until no erase at or below `offset` is in flight: nothing is written
/// into a sector before its erase is confirmed, so an erase sent again can
/// never wipe a write.
fn wait_erased(c: &mut Conn, pipe: &mut Pipe, t: &Timing, offset: u32) -> Result<()> {
    while pipe.pending.iter().any(|p| p.id == UPD_SECTOR_ERASE && p.offset <= offset) {
        service(c, pipe, t)?;
    }
    Ok(())
}

/// UART1's CFG-PRT (mode 8N1, UBX in and out only), as ubxfwupdate.exe sends it before the FIS.
pub fn cfg_prt(port_id: u8, baud: u32) -> Vec<u8> {
    let mut prt = vec![port_id, 0x00, 0x00, 0x00];
    prt.extend(0x0000_08C0u32.to_le_bytes());
    prt.extend(baud.to_le_bytes());
    prt.extend([1, 0, 1, 0, 0, 0, 0, 0]);
    prt
}

/// The update, in ubxfwupdate.exe's order (traced, NOTES.md). The caller has judged the receiver and the image.
pub fn update(c: &mut Conn, t: &Timing, image: &Image, db: &FlashDb, o: &UpdateOptions, progress: &mut dyn FnMut(&str)) -> Result<MonVer> {
    // ubxfwupdate.exe sends the training bytes, and sets UART1, on USB too (traced).
    if o.training {
        c.raw(&TRAINING)?;
    }
    let found = Found { ver: mon_ver(c, t)?, safeboot: None };
    // All of this is sent from the ROM too (traced: ubxfwupdate.exe started
    // with the receiver already in its ROM does the same, UPD-07 included).
    if found.ver.in_rom() {
        progress(&format!("already in the ROM ({}): the same steps, as ubxfwupdate.exe takes them", found.ver.sw));
    }
    // "ROM CRC Poll": U4 0, U4 ?, U4 the ROM's CRC (= MON-VER's ROM BASE).
    let crc = c.poll_then_ack(UPD_ROM_CRC, &[], t)?.context("no ROM CRC (UPD-25)")?;
    ensure!(crc.len() == 12, "ROM CRC reply of {} bytes", crc.len());
    let rom_crc = u32::from_le_bytes(crc[8..12].try_into().unwrap());
    if let Some(base) = found.ver.rom_base() {
        ensure!(base == rom_crc, "UPD-25 says ROM 0x{rom_crc:08X}, MON-VER 0x{base:08X}");
    }
    progress(&format!("ROM CRC 0x{rom_crc:08X}"));
    // "Getting Port connection to receiver": the port this link is (1 UART1, 2 UART2, 3 USB).
    let prt = c.poll(ubx::CLS_CFG, ubx::CFG_PRT, &[], t)?.context("no CFG-PRT reply")?;
    let port_id = *prt.first().context("empty CFG-PRT reply")?;
    progress(&format!("connected to port {port_id}"));
    {
        progress("safeboot: UPD-07, the receiver resets into its ROM");
        c.send(ubx::CLS_UPD, UPD_SAFEBOOT, &[])?;
        // On USB the port goes away as the receiver resets: a read error here is expected.
        let _ = c.drain(Duration::from_millis(100));
        c.link.reconnect(o.baud_safe, t.reconnect)?;
        std::thread::sleep(t.rom_settle);
        if o.training {
            c.raw(&TRAINING)?;
        }
        let rom = c.poll(ubx::CLS_MON, ubx::MON_VER, &[], t)?.context("no MON-VER from the ROM after safeboot")?;
        let rom = MonVer::parse(&rom).context("ROM MON-VER malformed")?;
        progress(&format!("now running: {}", rom.sw));
        ensure!(rom.in_rom(), "after safeboot the receiver still runs {:?}, not its ROM", rom.sw);
    }

    let id = c.poll_then_ack(UPD_FLASH_ID, &FLASH_ID_ARG.to_le_bytes(), t)?.context("no flash ID (UPD-08)")?;
    ensure!(id.len() == 8, "flash ID reply of {} bytes", id.len());
    let status = u32::from_le_bytes(id[..4].try_into().unwrap());
    let man = u16::from_le_bytes([id[4], id[5]]);
    let dev = u16::from_le_bytes([id[6], id[7]]);
    ensure!(status == 0, "flash ID status {status}");
    let fis = db.fis_for(man, dev)?;
    progress(&format!("flash 0x{man:02X} 0x{dev:04X} ({}): {} x {} bytes", fis.device.cmdset, fis.sector_count, fis.sector_size));
    let p = plan(image, fis, o.fis_mode)?;

    // UART1 set for the transfer (on USB too, and at an unchanged rate), then 1024 x FF and MON-VER: as ubxfwupdate.exe.
    {
        progress(&format!("UART1 at {} baud", o.baud_upd));
        c.send(ubx::CLS_CFG, ubx::CFG_PRT, &cfg_prt(1, o.baud_upd))?;
        c.drain(Duration::from_millis(100))?;
        c.link.set_baud(o.baud_upd)?;
        std::thread::sleep(Duration::from_millis(200));
        let mut ff = vec![0xFF; 1024];
        ff.extend(ubx::frame(ubx::CLS_MON, ubx::MON_VER, &[]));
        c.raw(&ff)?;
        c.wait(t.reply, |f| f.is(ubx::CLS_MON, ubx::MON_VER).then_some(()))?.context("no MON-VER at the update baud rate")?;
    }

    match c.acked(ubx::CLS_UPD, UPD_FIS, &p.fis.header, t.packet_feedback)? {
        Some(true) => {}
        Some(false) if o.ignore_fis_nak => progress("the ROM NAKed the FIS: going on, as ubxfwupdate.exe does"),
        other => bail!("the FIS (UPD-19) was not accepted: {other:?} (--ignore-fis-nak goes on, as ubxfwupdate.exe does)"),
    }

    let ss = p.fis.sector_size;
    let mut pipe = Pipe { pending: VecDeque::new(), statuses: 0, erase_refusals: 0 };
    let mut erased = 0u32;
    if o.chip_erase {
        progress("chip erase");
        match c.acked(ubx::CLS_UPD, UPD_CHIP_ERASE, &[], t.packet_feedback)? {
            Some(true) => {}
            other => bail!("chip erase (UPD-16): {other:?}"),
        }
        let r = c.wait(t.chip_erase, |f| f.is(ubx::CLS_UPD, UPD_CHIP_ERASE).then(|| f.payload.clone()))?.context("chip erase did not finish")?;
        ensure!(r == [1], "chip erase failed: {r:?}");
        erased = u32::MAX;
    }
    let total = p.blocks.len();
    let last_sector = if o.erase_all { p.fis.sector_count - 1 } else { (p.marker_offset / ss).min(p.fis.sector_count - 1) };
    // Erases run ERASE_AHEAD sectors ahead of the writes (ubxfwupdate.exe runs them further).
    let erase_to = |c: &mut Conn, pipe: &mut Pipe, sector: u32, erased: &mut u32| -> Result<()> {
        while *erased != u32::MAX && *erased <= sector.min(last_sector) {
            pipelined(c, pipe, t, UPD_SECTOR_ERASE, *erased * ss, &(*erased * ss).to_le_bytes())?;
            *erased += 1;
        }
        Ok(())
    };
    for (k, (off, data)) in p.blocks.iter().enumerate() {
        let end_sector = (off + data.len() as u32 - 1) / ss;
        erase_to(c, &mut pipe, end_sector + ERASE_AHEAD, &mut erased)?;
        wait_erased(c, &mut pipe, t, end_sector * ss)?;
        let mut payload = off.to_le_bytes().to_vec();
        payload.extend((data.len() as u32).to_le_bytes());
        payload.extend(data);
        pipelined(c, &mut pipe, t, UPD_WRITE, *off, &payload)?;
        if k % 256 == 0 || k + 1 == total {
            progress(&format!("write {}/{} blocks", k + 1, total));
        }
    }
    if o.fs_marker {
        erase_to(c, &mut pipe, p.marker_offset / ss, &mut erased)?;
        wait_erased(c, &mut pipe, t, p.marker_offset)?;
        let mut payload = p.marker_offset.to_le_bytes().to_vec();
        payload.extend((FS_MARKER.len() as u32).to_le_bytes());
        payload.extend(FS_MARKER);
        pipelined(c, &mut pipe, t, UPD_WRITE, p.marker_offset, &payload)?;
    }
    if o.erase_all && erased != u32::MAX && erased < p.fis.sector_count {
        progress(&format!("erase the rest: sectors {erased}..{}", p.fis.sector_count));
        erase_to(c, &mut pipe, p.fis.sector_count - 1, &mut erased)?;
    }
    settle(c, &mut pipe, t, 0)?;
    // Statuses still on their way.
    pump(c, &mut pipe, Instant::now() + Duration::from_millis(300))?;
    if pipe.erase_refusals > 0 {
        progress(&format!("note: {} erase(s) refused and sent again (the flash may be wearing)", pipe.erase_refusals));
    }

    progress("verify");
    pump(c, &mut pipe, Instant::now() + t.before_verify)?;
    c.send(ubx::CLS_UPD, UPD_VERIFY, &verify_payload(&p))?;
    let r = c.wait(t.verify, |f| f.is(ubx::CLS_UPD, UPD_VERIFY).then(|| f.payload.clone()))?.context("no verify reply (UPD-0D)")?;
    ensure!(r.len() == 5 && r[4] == 1, "verify FAILED: {} — the flash does not hold the image; the receiver stays in its ROM and can be flashed again", crate::image::hex(&r));
    progress("verified");

    if !o.reboot {
        return mon_ver(c, t);
    }
    c.send(ubx::CLS_UPD, UPD_REBOOT, &[])?;
    let _ = c.drain(Duration::from_millis(100));
    c.link.reconnect(o.baud_cur, t.reconnect)?;
    std::thread::sleep(Duration::from_millis(500));
    // On USB the old port can still be there after the first reconnect and go
    // away a moment later (seen on the owner's unit): open it afresh each try.
    let mut new = None;
    for k in 0..5 {
        if k > 0 && c.link.reconnect(o.baud_cur, t.reconnect).is_err() {
            continue;
        }
        if let Ok(v) = mon_ver(c, t) {
            new = Some(v);
            break;
        }
    }
    new.context("verified and rebooted, but no MON-VER since: try again in a few seconds")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flashdb::tests::sample_xml;
    use crate::image::tests::synthetic;
    use crate::sim::{Faults, Mode, SimReceiver};

    fn fast() -> Timing {
        Timing {
            reply: Duration::from_millis(100),
            reconnect: Duration::ZERO,
            rom_settle: Duration::ZERO,
            packet_feedback: Duration::from_millis(50),
            before_verify: Duration::ZERO,
            verify: Duration::from_millis(200),
            ..Timing::default()
        }
    }

    fn opts(fis_mode: FisMode, chip_erase: bool) -> UpdateOptions {
        UpdateOptions { fis_mode, chip_erase, training: true, baud_cur: 38400, baud_safe: 9600, baud_upd: 9600, reboot: true, erase_all: true, fs_marker: false, ignore_fis_nak: false }
    }

    fn image() -> Image {
        // Two images like HPG 1.51's, smaller: 20 000 + 9 012 bytes (+ 36).
        Image::parse(synthetic(&[20_000, 9_012]), "x.bin").unwrap()
    }

    fn run(sim: &mut SimReceiver, o: &UpdateOptions) -> Result<MonVer> {
        let db = FlashDb::parse(&sample_xml()).unwrap();
        let img = image();
        let mut c = Conn::new(sim, 0);
        update(&mut c, &fast(), &img, &db, o, &mut |_| {})
    }

    #[test]
    fn whole_update_by_sectors_leaves_the_flash_as_ubxfwupdate_does() {
        let mut sim = SimReceiver::zed_f9p();
        let new = run(&mut sim, &opts(FisMode::Merge, false)).unwrap();
        assert_eq!(new.fwver(), Some("HPG 1.51"));
        assert_eq!(sim.overwrites, 0, "every write went to erased flash");
        let db = FlashDb::parse(&sample_xml()).unwrap();
        let p = plan(&image(), db.fis_for(0xEF, 0x4015).unwrap(), FisMode::Merge).unwrap();
        assert_eq!(&sim.flash[..p.content.len()], &p.content[..]);
        assert_eq!(&sim.flash[..72], &sim.fis.clone().unwrap()[..], "the FIS sent is the FIS at offset 0");
        assert!(sim.flash[p.content.len()..].iter().all(|&b| b == 0xFF), "the rest of the flash erased, no marker");
        assert_eq!(sim.erases, 512, "every sector erased once");
        assert_eq!(sim.writes, p.blocks.len());
    }

    #[test]
    fn needed_sectors_only_and_sunrays_marker() {
        let mut sim = SimReceiver::zed_f9p();
        let o = UpdateOptions { erase_all: false, fs_marker: true, ..opts(FisMode::Merge, false) };
        run(&mut sim, &o).unwrap();
        let db = FlashDb::parse(&sample_xml()).unwrap();
        let p = plan(&image(), db.fis_for(0xEF, 0x4015).unwrap(), FisMode::Merge).unwrap();
        let m = p.marker_offset as usize;
        assert_eq!(&sim.flash[m..m + 4], &FS_MARKER);
        assert_eq!(sim.erases as u32, p.sectors);
        assert!(sim.flash[(p.sectors as usize) * 4096..].iter().all(|&b| b == 0x5A), "nothing past the marker's sector touched");
    }

    #[test]
    fn separate_fis_and_chip_erase() {
        let mut sim = SimReceiver::zed_f9p();
        run(&mut sim, &opts(FisMode::Separate, true)).unwrap();
        assert_eq!(sim.erases, 0);
        assert_eq!(&sim.flash[..72], &sim.fis.clone().unwrap()[..]);
        assert_eq!(&sim.flash[72..72 + 20_000 + 9_012 + 36], &image().bytes[..]);
    }

    fn with(faults: &[&str]) -> SimReceiver {
        let mut sim = SimReceiver::zed_f9p();
        sim.faults.on = faults.iter().map(|f| f.parse().unwrap()).collect();
        sim
    }

    const BLOCKS: usize = (72 + 29_048usize).div_ceil(BLOCK);

    // Each fault as ubxfwupdate.exe met it (traced, NOTES.md "Faults").

    #[test]
    fn a_write_unanswered_is_sent_again() {
        let mut sim = with(&["write:5:drop"]);
        run(&mut sim, &opts(FisMode::Merge, false)).unwrap();
        assert_eq!(sim.writes, BLOCKS + 1);
        assert_eq!(sim.mode, Mode::App);
    }

    #[test]
    fn a_write_acked_without_its_status_is_sent_again() {
        let mut sim = with(&["write:5:nostatus"]);
        run(&mut sim, &opts(FisMode::Merge, false)).unwrap();
        assert_eq!(sim.writes, BLOCKS + 1);
    }

    #[test]
    fn a_write_with_its_status_needs_no_ack() {
        let mut sim = with(&["write:5:noack"]);
        run(&mut sim, &opts(FisMode::Merge, false)).unwrap();
        assert_eq!(sim.writes, BLOCKS);
    }

    #[test]
    fn a_write_refused_ends_the_update_in_the_rom() {
        for f in ["write:5:nak", "write:5:fail"] {
            let mut sim = with(&[f]);
            let e = run(&mut sim, &opts(FisMode::Merge, false)).unwrap_err().to_string();
            assert!(e.contains("write at 0x000A00") && e.contains("defect flash"), "{f}: {e}");
            assert_eq!(sim.mode, Mode::Rom, "{f}: no reboot");
            assert_eq!(sim.verifies, 0);
        }
    }

    #[test]
    fn an_erase_unanswered_or_refused_is_sent_again() {
        for f in ["erase:2:drop", "erase:2:nak", "erase:2:fail", "erase:300:nak"] {
            let mut sim = with(&[f]);
            run(&mut sim, &opts(FisMode::Merge, false)).unwrap_or_else(|e| panic!("{f}: {e}"));
            assert_eq!(sim.erase_msgs, 513, "{f}");
            // A dropped answer's erase happened: that sector is erased twice. A refused one did not.
            assert_eq!(sim.erases, if f.ends_with("drop") { 513 } else { 512 }, "{f}");
            assert_eq!(sim.overwrites, 0, "{f}");
            assert_eq!(sim.mode, Mode::App, "{f}");
        }
    }

    #[test]
    fn an_erase_that_keeps_failing_ends_the_update_with_nothing_written_into_its_sector() {
        // (ubxfwupdate.exe hangs here.)
        let mut sim = with(&["erase:2:fail:sticky"]);
        let e = run(&mut sim, &opts(FisMode::Merge, false)).unwrap_err().to_string();
        assert!(e.contains("erase at 0x002000: refused after 3 tries"), "{e}");
        assert!(sim.write_offsets.iter().all(|&o| o < 0x2000), "no write into sector 2 or past it: {:?}", sim.write_offsets);
        assert_eq!(sim.mode, Mode::Rom);
    }

    #[test]
    fn from_the_rom_the_messages_are_ubxfwupdates() {
        // ubxfwupdate.exe v21.04 started with the receiver already in its ROM
        // (traced against the owner's ROM's replies, 2026-12-16): erases and writes aside,
        // then our one MON-VER after the reboot.
        let mut sim = SimReceiver::zed_f9p();
        sim.mode = Mode::Rom;
        sim.port_id = 3;
        run(&mut sim, &opts(FisMode::Merge, false)).unwrap();
        let sent: Vec<String> = sim
            .log
            .iter()
            .filter(|l| !l.starts_with(' ') && !l.contains("09-0B") && !l.contains("09-0C"))
            .map(|l| l.split_once(' ').unwrap().1.to_string())
            .collect();
        let vendor = ["0A-04 [0]", "09-25 [0]", "06-00 [0]", "09-07 [0]", "0A-04 [0]", "09-08 [4]", "06-00 [20]", "0A-04 [0]", "09-19 [72]", "09-0D [18]", "09-0E [0]", "0A-04 [0]"];
        assert_eq!(sent, vendor);
    }

    #[test]
    fn verify_payload_layout() {
        let db = FlashDb::parse(&sample_xml()).unwrap();
        let p = plan(&image(), db.fis_for(0xEF, 0x4015).unwrap(), FisMode::Merge).unwrap();
        let v = verify_payload(&p);
        assert_eq!(v.len(), 18);
        assert_eq!(&v[..6], &VERIFY_PREFIX);
        assert_eq!(u32::from_le_bytes(v[6..10].try_into().unwrap()) as usize, 72 + 29_048);
    }

    #[test]
    fn judge_the_owners_unit_against_hpg151() {
        let sim = SimReceiver::zed_f9p();
        let found = Found { ver: sim.app.clone(), safeboot: Some(false) };
        let name = crate::image::parse_name("UBX_F9_100_HPG151_ZED_F9P.6c43b30ccfed539322eccedfb96ad933.bin");
        let ok = Expect { module: "ZED-F9P".into(), rom_bases: vec![0x118B2060, 0xDD3FE36C] };
        let notes = judge(&found, &name, &ok).unwrap();
        assert!(notes.iter().any(|n| n == "HPG 1.13 -> HPG 1.51"), "{notes:?}");
        let other_rom = Expect { rom_bases: vec![0xDD3FE36C], ..ok.clone() };
        assert!(judge(&found, &name, &other_rom).unwrap_err().to_string().contains("ROM BASE"));
        let f9t = crate::image::parse_name("UBX_F9_100_TIM210_ZED_F9T.bin");
        assert!(judge(&found, &f9t, &ok).is_err());
    }
}
