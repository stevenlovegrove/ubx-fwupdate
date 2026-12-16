use std::path::PathBuf;

use anyhow::{bail, Context, Result};
use clap::{Parser, Subcommand, ValueEnum};

use ubx_fwupdate::flashdb::FlashDb;
use ubx_fwupdate::image::{hex, parse_name, Image};
use ubx_fwupdate::link::{Link, SerialLink};
use ubx_fwupdate::session::{self, Conn, Expect, FisMode, Timing, UpdateOptions};
use ubx_fwupdate::sim::SimReceiver;

/// ROMs the ZED-F9P HPG 1.50 / 1.51 images support (their release notes,
/// UBXDOC-963802114-12826 and -13110).
const HPG15_ROM_BASES: [u32; 3] = [0x118B2060, 0xDD3FE36C, 0xCAAF619C];

#[derive(Parser)]
#[command(version, about = "Firmware update of a u-blox ZED-F9P (the UBX-UPD ROM-loader protocol)")]
struct Cli {
    /// -v: steps; -vv: every frame
    #[arg(short, long, action = clap::ArgAction::Count, global = true)]
    verbose: u8,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(clap::Args)]
struct Target {
    /// Serial port: the ZED's own USB (/dev/cu.usbmodem*) or its UART1
    #[arg(short, long)]
    port: String,
    /// The receiver's current baud rate (ignored on USB)
    #[arg(short, long, default_value_t = 38400)]
    baud: u32,
}

#[derive(clap::Args)]
struct Fw {
    /// The firmware file, e.g. UBX_F9_100_HPG151_ZED_F9P.<md5>.bin
    #[arg(short, long)]
    image: PathBuf,
    /// ROM BASE values the image supports (from its release note)
    #[arg(long, value_parser = parse_hex, default_values = ["0x118B2060", "0xDD3FE36C", "0xCAAF619C"])]
    rom_base: Vec<u32>,
    /// The module the image is for
    #[arg(long, default_value = "ZED-F9P")]
    module: String,
}

#[derive(Clone, Copy, ValueEnum)]
enum FisArg {
    Merge,
    Separate,
}

#[derive(Subcommand)]
enum Cmd {
    /// Read-only: MON-VER (and MON-HW3) of the receiver, judged against an image
    Check {
        #[command(flatten)]
        target: Target,
        #[command(flatten)]
        fw: Option<Fw>,
    },
    /// Offline: check an image (and flash.xml), and show the write plan for a flash ID
    Image {
        #[command(flatten)]
        fw: Fw,
        #[arg(long)]
        flash_xml: Option<PathBuf>,
        /// A flash ID to plan for, as MAN:DEV hex (e.g. EF:4015)
        #[arg(long)]
        assume_flash: Option<String>,
        #[arg(long, value_enum, default_value = "merge")]
        fis: FisArg,
    },
    /// The whole update against a simulated receiver (no hardware)
    Sim {
        #[command(flatten)]
        fw: Fw,
        #[arg(long)]
        flash_xml: PathBuf,
        #[arg(long, value_enum, default_value = "merge")]
        fis: FisArg,
        #[arg(long)]
        chip_erase: bool,
        /// Write the simulated flash here at the end
        #[arg(long)]
        dump_flash: Option<PathBuf>,
        /// Write what the simulator received here, one message a line
        #[arg(long)]
        log: Option<PathBuf>,
    },
    /// Act as a simulated receiver on a command's stdin/stdout (e.g. ubxfwupdate.exe -p STDIO under Wine), logging every frame
    Serve {
        /// Where the frames both ways are logged (and the raw bytes, as <log>.host / <log>.rcv)
        #[arg(long)]
        log: PathBuf,
        /// Start in the ROM loader rather than the firmware
        #[arg(long)]
        rom: bool,
        /// Write the simulated flash here at the end
        #[arg(long)]
        dump_flash: Option<PathBuf>,
        /// The simulated receiver is on USB (CFG-PRT port 3) rather than UART1
        #[arg(long)]
        usb: bool,
        /// The simulated flash chip, MAN:DEV in hex (default EF:4015, a Winbond)
        #[arg(long)]
        flash: Option<String>,
        /// A fault: write|erase:N:drop|nak|fail|noack|nostatus[:sticky] (N 0-based; repeatable)
        #[arg(long)]
        fault: Vec<ubx_fwupdate::sim::Fault>,
        /// NAK the FIS (UPD-19)
        #[arg(long)]
        nak_fis: bool,
        /// Fail the verify: every time, or (--corrupt-once) the first time only
        #[arg(long)]
        corrupt: bool,
        #[arg(long)]
        corrupt_once: bool,
        /// The command, after --
        #[arg(last = true, required = true)]
        cmd: Vec<String>,
    },
    /// WRITES THE RECEIVER'S FLASH
    Flash {
        #[command(flatten)]
        target: Target,
        #[command(flatten)]
        fw: Fw,
        #[arg(long)]
        flash_xml: PathBuf,
        /// Where the FIS goes: merge (the header at offset 0, the image after it) is what ubxfwupdate.exe does
        #[arg(long, value_enum, default_value = "merge")]
        fis: FisArg,
        /// Baud rate in the ROM and during the transfer (UART only)
        #[arg(long, default_value_t = 9600)]
        baud_safe: u32,
        #[arg(long)]
        baud_upd: Option<u32>,
        #[arg(long)]
        chip_erase: bool,
        #[arg(long)]
        no_training: bool,
        #[arg(long)]
        no_reboot: bool,
        /// Erase only the sectors the image needs (ubxfwupdate.exe erases them all)
        #[arg(long)]
        erase_needed_only: bool,
        /// Write Sunray's 4-byte marker after the image (ubxfwupdate.exe v21.04 does not)
        #[arg(long)]
        fs_marker: bool,
        /// Go on when the ROM NAKs the FIS (UPD-19), as ubxfwupdate.exe does
        #[arg(long)]
        ignore_fis_nak: bool,
        /// Erases and writes in flight at once (ubxfwupdate.exe: about 1, traced; the owner's ROM NAKed the 12th of 16)
        #[arg(long, default_value_t = 1)]
        window: usize,
        /// Required: this erases and rewrites the receiver's firmware
        #[arg(long)]
        i_understand_this_writes_the_receiver: bool,
    },
}

fn parse_hex(s: &str) -> Result<u32, String> {
    u32::from_str_radix(s.trim_start_matches("0x").trim_start_matches("0X"), 16).map_err(|e| e.to_string())
}

fn load_image(fw: &Fw) -> Result<Image> {
    let bytes = std::fs::read(&fw.image).with_context(|| format!("reading {}", fw.image.display()))?;
    let name = fw.image.file_name().and_then(|n| n.to_str()).unwrap_or("");
    let img = Image::parse(bytes, name)?;
    let info = parse_name(name);
    println!("image {name}");
    println!("  {} bytes, MD5 {}{}", img.bytes.len(), hex(&img.md5), if info.md5.is_some() { " (matches its name)" } else { "" });
    println!("  UBFL trailer: images {:?}; words {}", img.trailer.image_sizes, img.trailer.words.iter().map(|w| format!("{w:08x}")).collect::<Vec<_>>().join(" "));
    println!("  for {} {}", info.product.as_deref().unwrap_or("?"), info.fwver.as_deref().unwrap_or("?"));
    if fw.rom_base == HPG15_ROM_BASES && !matches!(info.fwver.as_deref(), Some("HPG 1.50") | Some("HPG 1.51")) {
        println!("  note: the default ROM BASE list is HPG 1.50/1.51's; give --rom-base from this image's release note");
    }
    Ok(img)
}

fn load_db(p: &PathBuf) -> Result<FlashDb> {
    let db = FlashDb::parse(&std::fs::read_to_string(p).with_context(|| format!("reading {}", p.display()))?)?;
    println!("flash.xml: FIS version {}, revision {}, {} devices, {} command sets", db.fis_version, db.revision, db.devices.len(), db.cmdsets.len());
    Ok(db)
}

fn fis_mode(f: FisArg) -> FisMode {
    match f {
        FisArg::Merge => FisMode::Merge,
        FisArg::Separate => FisMode::Separate,
    }
}

fn show_plan(p: &session::Plan) {
    println!(
        "plan: FIS ({}) + image = {} bytes in {} blocks over {} sectors of {}; marker at 0x{:06X}; verify sums {:08x} {:08x}",
        p.fis.device.cmdset,
        p.content.len(),
        p.blocks.len(),
        p.sectors,
        p.fis.sector_size,
        p.marker_offset,
        p.sums.0,
        p.sums.1
    );
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let t = Timing::default();
    match cli.cmd {
        Cmd::Check { target, fw } => {
            let img = fw.as_ref().map(load_image).transpose()?;
            let mut link = SerialLink::open(&target.port, target.baud)?;
            let mut c = Conn::new(&mut link, cli.verbose);
            let found = session::identify(&mut c, &t)?;
            println!("receiver on {}", target.port);
            println!("  SW {}  HW {}", found.ver.sw, found.ver.hw);
            for e in &found.ver.ext {
                println!("  {e}");
            }
            if let Some(s) = found.safeboot {
                println!("  MON-HW3 safeBoot: {s}");
            }
            if let (Some(fw), Some(_)) = (fw, img) {
                let name = parse_name(fw.image.file_name().and_then(|n| n.to_str()).unwrap_or(""));
                match session::judge(&found, &name, &Expect { module: fw.module, rom_bases: fw.rom_base }) {
                    Ok(notes) => {
                        for n in notes {
                            println!("  ok: {n}");
                        }
                        println!("check passed");
                    }
                    Err(e) => bail!("check FAILED: {e}"),
                }
            }
        }
        Cmd::Image { fw, flash_xml, assume_flash, fis } => {
            let img = load_image(&fw)?;
            if let Some(x) = flash_xml {
                let db = load_db(&x)?;
                if let Some(a) = assume_flash {
                    let (m, d) = man_dev(&a)?;
                    let fis_ = db.fis_for(m, d)?;
                    println!("FIS header: {}", hex(&fis_.header));
                    show_plan(&session::plan(&img, fis_, fis_mode(fis))?);
                }
            }
        }
        Cmd::Sim { fw, flash_xml, fis, chip_erase, dump_flash, log } => {
            let img = load_image(&fw)?;
            let db = load_db(&flash_xml)?;
            let mut sim = SimReceiver::zed_f9p();
            let t = Timing { before_verify: std::time::Duration::ZERO, rom_settle: std::time::Duration::ZERO, ..t };
            let o = UpdateOptions { fis_mode: fis_mode(fis), chip_erase, training: true, baud_cur: 9600, baud_safe: 9600, baud_upd: 9600, reboot: true, erase_all: true, fs_marker: false, ignore_fis_nak: false };
            let new = {
                let mut c = Conn::new(&mut sim, cli.verbose);
                session::update(&mut c, &t, &img, &db, &o, &mut |s| println!("  {s}"))?
            };
            if let Some(d) = dump_flash {
                std::fs::write(d, &sim.flash)?;
            }
            if let Some(l) = log {
                std::fs::write(l, sim.log.join("\n"))?;
            }
            println!("simulated update done: now {} {}; {} erases, {} writes, {} bytes written twice", new.sw, new.fwver().unwrap_or("?"), sim.erases, sim.writes, sim.overwrites);
        }
        Cmd::Serve { log, rom, dump_flash, usb, flash, fault, nak_fis, corrupt, corrupt_once, cmd } => {
            let faults = ubx_fwupdate::sim::Faults { on: fault, nak_fis, corrupt, corrupt_once, ..Default::default() };
            serve(&log, rom, usb, flash.as_deref().map(man_dev).transpose()?, faults, dump_flash.as_ref(), &cmd)?
        }
        Cmd::Flash { target, fw, flash_xml, fis, baud_safe, baud_upd, chip_erase, no_training, no_reboot, erase_needed_only, fs_marker, ignore_fis_nak, window, i_understand_this_writes_the_receiver } => {
            if !i_understand_this_writes_the_receiver {
                bail!("refusing to write without --i-understand-this-writes-the-receiver");
            }
            let img = load_image(&fw)?;
            let db = load_db(&flash_xml)?;
            let mut link = SerialLink::open(&target.port, target.baud)?;
            let mut c = Conn::new(&mut link as &mut dyn Link, cli.verbose);
            let found = session::identify(&mut c, &t)?;
            let name = parse_name(fw.image.file_name().and_then(|n| n.to_str()).unwrap_or(""));
            for n in session::judge(&found, &name, &Expect { module: fw.module, rom_bases: fw.rom_base })? {
                println!("  ok: {n}");
            }
            let o = UpdateOptions {
                fis_mode: fis_mode(fis),
                chip_erase,
                training: !no_training,
                baud_cur: target.baud,
                baud_safe,
                baud_upd: baud_upd.unwrap_or(baud_safe),
                reboot: !no_reboot,
                erase_all: !erase_needed_only,
                fs_marker,
                ignore_fis_nak,
            };
            let t = Timing { window: window.max(1), ..t };
            let new = session::update(&mut c, &t, &img, &db, &o, &mut |s| println!("  {s}"))?;
            println!("done: {} {}", new.sw, new.fwver().unwrap_or(""));
        }
    }
    Ok(())
}

fn serve(log: &PathBuf, rom: bool, usb: bool, flash: Option<(u16, u16)>, faults: ubx_fwupdate::sim::Faults, dump: Option<&PathBuf>, cmd: &[String]) -> Result<()> {
    use std::io::{Read, Write};
    use std::process::{Command, Stdio};
    use std::sync::mpsc;
    use std::time::{Duration, Instant};
    use ubx_fwupdate::ubx::Framer;

    let mut child = Command::new(&cmd[0]).args(&cmd[1..]).stdin(Stdio::piped()).stdout(Stdio::piped()).spawn().context("starting the command")?;
    let mut to_child = child.stdin.take().unwrap();
    let mut from_child = child.stdout.take().unwrap();
    let (tx, rx) = mpsc::channel::<Vec<u8>>();
    std::thread::spawn(move || {
        let mut buf = [0u8; 8192];
        while let Ok(n) = from_child.read(&mut buf) {
            if n == 0 || tx.send(buf[..n].to_vec()).is_err() {
                break;
            }
        }
    });
    let mut sim = SimReceiver::zed_f9p();
    if rom {
        sim.mode = ubx_fwupdate::sim::Mode::Rom;
    }
    if usb {
        sim.port_id = 3;
    }
    if let Some((m, d)) = flash {
        (sim.man, sim.dev) = (m, d);
    }
    sim.faults = faults;
    let mut flog = std::fs::File::create(log)?;
    let mut raw_host = std::fs::File::create(log.with_extension("host"))?;
    let mut raw_rcv = std::fs::File::create(log.with_extension("rcv"))?;
    let (mut fh, mut fr) = (Framer::new(), Framer::new());
    let t0 = Instant::now();
    let mut text = Vec::new();
    let mut last_out = Instant::now();
    let mut filler = 0usize;
    loop {
        match rx.recv_timeout(Duration::from_millis(2)) {
            Ok(bytes) => {
                raw_host.write_all(&bytes)?;
                let frames = fh.push(&bytes);
                if frames.is_empty() && bytes.iter().all(|b| b.is_ascii_graphic() || b.is_ascii_whitespace()) {
                    text.extend(&bytes);
                }
                for f in frames {
                    let p = &f.payload;
                    writeln!(flog, "{:9.3} host> {:02X}-{:02X} [{}] {}", t0.elapsed().as_secs_f64(), f.class, f.id, p.len(), hex(&p[..p.len().min(96)]))?;
                }
                let (before, inj) = (sim.log.len(), sim.injected.len());
                sim.input(&bytes);
                for l in &sim.log[before..] {
                    writeln!(flog, "          sim: {l}")?;
                }
                for l in &sim.injected[inj..] {
                    writeln!(flog, "          FAULT: {l}")?;
                }
                if fh.skipped > 0 {
                    writeln!(flog, "          ({} non-frame bytes so far from host)", fh.skipped)?;
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
        let mut out = sim.output(usize::MAX);
        // A pipe has no read timeout: the host's waits for quiet would never end. A receiver is never quiet
        // anyway; send filler when idle (NMEA in the firmware, a zero byte in the ROM).
        if out.is_empty() && last_out.elapsed() > Duration::from_millis(5) {
            out = if sim.mode == ubx_fwupdate::sim::Mode::App { b"$GNTXT,01,01,02,idle*00\r\n".to_vec() } else { vec![0] };
            filler += out.len();
        } else if !out.is_empty() {
            for f in fr.push(&out) {
                let p = &f.payload;
                writeln!(flog, "{:9.3} <rcv  {:02X}-{:02X} [{}] {}", t0.elapsed().as_secs_f64(), f.class, f.id, p.len(), hex(&p[..p.len().min(96)]))?;
            }
        }
        if !out.is_empty() {
            raw_rcv.write_all(&out)?;
            last_out = Instant::now();
            if to_child.write_all(&out).and_then(|_| to_child.flush()).is_err() {
                break;
            }
        }
    }
    let status = child.wait()?;
    if !text.is_empty() {
        writeln!(flog, "--- text on the host's stdout ---\n{}", String::from_utf8_lossy(&text))?;
    }
    println!("filler bytes sent: {filler}");
    if let Some(d) = dump {
        std::fs::write(d, &sim.flash)?;
    }
    println!("faults injected: {:?}", sim.injected);
    println!("receiver left in {:?}; verifies {}", sim.mode, sim.verifies);
    println!("command exited {status}; sim: {} erases, {} writes, FIS {:?} bytes; log {}", sim.erases, sim.writes, sim.fis.as_ref().map(|f| f.len()), log.display());
    Ok(())
}

/// `9D:6015` or `0x9D:0x6015`.
fn man_dev(s: &str) -> Result<(u16, u16)> {
    let (m, d) = s.split_once(':').context("MAN:DEV")?;
    let h = |x: &str| u16::from_str_radix(x.trim_start_matches("0x").trim_start_matches("0X"), 16);
    Ok((h(m)?, h(d)?))
}
