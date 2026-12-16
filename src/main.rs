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
    },
    /// WRITES THE RECEIVER'S FLASH
    Flash {
        #[command(flatten)]
        target: Target,
        #[command(flatten)]
        fw: Fw,
        #[arg(long)]
        flash_xml: PathBuf,
        /// Where the FIS goes (unverified against ubxfwupdate.exe: see NOTES.md)
        #[arg(long, value_enum)]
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
                    let (m, d) = a.split_once(':').context("--assume-flash MAN:DEV")?;
                    let fis_ = db.fis_for(u16::from_str_radix(m, 16)?, u16::from_str_radix(d, 16)?)?;
                    println!("FIS header: {}", hex(&fis_.header));
                    show_plan(&session::plan(&img, fis_, fis_mode(fis))?);
                }
            }
        }
        Cmd::Sim { fw, flash_xml, fis, chip_erase } => {
            let img = load_image(&fw)?;
            let db = load_db(&flash_xml)?;
            let mut sim = SimReceiver::zed_f9p();
            let t = Timing { before_verify: std::time::Duration::ZERO, rom_settle: std::time::Duration::ZERO, ..t };
            let o = UpdateOptions { fis_mode: fis_mode(fis), chip_erase, training: true, baud_cur: 9600, baud_safe: 9600, baud_upd: 9600, reboot: true };
            let new = {
                let mut c = Conn::new(&mut sim, cli.verbose);
                session::update(&mut c, &t, &img, &db, &o, &mut |s| println!("  {s}"))?
            };
            println!("simulated update done: now {} {}; {} erases, {} writes, {} bytes written twice", new.sw, new.fwver().unwrap_or("?"), sim.erases, sim.writes, sim.overwrites);
        }
        Cmd::Flash { target, fw, flash_xml, fis, baud_safe, baud_upd, chip_erase, no_training, no_reboot, i_understand_this_writes_the_receiver } => {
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
            };
            let new = session::update(&mut c, &t, &img, &db, &o, &mut |s| println!("  {s}"))?;
            println!("done: {} {}", new.sw, new.fwver().unwrap_or(""));
        }
    }
    Ok(())
}
