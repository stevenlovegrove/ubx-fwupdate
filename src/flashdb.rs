//! u-blox's flash database, `flash.xml` (shipped with u-center; the user
//! supplies it: no u-blox data is bundled here).
//!
//! * `<category cmd=".." supply="..">` groups `<device jedec="xMMDDDD">`
//!   entries; `sectorSize`, `sectorCount`, `cfg`, `minEraseSuspend` and the
//!   `supply` attribute may be given on the category or the device, a
//!   device's own winning; a device may name another `cmd`.
//! * `<cmdset name="..">` holds `<length>` (4032), `<checksum>` (algorithm
//!   unknown: not CRC-32 or a sum of the code, tested) and `<code>`, hex:
//!   an 18-word header followed by ARM Thumb code (a flash driver) at 0x78.
//!   The header's first word is `length << 16 | 0x1B?? | fisVersion`-ish
//!   (its high half is the code's own length: WINBOND 0x08BC = 2236).
//!
//! The FIS (flash information structure) the loader is sent is that header
//! with the device's fields put in. Which fields, from the Sunray
//! reimplementation (built from wire captures) and agreeing with the
//! headers here: 1 JEDEC (`man | dev_hi << 8 | dev_lo << 16`), 2 sector
//! size, 3 sector count, 4 supply (3V → 2, 1.8V → 1: inferred), 5 cfg,
//! 6 minimum erase-suspend (µs), 15 the file's revision (0xFFFFFFFF in the
//! code). **Whether ubxfwupdate.exe sends only these 72 bytes or the whole
//! code, and where it puts it in flash, is not verified** (see NOTES.md).

use anyhow::{anyhow, bail, ensure, Context, Result};

pub const FIS_HEADER_LEN: usize = 72;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Device {
    pub jedec: u32, // 0xMMDDDD as written in the file
    pub cmdset: String,
    pub sector_size: Option<u32>,
    pub sector_count: Option<u32>,
    pub supply: Option<String>,
    pub cfg: Option<u32>,
    pub min_erase_suspend: Option<u32>,
}

#[derive(Clone, Debug)]
pub struct Cmdset {
    pub name: String,
    pub length: usize,
    pub checksum: u32,
    pub code: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct FlashDb {
    pub fis_version: u32,
    pub revision: u32,
    pub devices: Vec<Device>,
    pub cmdsets: Vec<Cmdset>,
}

/// What the loader is told of the flash.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fis {
    pub device: Device,
    /// The 72-byte header, the device's fields put in.
    pub header: [u8; FIS_HEADER_LEN],
    /// The whole code (header included), the device's fields put in.
    pub full: Vec<u8>,
    pub sector_size: u32,
    pub sector_count: u32,
}

fn num(s: &str) -> Result<u32> {
    let s = s.trim().trim_end_matches('/');
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Ok(u32::from_str_radix(h, 16)?)
    } else {
        Ok(s.parse()?)
    }
}

fn child_num(n: roxmltree::Node, tag: &str) -> Result<Option<u32>> {
    n.children().find(|c| c.has_tag_name(tag)).and_then(|c| c.text()).map(num).transpose()
}

impl FlashDb {
    pub fn parse(xml: &str) -> Result<FlashDb> {
        let doc = roxmltree::Document::parse_with_options(xml, roxmltree::ParsingOptions { allow_dtd: true, ..Default::default() })
            .context("flash.xml is not XML")?;
        let root = doc.root_element();
        ensure!(root.has_tag_name("flash"), "flash.xml: root is <{}>, not <flash>", root.tag_name().name());
        let fis_version = root.attribute("fisVersion").map(num).transpose()?.unwrap_or(0);
        let revision = root
            .attribute("revision")
            .and_then(|r| r.split(|c: char| !c.is_ascii_digit()).find(|p| !p.is_empty()).map(|d| d.parse::<u32>()))
            .transpose()?
            .unwrap_or(0);
        let mut devices = Vec::new();
        let mut cmdsets = Vec::new();
        for cat in root.children().filter(|c| c.has_tag_name("category")) {
            let ccmd = cat.attribute("cmd").ok_or_else(|| anyhow!("a <category> without cmd"))?;
            for dev in cat.children().filter(|c| c.has_tag_name("device")) {
                let j = dev.attribute("jedec").ok_or_else(|| anyhow!("a <device> without jedec"))?;
                let jedec = u32::from_str_radix(j.trim_start_matches(['x', 'X']), 16).with_context(|| format!("jedec {j}"))?;
                devices.push(Device {
                    jedec,
                    cmdset: dev.attribute("cmd").unwrap_or(ccmd).to_string(),
                    sector_size: child_num(dev, "sectorSize")?.or(child_num(cat, "sectorSize")?),
                    sector_count: child_num(dev, "sectorCount")?.or(child_num(cat, "sectorCount")?),
                    supply: dev.attribute("supply").or(cat.attribute("supply")).map(str::to_string),
                    cfg: child_num(dev, "cfg")?.or(child_num(cat, "cfg")?),
                    min_erase_suspend: child_num(dev, "minEraseSuspend")?.or(child_num(cat, "minEraseSuspend")?),
                });
            }
        }
        for cs in root.children().filter(|c| c.has_tag_name("cmdset")) {
            let name = cs.attribute("name").ok_or_else(|| anyhow!("a <cmdset> without name"))?.to_string();
            let length = child_num(cs, "length")?.ok_or_else(|| anyhow!("cmdset {name}: no length"))? as usize;
            let checksum = cs
                .children()
                .find(|c| c.has_tag_name("checksum"))
                .and_then(|c| c.text())
                .map(|t| u32::from_str_radix(t.trim(), 16))
                .transpose()?
                .unwrap_or(0);
            let hex: String = cs
                .children()
                .find(|c| c.has_tag_name("code"))
                .and_then(|c| c.text())
                .ok_or_else(|| anyhow!("cmdset {name}: no code"))?
                .chars()
                .filter(|c| c.is_ascii_hexdigit())
                .collect();
            ensure!(hex.len() % 2 == 0, "cmdset {name}: odd hex");
            let code: Vec<u8> = (0..hex.len()).step_by(2).map(|k| u8::from_str_radix(&hex[k..k + 2], 16).unwrap()).collect();
            ensure!(code.len() >= FIS_HEADER_LEN && code.len() <= length, "cmdset {name}: code of {} bytes (length {length})", code.len());
            let declared = u32::from_le_bytes(code[0..4].try_into().unwrap()) >> 16;
            ensure!(declared as usize == code.len(), "cmdset {name}: its header says {declared} bytes, the code is {}", code.len());
            cmdsets.push(Cmdset { name, length, checksum, code });
        }
        ensure!(!devices.is_empty() && !cmdsets.is_empty(), "flash.xml: no devices or no cmdsets");
        Ok(FlashDb { fis_version, revision, devices, cmdsets })
    }

    /// The FIS for the flash the loader reports (`man_id`, `dev_id` as
    /// UPD-0x08 gives them).
    pub fn fis_for(&self, man_id: u16, dev_id: u16) -> Result<Fis> {
        let key = ((man_id as u32 & 0xFF) << 16) | dev_id as u32;
        let device = self
            .devices
            .iter()
            .find(|d| d.jedec == key)
            .ok_or_else(|| anyhow!("flash 0x{key:06X} (manufacturer 0x{man_id:02X}, device 0x{dev_id:04X}) is not in flash.xml"))?
            .clone();
        let cs = self.cmdsets.iter().find(|c| c.name == device.cmdset).ok_or_else(|| anyhow!("cmdset {} missing", device.cmdset))?;
        let mut full = cs.code.clone();
        let put = |b: &mut Vec<u8>, word: usize, v: u32| b[4 * word..4 * word + 4].copy_from_slice(&v.to_le_bytes());
        let get = |b: &Vec<u8>, word: usize| u32::from_le_bytes(b[4 * word..4 * word + 4].try_into().unwrap());
        let jedec = (man_id as u32 & 0xFF) | ((dev_id as u32 >> 8) & 0xFF) << 8 | (dev_id as u32 & 0xFF) << 16;
        put(&mut full, 1, jedec);
        if let Some(v) = device.sector_size {
            put(&mut full, 2, v);
        }
        if let Some(v) = device.sector_count {
            put(&mut full, 3, v);
        }
        match device.supply.as_deref() {
            Some("3V") => put(&mut full, 4, 2),
            Some("1.8V") => put(&mut full, 4, 1),
            Some(s) => bail!("supply {s:?} unknown"),
            None => {}
        }
        if let Some(v) = device.cfg {
            put(&mut full, 5, v);
        }
        if let Some(v) = device.min_erase_suspend {
            put(&mut full, 6, v);
        }
        put(&mut full, 15, self.revision);
        let sector_size = get(&full, 2);
        let sector_count = get(&full, 3);
        ensure!(sector_size.is_power_of_two() && sector_size >= 256, "sector size {sector_size}");
        let header: [u8; FIS_HEADER_LEN] = full[..FIS_HEADER_LEN].try_into().unwrap();
        Ok(Fis { device, header, full, sector_size, sector_count })
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A cmdset's code: the WINBOND header words of u-center 22.02's
    /// flash.xml (as Sunray hard-codes them too), zeros, a stand-in for the
    /// code; 2236 bytes as its first word says.
    pub fn winbond_code() -> String {
        let words: [u32; 18] =
            [0x08BC1B02, 0x1340ef, 0x1000, 0x80, 0x2, 0xcc, 0x2ee0, 0x10, 0x89, 0x1e9, 0x275, 0x50d, 0x301, 0x6e9, 0xeb000000, 0xffffffff, 0x50007a75, 0];
        let mut b: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        b.resize(0x78, 0);
        b.extend([0x2d, 0xe9, 0xf0, 0x47]);
        b.resize(2236, 0xAB);
        b.iter().map(|x| format!("{x:02x}")).collect()
    }

    pub fn sample_xml() -> String {
        format!(
            r#"<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE flash SYSTEM "flash.dtd">
<flash fisVersion="2" revision="$Rev: 200061 $">
  <category cmd="WINBOND" supply="3V">
    <sectorSize>4096</sectorSize>
    <device jedec="xEF4015"><sectorCount>512</sectorCount></device>
    <device jedec="xEF6015" supply="1.8V"><sectorCount>512</sectorCount><minEraseSuspend>9600</minEraseSuspend></device>
  </category>
  <category cmd="MACRONIX">
    <sectorSize>4096</sectorSize>
    <sectorCount>256</sectorCount>
    <device jedec="xC22014" cmd="WINBOND"/>
  </category>
  <!-- autogenerated -->
  <cmdset name="WINBOND">
    <length>4032</length>
    <checksum>a14d2eeb</checksum>
    <code>{}</code>
  </cmdset>
</flash>"#,
            winbond_code()
        )
    }

    fn words(b: &[u8]) -> Vec<u32> {
        b.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
    }

    #[test]
    fn fis_of_a_winbond_w25q32() {
        let db = FlashDb::parse(&sample_xml()).unwrap();
        assert_eq!((db.fis_version, db.revision), (2, 200061));
        let fis = db.fis_for(0xEF, 0x4015).unwrap();
        let w = words(&fis.header);
        // Sunray's captured payload for this chip, but for the revision (theirs 200054).
        assert_eq!(
            w,
            vec![0x08BC1B02, 0x1540EF, 4096, 512, 2, 0xCC, 12000, 16, 137, 489, 629, 1293, 769, 1769, 0xEB000000, 200061, 0x50007A75, 0]
        );
        assert_eq!(fis.full.len(), 2236);
        assert_eq!(&fis.full[..72], &fis.header);
        assert_eq!((fis.sector_size, fis.sector_count), (4096, 512));
    }

    #[test]
    fn device_overrides_category() {
        let db = FlashDb::parse(&sample_xml()).unwrap();
        let w = words(&db.fis_for(0xEF, 0x6015).unwrap().header);
        assert_eq!((w[4], w[6]), (1, 9600));
        let mx = db.fis_for(0xC2, 0x2014).unwrap();
        assert_eq!(mx.device.cmdset, "WINBOND");
        assert_eq!(mx.sector_count, 256);
        assert_eq!(words(&mx.header)[4], 2, "no supply given: the code's own");
        assert!(db.fis_for(0x12, 0x3456).unwrap_err().to_string().contains("not in flash.xml"));
    }
}
