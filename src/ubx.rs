//! UBX framing: the frame (`B5 62`, class, id, little-endian length, payload,
//! Fletcher-8 checksum over class..payload), a streaming framer that finds
//! frames among other bytes (NMEA, RTCM, a ROM's boot text), and the few
//! messages this tool reads (MON-VER, MON-HW3, ACK).

pub const SYNC: [u8; 2] = [0xB5, 0x62];

pub const CLS_ACK: u8 = 0x05;
pub const ACK_NAK: u8 = 0x00;
pub const ACK_ACK: u8 = 0x01;
pub const CLS_CFG: u8 = 0x06;
pub const CFG_PRT: u8 = 0x00;
pub const CFG_RST: u8 = 0x04;
pub const CLS_MON: u8 = 0x0A;
pub const MON_VER: u8 = 0x04;
pub const MON_HW3: u8 = 0x37;
pub const CLS_UPD: u8 = 0x09;

/// The longest payload taken as a frame: a ROM loader's frames are small,
/// and a wrong length in a false sync would otherwise hold back up to 64 KiB
/// of good frames. (ubxfwupdate.exe rejects lengths over 2 * 8192.)
pub const MAX_PAYLOAD: usize = 2 * 8192;

/// Fletcher-8 over `bytes` (class, id, length and payload).
pub fn checksum(bytes: &[u8]) -> [u8; 2] {
    let (mut a, mut b) = (0u8, 0u8);
    for &x in bytes {
        a = a.wrapping_add(x);
        b = b.wrapping_add(a);
    }
    [a, b]
}

/// A whole frame for `class`, `id` and `payload`.
pub fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    assert!(payload.len() <= u16::MAX as usize);
    let mut out = Vec::with_capacity(payload.len() + 8);
    out.extend_from_slice(&SYNC);
    out.extend_from_slice(&[class, id]);
    out.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    out.extend_from_slice(payload);
    let ck = checksum(&out[2..]);
    out.extend_from_slice(&ck);
    out
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    pub class: u8,
    pub id: u8,
    pub payload: Vec<u8>,
}

impl Frame {
    pub fn is(&self, class: u8, id: u8) -> bool {
        self.class == class && self.id == id
    }
    /// ACK-ACK (Some(true)) or ACK-NAK (Some(false)) of `class`/`id`.
    pub fn ack_of(&self, class: u8, id: u8) -> Option<bool> {
        if self.class == CLS_ACK && self.payload.len() == 2 && self.payload[0] == class && self.payload[1] == id {
            match self.id {
                ACK_ACK => Some(true),
                ACK_NAK => Some(false),
                _ => None,
            }
        } else {
            None
        }
    }
    pub fn to_bytes(&self) -> Vec<u8> {
        frame(self.class, self.id, &self.payload)
    }
}

/// Finds frames in a byte stream however it arrives. A sync whose checksum
/// fails is skipped by one byte, so a false `B5 62` never hides a frame
/// behind it once the bytes are in.
#[derive(Default)]
pub struct Framer {
    buf: Vec<u8>,
    /// Bytes that were part of no frame (text, NMEA, a failed candidate's first byte).
    pub skipped: u64,
    pub checksum_failures: u64,
}

impl Framer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds `bytes` and returns the frames now whole, in order.
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Frame> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        let mut i = 0;
        loop {
            // Find the next sync.
            let Some(off) = self.buf[i..].windows(2).position(|w| w == SYNC) else {
                // Keep a trailing B5 not yet taken (a sync's first half).
                let keep = usize::from(self.buf.len() > i && self.buf.last() == Some(&SYNC[0]));
                let drop = self.buf.len() - keep;
                self.skipped += (drop - i) as u64;
                i = drop;
                break;
            };
            self.skipped += off as u64;
            i += off;
            if self.buf.len() - i < 6 {
                break;
            }
            let len = u16::from_le_bytes([self.buf[i + 4], self.buf[i + 5]]) as usize;
            if len > MAX_PAYLOAD {
                self.skipped += 1;
                i += 1;
                continue;
            }
            if self.buf.len() - i < len + 8 {
                break;
            }
            let body = &self.buf[i + 2..i + 6 + len];
            let ck = [self.buf[i + 6 + len], self.buf[i + 7 + len]];
            if checksum(body) == ck {
                out.push(Frame { class: body[0], id: body[1], payload: body[4..].to_vec() });
                i += len + 8;
            } else {
                self.checksum_failures += 1;
                self.skipped += 1;
                i += 1;
            }
        }
        self.buf.drain(..i);
        out
    }
}

/// MON-VER: software and hardware version and the extension strings.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MonVer {
    pub sw: String,
    pub hw: String,
    pub ext: Vec<String>,
}

fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).trim().to_string()
}

impl MonVer {
    pub fn parse(p: &[u8]) -> Option<MonVer> {
        if p.len() < 40 || (p.len() - 40) % 30 != 0 {
            return None;
        }
        Some(MonVer { sw: cstr(&p[..30]), hw: cstr(&p[30..40]), ext: p[40..].chunks(30).map(cstr).collect() })
    }

    /// The value of an extension `KEY=value`.
    pub fn field(&self, key: &str) -> Option<&str> {
        self.ext.iter().find_map(|e| e.strip_prefix(key).and_then(|r| r.strip_prefix('=')))
    }

    /// `ROM BASE 0x118B2060` → 0x118B2060 (an extension of the running firmware).
    pub fn rom_base(&self) -> Option<u32> {
        self.ext.iter().chain(std::iter::once(&self.sw)).find_map(|e| {
            let h = e.strip_prefix("ROM BASE ")?.trim();
            u32::from_str_radix(h.trim_start_matches("0x").trim_start_matches("0X"), 16).ok()
        })
    }

    pub fn module(&self) -> Option<&str> {
        self.field("MOD")
    }
    pub fn fwver(&self) -> Option<&str> {
        self.field("FWVER")
    }

    /// The receiver is running its ROM (loader) rather than a flash image:
    /// `ROM BOOT x.y` / `ROM LDR x.y` / `ROM CORE x.y` as its software.
    pub fn in_rom(&self) -> bool {
        self.sw.starts_with("ROM ")
    }

    /// Builds a payload (for tests and the fake receiver).
    pub fn to_payload(&self) -> Vec<u8> {
        fn pad(s: &str, n: usize) -> Vec<u8> {
            let mut v = s.as_bytes().to_vec();
            v.resize(n, 0);
            v
        }
        let mut p = pad(&self.sw, 30);
        p.extend(pad(&self.hw, 10));
        for e in &self.ext {
            p.extend(pad(e, 30));
        }
        p
    }
}

/// MON-HW3 (protocol 27+): `version` U1, `nPins` U1, `flags` X1 (bit 0
/// rtcCalib, bit 1 safeBoot, bit 2 xtalAbsent), `hwVersion` CH[10], ...
pub fn mon_hw3_safeboot(p: &[u8]) -> Option<bool> {
    (p.len() >= 22 && p[0] == 0).then(|| p[2] & 0x02 != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mon_ver_poll_is_the_well_known_bytes() {
        assert_eq!(frame(CLS_MON, MON_VER, &[]), [0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34]);
        // UPD 0x07 with payload 01 (start loader), as ubloxdump quotes it.
        assert_eq!(frame(CLS_UPD, 0x07, &[1]), [0xB5, 0x62, 0x09, 0x07, 0x01, 0x00, 0x01, 0x12, 0x4D]);
    }

    #[test]
    fn framer_finds_frames_split_anyhow_among_noise() {
        let a = frame(0x09, 0x0C, &[1, 2, 3, 4, 5, 6, 7, 8, 9]);
        let b = frame(0x05, 0x01, &[0x09, 0x0C]);
        let mut stream = b"$GNGGA,junk*00\r\n".to_vec();
        stream.extend(&a);
        stream.extend([0xB5, 0x62, 0xFF, 0xFF, 0x03, 0x00]); // false sync, then
        stream.extend(&b);
        stream.extend(b"ROM BOOT 1.02");
        for chunk in [1, 2, 3, 7, 64, stream.len()] {
            let mut f = Framer::new();
            let mut got = Vec::new();
            for c in stream.chunks(chunk) {
                got.extend(f.push(c));
            }
            assert_eq!(got.len(), 2, "chunk {chunk}");
            assert_eq!(got[0].to_bytes(), a);
            assert_eq!(got[1].ack_of(0x09, 0x0C), Some(true));
        }
    }

    #[test]
    fn framer_takes_a_frame_whose_checksum_ends_in_b5() {
        // Find a payload whose checksum's second byte is 0xB5 (a sync's first byte).
        let f = (0u8..=255).map(|x| frame(0x09, 0x0C, &[x])).find(|f| f[f.len() - 1] == 0xB5).unwrap();
        let mut fr = Framer::new();
        assert_eq!(fr.push(&f).len(), 1);
        assert_eq!(fr.push(&f).len(), 1);
        assert_eq!(fr.skipped, 0);
    }

    #[test]
    fn framer_skips_a_bad_checksum_and_counts_it() {
        let mut bad = frame(0x0A, 0x04, &[1, 2, 3]);
        let n = bad.len();
        bad[n - 1] ^= 0xFF;
        let good = frame(0x0A, 0x04, &[4]);
        let mut f = Framer::new();
        let got = f.push(&[bad, good.clone()].concat());
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].to_bytes(), good);
        assert_eq!(f.checksum_failures, 1);
    }

    #[test]
    fn mon_hw3_of_the_owners_unit() {
        // The start of the unit's reply (2026-12-16): version 0, 34 pins, flags rtcCalib.
        let mut p = vec![0x00, 0x22, 0x01];
        p.extend(b"00190000\0\0");
        p.resize(22 + 34 * 6, 0);
        assert_eq!(mon_hw3_safeboot(&p), Some(false));
        p[2] = 0x03;
        assert_eq!(mon_hw3_safeboot(&p), Some(true));
    }

    #[test]
    fn mon_ver_of_the_owners_unit() {
        let v = MonVer {
            sw: "EXT CORE 1.00 (f10c36)".into(),
            hw: "00190000".into(),
            ext: vec!["ROM BASE 0x118B2060".into(), "FWVER=HPG 1.13".into(), "PROTVER=27.12".into(), "MOD=ZED-F9P".into()],
        };
        let back = MonVer::parse(&v.to_payload()).unwrap();
        assert_eq!(back, v);
        assert_eq!(back.rom_base(), Some(0x118B2060));
        assert_eq!(back.module(), Some("ZED-F9P"));
        assert_eq!(back.fwver(), Some("HPG 1.13"));
        assert!(!back.in_rom());
        assert!(MonVer { sw: "ROM BOOT 1.02".into(), ..Default::default() }.in_rom());
    }
}
