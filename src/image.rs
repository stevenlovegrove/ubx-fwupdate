//! A u-blox F9 firmware file (`UBX_F9_100_HPG151_ZED_F9P.<md5>.bin`).
//!
//! What is known of it (the HPG 1.51 file, 1 354 632 bytes):
//!
//! * It is opaque (encrypted) from its first byte: no readable header.
//! * It ends in a 36-byte trailer of nine little-endian words, the last
//!   being the magic `UBFL`. Words 3.. hold the sizes of the images it
//!   carries (word 5 = 2 = their count in HPG 1.51), and the images plus
//!   the trailer are the whole file. Words 0 and 2 are not any CRC-32, sum
//!   or Fletcher sum of the file or its images (tested); ubxfwupdate.exe
//!   prints a "CRC" pair, probably these. The tool sends the file
//!   unchanged, so their meaning does not matter to it.
//! * u-blox names the file with its MD5, which is checked when the name
//!   carries one.
//!
//! The whole file, trailer included, is what is written to flash (as
//! ubxfwupdate.exe and the Sunray reimplementation both do).

use anyhow::{bail, ensure, Result};
use md5::{Digest, Md5};

pub const UBFL_MAGIC: &[u8; 4] = b"UBFL";
pub const TRAILER_LEN: usize = 36;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Trailer {
    pub words: [u32; 9],
    pub image_sizes: Vec<u32>,
}

#[derive(Clone, Debug)]
pub struct Image {
    pub bytes: Vec<u8>,
    pub trailer: Trailer,
    pub md5: [u8; 16],
}

/// What a file name says: `UBX_F9_100_HPG151_ZED_F9P.<32 hex>.bin` (u-blox
/// writes both `HPG151` and `HPG_151`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct NameInfo {
    /// e.g. "ZED_F9P"
    pub product: Option<String>,
    /// e.g. "HPG 1.51"
    pub fwver: Option<String>,
    pub md5: Option<[u8; 16]>,
}

pub fn parse_name(name: &str) -> NameInfo {
    let mut info = NameInfo::default();
    let parts: Vec<&str> = name.split('.').collect();
    if let Some(h) = parts.iter().find(|p| p.len() == 32 && p.chars().all(|c| c.is_ascii_hexdigit())) {
        let mut m = [0u8; 16];
        for (k, b) in m.iter_mut().enumerate() {
            *b = u8::from_str_radix(&h[2 * k..2 * k + 2], 16).unwrap();
        }
        info.md5 = Some(m);
    }
    let stem = parts[0];
    for p in ["ZED_F9P", "ZED_F9T", "ZED_F9R", "NEO_F9P", "ZED_F9H"] {
        if stem.contains(p) {
            info.product = Some(p.into());
        }
    }
    // HPG151 / HPG_151 → "HPG 1.51"
    for fam in ["HPG", "HPS", "TIM", "HDG", "LAP"] {
        if let Some(pos) = stem.find(fam) {
            let digits: String = stem[pos + fam.len()..].trim_start_matches('_').chars().take_while(|c| c.is_ascii_digit()).collect();
            if digits.len() == 3 {
                info.fwver = Some(format!("{fam} {}.{}", &digits[..1], &digits[1..]));
            }
        }
    }
    info
}

pub fn parse_trailer(bytes: &[u8]) -> Result<Trailer> {
    ensure!(bytes.len() >= TRAILER_LEN, "file too short for a UBFL trailer ({} bytes)", bytes.len());
    let t = &bytes[bytes.len() - TRAILER_LEN..];
    ensure!(&t[32..] == UBFL_MAGIC, "no UBFL trailer: not a u-blox F9 firmware file (or an older format this tool does not know)");
    let mut words = [0u32; 9];
    for (k, w) in words.iter_mut().enumerate() {
        *w = u32::from_le_bytes(t[4 * k..4 * k + 4].try_into().unwrap());
    }
    let count = words[5] as usize;
    ensure!((1..=3).contains(&count), "UBFL trailer: image count {count} (expected 1..3)");
    let image_sizes: Vec<u32> = words[3..3 + count].to_vec();
    let total: u64 = image_sizes.iter().map(|&s| s as u64).sum();
    ensure!(
        total == (bytes.len() - TRAILER_LEN) as u64,
        "UBFL trailer: images {:?} sum to {total} bytes, the file holds {} before the trailer",
        image_sizes,
        bytes.len() - TRAILER_LEN
    );
    ensure!(image_sizes.iter().all(|&s| s > 0), "UBFL trailer: an image of size 0");
    Ok(Trailer { words, image_sizes })
}

impl Image {
    /// Checks `bytes` as a firmware file; `name` (the file's name) is checked
    /// against its MD5 when it carries one.
    pub fn parse(bytes: Vec<u8>, name: &str) -> Result<Image> {
        let trailer = parse_trailer(&bytes)?;
        ensure!(bytes.len() % 4 == 0, "file length {} is not a multiple of 4", bytes.len());
        let md5: [u8; 16] = Md5::digest(&bytes).into();
        if let Some(want) = parse_name(name).md5 {
            if want != md5 {
                bail!("MD5 {} does not match the {} in the file name: the file is damaged or renamed", hex(&md5), hex(&want));
            }
        }
        Ok(Image { bytes, trailer, md5 })
    }
}

pub fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

/// The loader's verify sums (UPD-0x0D): over little-endian 32-bit words,
/// `s1 += w; s2 += s1`, wrapping. `bytes.len()` must be a multiple of 4.
pub fn verify_sums(bytes: &[u8]) -> (u32, u32) {
    assert!(bytes.len() % 4 == 0);
    let (mut s1, mut s2) = (0u32, 0u32);
    for w in bytes.chunks_exact(4) {
        s1 = s1.wrapping_add(u32::from_le_bytes(w.try_into().unwrap()));
        s2 = s2.wrapping_add(s1);
    }
    (s1, s2)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A file of `sizes` images and a trailer like HPG 1.51's.
    pub fn synthetic(sizes: &[u32]) -> Vec<u8> {
        let mut b: Vec<u8> = (0..sizes.iter().sum::<u32>()).map(|i| (i * 7 + 3) as u8).collect();
        let mut words = [0xa004f2a5, 0, 0xffee16ba, 0, 0, sizes.len() as u32, 0, 0, u32::from_le_bytes(*UBFL_MAGIC)];
        for (k, &s) in sizes.iter().enumerate() {
            words[3 + k] = s;
        }
        for w in words {
            b.extend(w.to_le_bytes());
        }
        b
    }

    #[test]
    fn names_as_u_blox_writes_them() {
        let n = parse_name("UBX_F9_100_HPG151_ZED_F9P.6c43b30ccfed539322eccedfb96ad933.bin");
        assert_eq!(n.product.as_deref(), Some("ZED_F9P"));
        assert_eq!(n.fwver.as_deref(), Some("HPG 1.51"));
        assert_eq!(hex(&n.md5.unwrap()), "6c43b30ccfed539322eccedfb96ad933");
        let n = parse_name("UBX_F9_100_HPG_150_ZED_F9P.82afa0b888dab694869a5098bf3a9f0b.bin");
        assert_eq!(n.fwver.as_deref(), Some("HPG 1.50"));
        assert_eq!(parse_name("firmware.bin"), NameInfo::default());
    }

    #[test]
    fn trailer_of_two_images() {
        let b = synthetic(&[766_056 / 8, 588_540 / 4]);
        let t = parse_trailer(&b).unwrap();
        assert_eq!(t.image_sizes, vec![766_056 / 8, 588_540 / 4]);
        assert_eq!(t.words[0], 0xa004f2a5);
    }

    #[test]
    fn trailer_refusals() {
        let mut b = synthetic(&[64, 32]);
        let n = b.len();
        b[n - 1] = b'X';
        assert!(parse_trailer(&b).unwrap_err().to_string().contains("no UBFL"));
        let mut b = synthetic(&[64, 32]);
        b.insert(0, 0); // one byte more than the sizes say
        assert!(parse_trailer(&b).unwrap_err().to_string().contains("sum to"));
        assert!(parse_trailer(&[0; 10]).is_err());
    }

    #[test]
    fn md5_in_the_name_is_checked() {
        let b = synthetic(&[64, 32]);
        let md5 = hex(&Md5::digest(&b));
        Image::parse(b.clone(), &format!("UBX_F9_100_HPG151_ZED_F9P.{md5}.bin")).unwrap();
        let wrong = format!("UBX_F9_100_HPG151_ZED_F9P.{}.bin", "0".repeat(32));
        assert!(Image::parse(b.clone(), &wrong).unwrap_err().to_string().contains("MD5"));
        Image::parse(b, "renamed.bin").unwrap();
    }

    #[test]
    fn verify_sums_by_hand() {
        // words 1, 2, 3: s1 = 6; s2 = 1 + 3 + 6 = 10
        let b: Vec<u8> = [1u32, 2, 3].iter().flat_map(|w| w.to_le_bytes()).collect();
        assert_eq!(verify_sums(&b), (6, 10));
        // wrapping
        let b: Vec<u8> = [u32::MAX, 2].iter().flat_map(|w| w.to_le_bytes()).collect();
        assert_eq!(verify_sums(&b), (1, u32::MAX.wrapping_add(1)));
    }
}
