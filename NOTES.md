# How a u-blox F9 receiver's firmware is updated: what is known, and from where

u-blox does not publish the update protocol: its UBX-UPD messages are
"restricted for non-public customer use" (u-blox to the pyubx2 maintainer,
github.com/semuconsulting/pyubx2/discussions/120), and the source of its
updater, ubxfwupdate (shipped with u-center), is NDA-only. This crate is
written from public observations only:

* **Sunray** (github.com/Ardumower/Sunray, `ublox_f9p_configs/ubxfwupdate.py`,
  May 2026): a reimplementation built from wire captures of ubxfwupdate.exe
  (its constants are named `CAPTURED_*`). The repository has **no licence**, so
  it is used here as a description of the protocol only; no code is taken.
  It names no firmware version it was tested with.
* **ubxfwupdate.exe itself**, as a black box: its help text and log messages
  (`strings`), from the copy in SparkFun's SparkFun_RTK_Firmware_Binaries
  (u-center 22.02). It has not been run or disassembled.
* **flash.xml** from the same place: the flash database u-center ships.
* meee1/ubloxdump, phkehl/ubloxcfg, gpsd: UPD message IDs (0x07 safeboot,
  0x08 flash detect, 0x0B erase, 0x0C write, 0x0D checksum, 0x0E reboot).
* u-blox's release notes (the image's name, MD5 and the ROMs it supports).
* The owner's unit (MON-VER, MON-HW3, read only).

Confidence: **H** two independent sources or documented; **M** one
capture-derived source (Sunray), consistent with ubxfwupdate.exe's log order;
**L** inference.

## The sequence (see `src/session.rs` for the table)

| step | | confidence |
|---|---|---|
| MON-VER; refuse unless MOD and ROM BASE match the image's release note | | H |
| UPD-07 (empty): the receiver resets into its ROM; USB re-enumerates | exe: "Commanding Safeboot", "Re-enumerating" | H |
| `55 55` training at the safeboot baud (`-t`; not on USB) | exe: "Sending training sequence" | M |
| UPD-07 `01`: start the loader task → ACK | exe: "Starting LDR TSK" | M |
| UPD-06: loader version (1 byte, nibbles) | exe: "Uploader version %u.%u" | M |
| CFG-RST stop GNSS | exe: "Stop GPS operation" | M |
| UPD-08 `48 00 00 00` → status, manufacturer, device | exe: "Flash ManId: 0x%04X DevId: 0x%04X" | M |
| CFG-PRT to the update baud; 1024 × FF + MON-VER | exe: "Setting baudrate to" | M |
| UPD-19: the FIS → ACK | exe: "FIS sent to the receiver" | M (layout L, below) |
| erase per sector (UPD-0B) or chip (UPD-16) | exe: "Chip erase started" | M |
| UPD-0C writes, 512 B, pipelined; ACK + `U4 offset, U1 1` | exe: "Chunk %d not accepted" | M |
| 4-byte marker `0D 05 00 00` at the next sector boundary | | M (meaning unknown) |
| UPD-0D verify: size and Fletcher-like sums of what was written | exe: "Polling verify message" | M |
| UPD-0E reboot | exe: "Rebooting receiver" | M |

ubxfwupdate.exe also has steps this tool does not do: a "ROM CRC" poll (to
name the ROM; this tool uses MON-VER's ROM BASE instead), "Getting Port
connection" (UPD-25 in Sunray), BBR patches and an erase-timeout patch for
older ROMs, UBX-UPD-POS (`--upd-pos`), and `UBX_UPD_QSIZE` (with `--max-num`).

## The open question: the FIS

flash.xml's `<cmdset>` entries are not just parameters: each `<code>` is
an 18-word header (word 0's high half is the code's own length, e.g.
WINBOND 0x08BC = 2236 bytes) followed, at 0x78, by ARM Thumb code: a flash
driver. Sunray sends and writes **only the 72-byte header** (with the
device's JEDEC ID, sector count, supply, cfg, erase-suspend and the file's
revision put in) and writes it at flash offset 0, the image after it. That
the driver code is never sent, though the header declares its length,
is the weakest point of the model. ubxfwupdate.exe's help says `--no-fis 1`
means "don't merge the image with anything", which SparkFun's GUI uses by
default, and which suggests the image may go to offset 0 with no FIS in
flash at all.

**Not settled without observing ubxfwupdate.exe.** The tool therefore
makes the caller choose (`--fis merge|separate`), both being Sunray's.
Settling it: run ubxfwupdate.exe (under Wine, `-p STDIO`) against
`ubx-fwupdate`'s simulated receiver and record what it sends.

## The image (HPG 1.51: 1 354 632 bytes, MD5 6c43b30ccfed539322eccedfb96ad933)

* Opaque (encrypted) from byte 0; ends in a 36-byte trailer of nine words
  ending `UBFL`: words 3–4 the two images' sizes (766 056 + 588 540), word 5
  their count; the images and trailer are the whole file. Words 0 and 2
  (`a004f2a5`, `ffee16ba`) are not a CRC-32, sum or Fletcher sum of the
  file or either image. ubxfwupdate.exe prints a "CRC" pair: probably these.
* Supports ROM BASE 0x118B2060 (ROM 1.02), 0xDD3FE36C (1.01), 0xCAAF619C (0.40).
* Written unchanged; the ROM presumably checks its signature at boot.

## Recovery

A failed update leaves no valid firmware: the receiver stays in its ROM
(MON-VER `ROM ...`) and can be flashed again (`check` reports it). If it
does not answer at all, SAFEBOOT_N held low through power-up forces the ROM.
On the RTK Facet that pin is not known to be reachable without opening it.

## The RTK Facet

Its USB-C reaches both the ESP32 (CH340, `/dev/cu.usbserial-*`) and the
ZED-F9P's own USB (`/dev/cu.usbmodem*`, 1546:01A9 "u_blox GNSS receiver").
UART1 is the ESP32's at a fixed 460 800 baud. ubxfwupdate.exe updates over
USB (`Re-enumerating`, `--usb-alt`); an older note (2019) says only UART1
works. Untested here.
