# How a u-blox F9 receiver's firmware is updated: what is known, and from where

u-blox does not publish the update protocol: its UBX-UPD messages are
"restricted for non-public customer use" (u-blox to the pyubx2 maintainer,
github.com/semuconsulting/pyubx2/discussions/120), and the source of its
updater, ubxfwupdate (shipped with u-center), is NDA-only. Everything here
comes from observation:

1. **ubxfwupdate.exe v21.04** (u-center 22.02, as SparkFun ships it in
   SparkFun_RTK_Firmware_Binaries), run as a black box: under Wine in an
   x86 Linux container with no network, `-p STDIO`, its stdin/stdout
   connected to this crate's simulated receiver (`ubx-fwupdate serve`), every
   byte both ways recorded. It was not disassembled.
2. **The owner's ZED-F9P** (HPG 1.13, ROM 1.02), for the replies the
   simulator had to give: MON-VER, MON-HW3, UPD-25 and CFG-PRT polls only.
3. **Sunray** (github.com/Ardumower/Sunray, `ublox_f9p_configs/ubxfwupdate.py`,
   May 2026), built from wire captures; no licence, so no code taken. It led
   the way; the trace corrected it in four places (below).
4. flash.xml (from the same place), u-blox's release notes, and message IDs
   in meee1/ubloxdump, phkehl/ubloxcfg and gpsd.

## The sequence: ubxfwupdate.exe's own, byte for byte

`ubxfwupdate.exe -p STDIO -b 9600:9600:9600 -F flash.xml -s 1 -t 1 -R 1 -C 0 UBX_F9_100_HPG151_ZED_F9P....bin`,
which is SparkFun's GUI's command line but for the port. Traced with the
simulator posing as UART1 and again as USB (CFG-PRT port 3): the same
bytes both times, the training `55 55` included. Traced:

| # | host sends | the receiver answers (as the owner's unit does) |
|---|---|---|
| 1 | `55 55` (training), MON-VER poll | MON-VER |
| 2 | UPD-25 (empty): "ROM CRC Poll" | UPD-25 `00000000 52b1c02a 60208b11` (U4 0, U4 ?, U4 0x118B2060) and ACK. The tool prints "ROM CRC: 0x118B2060", "u-blox9 ROM1.02 hardware detected": MON-VER's "ROM BASE" is this CRC. |
| 3 | CFG-PRT (empty poll): "Getting Port connection" | CFG-PRT of the port this link is: 1 UART1 (3 on USB) |
| 4 | UPD-07 (empty): "Commanding Safeboot" | nothing: the receiver resets into its ROM ("Re-enumerating...") |
| 5 | `55 55`, MON-VER | MON-VER of the ROM |
| 6 | UPD-08 `48 00 00 00` | UPD-08 `U4 0, U2 man, U2 dev` (W25Q16: `ef00 1540`) and ACK |
| 7 | CFG-PRT `01 00 0000 c0080000 <baud> 0100 0100 0000 0000` (UART1, 8N1, UBX only, at the update rate, even unchanged, and **on USB too**); 1024 × `FF`; MON-VER | ACK; MON-VER |
| 8 | UPD-19: the FIS, 72 bytes | ACK |
| 9 | UPD-0B `U4 offset` for **every** sector of the flash (512 for a W25Q16), running ahead of the writes | ACK; UPD-0B `U4 offset, 01` |
| 10 | UPD-0C `U4 offset, U4 len, data`: the FIS and then the image, from offset 0, 512-byte blocks (the last shorter) | ACK; UPD-0C `U4 offset, 01` |
| 11 | UPD-0D `01 01 00 00 00 00, U4 size, U4 s1, U4 s2`, 30 ms after the last write (s1 += w, s2 += s1 over little-endian words of FIS + image) | UPD-0D `U4 size, 01`: "CRC check SUCCESS" |
| 12 | UPD-0E: "Rebooting receiver" | (the new firmware) |

`ubx-fwupdate flash` sends the same messages in the same order; the
simulated flash after each tool's run is identical byte for byte (the
frames differ only in how far the erases run ahead of the writes).
`traces/` holds the frame list of the traced run (headers only: no u-blox data).

Where Sunray differs, ubxfwupdate.exe is followed:

* Sunray starts a loader task (UPD-07 `01`), polls its version (UPD-06) and
  stops GNSS (CFG-RST) between safeboot and the flash ID: ubxfwupdate.exe
  sends none of these; the ROM answers UPD-08 directly.
* Sunray writes a 4-byte marker `0D 05 00 00` after the image: ubxfwupdate.exe
  does not (`--fs-marker` to do it anyway).
* Sunray erases only the sectors the image needs: ubxfwupdate.exe erases the
  whole flash (its "Erase all: 1"; the old firmware's saved configuration
  goes with it). `--erase-needed-only` for Sunray's way.
* Sunray waits 14.4 s before the verify: ubxfwupdate.exe does not.

## Faults: how ubxfwupdate.exe takes them (traced), and what this tool does

Each run injected one fault into the simulated receiver (`ubx-fwupdate serve
--fault ...`; the 100th write is the block at 0xC800, the 50th erase sector 50).
The tool's own words are quoted.

| fault | ubxfwupdate.exe | ubx-fwupdate |
|---|---|---|
| write: no ACK, no status | sends it again (27 s later, after the rest); SUCCESS | the same, after 1.5 s |
| write: ACK, no status | sends it again: the status is what counts; SUCCESS | the same |
| write: status, no ACK | goes on; SUCCESS | the same |
| write: NAK, or status 0 | stops at once: "Defect flash (write failed) in range 0x0000C800:0x0000CA00"; FAILED (exit 2); no reboot: the receiver stays in its ROM | the same |
| erase: no answer | sends it again (12 s later); SUCCESS | the same, after 1.5 s |
| erase: NAK, or status 0, once | "Possibly defect flash (erase failed), sector 50"; sends it again; SUCCESS | sends it again; notes it at the end |
| erase: refused every time | sent twice, then **hangs** (killed after 15 min) | stops after 3 tries; nothing was written into that sector or past it (writes wait for their sector's erase to be confirmed) |
| FIS (UPD-19) NAKed | **ignores the NAK** and erases on; here each erase went unanswered and it gave up after 635 s: "Erase retries for sector 0 exceeded" | stops before any erase |
| verify fails | no retry: "CRC check ERROR", "Verify failed"; no reboot | the same |

In every failure ubxfwupdate.exe left the receiver in its ROM (no UPD-0E),
to be flashed again; so does this tool.

## The FIS

flash.xml's `<cmdset>` `<code>` is an 18-word header (word 0's high half the
code's own length, e.g. WINBOND 0x08BC = 2236) followed at 0x78 by ARM Thumb
code. ubxfwupdate.exe sends and writes **only the 72-byte header**, with
word 1 the JEDEC ID (`man | dev_hi << 8 | dev_lo << 16`), 2 sector size,
3 sector count, 4 supply (3V 2, 1.8V 1), 5 cfg, 6 min erase-suspend, 15
flash.xml's revision; it prints "Merging FIS: 0" and then "FIS information
merged", and puts it at flash offset 0 with the image after it. This
crate's header for a W25Q16 is identical to the one it sent.

## The image (HPG 1.51: 1 354 632 bytes, MD5 6c43b30ccfed539322eccedfb96ad933)

* Opaque (encrypted) from byte 0; ends in a 36-byte trailer of nine words
  ending `UBFL`: words 3–4 the two images' sizes (766 056 + 588 540), word 5
  their count; the images and trailer are the whole file. ubxfwupdate.exe
  reads it the same way ("image 0 size 766056", "image 1 size 588540",
  "config size 0"). Words 0 and 2 are not a CRC-32, sum or Fletcher sum.
* Written unchanged, trailer included.
* Supports ROM BASE 0x118B2060 (ROM 1.02), 0xDD3FE36C (1.01), 0xCAAF619C (0.40).

## What the trace cannot show

The simulator answers as the protocol model and the owner's unit say;
ubxfwupdate.exe's acceptance shows the tool and this crate send the same
thing, not what the real ROM does with it. Not seen: the real ROM's MON-VER
string, its timing (erase and write times, how long the reset into the ROM
takes on USB), and what it does on errors. On a real UART the tool
autobauds and retries; under `-p STDIO` it cannot.

## Recovery

A failed update leaves no valid firmware: the receiver stays in its ROM
(MON-VER `ROM ...`; `check` reports it) and can be flashed again. If it does
not answer at all, SAFEBOOT_N held low through power-up forces the ROM; on
the RTK Facet that pin is not known to be reachable without opening it.

## The RTK Facet

Its USB-C reaches both the ESP32 (CH340, `/dev/cu.usbserial-*`) and the
ZED-F9P's own USB (`/dev/cu.usbmodem*`, 1546:01A9). UART1 is the ESP32's at
460 800 baud. ubxfwupdate.exe supports USB (it re-enumerates after
safeboot); an older note (2019) says only UART1 works. Untested on hardware.

## On the owner's Facet (2026-12-16)

- Safeboot over USB: the port disappears as the receiver resets (a read error
  on the old handle, then the same /dev/cu.usbmodem name comes back within
  about 3 s). The ROM answers MON-VER with "ROM BOOT 1.02 (a11814)", HW 00190000.
- UPD-08 reply: `00000000 9d00 1560`: an ISSI flash, JEDEC 9D 60 15
  (flash.xml category ISSI2, 512 x 4 KiB), not the Winbond the simulator used.
- The ROM ACK-NAKs the FIS (UPD-19). The header is byte-identical to what
  ubxfwupdate.exe sends for 9D:6015 (traced: `serve --flash 9D:6015`), and the
  traffic before it matches the vendor tool's. ubxfwupdate.exe goes on after a
  NAKed FIS (traced); `--ignore-fis-nak` does the same. Untried as yet.
- The simulated ROM now answers byte for byte as the owner's ROM did to
  read-only polls (MON-VER 100 bytes with PROTVER=26.00 / MOD=ZED-F9P, UPD-25,
  CFG-PRT, MON-GNSS, UPD-06 -> 0x51; no answer to MON-HW3). Traced again with
  the ISSI chip, from the firmware and from the ROM: ubxfwupdate.exe sends the
  same 72-byte FIS every time (MD5 ba4562b5...). What the ROM says does not
  change the FIS.
- Started with the receiver already in its ROM, ubxfwupdate.exe still sends
  UPD-25, the CFG-PRT poll and UPD-07, waits ~1.8 s, and goes on as usual.
  The runs on the Facet that got the NAK had skipped those three (a shortcut
  for "already in the ROM", now removed). What the ROM does with UPD-07 is
  not known: probably a reset into a fresh ROM session.
- Retried with the vendor's full sequence from the ROM (UPD-25, CFG-PRT poll,
  UPD-07, MON-VER, UPD-08, CFG-PRT set, FF, MON-VER, UPD-19): the ROM still
  ACK-NAKs the FIS. The port did not go away after UPD-07 in the ROM; the
  ROM answered MON-VER as before. Nothing erased. (flash-real5, 2026-12-16)

## First update on the owner's Facet: done (2026-12-16, HPG 1.13 -> 1.51)

- The ROM ACK-NAKs the FIS for its ISSI 9D:6015 and drives the flash anyway
  (as ubxfwupdate.exe assumes: it ignores the NAK). `--ignore-fis-nak`.
- The ROM queues only about 11 messages: with 16 in flight it NAKed the 12th
  write, and sent no write statuses until then. ubxfwupdate.exe sends one at a
  time (traced: never more than one write without its status); `--window 1`
  is now the default. With it every erase and write got its ACK and status.
- 512 erases, 2646 writes, verify answered `00000000 01` (the first word is
  0 on the real ROM, the size on the simulator), reboot: MON-VER HPG 1.51,
  PROTVER 27.50, ROM BASE 0x118B2060.
- After UPD-0E on USB the first reopen found the old port, which then went
  away: the reboot now reopens it on each MON-VER try.
- Every saved setting is gone with the flash (the whole flash is erased): UART1
  is back at its default rate until facet-gnss-logger sets it again (at its
  start, or POST /gnss/link).


## Real hardware

A ZED-F9P-00B-01 (label), shipped firmware FW 1.00 HPG 1.10, PROTVER 27.10,
ROM BASE 0x118B2060, flash `0xEF 0x4015` (WINBOND) 512 x 4096 -- the W25Q16
whose FIS header this crate builds byte-identically to ubxfwupdate.exe's.
Host: Linux, rustc 1.97.1, flash.xml revision 200062 from u-center v26.10.
Updated to HPG 1.51 and verified; it came back as `EXT CORE 1.00 (9e1716)`,
`FWVER=HPG 1.51`, `PROTVER=27.50`, which is what `sim` predicts.

Three things that are worth knowing before trying it:

**Over the ZED's own USB, safeboot never completes.** `flash -p /dev/ttyACM1`
reports `connected to port 3`, sends UPD-07, the USB device re-enumerates, and
then:

```
safeboot: UPD-07, the receiver resets into its ROM
Error: no MON-VER from the ROM after safeboot
```

It stops before any erase or write, so nothing is lost, but the receiver is
left silent in its ROM loader and a soft USB reset will not clear it -- VBUS
has to drop. A physical replug brings it back on the old firmware intact.
The same unit flashes without trouble over UART1 (`connected to port 1`), so
the USB path, not the receiver, is what differs. Possibly the CDC handle the
tool holds is stale after the re-enumeration and needs reopening.

**Already in the ROM, `-b` must name the ROM's baud, not the firmware's.**
After an aborted attempt the module stays in the ROM at 9600, so a retry with
`-b 38400` dies instantly at `no MON-VER reply: wrong port or baud rate?`.
With `-b 9600` the tool correctly reports `the receiver is running its ROM
(ROM BOOT 1.02 (a11814)): no firmware in flash, or in safeboot` and carries
on. Picking the ROM baud automatically on that first poll, or saying which
baud to retry with, would save a confusing round trip.

**The final reboot check is too quick, and its failure looks like a flash
failure.** After a fully successful run -- all 2646 blocks written, trailing
sectors erased, `verify` / `verified` -- the tool exited **1** with:

```
Error: verified and rebooted, but no MON-VER since: try again in a few seconds
```

The firmware was fine; polling the receiver about eight seconds later showed
HPG 1.51 running normally. Since everything before it succeeded, this reads as
a warning rather than an error: a longer or retried post-reboot poll, and a
zero exit when the image verified, would avoid implying the write failed.

### A second unit: u-blox's own C099-F9P

A C099-F9P application board, shipped firmware HPG 1.12, PROTVER 27.11,
`EXT CORE 1.00 (61b2dd)` -- same ROM BASE 0x118B2060 and the same
`0xEF 0x4015` (WINBOND) 512 x 4096 flash. Updated to HPG 1.51 and verified,
`EXT CORE 1.00 (9e1716)` / `PROTVER=27.50`, again matching `sim`. The write
took the same shape as the first unit: 2646 blocks, sectors 335..512 erased,
`verified`, then the same premature post-reboot exit 1.

**The FIS NAK is not a property of one receiver.** Run deliberately without
`--ignore-fis-nak`, this board stops at exactly the same place:

```
  flash 0xEF 0x4015 (WINBOND): 512 x 4096 bytes
  UART1 at 9600 baud
Error: the FIS (UPD-19) was not accepted: Some(false)
```

That is three units now -- the author's, a SparkFun GPS-RTK2 and u-blox's own
reference board -- across HPG 1.10 and 1.12 and two different carrier boards.
Since ubxfwupdate.exe ignores the NAK anyway, going on looks like the normal
path rather than the exception, so the behaviour may belong on by default with
a flag to stop instead.

**A C099-F9P needs no external UART adapter.** The board brings ZED UART1 out
on its own USB bridge, enumerating as `1546:0502` "C099; ZED-F9P" (alongside
`1546:0503` for the ODIN-W2, and the ZED's own CDC as `1546:01a9`). Its
factory baud is **460800**, not the ZED's 38400, so `-b 460800`. Polling
MON-VER through it first is a cheap way to prove the write path before
flashing. Safeboot completes over this bridge, unlike over the ZED's CDC.

**The update resets the configuration database, which can look like a dead
port.** Afterwards UART1 is back to the u-blox default 38400, so on a C099 the
board's own bridge goes quiet at the 460800 it shipped with; the flash layer
reads empty too. Worth a line in the README, since the natural first move
after flashing is to reopen the same port at the same baud and conclude the
receiver did not survive.
