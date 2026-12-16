# ubx-fwupdate

Firmware update of a u-blox ZED-F9P from macOS or Linux, in place of
u-blox's Windows-only `ubxfwupdate.exe`. The protocol is not published; see
[NOTES.md](NOTES.md) for where each step comes from and how sure it is.

**The write path has not yet been run on a real receiver.** It sends the same
messages, in the same order, as u-blox's ubxfwupdate.exe v21.04: that tool was
run under Wine against this crate's simulated receiver
(`tools/trace-ubxfwupdate.sh`, `traces/`), and the simulated flash after its
run and after this tool's is identical byte for byte.

```
# Read only: the receiver's version, judged against the image
ubx-fwupdate check -p /dev/cu.usbmodem2111101 -i UBX_F9_100_HPG151_ZED_F9P.6c43b30ccfed539322eccedfb96ad933.bin

# Offline: the image, flash.xml (from u-center), and the write plan for a flash ID
ubx-fwupdate image -i UBX_F9_...bin --flash-xml flash.xml --assume-flash EF:4015

# The whole update against a simulated ZED-F9P
ubx-fwupdate sim -i UBX_F9_...bin --flash-xml flash.xml

# Writes the receiver
ubx-fwupdate flash -p PORT -i UBX_F9_...bin --flash-xml flash.xml --i-understand-this-writes-the-receiver

# Be the simulated receiver for another tool on its stdin/stdout (e.g. ubxfwupdate.exe -p STDIO)
ubx-fwupdate serve --log trace.log -- COMMAND...
```

`check` sends only MON-VER and MON-HW3 polls. It refuses an image whose
module or ROM BASE does not match (the HPG 1.50/1.51 ROMs by default;
`--rom-base` for another image's release note), and checks the image's
UBFL trailer and the MD5 u-blox puts in its file name.

No u-blox file is bundled: give it the image and u-center's `flash.xml`.
