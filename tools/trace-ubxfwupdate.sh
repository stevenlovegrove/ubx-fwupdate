#!/bin/zsh
# Runs u-blox's ubxfwupdate.exe (Windows) under Wine in an x86 Linux container with no network,
# its receiver port on stdin/stdout (-p STDIO) connected to `ubx-fwupdate serve`: a simulated
# ZED-F9P that logs every frame both ways. Nothing touches hardware.
#
#   tools/trace-ubxfwupdate.sh FLASHER_DIR IMAGE OUT_PREFIX [serve args...]
#
# FLASHER_DIR holds ubxfwupdate.exe, ftd2xx.dll, libMPSSE.dll and flash.xml (u-center's, or
# SparkFun_RTK_Firmware_Binaries/u-blox_Update_GUI). Writes OUT_PREFIX.log (frames),
# .host / .rcv (raw bytes) and .stderr (the tool's own log).
set -e
flasher=${1:A}; image=${2:A}; out=${3:A}; shift 3
here=${0:A:h}
docker image inspect ubx-wine >/dev/null 2>&1 || docker build --platform linux/amd64 -t ubx-wine -f $here/wine.Dockerfile $here
cargo build -q --manifest-path $here/../Cargo.toml
$here/../target/debug/ubx-fwupdate serve --log $out.log "$@" -- \
  docker run -i --rm --platform linux/amd64 --network none -v $flasher:/fw:ro -v ${image:h}:/img:ro ubx-wine \
  wine ubxfwupdate.exe -p STDIO -b 9600:9600:9600 -F flash.xml -s 1 -t 1 -v 2 -R 1 -C 0 "Z:\\img\\${image:t}" 2>$out.stderr
