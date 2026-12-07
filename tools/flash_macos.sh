#!/bin/zsh
# Build the firmware and flash it to the XIAO RP2040 without touching the
# BOOT button (macOS):
#   1. open the serial port at 1200 baud, which reboots the board into the
#      UF2 bootloader (the RPI-RP2 drive),
#   2. copy the .uf2 onto RPI-RP2 and wait for the drive to go away,
#   3. wait until macOS sees the device again as a SpaceMouse Compact.
# Usage: tools/flash_macos.sh            build, then flash (needs PlatformIO's `pio`)
#        tools/flash_macos.sh FILE.uf2   flash an existing build, no compiling
set -e
cd "${0:A:h}/.."
if [ -n "$1" ]; then
  UF2="${1:A}"
  [ -f "$UF2" ] || { echo "File not found: $1"; exit 1; }
else
  pio run -e seeed_xiao_rp2040 | tail -1
  UF2=.pio/build/seeed_xiao_rp2040/firmware.uf2
fi

if [ ! -d /Volumes/RPI-RP2 ]; then
  PORT=$(ls /dev/cu.usbmodem* 2>/dev/null | head -1)
  [ -n "$PORT" ] || { echo "Board not found on USB"; exit 1; }
  python3 -I -c "
import os,sys,termios
fd=os.open(sys.argv[1],os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
a=termios.tcgetattr(fd); a[4]=a[5]=termios.B1200; a[2]|=termios.HUPCL; termios.tcsetattr(fd,termios.TCSANOW,a)
# Toggle DTR as well: with the port only opened at 1200 baud and closed, the
# board sometimes missed the request.
import fcntl,struct,time
TIOCMBIS=0x8004746c; TIOCMBIC=0x8004746b; TIOCM_DTR=0x002
fcntl.ioctl(fd,TIOCMBIS,struct.pack('I',TIOCM_DTR)); time.sleep(0.1)
fcntl.ioctl(fd,TIOCMBIC,struct.pack('I',TIOCM_DTR)); time.sleep(0.1); os.close(fd)" "$PORT"
  for i in {1..100}; do [ -d /Volumes/RPI-RP2 ] && break; sleep 0.1; done
fi
[ -d /Volumes/RPI-RP2 ] || { echo "RPI-RP2 drive did not appear"; exit 1; }
ok=0
for i in {1..50}; do cp -X "$UF2" /Volumes/RPI-RP2/ 2>/dev/null && { ok=1; break; }; sleep 0.2; done
[ $ok = 1 ] || { echo "Copy to RPI-RP2 failed"; exit 1; }
for i in {1..100}; do [ -d /Volumes/RPI-RP2 ] || break; sleep 0.1; done
[ -d /Volumes/RPI-RP2 ] && { echo "RPI-RP2 still mounted: firmware not flashed"; exit 1; }
for i in {1..150}; do hidutil list 2>/dev/null | grep -qi "0x256f   0xc635" && break; sleep 0.1; done
if hidutil list 2>/dev/null | grep -qi "0x256f   0xc635"; then
  echo "Flashed: SpaceMouse Compact is present"
else
  echo "Device did not come back"; exit 1
fi
