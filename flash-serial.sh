#!/bin/bash
# Flash a unit over its serial header J2. Without "write", only checks the connection. See README.md.
cd "$(dirname "$0")" || exit 1
exec python3 flash-serial.py "${PORT:-/dev/cu.usbserial-0001}" out/AVR.ino.hex "${1:-check}"
