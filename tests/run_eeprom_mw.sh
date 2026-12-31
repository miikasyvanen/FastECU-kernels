#!/bin/sh
# Builds and runs tests/test_eeprom_mw.c (EEPROM probe and read against a model 93Cxx chip) as the SH7058 and as the SH7055 kernel,
# with eeprom_mw.c / eeprom_mw.h copied next to host stub headers (a quote-include would otherwise find the real platf.h).
set -e
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
cp "$here/../eeprom_mw.c" "$here/../eeprom_mw.h" "$here"/stub/stypes.h "$here"/stub_eep/*.h "$here/test_eeprom_mw.c" "$tmp"/
for mcu in SH7058 SH7055; do
	cc -Wall -Wextra -Wno-unused-function -D$mcu -o "$tmp/t_$mcu" "$tmp/test_eeprom_mw.c"
	"$tmp/t_$mcu"
done
rm -rf "$tmp"
