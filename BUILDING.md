# Building the Subaru (ssmk) kernels

All FastECU kernels: `./compile.sh` builds every one into `build/kernels/*.bin` (commit the ones you want in `kernels/`).
One kernel by hand:

    make clean BUILDWHAT=SH7058 BUILDCOMMS=CAN_TP BUILDMEM=FLASH
    make       BUILDWHAT=SH7058 BUILDCOMMS=CAN_TP BUILDMEM=FLASH

(`mkdir -p build/kernels` first; `compile.sh` does it.) Always `make clean` when changing a variable, objects are not rebuilt for it.

## Variables

| Variable | Values | Meaning |
|---|---|---|
| `BUILDWHAT` | `SH7055`, `SH7058`, `SH7058D_EURO4`, `SH7059D_EURO5` | MCU / ECU family |
| `BUILDCOMMS` | `KLINE`, `CAN`, `CAN_TP` | `CAN` = raw CAN frames; `CAN_TP` = ISO 15765 (the kernel uses the host application's mailboxes and IDs) |
| `BUILDMEM` | `FLASH` (default), `EEPROM` | `EEPROM` adds the serial-EEPROM commands (`..._eeprom.bin`) |
| `MCU_REV` | `VER_AUTO` (default), `VER_350`, `VER_180` | SH7055 flash driver, see below |
| `BUILDFOR` | empty, `TCU` | `TCU`: Denso SH7055 TCU kernel, see below |
| `PREFIX` | path prefix | toolchain, default `/usr/share/gnush_v13.01_elf-1/bin/sh-elf` (`$(PREFIX)-gcc`, `-ld`, `-objcopy`, ...) |

Output name: `ssmk_<comms>_<what>[_eeprom|_350|_180].bin`, lower case; TCU builds are `ssmk_tcu_<comms>_<what>.bin` (like the older `ssmk_tcu_can_sh7058.bin`).

## EEPROM builds (`BUILDMEM=EEPROM`)

`BUILDMEM=EEPROM` builds `ssmk_<comms>_<what>_eeprom.bin` with the serial-EEPROM (93Cxx, Microwire) commands and **only** 0x01 (id), 0x07 and
0x08: the flash, CRC and ROM-read commands answer `0x34`. FastECU's EEPROM read sends nothing else (its EEPROM protocols are read only),
and without the flash driver the SH7055 EEPROM kernels fit below 0xFFFF8000. `compile.sh` builds six: SH7055 / SH7058 `KLINE`, SH7055 /
SH7058 `CAN`, SH7058 `CAN_TP`, SH7058D_EURO4 `CAN_TP`.

The bus code is `eeprom_mw.c`: it bit-bangs the bus on GPIO at about 100 kHz (no SCI), so every bit can be seen, and puts back every
pin, SCI and port control register bit it touched as the ECU program left them (`eep_snapshot()` in `main()` before `init_mfg()`).

- **0x08 probe** (no payload): tries the wirings in turn, SCI3 pins + PJ2 (mode 2), SCI3 pins + PJ3 (3), SCI4 pins + PF10 (4); the SH7055
  has only mode 4. The first that answers wins. The address width is the number of address bits clocked before the chip's dummy zero
  (DO is driven high briefly before each bit); a second READ must repeat it. Reply `48` + format 1, chosen mode (0 none), address bits,
  stock pin-setup flags, one 10-byte record per wiring (mode, chip-select entry state | setup flags << 4, address bits, flags: bit 0
  dummy zero seen, bit 1 both reads equal, bit 2 DO low too early, bit 3 not tried; DO trace, first and second read), then 16 bytes of the
  registers kept at start.
- **0x07 read**, payload `mode(1) addr(3) len(2)`: mode 0 = the wiring the probe found (probed first if needed; none: `0x80`), 2 / 3 / 4
  force a wiring (one this MCU lacks, or an unknown mode: `0x30`). `addr` and `len` even, `len` 4..0x400. Reply: ack `47`, one
  `7F 07 80` per word whose dummy zero was missing, then the data as a message of its own (x16 parts word by word, high byte first; the
  address wraps at the chip's size).

Host test (model 93C46..93C86 chip on each wiring, register restore): `tests/run_eeprom_mw.sh`.

## Commit only inside the block just erased (flash builds)

A successful erase (0x25) records that erase block; a refused erase, flash enable (0x20) and flash disable (0x21) clear it. A real commit
(0x24 with flash enabled) must lie wholly inside the recorded block, else it is refused with `0x88` (`PFWB_OOB`) and nothing is
programmed; the drivers' own range / alignment / length checks come first, so their codes are unchanged. Validate (0x23) and 0x24 with
flash disabled (test write) never program and are not checked. A write request damaged on the wire (two address bytes swapped still
passes the K-line 8-bit sum) can no longer program a block that was not just erased.

## Replies

Every reply goes through `send_message()`, framed `BE EF len16 payload` (K-line: plus the 8-bit sum), refusals (`7F cmd code`) included.
The CAN sender builds its frames in a buffer of its own: callers that pass `txbuf` as the message (the unrecognised-command refusal, the
`FF C8` exit) used to have their message overwritten by the frame header before it was copied.

## SH7055 flash driver (`MCU_REV`)

The SH7055 exists as 0.35um and 0.18um silicon with different flash controllers.

- **`VER_AUTO` (default)**: builds both drivers (`pl_flash_7055_350nm.c`, `pl_flash_705x_180nm.c`) plus `pl_flash_7055_auto.c`, with `-DFLASH_AUTO`.
  At `platf_flash_init` the kernel writes `0x33` then `0xCC` to `FKEY` (`0xFFFFE804`), which only 0.18um parts have: it reads back, so the 180nm
  driver is used, otherwise the 350nm one. Both drivers stay write-protected until their own init has succeeded. Output has no suffix
  (`ssmk_can_sh7055.bin`).
- **`VER_350`** / **`VER_180`**: one driver only (smaller; for debugging). Output gets `_350` / `_180`.

`MCU_REV` is also passed to the compiler as `-D`, and `platf.h` picks the 180nm register header for `VER_180`, the 350nm one otherwise.
SH7058 / SH7059 have a single flash driver; `MCU_REV` does nothing there.

## Denso SH7055 TCU kernel (`BUILDFOR=TCU`)

    make clean BUILDWHAT=SH7055 BUILDCOMMS=CAN_TP BUILDMEM=FLASH BUILDFOR=TCU
    make       BUILDWHAT=SH7055 BUILDCOMMS=CAN_TP BUILDMEM=FLASH BUILDFOR=TCU     # -> ssmk_tcu_can_tp_sh7055.bin

- Forces `MCU_REV = VER_350` (the TCU is 0.35um): 350nm driver only, no auto-detect, `-DTCU`.
- Links with `ldscripts/lkr_subaru_7055_tcu.ld`: code at `0xFFFF9000`, at most 8KB (the TCU bootloader's fixed upload window), `.bss` and stack
  elsewhere in RAM (not uploaded).
- ISO 15765 on the TCU application's own CAN mailboxes (RX 14 / TX 15), IDs 0x7E1 / 0x7E9.
- `BUILDCOMMS=KLINE` gives `ssmk_tcu_kline_sh7055.bin` for the K-Line-only Denso SH7055 TCUs (FastECU `sub_tcu_denso_sh7055_kline`): the same
  K-Line build (ldscripts/lkr_subaru_7055_tcu_kline.ld): the Denso SH7055 K-Line TCU bootloader (04 BXT 63FE2TA2, 05 FXT 86FE7WA1 and siblings)
  accepts a 34 range from 0xFFFF8000 to 0xFFFFDFFF, checks the 0x5AA5 sum on 31 01 01 and then always jumps to 0xFFFF8004 (ROM 0x40), so this
  image is linked and uploaded at 0xFFFF8004, .bss at 0xFFFFA000, stack 0xFFFFDEFC. Comms on SCI3 (the bootloader's channel); init_mfg skips the
  ECU EEPROM / FWE pin setup (only the PB15 watchdog pin is kept). Earlier builds linked at 0xFFFF9000 were started at 0xFFFF8004 and reset the TCU. Their bootloader refused the ECU kernel's 0xFFFF6004 upload with NRC 0x22 (first
- SH7054 K-Line TCU (BUILDCHIP=SH7054 with BUILDWHAT=SH7055 BUILDCOMMS=KLINE BUILDFOR=TCU, ssmk_tcu_kline_sh7054.bin): the early-2000s Denso 4EAT
  TCU on the SH7054F (384 kB flash, 16 kB RAM 0xFFFF8000-0xFFFFBFFF; same peripheral addresses as the SH7055). Its boot block is the
  sub_ecu_denso_sh7055_02 loader (Line End Check pulse, 'M' / 'S' frames, magic 0x30B1) and jumps to 0xFFFF8004: code there, .bss 0xFFFF9400,
  stack 0xFFFFBEFC (ldscripts/lkr_subaru_7054_tcu_kline.ld). Read only: the SH7054F flash is controlled by FLMCR1 alone, pl_flash_7055_350nm
  is not for it.
  test, TCU ID ABE5006100); the 0xFFFF9000 window is assumed from the CAN TCU bootloader and not yet confirmed on a K-Line TCU.

## Toolchain

GNUSH 13.01 `sh-elf` (gcc 4.7). The binaries are **32-bit x86**. On a 64-bit host without 32-bit glibc (e.g. Fedora) install the i386 libc, or
run each tool through a sandbox with an i386 libc mounted, for example:

1. Extract the toolchain: `rpm2cpio gnush_v13.01_elf-1-1.i386.rpm | cpio -idm`.
2. Extract the Ubuntu `libc6_*_i386.deb` (and `zlib1g`, `libtinfo5`, `libncurses5` i386 debs) with `ar x` + `tar` into `libs/`.
3. Wrapper script `shwrap`:

       bwrap --ro-bind /usr /usr --symlink usr/lib64 /lib64 --symlink usr/bin /bin --symlink usr/sbin /sbin \
         --tmpfs /lib --ro-bind libs/lib/i386-linux-gnu /lib/i386-linux-gnu --ro-bind libs/lib/ld-linux.so.2 /lib/ld-linux.so.2 \
         --ro-bind libs/usr/lib/i386-linux-gnu /lib/i386-usr --ro-bind /etc /etc --proc /proc --dev /dev \
         --bind /tmp /tmp --bind /home /home \
         --setenv LD_LIBRARY_PATH /lib/i386-linux-gnu:/lib/i386-usr "$@"

   (Do not bind into `/usr/lib`, it is read-only; do not `--tmpfs /tmp`.)
4. One tiny script per tool (`sh-elf-gcc`, `-ld`, `-objcopy`, `-size`, `-ar`, `-as`, `-nm`, `-objdump`) in a directory of its own:
   `exec shwrap <real tool path> "$@"`.
5. `make PREFIX=<that directory>/sh-elf BUILDWHAT=... BUILDCOMMS=... BUILDMEM=...` (or put the wrappers where the Makefile's default `PREFIX` points;
   `compile.sh` passes no `PREFIX`, so it needs the default location).

Builds are reproducible: with this setup the committed `kernels/*.bin` are rebuilt byte-identical.
