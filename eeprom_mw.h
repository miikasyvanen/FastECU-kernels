/* Serial (Microwire, 93Cxx) EEPROM of the Denso SH705x ECUs: probe (command 0x08) and read (command 0x07).
 * Only in the EEPROM builds (BUILDMEM=EEPROM, -DEEPROM_SUPPORT). */
#ifndef EEPROM_MW_H
#define EEPROM_MW_H

#include "stypes.h"

#if defined(SH7055)
#define EEP_NWIRING	1	/* SCI4 pins + PF10, the only wiring on the SH7055 */
#else
#define EEP_NWIRING	3	/* SCI3 pins + PJ2, SCI3 pins + PJ3, SCI4 pins + PF10 (D2ZX110B) */
#endif
#define EEP_PROBE_LEN	(4 + EEP_NWIRING * 10 + 16)

/* keep the pin / SCI / port registers the ECU program left: call first thing at kernel start, before init_mfg() */
void eep_snapshot(void);

/* probe every wiring in turn until one answers; fills EEP_PROBE_LEN bytes (format in eeprom_mw.c) */
void eep_probe(u8 *out);

/* Resolve a host mode (0 = the wiring the probe found, else 2 / 3 / 4) to a wiring and the chip's address width;
 * probes first when needed. Returns 0, or the refusal code: 0x80 nothing answered (mode 0), 0x30 a wiring this MCU does not have. */
u8 eep_select(u8 mode, u8 *wiring, u8 *abits);

/* Read len bytes from byte address addr (wraps at the chip's size). x16 parts word by word, high byte first.
 * notice() is called once for each word whose dummy zero was missing. */
void eep_read(u8 wiring, u8 abits, u32 addr, u32 len, u8 *out, void (*notice)(void));

#endif
