/* Serial (Microwire, 93Cxx) EEPROM of the Denso SH705x ECUs: wiring / size probe and read, by bit-banging the bus on GPIO.
 * GPLv3, see COPYING.txt.
 *
 * Wirings (host modes), from ROM traces of the ECU programs:
 *   2: SCI3 pins, DI PB8 (TxD3), DO PB9 (RxD3), clock PL8 (SCK3), chip select PJ2  - SH7058 / 7058D / 7059D (AZ1G202G, EE5F300A, EE5I500A ...)
 *   3: SCI3 pins as above, chip select PJ3                                           - SH7058 / 7058D / 7059D (D2TB201V, JP5E001B, JP3F541A ...)
 *   4: SCI4 pins, DI PB10 (TxD4), DO PB11 (RxD4), clock PL9 (SCK4), chip select PF10 - the SH7055 (A2ZJ601A, D2WD610H), and the SH7058 D2ZX110B
 * Chip select is active high. The ECU programs set both PJ2 and PJ3 as outputs, so register read-back cannot tell them apart: only the bus can.
 *
 * 93Cxx facts (Microchip DS21795E / DS21796M / DS21797L): DI is clocked in on the rising clock edge, DO is valid 200 ns after it; the start
 * bit is the first rising edge with CS and DI high; READ = 1, 10, the address MSB first, then a dummy zero and 16 (x16) or 8 (x8) data bits;
 * DO is high-Z except while data or Ready/Busy is output. Address widths: 93C46 6 / 7, 93C56 / 66 8 / 9, 93C76 / 86 10 / 11 (x16 / x8): an
 * odd width is an x8 part.
 *
 * Presence test: DO is high-Z during the address bits, so it is driven high briefly before each one and then released. Only a selected chip
 * pulls it low, with the dummy zero after its last address bit: the number of address bits clocked by then is the chip's address width. A
 * wrong chip select or no chip leaves the line high. DO low before 6 bits means the line is not held high at all and proves nothing.
 *
 * The bus runs at about 100 kHz (half periods of 4 ticks of the 1.6 us ATU0 counter, 4.8 .. 6.4 us). Every pin, SCI and port control register
 * bit touched is put back as the ECU program left it (eep_snapshot() at kernel start). PB15, the external watchdog feed, shares PBDR with the
 * data pins and is toggled from the timer interrupt: PBDR / PBIOR read-modify-writes are made with interrupts masked.
 */

#include "stypes.h"
#include "functions.h"
#include "platf.h"
#include "eeprom_mw.h"

#ifdef EEPROM_SUPPORT

/* registers by address: the same on the SH7055, SH7058 and SH7059 (tests/test_eeprom_mw.c maps them onto a model) */
#ifndef R16
#define R16(a)		(*(volatile u16 *)(a))
#define R8(a)		(*(volatile u8 *)(a))
#endif
#define PBIOR		R16(0xFFFFF730)
#define PBCRH		R16(0xFFFFF732)
#define PBDR		R16(0xFFFFF738)
#define PFIOR		R16(0xFFFFF748)
#define PFCRH		R16(0xFFFFF74A)
#define PFDR		R16(0xFFFFF74E)
#define PLIOR		R16(0xFFFFF756)
#define PLCRH		R16(0xFFFFF758)
#define PLDR		R16(0xFFFFF75E)
#define PJIOR		R16(0xFFFFF766)
#define PJCRL		R16(0xFFFFF76A)
#define PJDR		R16(0xFFFFF76C)
#define SCI_SMR(n)	R8(0xFFFFF000 + 8 * (n))
#define SCI_BRR(n)	R8(0xFFFFF001 + 8 * (n))
#define SCI_SCR(n)	R8(0xFFFFF002 + 8 * (n))
#define SCI_SDCR(n)	R8(0xFFFFF006 + 8 * (n))

#define EEP_MIN_ABITS	6	/* 93C46 x16 */
#define EEP_MAX_ABITS	11	/* 93C86 x8 */

/* one SCI's pin set: data in / data out bits in PB, their PBCRH mode field and its SCI value, clock bit in PL, its PLCRH field / SCI value */
struct eep_pins { u8 sci; u16 di, dout, pbmd, pbmd_sci, clk, plmd, plmd_sci; };
static const struct eep_pins sci3_pins = { 3, 0x0100, 0x0200, 0x000F, 0x0005, 0x0100, 0x0001, 0x0001 };
static const struct eep_pins sci4_pins = { 4, 0x0400, 0x0800, 0x00F0, 0x0050, 0x0200, 0x000C, 0x0004 };

/* a wiring: host mode, pin set, chip-select bit, its port control mode field, and the port's DR / IOR / CR */
struct eep_wiring { u8 mode; const struct eep_pins *p; u16 cs, csmd; volatile u16 *dr, *ior, *cr; };
static const struct eep_wiring wirings[EEP_NWIRING] = {
#if !defined(SH7055)
	{ 2, &sci3_pins, 0x0004, 0x0010, &PJDR, &PJIOR, &PJCRL },	/* PJ2 */
	{ 3, &sci3_pins, 0x0008, 0x0040, &PJDR, &PJIOR, &PJCRL },	/* PJ3 */
#endif
	{ 4, &sci4_pins, 0x0400, 0x0010, &PFDR, &PFIOR, &PFCRH },	/* PF10 */
};

static struct {
	u8 sci[2][4];			/* SCI3, SCI4: SMR, BRR, SCR, SDCR */
	u16 pbcrh, pbior, pbdr, plcrh, plior, pldr;
	u16 cs_dr[EEP_NWIRING], cs_ior[EEP_NWIRING], cs_cr[EEP_NWIRING];
} snap;

static struct {
	u8 done;			/* the probe has run */
	u8 chosen;			/* host mode of the wiring that answered, 0 = none */
	u8 abits[EEP_NWIRING];		/* address width found per wiring, 0 = none */
	u8 tried[EEP_NWIRING];
} st;

static const struct eep_wiring *cur;
static u8 cur_i;

/* reg = (reg & ~mask) | (val & mask) with interrupts masked (PBDR / PBIOR also hold the watchdog pin) */
static void put_bits(volatile u16 *reg, u16 mask, u16 val)
{
	int old = get_imask();
	set_imask(0x0F);
	*reg = (u16)((*reg & (u16)~mask) | (val & mask));
	set_imask(old);
}

static void eep_wait(u32 ticks)
{
	u32 t0 = get_mclk_ts();
	while ((u32)(get_mclk_ts() - t0) < ticks) { }
}

#define eep_half()	eep_wait(4)

void eep_snapshot(void)
{
	u8 n;
	for (n = 0; n < 2; n++) {
		snap.sci[n][0] = SCI_SMR(3 + n);
		snap.sci[n][1] = SCI_BRR(3 + n);
		snap.sci[n][2] = SCI_SCR(3 + n);
		snap.sci[n][3] = SCI_SDCR(3 + n);
	}
	snap.pbcrh = PBCRH; snap.pbior = PBIOR; snap.pbdr = PBDR;
	snap.plcrh = PLCRH; snap.plior = PLIOR; snap.pldr = PLDR;
	for (n = 0; n < EEP_NWIRING; n++) {
		snap.cs_dr[n] = *wirings[n].dr;
		snap.cs_ior[n] = *wirings[n].ior;
		snap.cs_cr[n] = *wirings[n].cr;
	}
}

static void put16(u8 *p, u16 v) { p[0] = (u8)(v >> 8); p[1] = (u8)v; }

/* the ECU program's setup of a wiring's pins, from the snapshot: bit 0 its SCI clocked synchronous, bit 1 its data pins on the SCI,
 * bit 2 its clock pin on the SCI, bit 3 its SCI MSB first */
static u8 stock_flags(u8 w)
{
	const struct eep_pins *p = wirings[w].p;
	const u8 *r = snap.sci[p->sci - 3];
	u8 f = 0;
	if (r[0] & 0x80) f |= 1;
	if ((snap.pbcrh & p->pbmd) == p->pbmd_sci) f |= 2;
	if ((snap.plcrh & p->plmd) == p->plmd_sci) f |= 4;
	if (r[3] & 0x08) f |= 8;
	return f;
}

/* chip-select pin at kernel start: bit 0 its level, bit 1 it was an output */
static u8 cs_entry(u8 w)
{
	return (u8)(((snap.cs_dr[w] & wirings[w].cs) ? 1 : 0) | ((snap.cs_ior[w] & wirings[w].cs) ? 2 : 0));
}

/* bus pins to general I/O: chip select, clock and data in outputs, low; data out an input; the SCI off */
static void bus_open(u8 w)
{
	const struct eep_pins *p = wirings[w].p;
	cur_i = w;
	cur = &wirings[w];
	SCI_SCR(p->sci) = 0;
	put_bits(&PBDR, p->di, 0);
	PLDR &= (u16)~p->clk;
	*cur->dr &= (u16)~cur->cs;
	put_bits(&PBCRH, p->pbmd, 0);
	PLCRH &= (u16)~p->plmd;
	*cur->cr &= (u16)~cur->csmd;
	put_bits(&PBIOR, p->di | p->dout, p->di);
	PLIOR |= p->clk;
	*cur->ior |= cur->cs;
}

/* every bit bus_open() changed back to the snapshot */
static void bus_close(void)
{
	const struct eep_pins *p = cur->p;
	u8 i = cur_i;
	*cur->dr = (u16)((*cur->dr & (u16)~cur->cs) | (snap.cs_dr[i] & cur->cs));
	*cur->ior = (u16)((*cur->ior & (u16)~cur->cs) | (snap.cs_ior[i] & cur->cs));
	*cur->cr = (u16)((*cur->cr & (u16)~cur->csmd) | (snap.cs_cr[i] & cur->csmd));
	put_bits(&PBDR, p->di | p->dout, snap.pbdr);
	put_bits(&PBIOR, p->di | p->dout, snap.pbior);
	put_bits(&PBCRH, p->pbmd, snap.pbcrh);
	PLDR = (u16)((PLDR & (u16)~p->clk) | (snap.pldr & p->clk));
	PLIOR = (u16)((PLIOR & (u16)~p->clk) | (snap.plior & p->clk));
	PLCRH = (u16)((PLCRH & (u16)~p->plmd) | (snap.plcrh & p->plmd));
	SCI_SCR(p->sci) = snap.sci[p->sci - 3][2];
}

static void pin_cs(int on) { if (on) *cur->dr |= cur->cs; else *cur->dr &= (u16)~cur->cs; }
static void pin_sk(int on) { if (on) PLDR |= cur->p->clk; else PLDR &= (u16)~cur->p->clk; }
static void pin_di(int on) { put_bits(&PBDR, cur->p->di, on ? cur->p->di : 0); }
static int pin_do(void) { return (PBDR & cur->p->dout) ? 1 : 0; }

/* drive DO high for a moment, then let go (input again) */
static void do_precharge(void)
{
	u16 d = cur->p->dout;
	int old = get_imask();
	set_imask(0x0F);
	PBDR |= d;
	PBIOR |= d;
	eep_wait(2);
	PBIOR &= (u16)~d;
	set_imask(old);
}

/* one clock with DI = b; returns DO sampled at the end of the clock-high half. With precharge, DO is driven high first (address bits). */
static int clock_bit(int b, int precharge)
{
	int v;
	pin_di(b);
	if (precharge)
		do_precharge();
	eep_half();
	pin_sk(1);
	eep_half();
	v = pin_do();
	pin_sk(0);
	return v;
}

static void chip_select(void)
{
	pin_sk(0);
	pin_di(0);
	pin_cs(1);
	eep_half();
	clock_bit(1, 0);		/* start bit */
	clock_bit(1, 0);		/* READ = 10 */
	clock_bit(0, 0);
}

static void chip_deselect(void)
{
	pin_cs(0);
	pin_di(0);
	eep_half();			/* well over the 250 ns CS low time */
}

static u16 data_word(u8 abits)
{
	u16 v = 0;
	u8 i, n = (abits & 1) ? 8 : 16;
	for (i = 0; i < n; i++)
		v = (u16)((v << 1) | (clock_bit(0, 0) ? 1 : 0));
	return v;
}

/* READ of address 0 without knowing the width: count address bits until the dummy zero */
static u8 detect(u16 *trace, u16 *value, u8 *early)
{
	u8 k, w = 0;
	u16 t = 0;

	*value = 0;
	*early = 0;
	chip_select();
	for (k = 1; k <= EEP_MAX_ABITS; k++) {
		int d = clock_bit(0, 1);
		t = (u16)((t << 1) | (d ? 1 : 0));
		if (!d) { w = k; break; }
	}
	if (w >= EEP_MIN_ABITS)
		*value = data_word(w);
	chip_deselect();
	*trace = t;
	if (w && w < EEP_MIN_ABITS) { *early = 1; w = 0; }
	return w;
}

/* 1 << n without a variable shift (SH-2 has none; it would pull in a libgcc helper) */
static u32 bit_at(u8 n)
{
	u32 m = 1;
	while (n--) m <<= 1;
	return m;
}

/* READ with a known width; *dummy_ok = DO was low after the last address bit */
static u16 read_one(u8 abits, u32 a, int *dummy_ok)
{
	int d = 1;
	u32 m;
	u16 v;
	chip_select();
	for (m = bit_at((u8)(abits - 1)); m; m >>= 1)
		d = clock_bit((a & m) ? 1 : 0, 1);
	*dummy_ok = (d == 0);
	v = data_word(abits);
	chip_deselect();
	return v;
}

/* Try one wiring: a READ of address 0 counting address bits, then a second READ with the width found. Fills bytes 2..9 of its record. */
static void probe_one(u8 w, u8 *p)
{
	u16 trace, v1, v2 = 0;
	u8 early, abits, flags = 0;
	int ok = 0;

	bus_open(w);
	abits = detect(&trace, &v1, &early);
	if (abits) {
		v2 = read_one(abits, 0, &ok);
		if (ok) flags |= 1;
		if (v1 == v2) flags |= 2;
		if (!ok || v1 != v2) abits = 0;		/* an answer that does not repeat is not trusted */
	}
	bus_close();
	if (early) flags |= 4;
	st.abits[w] = abits;
	st.tried[w] = 1;
	p[2] = abits;
	p[3] = flags;
	put16(p + 4, trace);
	put16(p + 6, v1);
	put16(p + 8, v2);
}

/* Probe reply (EEP_PROBE_LEN bytes):
 *   [0] format 1, [1] chosen host mode (0 none), [2] its address width, [3] stock_flags() of the chosen wiring (of the first when none);
 *   one 10-byte record per wiring, in the order tried: mode; cs_entry() | stock_flags() << 4; address width (0 none);
 *     flags (bit 0 the second read had its dummy zero, bit 1 both reads equal, bit 2 DO low before 6 address bits, bit 3 not tried: an
 *     earlier wiring answered); DO trace of the address bits (u16, first bit highest); first read; second read;
 *   16 bytes kept at kernel start for the chosen wiring (the first when none): SMR, BRR, SCR, SDCR of its SCI, PBCRH, PLCRH, the chip-select
 *     port's IOR, CR, DR, then PBIOR (16-bit ones high byte first).
 * The first wiring that answers ends the probe, so the pins of later ones are not pulsed. */
void eep_probe(u8 *out)
{
	u8 w, i, shown = 0;
	u8 *p = out + 4;
	const u8 *r;

	st.chosen = 0;
	out[2] = 0;
	for (w = 0; w < EEP_NWIRING; w++, p += 10) {
		p[0] = wirings[w].mode;
		p[1] = (u8)(cs_entry(w) | (stock_flags(w) << 4));
		if (st.chosen) {
			st.tried[w] = 0;
			st.abits[w] = 0;
			for (i = 2; i < 10; i++) p[i] = 0;
			p[3] = 8;
			continue;
		}
		probe_one(w, p);
		if (st.abits[w]) {
			st.chosen = wirings[w].mode;
			out[2] = st.abits[w];
			shown = w;
		}
	}
	out[0] = 1;
	out[1] = st.chosen;
	out[3] = stock_flags(shown);
	r = snap.sci[wirings[shown].p->sci - 3];
	p[0] = r[0]; p[1] = r[1]; p[2] = r[2]; p[3] = r[3];
	put16(p + 4, snap.pbcrh);
	put16(p + 6, snap.plcrh);
	put16(p + 8, snap.cs_ior[shown]);
	put16(p + 10, snap.cs_cr[shown]);
	put16(p + 12, snap.cs_dr[shown]);
	put16(p + 14, snap.pbior);
	st.done = 1;
}

u8 eep_select(u8 mode, u8 *wiring, u8 *abits)
{
	static u8 scratch[EEP_PROBE_LEN];
	u8 w;

	if (!st.done)
		eep_probe(scratch);
	if (mode == 0) {
		if (!st.chosen)
			return 0x80;			/* nothing answered */
		mode = st.chosen;
	}
	for (w = 0; w < EEP_NWIRING; w++) {
		if (wirings[w].mode != mode)
			continue;
		if (!st.tried[w])
			probe_one(w, scratch + 4);	/* a wiring the probe skipped: find its width now */
		*wiring = w;
		*abits = st.abits[w] ? st.abits[w] : 8;	/* nothing found: the usual 93C56 / 66 x16 */
		return 0;
	}
	return 0x30;					/* a wiring this MCU does not have, or an unknown mode */
}

void eep_read(u8 wiring, u8 abits, u32 addr, u32 len, u8 *out, void (*notice)(void))
{
	u32 i, mask = bit_at(abits) - 1;
	int ok;

	bus_open(wiring);
	if (abits & 1) {				/* x8: one byte per READ */
		for (i = 0; i < len; i++) {
			out[i] = (u8)read_one(abits, (addr + i) & mask, &ok);
			if (!ok) notice();
		}
	} else {					/* x16: words, high byte first */
		for (i = 0; i < len; i += 2) {
			u16 v = read_one(abits, ((addr + i) >> 1) & mask, &ok);
			out[i] = (u8)(v >> 8);
			out[i + 1] = (u8)v;
			if (!ok) notice();
		}
	}
	bus_close();
}

#endif /* EEPROM_SUPPORT */
