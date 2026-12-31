/* Host-side test of the EEPROM probe and read (eeprom_mw.c) against a model 93Cxx chip. The port / SCI registers are shadow memory; every
 * read of the ATU0 counter (the bus delays) steps the model, which sees the pins the kernel drives and drives DO back. Built twice, as the
 * SH7058 kernel (three wirings) and as the SH7055 kernel (one).
 *
 *   tests/run_eeprom_mw.sh
 *
 * Model facts (Microchip DS21795E): the start bit is the first rising clock edge with CS and DI high; READ = 10, then the address MSB first;
 * after the rising edge of the last address bit the chip drives the dummy zero, then one data bit per rising edge, MSB first, and goes on
 * with the next address (sequential read); DO is high-Z otherwise. A pin follows the kernel only while it is general I/O and an output. */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "stypes.h"

static u16 regs16[0x80];	/* 0xFFFFF700 .. 0xFFFFF7FF */
static u8 regs8[0x40];		/* 0xFFFFF000 .. 0xFFFFF03F (SCI0..SCI7) */
#define R16(a)	(*(volatile u16 *)&regs16[((a) - 0xFFFFF700u) / 2])
#define R8(a)	(*(volatile u8 *)&regs8[(a) - 0xFFFFF000u])
int test_imask = 7;

#define EEPROM_SUPPORT
#include "eeprom_mw.c"

/* ---- the model */
enum { W_PJ2, W_PJ3, W_PF10, W_NONE };
static struct {
	int wiring;		/* where the chip is, W_NONE = no chip */
	int abits;		/* 6..11 */
	int do_low;		/* the SCI3 DO line is held low (a short): nothing can be read there */
	u8 mem[2048];
	/* bus state */
	int prev_sk, st, n, op, addr, outn, driving, dobit;
	u16 word;
	int line[2];		/* level of DO lines PB9, PB11 while nobody drives them (charge) */
	u32 ticks;
	int max_imask_seen_low_pbdr;
} m;
enum { S_IDLE, S_OP, S_ADDR, S_DATA, S_IGNORE };

static int x8(void) { return m.abits & 1; }
static u16 chip_word(int a)
{
	if (x8()) return m.mem[a & ((1 << m.abits) - 1)];
	a &= (1 << m.abits) - 1;
	return (u16)(m.mem[2 * a] << 8 | m.mem[2 * a + 1]);
}

/* a port pin's level as the chip sees it: the data register bit if the pin is a general-purpose output, else low */
static int out_pin(u32 dr, u32 ior, u32 cr, u16 crmask, u16 bit)
{
	if (cr && (R16(cr) & crmask)) return 0;		/* not general I/O: the peripheral holds it (idle low here) */
	if (!(R16(ior) & bit)) return 0;		/* input: pulled low on the board */
	return (R16(dr) & bit) ? 1 : 0;
}

static void model_step(void)
{
	int cs, sk, di, sci4 = (m.wiring == W_PF10);
	if (m.wiring == W_NONE) { cs = 0; sk = 0; di = 0; }
	else {
		if (m.wiring == W_PJ2) cs = out_pin(0xFFFFF76C, 0xFFFFF766, 0xFFFFF76A, 0x0030, 0x0004);
		else if (m.wiring == W_PJ3) cs = out_pin(0xFFFFF76C, 0xFFFFF766, 0xFFFFF76A, 0x00C0, 0x0008);
		else cs = out_pin(0xFFFFF74E, 0xFFFFF748, 0xFFFFF74A, 0x0030, 0x0400);
		sk = sci4 ? out_pin(0xFFFFF75E, 0xFFFFF756, 0xFFFFF758, 0x000C, 0x0200) : out_pin(0xFFFFF75E, 0xFFFFF756, 0xFFFFF758, 0x0003, 0x0100);
		di = sci4 ? out_pin(0xFFFFF738, 0xFFFFF730, 0xFFFFF732, 0x0030, 0x0400) : out_pin(0xFFFFF738, 0xFFFFF730, 0xFFFFF732, 0x0003, 0x0100);
	}
	if (!cs) {
		m.st = S_IDLE;
		m.driving = 0;
	} else if (sk && !m.prev_sk) {
		switch (m.st) {
		case S_IDLE: if (di) { m.st = S_OP; m.n = 0; m.op = 0; } break;
		case S_OP:
			m.op = m.op << 1 | di;
			if (++m.n == 2) { m.st = (m.op == 2) ? S_ADDR : S_IGNORE; m.n = 0; m.addr = 0; }
			break;
		case S_ADDR:
			m.addr = m.addr << 1 | di;
			if (++m.n == m.abits) {
				m.driving = 1; m.dobit = 0; m.st = S_DATA;
				m.word = chip_word(m.addr); m.outn = x8() ? 8 : 16;
			}
			break;
		case S_DATA:
			if (m.outn == 0) { m.addr++; m.word = chip_word(m.addr); m.outn = x8() ? 8 : 16; }
			m.dobit = (m.word >> (m.outn - 1)) & 1;
			m.outn--;
			break;
		default: break;
		}
	}
	m.prev_sk = sk;

	/* DO lines: PB9 (index 0), PB11 (index 1) */
	for (int i = 0; i < 2; i++) {
		u16 bit = i ? 0x0800 : 0x0200;
		int chip_here = m.wiring != W_NONE && (i == 1) == sci4;
		int lvl;
		if (R16(0xFFFFF730) & bit) lvl = (R16(0xFFFFF738) & bit) ? 1 : 0;	/* the kernel drives it */
		else if (chip_here && m.driving) lvl = m.dobit;
		else if (i == 0 && m.do_low) lvl = 0;
		else lvl = m.line[i];						/* high-Z keeps its charge */
		m.line[i] = lvl;
		if (!(R16(0xFFFFF730) & bit))
			R16(0xFFFFF738) = (u16)((R16(0xFFFFF738) & ~bit) | (lvl ? bit : 0));
	}
}

u32 test_mclk(void)
{
	model_step();
	return ++m.ticks;
}

/* ---- the ECU program's register state at kernel entry (AZ1G202G-like: SCI3 synchronous, PB8/9 TxD3/RxD3, PL8 SCK3, PJ2/PJ3 outputs) */
static u16 init16[0x80];
static u8 init8[0x40];
static void ecu_state(void)
{
	memset(regs16, 0, sizeof regs16);
	memset(regs8, 0, sizeof regs8);
	R16(0xFFFFF730) = 0x8D00;	/* PBIOR: PB15, PB8, PB10, PB11? (PB11 input normally; set some bits to check they come back) */
	R16(0xFFFFF732) = 0x1455;	/* PBCRH */
	R16(0xFFFFF738) = 0x8000;	/* PBDR: watchdog pin high */
	R16(0xFFFFF748) = 0x2780;	/* PFIOR */
	R16(0xFFFFF74A) = 0x8000;	/* PFCRH */
	R16(0xFFFFF74E) = 0x0001;	/* PFDR */
	R16(0xFFFFF756) = 0x0100;	/* PLIOR */
	R16(0xFFFFF758) = 0x0051;	/* PLCRH */
	R16(0xFFFFF75E) = 0x0000;	/* PLDR */
	R16(0xFFFFF766) = 0x003D;	/* PJIOR */
	R16(0xFFFFF76A) = 0x0000;	/* PJCRL */
	R16(0xFFFFF76C) = 0x0001;	/* PJDR */
	R8(0xFFFFF018) = 0x80; R8(0xFFFFF019) = 6; R8(0xFFFFF01A) = 0x30; R8(0xFFFFF01E) = 0xFA;	/* SCI3 */
	R8(0xFFFFF020) = 0x80; R8(0xFFFFF021) = 6; R8(0xFFFFF022) = 0x00; R8(0xFFFFF026) = 0xF2;	/* SCI4 */
	memcpy(init16, regs16, sizeof regs16);
	memcpy(init8, regs8, sizeof regs8);
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void check_restored(const char *what)
{
	for (unsigned i = 0; i < 0x80; i++) {
		/* PBDR: reading an input pin gives the pin, not the latch the kernel restored, so compare the output pins only */
		u16 mask = (0xFFFFF700u + 2 * i == 0xFFFFF738u) ? init16[(0xFFFFF730u - 0xFFFFF700u) / 2] : 0xFFFF;
		CHECK((regs16[i] & mask) == (init16[i] & mask), "%s: reg 0x%08X = 0x%04X, was 0x%04X", what, 0xFFFFF700u + 2 * i, regs16[i], init16[i]);
	}
	for (unsigned i = 0; i < 0x40; i++)
		CHECK(regs8[i] == init8[i], "%s: reg 0x%08X = 0x%02X, was 0x%02X", what, 0xFFFFF000u + i, regs8[i], init8[i]);
	CHECK(test_imask == 7, "%s: interrupt mask left at %d", what, test_imask);
}

static int notices;
static void count_notice(void) { notices++; }

/* fresh kernel: model chip, ECU registers, snapshot, cleared probe state */
static void boot(int wiring, int abits, int do_low)
{
	memset(&m, 0, sizeof m);
	m.wiring = wiring; m.abits = abits; m.do_low = do_low;
	for (int i = 0; i < 2048; i++) m.mem[i] = (u8)(rand() & 0xFF);
	memset(&st, 0, sizeof st);
	ecu_state();
	eep_snapshot();
	notices = 0;
}

static int mode_of(int w) { return w == W_PJ2 ? 2 : w == W_PJ3 ? 3 : 4; }

/* probe then read the whole chip through mode 0, in 0x400-byte chunks as the host does */
static void whole_chip(int wiring, int abits)
{
	u8 rep[EEP_PROBE_LEN], buf[0x400], w, ab;
	char what[64];
	int size = (abits & 1) ? (1 << abits) : (2 << abits);

	snprintf(what, sizeof what, "wiring %d abits %d", mode_of(wiring), abits);
	boot(wiring, abits, 0);
	eep_probe(rep);
	check_restored(what);
	CHECK(rep[0] == 1, "%s: format %d", what, rep[0]);
	CHECK(rep[1] == mode_of(wiring), "%s: chosen mode %d", what, rep[1]);
	CHECK(rep[2] == abits, "%s: width %d", what, rep[2]);
	/* records: wirings before the right one answer nothing (11 ones), the right one both flags, later ones not tried */
	for (int i = 0; i < EEP_NWIRING; i++) {
		u8 *r = rep + 4 + 10 * i;
		int wi = (EEP_NWIRING == 1) ? W_PF10 : i;
		CHECK(r[0] == mode_of(wi), "%s: record %d mode %d", what, i, r[0]);
		if (wi < wiring) CHECK(r[2] == 0 && r[3] == 0 && r[4] == 0x07 && r[5] == 0xFF, "%s: record %d %02X %02X %02X%02X", what, i, r[2], r[3], r[4], r[5]);
		else if (wi == wiring) CHECK(r[2] == abits && r[3] == 3 && ((r[6] << 8 | r[7]) == chip_word(0)), "%s: record %d %02X %02X", what, i, r[2], r[3]);
		else CHECK(r[3] == 8, "%s: record %d not marked untried", what, i);
	}
	for (int a = 0; a < size; a += 0x400) {
		int len = size - a < 0x400 ? size - a : 0x400;
		CHECK(eep_select(0, &w, &ab) == 0, "%s: select", what);
		eep_read(w, ab, (u32)a, (u32)len, buf, count_notice);
		CHECK(memcmp(buf, m.mem + a, (size_t)len) == 0, "%s: data at 0x%X differ", what, a);
	}
	CHECK(notices == 0, "%s: %d notices", what, notices);
	check_restored(what);
	/* the address wraps at the chip's size */
	eep_read(w, ab, (u32)(size - 2), 4, buf, count_notice);
	CHECK(buf[0] == m.mem[size - 2] && buf[1] == m.mem[size - 1] && buf[2] == m.mem[0] && buf[3] == m.mem[1], "%s: wrap", what);
}

int main(void)
{
	u8 rep[EEP_PROBE_LEN], w, ab, buf[16];
	(void) buf;
	srand(1);

#if EEP_NWIRING == 3
	printf("SH7058 build (3 wirings)\n");
	for (int ab2 = 6; ab2 <= 11; ab2++) {
		whole_chip(W_PJ2, ab2);
		whole_chip(W_PJ3, ab2);
		whole_chip(W_PF10, ab2);
	}
	/* no chip: nothing chosen, mode 0 refused 0x80, a forced wiring still reads (as 8 address bits) */
	boot(W_NONE, 8, 0);
	eep_probe(rep);
	CHECK(rep[1] == 0 && rep[2] == 0, "no chip: chosen %d", rep[1]);
	CHECK(eep_select(0, &w, &ab) == 0x80, "no chip: mode 0 not refused 0x80");
	CHECK(eep_select(3, &w, &ab) == 0 && ab == 8, "no chip: mode 3");
	CHECK(eep_select(5, &w, &ab) == 0x30 && eep_select(1, &w, &ab) == 0x30, "unknown mode not refused 0x30");
	check_restored("no chip");
	/* SCI3 DO held low: flagged 'low too early' on wirings 2 and 3, the chip on PF10 still found */
	boot(W_PF10, 8, 1);
	eep_probe(rep);
	CHECK((rep[4 + 3] & 4) && (rep[14 + 3] & 4), "DO low: flags %02X %02X", rep[4 + 3], rep[14 + 3]);
	CHECK(rep[1] == 4, "DO low: chosen %d", rep[1]);
	/* reading without a probe first: mode 0 probes by itself */
	boot(W_PJ3, 8, 0);
	CHECK(eep_select(0, &w, &ab) == 0 && ab == 8 && w == 1, "select without probe");
	eep_read(w, ab, 0x10, 4, buf, count_notice);
	CHECK(memcmp(buf, m.mem + 0x10, 4) == 0, "select without probe: data");
	/* forcing an untried wiring after the probe stopped early probes it for its width */
	boot(W_PJ2, 10, 0);
	eep_probe(rep);
	CHECK(eep_select(4, &w, &ab) == 0 && w == 2 && st.tried[2], "forced untried wiring");
	check_restored("forced untried");
	/* chip pulled out mid-read: words without the dummy zero give notices */
	boot(W_PJ2, 8, 0);
	eep_select(0, &w, &ab);
	m.wiring = W_NONE;
	eep_read(w, ab, 0, 8, buf, count_notice);
	CHECK(notices == 4, "missing dummy zero: %d notices", notices);
#else
	printf("SH7055 build (1 wiring)\n");
	for (int ab2 = 6; ab2 <= 11; ab2++)
		whole_chip(W_PF10, ab2);
	boot(W_PF10, 8, 0);
	CHECK(eep_select(2, &w, &ab) == 0x30 && eep_select(3, &w, &ab) == 0x30, "SH7055: SCI3 wirings not refused 0x30");
	boot(W_NONE, 8, 0);
	eep_probe(rep);
	CHECK(rep[1] == 0 && (rep[4 + 3] & 8) == 0 && rep[4 + 4] == 0x07 && rep[4 + 5] == 0xFF, "SH7055 no chip");
	CHECK(eep_select(0, &w, &ab) == 0x80, "SH7055 no chip: mode 0");
#endif
	printf("%s (%d failures), model ran %u ticks in the last case\n", fails ? "FAILED" : "ok", fails, m.ticks);
	return fails ? 1 : 0;
}
