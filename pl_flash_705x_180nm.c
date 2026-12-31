/* platform-specific code that implements the reflashing back-end commands
 * (see platf.h)
 */

/* (c) copyright fenugrec 2016
 * GPLv3
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */


/* Both SH7055 flash drivers are linked into one kernel when FLASH_AUTO is set (the default SH7055 build): each gets private
 * names for the platf_flash_* API and its block table, and pl_flash_7055_auto.c picks one at run time. */
#ifdef FLASH_AUTO
#define platf_flash_init	flash180_init
#define platf_flash_protect	flash180_protect
#define platf_flash_unprotect	flash180_unprotect
#define platf_flash_eb		flash180_eb
#define platf_flash_wb		flash180_wb
#define fblocks			fblocks_flash180
/* this driver needs the 0.18um register definitions (FKEY, FCCS, FPCS...) whatever the rest of the kernel uses */
#define VER_180
#endif

#include "functions.h"
#include "extra_functions.h"

#include <string.h>	//memcmp
#include "stypes.h"
#include "platf.h"
#include "iso_cmds.h"
#include "npk_errcodes.h"

enum internal_errcodes {
    ERR_OK = 0,     // 3 following errors can be ORed
    ERR_SDSR = 1,	// HUDI.SDSR mismatch
    ERR_SWE = 2,	//SWE test (180 vs 350nm)
    ERR_FKEY = 4,	//FKEY test (180 vs 350nm)
    ERR_FCCS = 8,
    ERR_RAMER = 16,
    //5,6,7 : combinations
};

/*********  Reflashing defines
 *
 * These are for SH7058 and SH7055 (0.18um), and assume a RAM map with
 * a stack @ 0xFFFF BFFC (growing downwards), as well as:
 *
 **** on 7058 ****
 * - 2x 4kB for builtin "microcodes" at 0xFFFF1000-2FFF
 * - on Subaru : kernel @ 0xFFFF3000
 * - on Nissan : kernel @ 0xFFFF8100, this leaves ~16k for both kernel + stack

 **** on 7055 ****
 * - 2x 2kB for builtin "microcodes" at 0xFFFF6000-6FFF
 * - on Subaru : TODO
 * - on Nissan : kernel @ 0xFFFF8100, this leaves ~16k for both kernel + stack
 */

/* Select area in which to download the erase + write microcode.
 * skip 00 and 01 in case someone wants to use RAMER at some point
 */

#if defined(SH7058)
// 7058S needs 3kB for each microcode (vs 2k for 7055_18 / 7058).
// leaving one 2k chunk empty between ERASE and WRITE does no harm
// on 7058.
    #define FTDAR_ERASE 0x02
    #define FTDAR_WRITE 0x04
    #define FL_ERASE_BASE	0xFFFF1000
    #define FL_WRITE_BASE	0xFFFF2000

    #define FL_MAXROM	(1024*1024UL - 1UL)

    const u32 fblocks[] = {
        0x00000000,
        0x00001000,
        0x00002000,
        0x00003000,
        0x00004000,
        0x00005000,
        0x00006000,
        0x00007000,
        0x00008000,
        0x00020000,
        0x00040000,
        0x00060000,
        0x00080000,
        0x000A0000,
        0x000C0000,
        0x000E0000,
        0x00100000,	/* end delimiter */
    };

#elif defined(SH7059D_EURO5)
// 7059 is basicly 7058S with more memory
// 7058S needs 3kB for each microcode (vs 2k for 7055_18 / 7058).
// leaving one 2k chunk empty between ERASE and WRITE does no harm
// on 7058.
    #define FTDAR_ERASE 0x02
    #define FTDAR_WRITE 0x04
    #define FL_ERASE_BASE	0xFFFE9000
    #define FL_WRITE_BASE	0xFFFEA000

    #define FL_MAXROM	(1536*1024UL - 1UL)

    const u32 fblocks[] = {
        0x00000000,
        0x00001000,
        0x00002000,
        0x00003000,
        0x00004000,
        0x00005000,
        0x00006000,
        0x00007000,
        0x00008000,
        0x00020000,
        0x00040000,
        0x00060000,
        0x00080000,
        0x000C0000,
        0x00100000,
        0x00140000,
        0x00180000,	/* end delimiter */
    };

#elif defined(SH7058D_EURO4)
// 7058S needs 3kB for each microcode (vs 2k for 7055_18 / 7058).
// leaving one 2k chunk empty between ERASE and WRITE does no harm
// on 7058.
    #define FTDAR_ERASE 0x02
    #define FTDAR_WRITE 0x04
    #define FL_ERASE_BASE	0xFFFF1000
    #define FL_WRITE_BASE	0xFFFF2000

    #define FL_MAXROM	(1024*1024UL - 1UL)

    const u32 fblocks[] = {
        0x00000000,
        0x00001000,
        0x00002000,
        0x00003000,
        0x00004000,
        0x00005000,
        0x00006000,
        0x00007000,
        0x00008000,
        0x00020000,
        0x00040000,
        0x00060000,
        0x00080000,
        0x000A0000,
        0x000C0000,
        0x000E0000,
        0x00100000,	/* end delimiter */
    };

#elif defined(SH7055)
    #define FTDAR_ERASE 0x04
    #define FTDAR_WRITE 0x05
    #define FL_ERASE_BASE	0xFFFF8000
    #define FL_WRITE_BASE	0xFFFF8800

    #define FL_MAXROM	(512*1024UL - 1UL)

    const u32 fblocks[] = {
        0x00000000,
        0x00001000,
        0x00002000,
        0x00003000,
        0x00004000,
        0x00005000,
        0x00006000,
        0x00007000,
        0x00008000,
        0x00010000,
        0x00020000,
        0x00030000,
        0x00040000,
        0x00050000,
        0x00060000,
        0x00070000,
        0x00080000,	/* end delimiter */
    };

#else
    #error No target specified !

#endif


#define FL_FPEFEQ	(40 * 100)
#define FL_ERASEBLOCKS	15	//EB0...EB15; see DS





/* Function pointers to builtin microcodes, once "downloaded" to RAM.
 * These protos assume that gcc follows this part of the renesas calling convention :
 * r0 : function return value
 * r4 : first arg
 * r5 : second arg
 */

static uint32_t (*const fl_erase_init)(uint32_t FPEFEQ, uint32_t FUBRA) = (void *) ((u32) FL_ERASE_BASE + 32);
static uint32_t (*const fl_write_init)(uint32_t FPEFEQ, uint32_t FUBRA) = (void *) ((u32) FL_WRITE_BASE + 32);
static uint32_t (*const fl_erase)(uint32_t FEBS) = (void *) ((u32) FL_ERASE_BASE + 16);
/** FMPAR : destination in ROM;
 * FMPDR : source data
 */
static uint32_t (*const fl_write)(uint32_t FMPDR, uint32_t FMPAR) = (void *) ((u32) FL_WRITE_BASE + 16);






static bool reflash_enabled = 0;	//global flag to protect flash, see platf_flash_enable()


/*
 *
 * Copy + initialize mcu's builtin write + erase functions.
 *
 */
bool platf_flash_init(u8 *err)
{
	volatile u8 *DPFR;
	uint32_t FPFR;
	unsigned imask_save;
	void *vbr_save;

    reflash_enabled = 0;
    u8 errval = 0;

    //Check 180nm vs 350nm: on 350nm, FKEY is undefined; 180nm has an 8bit RW register
	FLASH.FKEY = 0x33;
	if (FLASH.FKEY != 0x33) {
        errval |= ERR_FKEY;
	}

	if (FLASH.FCCS.BYTE != 0x80) {
		//FLER bit set, or FWE pin bad level
        errval = ERR_FCCS;
    }

	if (FLASH.RAMER.WORD) {
		// RAMER enabled; can't proceed
        errval = ERR_RAMER;
    }

    if (errval) {
        *err = errval;
        goto badexit;
    }

    /*****  copy Erase prog */
	DPFR = (void *) FL_ERASE_BASE;
	*DPFR = 0xFF;	//preload ret value to Error state

	FLASH.FPCS.BYTE = 0;
	FLASH.FECS.BYTE = 1;	//select Erase microcode
	FLASH.FTDAR.BYTE = FTDAR_ERASE;

	imask_save = imask_savedisable();
	vbr_save = get_vbr();
	set_vbr(0);	/* Copying takes about 75us per microcode, so no problem for WDT disruption */

	FLASH.FKEY = 0xA5;
	FLASH.FCCS.BIT.SCO = 1;	//start copying
	nop();
	nop();
	nop();
	nop();
	nop();
	nop();
	nop();
	nop();
	/* from datasheet:
	 *	If the value of the DPFR parameter is the same as before downloading (e.g. H'FF),
	 * the address setting of the download destination in FTDAR may be abnormal. In this
	 * case, confirm the setting of the TDER bit (bit 7) in FTDAR.
	 * If the value of the DPFR parameter is different from before downloading, check the SS
	 * bit (bit 2) and the FK bit (bit 1) in the DPFR parameter to ensure that the download
	 * program selection and FKEY register setting were normal, respectively.
	 */
	u8 DPFR_tmp = *DPFR;
	if (DPFR_tmp == 0xFF) {
		if (FLASH.FTDAR.BIT.TDER) {
			*err = SID34_BADINIT_TDER;
			goto badexit_restore;
		} else {
			//DPFR still 0xFF but TDER not set ?? no clue
			*err = SID34_BADDL_ERASE;
			goto badexit_restore;
		}
	} else if (DPFR_tmp) {
		//DPFR changed but non-zero : keep SS and FK bits
		*err = (DPFR_tmp & 0x06) | SID34_DPFR_BASE;
		goto badexit_restore;
	}

	/******** copy Write prog */
	DPFR = (void *) FL_WRITE_BASE;
	*DPFR = 0xFF;	//preload ret value to Error state
	FLASH.FECS.BYTE = 0;
	FLASH.FPCS.BYTE = 1;	//select Write microcode
	FLASH.FTDAR.BYTE = FTDAR_WRITE;
	FLASH.FKEY = 0xA5;
	FLASH.FCCS.BIT.SCO = 1;
	nop();
	nop();
	nop();
	nop();
	nop();
	nop();
	nop();
	nop();
	DPFR_tmp = *DPFR;
	if (DPFR_tmp == 0xFF) {
		if (FLASH.FTDAR.BIT.TDER) {
			*err = SID34_BADINIT_TDER;
			goto badexit_restore;
		} else {
			//DPFR still 0xFF but TDER not set ?? no clue
			*err = SID34_BADDL_WRITE;
			goto badexit_restore;
		}
	} else if (DPFR_tmp) {
		//DPFR changed but non-zero : keep SS and FK bits
		*err = (DPFR_tmp & 0x06) | SID34_DPFR_BASE;
		goto badexit_restore;
	}

	/***** Restore ints + VBR ****/
	set_vbr(vbr_save);
	imask_restore(imask_save);
	FLASH.FKEY = 0;


	/***** initialize both microcodes */
	FPFR = fl_erase_init(FL_FPEFEQ, 0);
	if (FPFR) {
		*err = SID34_BADINIT_ERASE;
		goto badexit;
	}
	FPFR = fl_write_init(FL_FPEFEQ, 0);
	if (FPFR) {
		*err = SID34_BADINIT_WRITE;
		goto badexit;
	}

    // success!
	return 1;

badexit_restore:
	/* only from the microcode copy, where interrupts and VBR were saved and changed: the earlier exits have nothing to
	 * restore (imask_save / vbr_save not set yet), the later ones restored both already */
	FLASH.FKEY = 0;
	set_vbr(vbr_save);
	imask_restore(imask_save);
badexit:
	return 0;
}

void platf_flash_protect(void) {
    reflash_enabled = 0;
}

void platf_flash_unprotect(void) {
    reflash_enabled = 1;
}


uint32_t platf_flash_eb(u32 addr) {
	uint32_t FPFR;
    // no match = no block: an address that is not a block start must not fall through to block 0 (the boot block)
    unsigned blockno = FL_ERASEBLOCKS + 1;

    for (int i = 0; i < (FL_ERASEBLOCKS + 1); i++)
    {
        if (addr == fblocks[i])
        {
            blockno = i;
            break;
        }
    }

    if (blockno > FL_ERASEBLOCKS)
        return PFEB_BADBLOCK;
    flash_eb_next = fblocks[blockno + 1];

    if (!reflash_enabled)
        return 0;	//pretend success

	FLASH.FKEY = 0x5A;
	FPFR = fl_erase(blockno);
	if (FPFR) {
		FLASH.FKEY = 0;
		return ((FPFR & 0x06) | PF_FPFR_BASE);
	}
	FLASH.FKEY = 0;
#ifdef POSTERASE_VERIFY
	uint32_t vcur = fblocks[blockno];
	uint32_t end = fblocks[blockno + 1];
	for (; vcur < end; vcur += 4) {
		if (*(uint32_t *) vcur != 0xFFFFFFFF) return PFEB_VERIFAIL;
	}
#endif
	return 0;
}


/** ret 0 if ok, FPFR value if failed
 * assumes params are ok, and that block was already erased
 */
static uint32_t flash_write(uint32_t dest, uint32_t src) {
	uint32_t FPFR;

	FLASH.FKEY = 0x5A;
	FPFR = fl_write(src, dest);
	FLASH.FKEY = 0;
	return FPFR;
}


uint32_t platf_flash_wb(uint32_t dest, uint32_t src, uint32_t len) {

    uint32_t rv = 0;

	if (dest > FL_MAXROM) return PFWB_OOB;
    if (dest & (flashchunksize-1)) return PFWB_MISALIGNED;	//dest not aligned on flashblocksize bytes boundary
    if (len & (flashchunksize-1)) return PFWB_LEN;	//must be multiple of flashblocksize bytes too

    if (!reflash_enabled)
        return 0;	//pretend success

    if (!FLASH_WB_IN_ERASED(dest, len))
        return PFWB_OOB;	// outside the block the last erase erased

	while (len) {
        rv = 0;

		rv = flash_write(dest, src);

		if (rv) {
			return (rv & 0x06) | PF_FPFR_BASE;	//tweak into valid NRC
		}

        if (memcmp((void *)dest, (void *)src, flashchunksize) != 0)
            return PFWB_VERIFAIL;

        dest += flashchunksize;
        src += flashchunksize;
        len -= flashchunksize;
	}
	return 0;
}
