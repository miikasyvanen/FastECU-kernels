/* host stub for tests/test_eeprom_mw.c: the ATU0 counter read steps the EEPROM model */
#include "stypes.h"
u32 test_mclk(void);
#define get_mclk_ts(x) test_mclk()
