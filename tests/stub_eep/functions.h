/* host stub for tests/test_eeprom_mw.c: interrupt mask kept in a variable the test can check */
extern int test_imask;
static inline int get_imask(void) { return test_imask; }
static inline void set_imask(unsigned long m) { test_imask = (int) m; }
