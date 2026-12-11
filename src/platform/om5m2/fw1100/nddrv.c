/* Live ND beyond ND16 (API 22, core/nd.c) for OM-5 Mark II 1.1: ND32 (5 EV) and ND64 (6 EV), as the OM-1 has them.
 *
 * The firmware knows both already: the ND number setting 1710 MODE_DIGITAL_ND_NUMBER has 7 values in its list (ND2..ND128,
 * table B of the backup), the menu's popup record (GUI overlay, 0x611f0fa8) lists 7 items with their strings (3722 ND32,
 * 4660 ND64), the CP button has a show cell for every step (2213..2218 MODE_CP_DISP_DIGITAL_ND_NUMBER_1..6_ONOFF) and its
 * mode list 2228 MODE_CP_ORIGINALLY a value for each (ND2..ND64 = 3..8). What keeps the OM-5 II at ND16 (E148 1.100,
 * static analysis and the emulator):
 *  - the settings' range records (hash table 0x620dc288; {u16 id, u16 flags, u32 the allowed values, u32 0, u16 their
 *    size in bytes, u16 a value's size}) allow 1..4 for 1710 (0x6051485c -> bytes 0x6050d499) and 1..6, 14..17 for 2228
 *    (0x60515694 -> u16 0x6050da8e): the popup shows as many rows as the record has values (0x602d1cee, 0x602e1889), the
 *    CP mode cycle takes only allowed values. Here the records point at our lists: 1710 1..max, 2228 with 7 (ND32) and
 *    8 (ND64). Main data, the protected range: written past the cache, the cache lines then dropped;
 *  - the CP Button Settings screen (0x16f) lists the show cells of ND2..ND16 only: its entry in the GUI's screen table
 *    (0x611943a4 {u32 screen, u32 the list, u32 its count}; the list u16 2211..2216, 2224..2227 at 0x61193dc0) points at
 *    ours, with 2217 (ND32) and 2218 (ND64) after 2216. GUI overlay data (section 6/7): the firmware unpacks it again
 *    after a sleep or a change of language, so the service puts ours back while the entry is stock;
 *  - the exposure module's step selector 0x6023c84d (after the provider callback (0xa26ffa0c) filled the ND settings: +28
 *    on, +29 the number) turns the number 1..4 into steps of the EV step (85/128/256 -> 3/2/1 a stop) at (84,sp) and
 *    logs 2319 and gives 0 for any other: drv_tramp_nd (thunks.s) at 0x6023c858 gives 5 and 6 too. The Tv tables and the
 *    composition (frames = 1 << number, 0x6023ca85) take them as they are.
 * The values the firmware keeps (1710 = 5 or 6, the CP mode 7 or 8) outlive the module: without it the popup has an empty
 * row and the selector gives no ND (log 2319). Not tried on the camera yet: the frames of a 64-frame composition (this
 * camera has 3 DIGITAL_ND_9BIT_BAYER buffers, the OM-1 6), the live view simulation (1711), the shooting screen's sign */
#include "omk_drv.h"
#include "omk_core.h"
#include "omk_log.h"

#define UNCACHED DRV_UNCACHED
#define REC_ND 0x6051485cu                  /* 1710's range record */
#define REC_CP 0x60515694u                  /* 2228's */
#define REC_VALUES 4                        /* u32: the allowed values */
#define REC_SIZE 12                         /* u16: their size in bytes */
#define REC_ELEM 14                         /* u16: a value's size */
#define STOCK_ND_VALUES 0x6050d499u
#define STOCK_CP_VALUES 0x6050da8eu
#define ID_ND 1710
#define ID_CP 2228
#define CP_ENTRY 0x611943a4u                /* the CP Button Settings screen's entry: screen, list, count */
#define CP_SCREEN 0x16f
#define CP_STOCK_LIST 0x61193dc0u
#define CP_STOCK_N 10
#define SEL_SITE 0x6023c858u                /* cmp 3,d0; beq 0x6023c869; cmp 4,d0 */
#define ND_STOCK_MAX 4
#define ND_MAX 6                            /* ND64; drv_tramp_nd takes 5..6 */

extern void drv_tramp_nd(void);

/* 1710's values 1..6 (bytes), 2228's (u16) with ND32 and ND64, the CP Button Settings list with their cells. Constants of
 * the core image: the settings server and the GUI only read them */
static const u8 nd_values[ND_MAX] = {1, 2, 3, 4, 5, 6};
static const u16 cp_values[2][12] = {{1, 2, 3, 4, 5, 6, 7, 14, 15, 16, 17}, {1, 2, 3, 4, 5, 6, 7, 8, 14, 15, 16, 17}};
#define CP_STOCK_VALUES 10
static const u16 cp_list[2][12] = {{2211, 2212, 2213, 2214, 2215, 2216, 2217, 2224, 2225, 2226, 2227},
                                   {2211, 2212, 2213, 2214, 2215, 2216, 2217, 2218, 2224, 2225, 2226, 2227}};
static const u16 cp_stock[CP_STOCK_N] = {2211, 2212, 2213, 2214, 2215, 2216, 2224, 2225, 2226, 2227};
static const u16 cp_stock_values[CP_STOCK_VALUES] = {1, 2, 3, 4, 5, 6, 14, 15, 16, 17};

static u32 max;                             /* 5 or 6 once installed; 0 */
static u32 puts;                            /* the CP entry put back */

static volatile u8 *mem8(u32 a)
{
    return (volatile u8 *)(a + UNCACHED);
}

static volatile u16 *mem16(u32 a)
{
    return (volatile u16 *)(a + UNCACHED);
}

static volatile u32 *mem32(u32 a)
{
    return (volatile u32 *)(a + UNCACHED);
}

/* The record of `id` as the stock firmware has it: its values at `values`, n of them of `elem` bytes */
static int rec_stock(u32 rec, u32 id, u32 values, u32 n, u32 elem)
{
    return *mem16(rec) == id && *mem32(rec + REC_VALUES) == values && *mem16(rec + REC_SIZE) == n * elem &&
           *mem16(rec + REC_ELEM) == elem;
}

static void rec_put(u32 rec, const void *values, u32 n, u32 elem)
{
    *mem16(rec + REC_SIZE) = n * elem;
    *mem32(rec + REC_VALUES) = (u32)values;
    drv_dcache_inv(rec, 16);                /* the lines of the record (it never is dirty: the protected range) */
}

static int cp_entry_stock(void)
{
    volatile const u32 *e = (volatile const u32 *)CP_ENTRY;
    volatile const u16 *l = (volatile const u16 *)CP_STOCK_LIST;
    u32 i;

    if (e[0] != CP_SCREEN || e[1] != CP_STOCK_LIST || e[2] != CP_STOCK_N)
        return 0;
    for (i = 0; i < CP_STOCK_N; i++)
        if (l[i] != cp_stock[i])
            return 0;
    return 1;
}

/* GUI task data, CPU 0 (the core task's CPU): an ordinary write */
static void cp_entry_put(void)
{
    volatile u32 *e = (volatile u32 *)CP_ENTRY;

    e[2] = 0;                               /* the count last: never a long count over the stock list */
    e[1] = (u32)cp_list[max - 5];
    e[2] = CP_STOCK_N + max - ND_STOCK_MAX;
}

int drv_nd_supported(void)
{
    return ND_MAX;
}

/* Everything checked first, nothing changed unless all of it is stock. 0, or 1 - unexpected values (the firmware or
 * another patch), 2 - the jump could not go in, -1 bad max */
int drv_nd_install(u32 m)
{
    static const u8 before[5] = {0xa0, 0x03, 0xc8, 0x0f, 0xa0};
    volatile const u8 *v = mem8(STOCK_ND_VALUES);
    volatile const u16 *c = mem16(STOCK_CP_VALUES);
    u32 i;
    int rc;

    if (max)
        return 0;
    if (m <= ND_STOCK_MAX || m > ND_MAX)
        return -1;
    if (!rec_stock(REC_ND, ID_ND, STOCK_ND_VALUES, ND_STOCK_MAX, 1) ||
        !rec_stock(REC_CP, ID_CP, STOCK_CP_VALUES, CP_STOCK_VALUES, 2))
        return 1;
    for (i = 0; i < ND_STOCK_MAX; i++)
        if (v[i] != i + 1)
            return 1;
    for (i = 0; i < CP_STOCK_VALUES; i++)
        if (c[i] != cp_stock_values[i])
            return 1;
    rc = drv_code_jump(SEL_SITE, before, (void *)drv_tramp_nd);
    if (rc)
        return rc == 1 ? 1 : 2;
    max = m;
    rec_put(REC_ND, nd_values, m, 1);
    rec_put(REC_CP, cp_values[m - 5], CP_STOCK_VALUES + m - ND_STOCK_MAX, 2);
    if (cp_entry_stock())
        cp_entry_put();
    log_printf(OMK_LOG_INFO, "live nd: up to ND%u", 1u << m);
    return 0;
}

/* Core loop: the CP Button Settings entry back after the firmware unpacked the GUI's data again. 1 - put back */
int drv_nd_service(void)
{
    if (!max || !cp_entry_stock())
        return 0;
    cp_entry_put();
    puts++;
    return 1;
}

/* For the log and INFO: the highest step (0 - not installed), the ND number now, the times the entry was put back */
void drv_nd_state(u32 *m, u32 *number, u32 *put)
{
    *m = max;
    *number = drv_setting_read(ID_ND);
    *put = puts;
}
