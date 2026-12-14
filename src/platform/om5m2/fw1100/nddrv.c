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
 *    composition (frames = 1 << number, 0x6023ca85) take them as they are;
 *  - but the camera fails at the end of a shot of more than 16 frames when they are longer than 1/8 s (on the camera:
 *    ND32 4 s works, 5 s fails; ND64 8 s works, 10 s fails; ND16 60 s, 3.75 s frames, works; noise reduction off changes
 *    nothing). The OM-3 1.1 (E147), which has ND64, has the same conversions and Tv tables; it differs in the image
 *    engine (6 DIGITAL_ND_9BIT_BAYER buffers to our 3) and in the frame_max table 0x6023c982 (30 per second of the total,
 *    up to 960 to our 240; at ND32 5 s both give 151, so not the cause). The camera's own merge holds every frame's
 *    buffer to the end and loses the frames past 16 (below); OMKit's merge (drv_nd_merge) keeps them all. Without it the
 *    frames are held at 1/8 s at the longest above ND16. The exposure's own limit: rule 26 (Live ND on) of the Tv limit
 *    table 0x6058aa88 calls 0x6023bcc4, the slowest frame by number (ND2 32 s, ND4 16 s, ND8 8 s, any other 4 s; the
 *    OM-3 has ND32 2 s, ND64 1 s): there drv_tramp_nd_slow gives 5 and 6 the OM-3's while OMKit's merge is in
 *    (drv_nd_long: 60 s in all, as ND16), else 1/8 s, so the program stops the aperture (A) or the shutter at ND32 4 s,
 *    ND64 8 s, as at ND16 60 s. Besides, drv_tramp_nd_total / drv_tramp_nd_frame in the lookups of frame -> total
 *    0x6023c899 and total -> frame 0x6023c902 (the shutter speed shown, 0x614ba17d; call 131367) keep the 1/8 s limit
 *    while it holds. ND2..ND16 unchanged.
 * The values the firmware keeps (1710 = 5 or 6, the CP mode 7 or 8) outlive the module: without it the popup has an empty
 * row and the selector gives no ND (log 2319). Used on the camera (0.4.0 test release): the menus, the CP button, the
 * exposure. Not tried there yet: many 64-frame compositions (this camera has 3 DIGITAL_ND_9BIT_BAYER buffers, the OM-1 6),
 * the live view simulation (1711); the pictures below (emulator only) */
#include "omk_drv.h"
#include "omk_core.h"
#include "omk_log.h"
#include "optprobe.h"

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
#define SLOW_SITE 0x6023bcc4u               /* Live ND's slowest frame: movbu (29,a0),d0; cmp 1,d0 */
#define TOTAL_SITE 0x6023c8c4u             /* frame -> total's lookup: mov (16,sp),a0; extbu d1; add d1,d1; movhu */
#define FRAME_SITE 0x6023c944u              /* total -> frame's, the same */
#define ND_STOCK_MAX 4
#define ND_MAX 6                            /* ND64; drv_tramp_nd takes 5..6 */

extern void drv_tramp_nd(void);
extern void drv_tramp_nd_slow(void);
extern void drv_tramp_nd_total(void);
extern void drv_tramp_nd_frame(void);

/* 1710's values 1..6 (bytes), 2228's (u16) with ND32 and ND64, the CP Button Settings list with their cells. Constants of
 * the core image: the settings server and the GUI only read them */
static const u8 nd_values[ND_MAX] = {1, 2, 3, 4, 5, 6};
/* 2228's values and the CP Button Settings cells by [ND32/ND64: 0 none, 1 ND32, 2 both][Live GND's GND2 and GND4: 0, 1].
 * The values are the cells less 2210: 1, 2 the high res shots, 3..8 ND2..ND64, 9..13 GND2..GND32 (the OM-3's, which this
 * firmware keeps: 2219..2223 MODE_CP_DISP_DIGITAL_GND_NUMBER_1..5_ONOFF; the strip's pictures 14121..14125 the stub),
 * 14..17 focus stacking, HDR1, HDR2, multiple exposure. [0][0] is the stock list */
#define CP_LIST 14
static const u16 cp_values[3][2][CP_LIST] = {
    {{1, 2, 3, 4, 5, 6, 14, 15, 16, 17}, {1, 2, 3, 4, 5, 6, 9, 10, 14, 15, 16, 17}},
    {{1, 2, 3, 4, 5, 6, 7, 14, 15, 16, 17}, {1, 2, 3, 4, 5, 6, 7, 9, 10, 14, 15, 16, 17}},
    {{1, 2, 3, 4, 5, 6, 7, 8, 14, 15, 16, 17}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 14, 15, 16, 17}}};
static const u16 cp_list[3][2][CP_LIST] = {
    {{2211, 2212, 2213, 2214, 2215, 2216, 2224, 2225, 2226, 2227},
     {2211, 2212, 2213, 2214, 2215, 2216, 2219, 2220, 2224, 2225, 2226, 2227}},
    {{2211, 2212, 2213, 2214, 2215, 2216, 2217, 2224, 2225, 2226, 2227},
     {2211, 2212, 2213, 2214, 2215, 2216, 2217, 2219, 2220, 2224, 2225, 2226, 2227}},
    {{2211, 2212, 2213, 2214, 2215, 2216, 2217, 2218, 2224, 2225, 2226, 2227},
     {2211, 2212, 2213, 2214, 2215, 2216, 2217, 2218, 2219, 2220, 2224, 2225, 2226, 2227}}};
#define CP_STOCK_VALUES 10
#define cp_stock (cp_list[0][0])
#define cp_stock_values (cp_values[0][0])

static u32 max;                             /* 5 or 6 once installed; 0 */
static u32 puts;                            /* the CP entry put back */
static u32 gnd_cp;                          /* Live GND's GND2 and GND4 in the CP lists (cp_apply) */

static u32 cp_count(void)
{
    return CP_STOCK_VALUES + (max ? max - ND_STOCK_MAX : 0) + (gnd_cp ? 2 : 0);
}

static const u16 *cp_values_now(void)
{
    return cp_values[max ? max - ND_STOCK_MAX : 0][gnd_cp];
}

static const u16 *cp_list_now(void)
{
    return cp_list[max ? max - ND_STOCK_MAX : 0][gnd_cp];
}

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

/* The entry points at one of our lists (put by cp_entry_put before the lists changed) */
static int cp_entry_ours(void)
{
    volatile const u32 *e = (volatile const u32 *)CP_ENTRY;
    u32 i, g;

    if (e[0] != CP_SCREEN)
        return 0;
    for (i = 0; i < 3; i++)
        for (g = 0; g < 2; g++)
            if ((i || g) && e[1] == (u32)cp_list[i][g])
                return 1;
    return 0;
}

/* GUI task data, CPU 0 (the core task's CPU): an ordinary write */
static void cp_entry_put(void)
{
    volatile u32 *e = (volatile u32 *)CP_ENTRY;

    e[2] = 0;                               /* the count last: never a long count over the stock list */
    e[1] = (u32)cp_list_now();
    e[2] = cp_count();
}

/* 2228's record as the firmware has it, or as cp_apply left it */
static int cp_rec_ok(void)
{
    volatile const u16 *c = mem16(STOCK_CP_VALUES);
    u32 i, g, n;

    if (*mem16(REC_CP) != ID_CP || *mem16(REC_CP + REC_ELEM) != 2)
        return 0;
    n = *mem16(REC_CP + REC_SIZE) / 2;
    if (*mem32(REC_CP + REC_VALUES) == STOCK_CP_VALUES) {
        if (n != CP_STOCK_VALUES)
            return 0;
        for (i = 0; i < CP_STOCK_VALUES; i++)
            if (c[i] != cp_stock_values[i])
                return 0;
        return 1;
    }
    for (i = 0; i < 3; i++)
        for (g = 0; g < 2; g++)
            if ((i || g) && *mem32(REC_CP + REC_VALUES) == (u32)cp_values[i][g] &&
                n == CP_STOCK_VALUES + i + 2 * g)
                return 1;
    return 0;
}

/* 2228's values and the CP Button Settings list as max and gnd_cp say (both checked by the caller with cp_rec_ok) */
static void cp_apply(void)
{
    if (max || gnd_cp)
        rec_put(REC_CP, cp_values_now(), cp_count(), 2);
    else
        rec_put(REC_CP, (const void *)STOCK_CP_VALUES, CP_STOCK_VALUES, 2);
    if (cp_entry_stock() || cp_entry_ours())
        cp_entry_put();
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
    static const u8 lookup[5] = {0x5c, 0x10, 0x15, 0xe5, 0xf4};
    static const u8 slow[5] = {0xf8, 0x40, 0x1d, 0xa0, 0x01};
    volatile const u8 *v = mem8(STOCK_ND_VALUES);
    u32 i;
    int rc;

    if (max)
        return 0;
    if (m <= ND_STOCK_MAX || m > ND_MAX)
        return -1;
    if (!rec_stock(REC_ND, ID_ND, STOCK_ND_VALUES, ND_STOCK_MAX, 1) || !cp_rec_ok())
        return 1;                           /* 2228's: stock, or Live GND's (cp_apply) */
    for (i = 0; i < ND_STOCK_MAX; i++)
        if (v[i] != i + 1)
            return 1;
    /* the frame limit first: alone it changes nothing (it acts on more than 4 EV of steps, which only the selector gives) */
    rc = drv_code_jump(SLOW_SITE, slow, (void *)drv_tramp_nd_slow);
    if (!rc)
        rc = drv_code_jump(TOTAL_SITE, lookup, (void *)drv_tramp_nd_total);
    if (!rc)
        rc = drv_code_jump(FRAME_SITE, lookup, (void *)drv_tramp_nd_frame);
    if (!rc)
        rc = drv_code_jump(SEL_SITE, before, (void *)drv_tramp_nd);
    if (rc)
        return rc == 1 ? 1 : 2;
    max = m;
    rec_put(REC_ND, nd_values, m, 1);
    cp_apply();
    log_printf(OMK_LOG_INFO, "live nd: up to ND%u", 1u << m);
    return 0;
}

/* The pictures of ND32 and ND64. The firmware's picture table (as in pictprof.c: u32 object pointers, unused numbers at one
 * stub) has numbers for both but the stub there: the CP button's strip (80x60; lists 0x611b30c8 and 0x611b35c0: 9044..9047
 * ND2..ND16, 9048 ND32, 11396 ND64) and the shooting screen's sign (56x28; 8286..8289 ND2..ND16, list 0x61071ca4 with 8290
 * and 11005 after them; list 0x610eaacc with picture 1, the stub, for ND32 and ND64). The camera has no picture of a 3,
 * a 6 next to a 4 or of ND with two wide digits: ours are put together here, at run time, from the camera's own pictures
 * (nothing of the firmware's is in OMKit): "ND" and the 6 of ND16, the 4 of ND4, the 2 of ND2, a 3 made from the 8 of ND8
 * without the left halves of its loops. Only their sign pixels (palette 10, 11, 12) are taken; the outline around them
 * drawn again as the camera's is: 7 within a distance of sqrt 5 (strip), 7 next to the sign and 9 within 2 (sign) */
#define IMG_RECORD0 0xa3091004u             /* -> the table */
#define IMG_TABLE 0xa3435cccu
#define IMG_STUB 0xa3435cb8u
#define IMG_TYPE 14
#define BITMAP_0B 0x0b
#define INK_LO 10                           /* the sign: 10 face, 11 and 12 its edges */
#define INK_HI 12
#define PIC_MAX (80 * 60)
#define LV_LIST 0x610eaaccu                 /* {u32 0xffff, 7, 7, picture} a choice, ND2.. */
#define LV_CHOICE 16
#define LV_STOCK_PIC 1                      /* ND32's and ND64's there: the stub */
#define PICS 6

enum { OP_COPY, OP_MIRROR, OP_CLEAR, OP_FILL };

typedef struct {
    u16 pic;                                /* the source (copy, mirror) */
    u8 kind, ink;                           /* OP_*; the fill's palette index */
    u8 sx0, sy0, sx1, sy1;                  /* its rectangle (the canvas's for a clear or a fill) */
    u8 dx, dy;                              /* where its top left goes (mirror: its top right, the rows as they are) */
} pic_op;

enum { PG_ND32, PG_ND64, PG_GND };          /* who needs a picture: drv_nd_install's max 5 / 6, Live GND's strip cells */

typedef struct {
    u16 number, w, h;
    u8 sign;                                /* 1 - the shooting screen's outline */
    u8 group;                               /* PG_* */
    u8 nops;
    const pic_op *ops;
} pic_def;

static const pic_op strip64[] = {{9047, OP_COPY, 0, 0, 0, 79, 29, 0, 0}, {9047, OP_COPY, 0, 40, 31, 50, 52, 29, 31},
                                 {9045, OP_COPY, 0, 35, 31, 46, 52, 43, 31}};
static const pic_op strip32[] = {{9047, OP_COPY, 0, 0, 0, 79, 29, 0, 0},   {9046, OP_COPY, 0, 36, 31, 46, 52, 30, 31},
                                 {9044, OP_COPY, 0, 35, 31, 44, 52, 44, 31}, {0, OP_CLEAR, 0, 30, 37, 33, 39, 0, 0},
                                 {0, OP_CLEAR, 0, 30, 40, 32, 42, 0, 0},     {0, OP_CLEAR, 0, 30, 43, 34, 43, 0, 0},
                                 {0, OP_CLEAR, 0, 30, 44, 33, 46, 0, 0}};
static const pic_op sign64[] = {{8289, OP_COPY, 0, 2, 0, 30, 27, 0, 0}, {8289, OP_COPY, 0, 43, 0, 53, 27, 30, 0},
                                {8287, OP_COPY, 0, 42, 0, 52, 27, 43, 0}};
static const pic_op sign32[] = {{8289, OP_COPY, 0, 0, 0, 30, 27, 0, 0},  {8288, OP_COPY, 0, 43, 0, 52, 27, 32, 0},
                                {8286, OP_COPY, 0, 44, 0, 53, 27, 44, 0}, {0, OP_CLEAR, 0, 32, 8, 36, 10, 0, 0},
                                {0, OP_CLEAR, 0, 32, 11, 35, 11, 0, 0},   {0, OP_CLEAR, 0, 32, 12, 34, 14, 0, 0},
                                {0, OP_CLEAR, 0, 32, 15, 36, 18, 0, 0}};
/* GND2 and GND4 in the CP strip (80x60): "ND" of ND2 (or ND4) one letter's width to the right, a G before it made from
 * the D mirrored (its curve on the left), the top of the G's right stroke cut away (rows 11..17) and its bar drawn (an
 * edge row of 11, two rows of 10, as the camera's strokes), the digit of ND2 (ND4) where it is. Laid out on the emulator */
#define GND_STRIP(src)                                                                                                  \
    {                                                                                                                   \
        {src, OP_COPY, 0, 20, 0, 63, 29, 28, 0}, {src, OP_MIRROR, 0, 42, 0, 56, 29, 17, 0},                             \
            {0, OP_CLEAR, 0, 29, 11, 33, 17, 0, 0}, {0, OP_FILL, 11, 25, 18, 31, 18, 0, 0},                             \
            {0, OP_FILL, 10, 25, 19, 31, 20, 0, 0}, {src, OP_COPY, 0, 20, 31, 60, 53, 20, 31}                           \
    }
static const pic_op strip_gnd2[] = GND_STRIP(9044);
static const pic_op strip_gnd4[] = GND_STRIP(9045);
/* ND32's sign right after its strip, ND64's after its: pics_put's sign list takes them so */
static const pic_def pic_defs[PICS] = {{9048, 80, 60, 0, PG_ND32, 7, strip32},     {8290, 56, 28, 1, PG_ND32, 7, sign32},
                                       {11396, 80, 60, 0, PG_ND64, 3, strip64},    {11005, 56, 28, 1, PG_ND64, 3, sign64},
                                       {14121, 80, 60, 0, PG_GND, 6, strip_gnd2}, {14122, 80, 60, 0, PG_GND, 6, strip_gnd4}};

static u32 pic_obj[PICS];                   /* our objects (arena); 0 - not built */
static u8 pic_state[PICS];                  /* 0 not tried yet, 1 built, 2 given up */

static u32 rd32(u32 a)
{
    volatile const u8 *p = (volatile const u8 *)a;

    return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

static void wr32(volatile u8 *p, u32 v)
{
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

static int table_ok(void)
{
    return *(volatile const u32 *)IMG_RECORD0 == IMG_TABLE;
}

/* The sign pixels of picture `number`, w x h, BITMAP 0x0B (12-bit codes {palette index, repeat - 1}, five to a 64-bit word,
 * none across a row), into px (others 0). 0, or -1 not the picture expected */
static int pic_decode(u32 number, u32 w, u32 h, u8 *px)
{
    u32 o = ((volatile const u32 *)IMG_TABLE)[number], data, size, hdr, x = 0, y = 0, i, k, lo, hi, bit, code, c, run;

    if (!o || o == IMG_STUB || (rd32(o) & 0xffff) != IMG_TYPE || rd32(o) >> 16 != w || (rd32(o + 4) & 0xffff) != h)
        return -1;
    size = rd32(o + 12);
    data = rd32(o + 16);
    hdr = rd32(data);
    if (hdr >> 24 != BITMAP_0B || (hdr & 0xfff) != h - 1 || ((hdr >> 12) & 0xfff) != w - 1 || size > 4 + 8 * w * h)
        return -1;
    mem_set(px, 0, w * h);
    for (i = 4; i + 8 <= size && y < h; i += 8) {
        lo = rd32(data + i);
        hi = rd32(data + i + 4);
        for (k = 0; k < 5 && y < h; k++) {
            bit = 12 * k;
            code = (bit < 32 ? lo >> bit | (bit > 20 ? hi << (32 - bit) : 0) : hi >> (bit - 32)) & 0xfff;
            c = code >> 4;
            run = (code & 15) + 1;
            if (x + run > w)
                return -1;
            if (c >= INK_LO && c <= INK_HI)
                mem_set(px + y * w + x, c, run);
            x += run;
            if (x == w) {
                x = 0;
                y++;
            }
        }
    }
    return 0;
}

/* The outline around the sign of cv (w x h) */
static void pic_outline(u8 *cv, u32 w, u32 h, u32 sign)
{
    int x, y, dx, dy, d, best;

    for (y = 0; y < (int)h; y++)
        for (x = 0; x < (int)w; x++) {
            if (cv[y * w + x] >= INK_LO)
                continue;
            best = 99;
            for (dy = -2; dy <= 2; dy++)
                for (dx = -2; dx <= 2; dx++) {
                    if (y + dy < 0 || y + dy >= (int)h || x + dx < 0 || x + dx >= (int)w || cv[(y + dy) * w + x + dx] < INK_LO)
                        continue;
                    d = dx * dx + dy * dy;
                    if (d < best)
                        best = d;
                }
            cv[y * w + x] = sign ? (best == 1 ? 7 : best <= 4 ? 9 : 0) : best <= 5 ? 7 : 0;
        }
}

/* The codes of cv (out 0: count them only) */
static u32 pic_encode(const u8 *cv, u32 w, u32 h, volatile u8 *out)
{
    u32 x, y, n = 0, run, code, bit, lo = 0, hi = 0;

    for (y = 0; y < h; y++)
        for (x = 0; x < w; x += run) {
            for (run = 1; x + run < w && run < 16 && cv[y * w + x + run] == cv[y * w + x]; run++)
                ;
            if (out) {
                code = (u32)cv[y * w + x] << 4 | (run - 1);
                bit = 12 * (n % 5);
                if (bit < 32) {
                    lo |= code << bit;
                    if (bit > 20)
                        hi |= code >> (32 - bit);
                } else {
                    hi |= code << (bit - 32);
                }
                if (n % 5 == 4) {
                    wr32(out + 4 + n / 5 * 8, lo);
                    wr32(out + 8 + n / 5 * 8, hi);
                    lo = hi = 0;
                }
            }
            n++;
        }
    if (out && n % 5) {
        wr32(out + 4 + n / 5 * 8, lo);
        wr32(out + 8 + n / 5 * 8, hi);
    }
    return n;
}

/* Picture d put together in cv (src: work space); its object, 0 if a source is not as expected or no memory */
static u32 pic_build(const pic_def *d, u8 *cv, u8 *src)
{
    const pic_op *op;
    u32 i, x, y, size;
    volatile u8 *obj;

    mem_set(cv, 0, d->w * d->h);
    for (i = 0; i < d->nops; i++) {
        op = &d->ops[i];
        if ((op->kind == OP_COPY || op->kind == OP_MIRROR) && pic_decode(op->pic, d->w, d->h, src))
            return 0;
        for (y = op->sy0; y <= op->sy1; y++)
            for (x = op->sx0; x <= op->sx1; x++)
                if (op->kind == OP_CLEAR)
                    cv[y * d->w + x] = 0;
                else if (op->kind == OP_FILL)
                    cv[y * d->w + x] = op->ink;
                else if (src[y * d->w + x])
                    cv[(y - op->sy0 + op->dy) * d->w +
                       (op->kind == OP_MIRROR ? op->dx + op->sx1 - x : x - op->sx0 + op->dx)] = src[y * d->w + x];
    }
    pic_outline(cv, d->w, d->h, d->sign);
    size = 4 + (pic_encode(cv, d->w, d->h, 0) + 4) / 5 * 8;
    obj = mem_alloc(24 + size);
    if (!obj)
        return 0;
    wr32(obj, IMG_TYPE | (u32)d->w << 16);
    wr32(obj + 4, d->h | 8u << 16);
    wr32(obj + 8, 0);
    wr32(obj + 12, size);
    wr32(obj + 16, (u32)obj + 24);
    wr32(obj + 20, 0);
    wr32(obj + 24, ((d->h - 1) & 0xfff) | ((d->w - 1) & 0xfff) << 12 | (u32)BITMAP_0B << 24);
    pic_encode(cv, d->w, d->h, obj + 24);
    return (u32)obj;
}

static int pic_needed(u32 i)
{
    switch (pic_defs[i].group) {
    case PG_ND32:
        return max >= 5;
    case PG_ND64:
        return max == ND_MAX;
    default:
        return gnd_cp != 0;
    }
}

static const char *pic_what(u32 i)
{
    return pic_defs[i].group == PG_GND ? "GND2/GND4" : "ND32/ND64";
}

/* When the table is there: each picture needed and not tried yet built once, its number still the stub; a group with one
 * picture that could not be made gets none (given up) */
static void pics_build(void)
{
    volatile const u32 *t = (volatile const u32 *)IMG_TABLE;
    u8 *cv = 0, *src;
    u32 i, k;

    if (!table_ok())
        return;
    for (i = 0; i < PICS; i++) {
        if (pic_state[i] || !pic_needed(i))
            continue;
        pic_state[i] = 2;
        if (t[pic_defs[i].number] != IMG_STUB) {
            log_printf(OMK_LOG_WARN, "live nd: picture %u not the stub, no %s pictures", pic_defs[i].number, pic_what(i));
        } else {
            if (!cv && !(cv = mem_alloc(2 * PIC_MAX)))
                return;
            src = cv + PIC_MAX;
            if ((pic_obj[i] = pic_build(&pic_defs[i], cv, src))) {
                pic_state[i] = 1;
                continue;
            }
            log_printf(OMK_LOG_WARN, "live nd: picture %u could not be made, no %s pictures", pic_defs[i].number,
                       pic_what(i));
        }
        for (k = 0; k < PICS; k++)          /* its group given up: what was built stays in the arena, never in the table */
            if (pic_defs[k].group == pic_defs[i].group) {
                pic_state[k] = 2;
                pic_obj[k] = 0;
            }
    }
    if (cv)
        mem_free(cv);
}

/* Ours into the table where the stub is, the sign list's ND32 and ND64 choices at our numbers while they are the stub's
 * (GUI overlay data, CPU 0: ordinary writes). Count of words written */
static u32 pics_put(void)
{
    volatile u32 *t = (volatile u32 *)IMG_TABLE, *l = (volatile u32 *)LV_LIST;
    u32 i, n = 0;

    if (!table_ok())
        return 0;
    for (i = 0; i < PICS; i++)
        if (pic_state[i] == 1 && t[pic_defs[i].number] == IMG_STUB) {
            t[pic_defs[i].number] = pic_obj[i];
            n++;
        }
    for (i = 0; i < 4; i++)
        if (l[4 * i] != 0xffff || l[4 * i + 3] != 8286 + i)
            return n;                       /* not the list we know */
    for (i = 4; i < 6; i++)                 /* ND32's sign (pic_defs[1]), ND64's (pic_defs[3]) */
        if (pic_state[2 * (i - 4) + 1] == 1 && l[4 * i] == 0xffff && l[4 * i + 3] == LV_STOCK_PIC) {
            l[4 * i + 3] = pic_defs[2 * (i - 4) + 1].number;
            n++;
        }
    return n;
}

/* Core loop: the CP Button Settings entry back after the firmware unpacked the GUI's data again, the pictures (made once
 * the table is there) back in the table and the sign list. 1 - something put back */
int drv_nd_service(void)
{
    int r = 0;
    u32 i;

    if (!max && !gnd_cp)
        return 0;
    for (i = 0; i < PICS; i++)
        if (!pic_state[i] && pic_needed(i)) {
            pics_build();
            break;
        }
    if (pics_put())
        r = 1;
    if (cp_entry_stock()) {
        cp_entry_put();
        r = 1;
    }
    puts += r;
    return r;
}

/* For the log and INFO: the highest step (0 - not installed), the ND number now, the times the entry was put back */
void drv_nd_state(u32 *m, u32 *number, u32 *put)
{
    *m = max;
    *number = drv_setting_read(ID_ND);
    *put = puts;
}

/* Every frame of ND32 and ND64 merged ([LIVEND] merge, core/nd.c). The capture's composition (ISEQ task, CPU 0): the
 * shot's start 0x6067c0e4 sets the light list, entries {u16 id, x, y, w, h} at 0xa273f7f0, their count at 0xa273f7ee;
 * every frame is added with 0x6067c8c9 (d0 0 light / 1 dark, d1 its buffer id, a0 the ISEQ's context), which only
 * writes the entry and the count; after the last frame 0x6067c33a makes the parameters of job 11 (0xa273f898 for light:
 * per input {u32 address, u16 x, y, w, h}, +384 the output's address, +396 the count, +400..408 three words, +412 four
 * clip levels; the builder 0x6067c9f2) and asks for it with 0x6067ceea {callback, context, parameters}; the image
 * engine's end callbacks are 0x6067cda6 (light) and 0x6067ce45 (dark). The job merges its inputs into their mean.
 * Why the camera keeps 16 frames: every frame has a buffer of the pool 0x6b00 (19 buffers, about 32.8 MB each; the
 * buffer manager: 0x604125b2 allocates, 0x6041271e frees, 0x60412c0d a pool's free count, 0x60412932 a buffer's
 * address), all held until the merge at the end. The capture allocates one per frame about 3 ms before it comes in, and
 * once the pool is empty asks again every 240 ms until the exposure ends: frames past 16 are lost (on the camera, ND32
 * 4 s and ND64 8 s pictures held the first 2 s).
 * The merge here: the firmware keeps frame 0 in its list (it frees it at the end); every later frame is taken from
 * 0x6067c8c9 (it returns 0 at once: the ISEQ has its reference already) into our list. Every 4 frames are merged into a
 * new buffer of the pool once the frame after them has come in (the newest one may not be written yet) and, once the
 * job ended, given back (0x6041271e); two results of the same number of frames are merged in turn. At the firmware's
 * request (its list: frame 0 alone) what is left is merged two at a time, the fewest frames first, each weighted by its
 * frames, and the picture handed to the firmware's list as its 2nd entry (the count 2: the firmware frees it), the
 * request changed to it twice. Our jobs take the words the merge handler would make: +400..408 the builder's constants,
 * +412 each (level x min(g1, g2) / gi) >> 2 with g the white balance words x2 (0x6068574c's block +50..56) and the level
 * from 0x605a4671 (from those, the frame's four words and the handler context's +6708 word). The white balance words
 * and that word come in between frame 0 and frame 1 (0 at frame 0 after power-on, else the shot before's), so they are
 * read at frame 1. On the camera: 32 of 32 frames at ND32 4 s, 64 of 64 at ND64 8 s (a stopwatch on a phone: the
 * picture covers the whole exposure), the pool never below 4 free, our words the firmware's own, the first shot after
 * power-on and after a change of white balance included.
 * Only compositions of ND32 and ND64 (the ND number setting at frame 0): at ND2..ND16 every hook returns at once and the
 * camera merges as it always has. Should our job fail, every buffer of ours is given back and the request goes as it is
 * (its list: frame 0 alone; the picture wrong, never the pool); should a job of ours never end, no merge of ours until
 * the camera restarts, and the frames held at 1/8 s again (drv_nd_long).
 * Everything the hooks touch is in arena memory (uncached); they do nothing off CPU 0, but for the allocation's record */
#define NDP_FRAME_SITE 0x6067c8c9u
#define NDP_REQ_SITE 0x6067ceeau
#define NDP_LDONE_SITE 0x6067cda6u
#define NDP_DDONE_SITE 0x6067ce45u
#define NDP_ALLOC_SITE 0x604125b2u
#define NDP_LIGHT_CB 0x6067cda6u            /* a request's word 0 for light */
#define NDP_COUNT 0xa273f7eeu               /* u16: light frames in */
#define NDP_ENTRY 0xa273f7f0u               /* {u16 id, x, y, w, h} */
#define NDP_POOL 0x6b00u                    /* the frames' (PRIM_DIGITAL_ND_BAYER) */
#define NDP_CTX_WORDS 28620                 /* the ISEQ context's four words of the frame (x, y, w, h of an entry) */
#define NDP_CTX_LEVEL 6708                  /* the ISEQ context's word of the clip level's block (<< 2) */
#define NDP_HCTX 0xa273f598u                /* the merge handler's context pointer (0x6067d6f8) */
#define NDP_WB 0xa27403ccu                  /* 0x6068574c's block: +50, +52, +54, +56 the white balance words */
#define NDP_LEVEL 15351u                    /* 0x605a4671's level on every shot seen: green's clip level 3837 = it >> 2 */
#define NDP_K01 5240u                       /* +400, +404: the builder's constants */
#define NDP_K2 3912u                        /* +408 */
#define NDP_PARAM_WORDS 105                 /* 420 bytes */
#define NDP_P_OUT 96                        /* words */
#define NDP_P_N 99
#define NDP_P_K 100
#define NDP_P_RECT16 206                    /* u16 */
#define NDP_FULL 16                         /* a job's inputs at most */
#define NDP_GROUP 4                         /* frames per first-level job */
#define NDP_LAG 1                           /* frames that must have come in after a group's last before its job */
#define NDP_PEND 24                         /* frames waiting for their job */
#define NDP_RES 12                          /* results waiting for their pair (and, at the end, the frames left) */
#define NDP_WAIT_MS 1000                    /* a job of ours waited for this long at the most */
#define NDP_QUIET_US 5000000u               /* the log written this long after the last event... */
#define NDP_WAIT_US 70000000u               /* ...if the composition ended (or after this long anyway) */
#define NDP_TEV 200
#define NDP_IEV 48
#define NDP_AEV 200
#define NDP_SUMS 8

/* Live GND (API 23, core nd.c, module LIVEGND): while it is on, the CP strip's GND2 and GND4 are Live ND shots of 2 and 4
 * frames (drv_gnd_force, below). Their frames are merged by us as ND32's (the mean), then the CPU takes the picture's rows through the firmware's
 * window, past the data cache (the window map 0x60411572, as fxraw.c) before the firmware sees it, and multiplies every
 * code over the black by a gain: 1 on the line's dark side (the sky: the mean, the light of one frame of 1/N of the
 * time), N on its other side (the sum of the N frames: the whole time's light), and in between 2^(s x log2 N), s going
 * from 0 to 1 across the transition. So the picture is the one a graduated ND filter of N in front of the lens gives with
 * the frames' sum as exposure: the exposure is taken for the foreground at -log2 N EV (the camera meters Live ND for the
 * mean), the sky keeps what one short frame keeps. The rows: GM_PITCH bytes, 10 pixels to 16 bytes, the first in the low
 * bits (the RAW's format 0x107, fxraw.h); each Bayer channel is clipped at the merge's own clip level for it (ndp_limits:
 * R, Gr, Gb, B, taken as the mosaic's RGGB from the buffer's corner). Rows and 10-pixel groups wholly on the dark side are
 * not read at all; the window is mapped again every GM_CHUNK rows, so its semaphore is never held long. Measured with the
 * test of this code (an ND32 picture, x2 on its lower half): 1.1 ms a row read and written, a whole frame about 4.4 s.
 * The line: through the area's point (centre, position per mille of its height from the top), turned by the angle
 * clockwise; at 0 the dark side is above it. The geometry is taken from core's setting at frame 0 */
#define GM_PITCH 8384u
#define GM_ROWS 3912u
#define GM_WIDTH 5240u                      /* pixels a row, the pad included */
#define GM_GROUPS 524u                      /* 16-byte groups a row */
#define GM_AX 12                            /* the picture's area (fxraw.h): its corner, its size */
#define GM_AY 12
#define GM_AW 5184
#define GM_AH 3888
#define GM_BLACK 256u
#define GM_MAX 4095u
#define GM_CHUNK 32u
#define GM_WIN_NOWAIT 1u
#define GM_Q 16384                          /* Q14 */
#define GM_HALF_MIN 8                       /* pixels: half the transition at least */
enum { GM_ROWS_DONE, GM_GROUPS_DONE, GM_US, GM_MAPS, GM_MAP_US, GM_NOMAP, GM_SKIP, GM_CLIP, GM_LIT_SUM, GM_LIT_N, GM_DARK_SUM, GM_DARK_N, GM_BUS, GM_F0, GM_WORDS };

/* 2^(i/256) in Q8, i = 0..256 */
static const u16 gm_exp2[257] = {
    256, 257, 257, 258, 259, 259, 260, 261, 262, 262, 263, 264, 264, 265, 266, 267,
    267, 268, 269, 270, 270, 271, 272, 272, 273, 274, 275, 275, 276, 277, 278, 278,
    279, 280, 281, 281, 282, 283, 284, 285, 285, 286, 287, 288, 288, 289, 290, 291,
    292, 292, 293, 294, 295, 296, 296, 297, 298, 299, 300, 300, 301, 302, 303, 304,
    304, 305, 306, 307, 308, 309, 309, 310, 311, 312, 313, 314, 314, 315, 316, 317,
    318, 319, 320, 321, 321, 322, 323, 324, 325, 326, 327, 328, 328, 329, 330, 331,
    332, 333, 334, 335, 336, 337, 337, 338, 339, 340, 341, 342, 343, 344, 345, 346,
    347, 348, 349, 350, 350, 351, 352, 353, 354, 355, 356, 357, 358, 359, 360, 361,
    362, 363, 364, 365, 366, 367, 368, 369, 370, 371, 372, 373, 374, 375, 376, 377,
    378, 379, 380, 381, 382, 383, 384, 385, 386, 387, 388, 389, 391, 392, 393, 394,
    395, 396, 397, 398, 399, 400, 401, 402, 403, 405, 406, 407, 408, 409, 410, 411,
    412, 413, 415, 416, 417, 418, 419, 420, 421, 422, 424, 425, 426, 427, 428, 429,
    431, 432, 433, 434, 435, 436, 438, 439, 440, 441, 442, 444, 445, 446, 447, 448,
    450, 451, 452, 453, 454, 456, 457, 458, 459, 461, 462, 463, 464, 466, 467, 468,
    470, 471, 472, 473, 475, 476, 477, 478, 480, 481, 482, 484, 485, 486, 488, 489,
    490, 492, 493, 494, 496, 497, 498, 500, 501, 502, 504, 505, 506, 508, 509, 511,
    512,
};

/* sin(i degrees) in Q14, i = 0..90 */
static const u16 gm_sin90[91] = {
    0, 286, 572, 857, 1143, 1428, 1713, 1997, 2280, 2563, 2845, 3126, 3406,
    3686, 3964, 4240, 4516, 4790, 5063, 5334, 5604, 5872, 6138, 6402, 6664, 6924,
    7182, 7438, 7692, 7943, 8192, 8438, 8682, 8923, 9162, 9397, 9630, 9860, 10087,
    10311, 10531, 10749, 10963, 11174, 11381, 11585, 11786, 11982, 12176, 12365, 12551, 12733,
    12911, 13085, 13255, 13421, 13583, 13741, 13894, 14044, 14189, 14330, 14466, 14598, 14726,
    14849, 14968, 15082, 15191, 15296, 15396, 15491, 15582, 15668, 15749, 15826, 15897, 15964,
    16026, 16083, 16135, 16182, 16225, 16262, 16294, 16322, 16344, 16362, 16374, 16382, 16384,
};

enum { EV_LIGHT = 1, EV_DARK, EV_REQ, EV_SUBMIT, EV_WAIT, EV_FWDONE, EV_DONE, EV_ALLOC, EV_TAKE, EV_RETIRE, EV_NOALLOC,
       EV_DROP, EV_LEFT, EV_TAKEN, EV_LIMITS, EV_FAIL };
/* a shot's outcome (the summary) */
enum { OUT_MERGED = 1, OUT_STUCK, OUT_NOWB, OUT_FAILED, OUT_NEVER };

typedef struct {
    u32 t;                                  /* drv_ticks */
    u32 c;
    u16 b;
    u8 kind, a;
} ndp_ev;

typedef struct {
    u16 id;                                 /* buffer */
    u16 w[4];                               /* the four words of its frame (a result: those of its first input) */
    u8 own;                                 /* 1 - ours to give back; 0 - frame 0, the firmware's */
    u8 n;                                   /* frames in it */
} ndp_item;

typedef struct {
    u8 nd, outcome;
    u8 frames, merged;                      /* light frames come in; frames in the picture */
    u8 gnd, pad;                            /* a GND's step (0 - Live ND) */
    u16 rows;                               /* its gain map: rows taken */
    u16 skip, ms;                           /* rows not reached; its time */
    u32 clip;                               /* codes clipped */
    u16 lit, dark;                          /* test: the mean code before the gain, bright side and dark side */
    u32 bus, f0;                            /* test: the picture's bus address; 1 - it is frame 0's buffer */
} ndp_sum;

typedef struct {
    u32 param[NDP_PARAM_WORDS];             /* ours, first: 16-aligned */
    u32 rec[19];
    u32 ntev, niev, naev, last, shots;
    u32 posted, ended, failed;              /* our jobs in this composition: posted, ended (callbacks), not 0 among them */
    u32 k[3];                               /* +400..408 */
    u16 rect[4];                            /* +412 */
    u16 blk[10];                            /* the clip level's block (0x605a4671) */
    u32 have;                               /* k and rect made for a shot before */
    u32 lvl;                                /* the level of the firmware's last light request (its green << 2 | 2), 0 none */
    u32 frames, dark;                       /* light and dark frames of this composition */
    u32 nd;                                 /* its ND number */
    u32 take, bad, busy, stuck;             /* ours; something failed; a job of ours running; one never ended */
    u32 npend, nres, jn, freed, dropped;
    ndp_item f0, jout;                      /* frame 0; the running job's output */
    ndp_item pend[NDP_PEND], res[NDP_RES], jin[NDP_FULL];
    u32 shead, stail;                       /* the summaries: written by the task, read by the core loop */
    ndp_sum sums[NDP_SUMS];
    u32 hooks, logged, merge;               /* the hooks in; the log's too; ND32 and ND64 merged (drv_nd_merge) */
    u32 prop, seen;                         /* Live GND: the four calls' jumps in; the state last logged + 1 */
    u32 gnd_on, gnd_pos, gnd_width;         /* Live GND, core's setting (drv_nd_gnd): on, per mille, per mille */
    s32 gnd_angle;                          /* degrees */
    u32 gnd;                                /* this shot: 0, or its GND's step (1 GND2, 2 GND4) */
    s32 g_cx, g_cy, g_dx, g_dy, g_half;     /* its line (gm_setup) */
    u32 gm[GM_WORDS];                       /* its gain map's record */
    ndp_ev tev[NDP_TEV];                    /* the task's (ISEQ, CPU 0) */
    ndp_ev iev[NDP_IEV];                    /* the interrupts' (end callbacks) */
    ndp_ev aev[NDP_AEV];                    /* the frames' pool's allocations (any CPU) */
} ndp_t;

extern void drv_tramp_ndp_frame(void);
extern void drv_tramp_ndp_req(void);
extern void drv_tramp_ndp_ldone(void);
extern void drv_tramp_ndp_ddone(void);
extern void drv_tramp_ndp_done(void);
extern void drv_tramp_ndp_alloc(void);
u32 drv_fw_buf_free(u32 pool);
void drv_ndp_alloc(u32 pool, u32 caller);
u32 drv_fw_buf_addr(u32 id);
u32 drv_fw_nd_merge(volatile u32 *rec);
u32 drv_fw_nd_limit(volatile u16 *blk);
u32 drv_ndp_frame(u32 type, u32 id, u32 ctx);
u32 drv_fw_buf_alloc(u32 pool, u16 *id);
u32 drv_fw_buf_release(u32 id);
void drv_ndp_req(u32 req);
void drv_ndp_fwdone(u32 result, u32 dark);
void drv_ndp_done(u32 result);
u32 drv_fw_win_map(u32 bus, u32 flags);     /* thunks.s: 0x60411572 */
u32 drv_fw_win_unmap(u32 win);

/* thunks.s: ND32's and ND64's slowest frame and the shutter speed's lookups (the exposure module, any CPU). Word 0: 0 -
 * 1/8 s (4 s and 8 s in all), 1 - 2 s and 1 s (60 s in all, as ND16): only while our merge is in. 64 bytes, own cache
 * lines, used only through the uncached alias (nd_long_set; the trampolines read it by address) */
u32 drv_nd_long[16] __attribute__((aligned(64), section(".data.cpu_shared")));

static void nd_long_set(u32 on)
{
    *(volatile u32 *)((u32)drv_nd_long + UNCACHED) = on;
}

/* Live GND's shot. This firmware keeps the OM-3's Live GND settings and its CP strip cells (emulator, E148): 2166
 * MODE_DIGITAL_GND (on), 2167 MODE_DIGITAL_GND_NUMBER (1 GND2, 2 GND4, 3 GND8), 2168 MODE_DIGITAL_GND_FILTER, the line's
 * 2169..2172 and 2175; the CP values 9..13 (cp_apply lets in 9 and 10) set 2166 and 2167 and the strip shows "Live GND :
 * GND4(2EV)"; 2166 and 2167 reach properties 43329 and 43345 (as on the OM-3) and 2166 stays on in P and A, where the
 * camera clears Live ND (1709). What it lacks is the shot: the exposure module (its provider 0x6023dabe: +28 on, +29 the
 * number, from 7745 and 7761 by the property reader 0x6005faa9) and the still sequence (its Live ND mode, from 7745)
 * know Live ND only. The OM-3 1.1 (E147) has the same exposure code (0x6031a796 as 0x6023c7c1, the same Tv tables) with
 * GND's own pair of inputs beside ND's (43329: on +60, number +61; frames 1 << number, 0x6031ac38), nothing there that
 * looks at the mode. Here four calls of the reader (drv_tramp_gnd_a..d, thunks.s: the provider's two, the still set-up's,
 * the shooting code's reader 0x602bbed5) answer 7745 with 1 and 7761 with the GND number while drv_gnd_force holds it
 * (the reader's own entry, patched, made starts crash: every CPU runs it all the time): a Live ND shot of 2 or 4 frames, which OMKit's merge and
 * gain map make a GND2 or GND4. The service sets the word with LIVEGND on, the CP choice (2228) at GND2 or GND4, 2166 on
 * and the mode dial at P, A, S or M (MODE_EXPOSE, setting 24: P 3, A 4, S 5, M 6 - the emulator's dial; movie 76, ART
 * 70, SCN 11, AUTO 7).
 * Word 0: 0, or the number; 64 bytes, own cache lines, through the uncached alias only (any CPU reads properties) */
#define ID_ND_ON 1709
#define ID_GND_ON 2166
#define ID_GND_NUMBER 2167
#define ID_GND_FILTER 2168                  /* the strip's "Filter Type": logged only so far */
#define ID_EXPOSE 24
#define EXPOSE_P 3
#define EXPOSE_M 6
#define CP_GND2 9                           /* 2228's values for GND2 and GND4 */
#define CP_GND4 10
u32 drv_gnd_force[16] __attribute__((aligned(64), section(".data.cpu_shared")));
extern void drv_tramp_gnd_a(void), drv_tramp_gnd_b(void), drv_tramp_gnd_c(void), drv_tramp_gnd_d(void);
/* the four calls: each site's first five bytes, as the firmware has them */
static const struct {
    u32 site;
    u8 before[5];
    void (*tramp)(void);
} gnd_sites[] = {
    {0x6023dd18, {0xdd, 0x91, 0x1d, 0xe2, 0xff}, drv_tramp_gnd_a},  /* the provider: call (7745) */
    {0x6023dd27, {0x2c, 0x51, 0x1e, 0x90, 0x00}, drv_tramp_gnd_b},  /* the provider: mov 7761,d0; mov 0,a0 */
    {0x60467981, {0xdd, 0x28, 0x81, 0xbf, 0xff}, drv_tramp_gnd_c},  /* the still set-up: call (7745) */
    {0x602bbf01, {0xdd, 0xa8, 0x3b, 0xda, 0xff}, drv_tramp_gnd_d},  /* the shooting code's reader: call */
};
/* the shooting-kind function's GND test (mov (28,sp),a0; cmp 1,a0; bne): kind 37, GND, is a leftover of the OM-3 here (the
 * camera showed HDR and crashed after the shot; the camera keeps 2166 on after the CP strip leaves GND, and starts with it
 * on froze, with or without LIVEGND); drv_tramp_gnd_kind makes it 11, Live ND, while the force is set, else passes GND
 * over. In from core's start (drv_gnd_guard), whatever the modules */
#define GND_KIND_SITE 0x602debb3u
extern void drv_tramp_gnd_kind(void);
static u32 gnd_guard_in;

/* Core's start: the shot kind never 37. 0, or as drv_code_jump (nothing changed) */
int drv_gnd_guard(void)
{
    static const u8 kind[5] = {0x5c, 0x1c, 0xb0, 0x01, 0xc9};
    int rc;

    if (gnd_guard_in)
        return 0;
    *(volatile u32 *)((u32)drv_gnd_force + UNCACHED) = 0;
    rc = drv_code_jump(GND_KIND_SITE, kind, (void *)drv_tramp_gnd_kind);
    gnd_guard_in = !rc;
    return rc;
}

static void gnd_force_set(u32 number)
{
    *(volatile u32 *)((u32)drv_gnd_force + UNCACHED) = number;
}

static volatile ndp_t *ndp;                 /* set once, before the hooks */
static u32 ndp_log;
static void gm_setup(volatile ndp_t *p);

static void ndp_put(volatile ndp_ev *list, volatile u32 *n, u32 max, u32 kind, u32 a, u32 b, u32 c)
{
    u32 i = *n, t = drv_ticks();

    if (i < max) {
        list[i].t = t;
        list[i].kind = kind;
        list[i].a = a;
        list[i].b = b;
        list[i].c = c;
    }
    *n = i + 1;
    ndp->last = t;
}

static void ndp_task(volatile ndp_t *p, u32 kind, u32 a, u32 b, u32 c)
{
    ndp_put(p->tev, &p->ntev, NDP_TEV, kind, a, b, c);
}

static void ndp_summary(volatile ndp_t *p, u32 outcome, u32 merged)
{
    volatile ndp_sum *s;

    if (p->shead - p->stail >= NDP_SUMS)
        return;
    s = &p->sums[p->shead % NDP_SUMS];
    s->nd = p->nd;
    s->outcome = outcome;
    s->frames = p->frames < 255 ? p->frames : 255;
    s->merged = merged < 255 ? merged : 255;
    s->gnd = p->gnd;
    s->rows = s->skip = s->ms = 0;
    s->clip = 0;
    s->lit = s->dark = 0;
    s->bus = s->f0 = 0;
    if (p->gnd && outcome == OUT_MERGED) {
        s->rows = p->gm[GM_ROWS_DONE];
        s->skip = p->gm[GM_SKIP] + p->gm[GM_NOMAP];
        s->ms = p->gm[GM_US] / 1000u;
        s->clip = p->gm[GM_CLIP];
        s->lit = p->gm[GM_LIT_N] ? p->gm[GM_LIT_SUM] / p->gm[GM_LIT_N] : 0;
        s->dark = p->gm[GM_DARK_N] ? p->gm[GM_DARK_SUM] / p->gm[GM_DARK_N] : 0;
        s->bus = p->gm[GM_BUS];
        s->f0 = p->gm[GM_F0];
    }
    p->shead++;
}

static void item_set(volatile ndp_item *d, u32 id, const volatile u16 *w, u32 own, u32 n)
{
    u32 k;

    d->id = id;
    for (k = 0; k < 4; k++)
        d->w[k] = w[k];
    d->own = own;
    d->n = n;
}

static void item_copy(volatile ndp_item *d, const volatile ndp_item *s)
{
    item_set(d, s->id, s->w, s->own, s->n);
}

static void item_release(volatile ndp_t *p, const volatile ndp_item *it)
{
    if (it->own) {
        drv_fw_buf_release(it->id);
        p->freed++;
    }
}

static void list_drop(volatile ndp_item *l, volatile u32 *n, u32 at, u32 count)
{
    u32 i;

    for (i = at; i + count < *n; i++)
        item_copy(&l[i], &l[i + count]);
    *n -= count;
}

/* Our job of n items into buffer out, with this shot's words. 1 posted */
static int ndp_post(volatile ndp_t *p, const volatile ndp_item *in, u32 n, u32 out)
{
    volatile u16 *q16 = (volatile u16 *)p->param;
    u32 i, k, rc;

    if (p->ended != p->posted || !n || n > NDP_FULL)
        return 0;
    for (i = 0; i < NDP_PARAM_WORDS; i++)
        p->param[i] = 0;
    for (i = 0; i < n; i++) {
        p->param[3 * i] = drv_fw_buf_addr(in[i].id);
        for (k = 0; k < 4; k++)
            q16[6 * i + 2 + k] = in[i].w[k];
    }
    p->param[NDP_P_OUT] = drv_fw_buf_addr(out);
    p->param[NDP_P_N] = n;
    for (i = 0; i < 3; i++)
        p->param[NDP_P_K + i] = p->k[i];
    for (i = 0; i < 4; i++)
        q16[NDP_P_RECT16 + i] = p->rect[i];
    for (i = 0; i < 19; i++)
        p->rec[i] = 0;
    p->rec[0] = (u32)drv_tramp_ndp_done;
    p->rec[1] = (u32)p;
    p->rec[2] = (u32)p->param;
    rc = drv_fw_nd_merge(p->rec);
    ndp_task(p, EV_SUBMIT, n, out, (u32)in[0].id << 16 | rc);
    if (rc)
        return 0;
    p->posted++;
    return 1;
}

/* The job of jin[0..n-1] into a new buffer of the pool (frames: their sum). 1 running */
static int ndp_start(volatile ndp_t *p, u32 n, u32 frames)
{
    u16 id;

    if (drv_fw_buf_alloc(NDP_POOL, &id)) {
        ndp_task(p, EV_NOALLOC, n, 0, drv_fw_buf_free(NDP_POOL));
        return 0;
    }
    item_set(&p->jout, id, p->jin[0].w, 1, frames);
    if (!ndp_post(p, p->jin, n, id)) {
        drv_fw_buf_release(id);
        p->bad = 1;
        return 0;
    }
    p->busy = 1;
    p->jn = n;
    return 1;
}

/* Our jobs ended (callbacks counted) within NDP_WAIT_MS; 1 all ended */
static int ndp_wait(volatile ndp_t *p)
{
    u32 t = drv_ticks();

    while (p->ended != p->posted && drv_ticks_since(t) < NDP_WAIT_MS * 1000u)
        drv_sleep(1);
    ndp_task(p, EV_WAIT, p->ended == p->posted, 0, drv_ticks_since(t));
    return p->ended == p->posted;
}

/* Task (ISEQ): the ended job retired (its inputs given back, its output a result), then the next one started: two results
 * of the same frames first, else the first NDP_GROUP frames waiting once `lag` more have come in */
static void ndp_pump(volatile ndp_t *p, u32 lag)
{
    u32 i, j;

    if (p->busy) {
        if (p->ended != p->posted)
            return;
        p->busy = 0;
        for (i = 0; i < p->jn; i++)
            item_release(p, &p->jin[i]);
        if (p->failed) {                    /* ended, but no merge: its inputs and output back, the picture lost */
            p->bad = 1;
            item_release(p, &p->jout);
            return;
        }
        if (p->nres < NDP_RES) {
            item_copy(&p->res[p->nres++], &p->jout);
        } else {
            item_release(p, &p->jout);
            p->bad = 1;
        }
        ndp_task(p, EV_RETIRE, p->jn, p->jout.id, drv_fw_buf_free(NDP_POOL));
    }
    if (p->bad)
        return;
    for (i = 0; i < p->nres; i++)
        for (j = i + 1; j < p->nres; j++)
            if (p->res[i].n == p->res[j].n) {
                item_copy(&p->jin[0], &p->res[i]);
                item_copy(&p->jin[1], &p->res[j]);
                if (ndp_start(p, 2, p->res[i].n + p->res[j].n)) {
                    list_drop(p->res, &p->nres, j, 1);
                    list_drop(p->res, &p->nres, i, 1);
                }
                return;
            }
    if (p->npend >= NDP_GROUP + lag) {
        for (i = 0; i < NDP_GROUP; i++)
            item_copy(&p->jin[i], &p->pend[i]);
        if (ndp_start(p, NDP_GROUP, NDP_GROUP))
            list_drop(p->pend, &p->npend, 0, NDP_GROUP);
    }
}

/* Every buffer of ours given back (not while a job of ours may still write); count. A posted job owns its inputs jin[0..jn)
 * (out of the lists) and its output jout */
static u32 ndp_give_back(volatile ndp_t *p)
{
    u32 i, n = p->freed;

    if (p->busy && p->ended != p->posted) {
        p->stuck = 1;
        nd_long_set(0);                     /* the camera's own merge from now on: frames of 1/8 s at most */
        return 0;
    }
    if (p->busy) {
        for (i = 0; i < p->jn; i++)
            item_release(p, &p->jin[i]);
        item_release(p, &p->jout);
        p->busy = 0;
    }
    for (i = 0; i < p->npend; i++)
        item_release(p, &p->pend[i]);
    for (i = 0; i < p->nres; i++)
        item_release(p, &p->res[i]);
    p->npend = p->nres = 0;
    return p->freed - n;
}

/* The handler's context (0x6067d6f8), else the frame's */
static u32 ndp_hctx(u32 ctx)
{
    u32 h = *(volatile u32 *)NDP_HCTX;

    return h ? h : ctx;
}

/* This shot's words, as the merge handler (0x6067c33a) will make them. 1 made */
static int ndp_limits(volatile ndp_t *p, u32 ctx)
{
    volatile u16 *wb = (volatile u16 *)(NDP_WB + 50), *w;
    u32 g[4], m, x, i, rc, h = ndp_hctx(ctx), lw;

    w = (volatile u16 *)(h + NDP_CTX_WORDS);
    lw = *(volatile u16 *)(h + NDP_CTX_LEVEL);
    for (i = 0; i < 4; i++)
        g[i] = 2u * wb[i];                  /* +50, +52, +54, +56 */
    if (!g[0] || !g[1] || !g[2] || !g[3]) {
        ndp_task(p, EV_LIMITS, 0, lw, g[0] | g[3] << 16);
        return 0;
    }
    p->blk[0] = g[0];
    p->blk[1] = g[3];
    p->blk[2] = g[1];
    p->blk[3] = g[2];
    for (i = 0; i < 4; i++)
        p->blk[4 + i] = w[i];
    p->blk[8] = lw << 2;
    p->blk[9] = 0;
    rc = lw ? drv_fw_nd_limit(p->blk) : 1;
    if (!rc && p->blk[9])
        x = p->blk[9];                      /* the firmware's own: what its merge handler will make */
    else
        x = p->lvl ? p->lvl : NDP_LEVEL;    /* the level of the firmware's last light request, else the one seen always */
    m = g[1] < g[2] ? g[1] : g[2];
    for (i = 0; i < 4; i++)
        p->rect[i] = (x * m / g[i]) >> 2;
    p->k[0] = p->k[1] = NDP_K01;
    p->k[2] = NDP_K2;
    p->have = 1;
    ndp_task(p, EV_LIMITS, 1 | (rc || !p->blk[9]) << 1, x, g[0] | g[3] << 16);
    return 1;
}

/* Light frame idx of buffer id: 1 taken (the firmware's add returns at once) */
static u32 ndp_take_frame(volatile ndp_t *p, u32 idx, u32 id, u32 ctx)
{
    const volatile u16 *w = (const volatile u16 *)(ctx + NDP_CTX_WORDS);
    u32 n;

    if (!idx) {
        if (p->take) {                      /* a composition before that never came to its request */
            n = ndp_give_back(p);
            ndp_task(p, EV_LEFT, 0, 0, n);
            ndp_summary(p, OUT_NEVER, 0);
        }
        p->take = 0;
        /* Live GND's shot: the frames our hook asked for (drv_gnd_force, the GND number); else the camera's Live ND */
        p->gnd = p->gnd_on ? *(volatile u32 *)((u32)drv_gnd_force + UNCACHED) : 0;
        p->nd = p->gnd ? p->gnd : drv_setting_read(ID_ND);
        if (p->gnd)
            gm_setup(p);
        else if (p->nd <= ND_STOCK_MAX || !p->merge) {  /* the camera's own: ND2..ND16, ND32 and ND64 without merge */
            if (ndp_log)
                ndp_task(p, EV_TAKE, 0, id, p->nd | 0x40);
            return 0;
        }
        if (!p->stuck)
            p->posted = p->ended = p->failed = 0;
        p->take = !p->stuck;
        p->bad = p->busy = 0;
        p->npend = p->nres = p->freed = p->dropped = 0;
        ndp_task(p, EV_TAKE, p->take, id, p->nd);
        if (!p->take) {
            ndp_summary(p, OUT_STUCK, 0);
            return 0;
        }
        item_set(&p->f0, id, w, 0, 1);
        item_copy(&p->pend[p->npend++], &p->f0);
        return 0;                           /* the firmware's own list: frame 0 alone */
    }
    if (!p->take)
        return 0;
    if (idx == 1 && !ndp_limits(p, ctx) && !p->have) {
        p->take = 0;                        /* nothing taken yet: the firmware's composition from here, as without us */
        p->npend = 0;
        ndp_task(p, EV_TAKE, 0, id, p->nd | 0x80);
        ndp_summary(p, OUT_NOWB, 0);
        return 0;
    }
    if (p->bad || p->npend >= NDP_PEND) {
        drv_fw_buf_release(id);             /* the frame lost, its buffer back in the pool */
        p->dropped++;
        ndp_task(p, EV_DROP, idx, id, p->bad);
    } else {
        item_set(&p->pend[p->npend++], id, w, 1, 1);
    }
    ndp_pump(p, NDP_LAG);
    return 1;
}

static u32 ndp_gcd(u32 a, u32 b)
{
    u32 t;

    while (b) {
        t = a % b;
        a = b;
        b = t;
    }
    return a;
}

/* At the end: the results and frames left merged into one, two at a time, the fewest frames first, each input repeated as
 * many times as its frames weigh against the other's (16 inputs at most: the weights rounded beyond). 1 one left */
static int ndp_finish(volatile ndp_t *p)
{
    u32 i, j, k, a, b, wa, wb, g;

    if (p->nres + p->npend > NDP_RES)
        return 0;
    for (i = 0; i < p->npend; i++)
        item_copy(&p->res[p->nres++], &p->pend[i]);
    p->npend = 0;
    while (p->nres > 1) {
        for (i = 0, k = 1; k < p->nres; k++)
            if (p->res[k].n < p->res[i].n)
                i = k;
        for (j = i ? 0 : 1, k = 0; k < p->nres; k++)
            if (k != i && p->res[k].n < p->res[j].n)
                j = k;
        a = p->res[i].n;
        b = p->res[j].n;
        g = ndp_gcd(a, b);
        wa = a / g;
        wb = b / g;
        if (wa + wb > NDP_FULL) {
            wa = (NDP_FULL * a + (a + b) / 2) / (a + b);
            if (!wa)
                wa = 1;
            if (wa > NDP_FULL - 1)
                wa = NDP_FULL - 1;
            wb = NDP_FULL - wa;
        }
        for (k = 0; k < wa; k++)
            item_copy(&p->jin[k], &p->res[i]);
        for (k = 0; k < wb; k++)
            item_copy(&p->jin[wa + k], &p->res[j]);
        if (!ndp_start(p, wa + wb, a + b))
            return 0;
        p->jn = 0;                          /* its inputs stay in res until it ended: each given back once */
        if (!ndp_wait(p) || p->failed)
            return 0;
        p->busy = 0;
        item_release(p, &p->res[i]);
        item_release(p, &p->res[j]);
        list_drop(p->res, &p->nres, i > j ? i : j, 1);
        list_drop(p->res, &p->nres, i > j ? j : i, 1);
        item_copy(&p->res[p->nres++], &p->jout);
        ndp_task(p, EV_RETIRE, wa + wb, p->jout.id, drv_fw_buf_free(NDP_POOL));
    }
    return p->nres == 1;
}

/* Live GND's window: the bank mapped now (its window address, 0 - none) and the counts */
typedef struct {
    u32 bank, win, maps, map_us, nomap;
} gm_win;

static void gm_unmap(gm_win *m)
{
    if (m->win)
        drv_fw_win_unmap(m->win);
    m->win = 0;
}

/* Where the CPU reaches the row at bus (GM_PITCH bytes), past the cache: the DRAM's uncached alias, or the window of its
 * bank (mapped if another one or none is); 0 - not reachable (a row across two banks, the map refused) */
static volatile u32 *gm_at(gm_win *m, u32 bus)
{
    u32 k = op_bus_kind(bus, GM_PITCH), t, i, w = 0;

    if (k == OP_BUS_DIRECT)
        return (volatile u32 *)op_direct(bus);
    if (k != OP_BUS_WINDOW)
        return 0;
    if (!m->win || (bus & ~OP_BANK_MASK) != m->bank) {
        gm_unmap(m);
        t = drv_ticks();
        for (i = 0; i < 5; i++) {
            w = drv_fw_win_map(bus, GM_WIN_NOWAIT);
            if (w && !op_win_ok(bus, w)) {
                drv_fw_win_unmap(w);
                w = 0;
            }
            if (w)
                break;
            drv_sleep(1);
        }
        m->map_us += drv_ticks_since(t);
        if (!w) {
            m->nomap++;
            return 0;
        }
        m->maps++;
        m->win = w;
        m->bank = bus & ~OP_BANK_MASK;
    }
    return (volatile u32 *)((m->win & ~OP_BANK_MASK) | (bus & OP_BANK_MASK));
}

/* sin of a degrees (any), Q14 */
static s32 gm_sin(s32 a)
{
    s32 s = 1;

    a %= 360;
    if (a < 0)
        a += 360;
    if (a >= 180) {
        a -= 180;
        s = -1;
    }
    if (a > 90)
        a = 180 - a;
    return s * (s32)gm_sin90[a];
}

/* This shot's line from core's setting (ISEQ task, frame 0): d(x, y) = (x - cx) dx + (y - cy) dy, Q14 pixels, grows
 * towards the bright side */
static void gm_setup(volatile ndp_t *p)
{
    s32 a = p->gnd_angle, half = (s32)(p->gnd_width * (u32)GM_AH / 2000u);

    if (half < GM_HALF_MIN)
        half = GM_HALF_MIN;
    p->g_cx = GM_AX + GM_AW / 2;
    p->g_cy = GM_AY + (s32)(p->gnd_pos * (u32)GM_AH / 1000u);
    p->g_dx = -gm_sin(a);
    p->g_dy = gm_sin(a + 90);
    p->g_half = half;
}

/* The gain at d (Q14 pixels from the line), Q8: 256 on the dark side, 256 << n on the bright side, 2^(S(s) n) between
 * (s = 0..1 across 2 halfq, S the smoothstep 3s^2 - 2s^3: no kink where the transition starts and ends, which the eye
 * saw as a line); rcp = 2^30 / (2 halfq) */
static u32 gm_gain(s32 d, s32 halfq, u32 rcp, u32 n)
{
    s32 t = d + halfq;
    u32 i;

    if (t <= 0)
        return 256;
    if (t >= 2 * halfq)
        return 256u << n;
    i = ((u32)t >> 6) * rcp >> 16;
    if (i > 256)
        i = 256;
    i = i * i * (768u - 2u * i) >> 16;      /* smoothstep, 0..256 */
    if (n == 1)
        return gm_exp2[i];
    i *= 2;
    return i <= 256 ? gm_exp2[i] : 2u * gm_exp2[i - 256];
}

/* One 16-byte group of 10 codes: each over the black times its gain g[k] (Q8; 256 unchanged), clipped at ce (even
 * columns) or co (odd); bits 120..127 kept. The codes clipped */
static u32 gm_group(volatile u32 *gw, const u32 *g, u32 ce, u32 co)
{
    u32 w0 = gw[0], w1 = gw[1], w2 = gw[2], w3 = gw[3], v[10], k, x, lim, c = 0;

    v[0] = w0 & 0xfffu;
    v[1] = w0 >> 12 & 0xfffu;
    v[2] = (w0 >> 24 | w1 << 8) & 0xfffu;
    v[3] = w1 >> 4 & 0xfffu;
    v[4] = w1 >> 16 & 0xfffu;
    v[5] = (w1 >> 28 | w2 << 4) & 0xfffu;
    v[6] = w2 >> 8 & 0xfffu;
    v[7] = w2 >> 20 & 0xfffu;
    v[8] = w3 & 0xfffu;
    v[9] = w3 >> 12 & 0xfffu;
    for (k = 0; k < 10; k++) {
        if (g[k] == 256u || v[k] <= GM_BLACK)
            continue;
        x = GM_BLACK + ((v[k] - GM_BLACK) * g[k] >> 8);
        lim = k & 1 ? co : ce;
        if (x > lim) {
            x = lim;
            c++;
        }
        v[k] = x;
    }
    gw[0] = v[0] | v[1] << 12 | v[2] << 24;
    gw[1] = v[2] >> 8 | v[3] << 4 | v[4] << 16 | v[5] << 28;
    gw[2] = v[5] >> 4 | v[6] << 8 | v[7] << 20;
    gw[3] = v[8] | v[9] << 12 | (w3 & 0xff000000u);
    return c;
}

/* One 16-byte group of 10 codes at the full gain 2^n: each over the black shifted, clipped as gm_group. The codes clipped */
static u32 gm_group_full(volatile u32 *gw, u32 n, u32 ce, u32 co)
{
    u32 w0 = gw[0], w1 = gw[1], w2 = gw[2], w3 = gw[3], v[10], k, x, lim, c = 0;

    v[0] = w0 & 0xfffu;
    v[1] = w0 >> 12 & 0xfffu;
    v[2] = (w0 >> 24 | w1 << 8) & 0xfffu;
    v[3] = w1 >> 4 & 0xfffu;
    v[4] = w1 >> 16 & 0xfffu;
    v[5] = (w1 >> 28 | w2 << 4) & 0xfffu;
    v[6] = w2 >> 8 & 0xfffu;
    v[7] = w2 >> 20 & 0xfffu;
    v[8] = w3 & 0xfffu;
    v[9] = w3 >> 12 & 0xfffu;
    for (k = 0; k < 10; k++) {
        if (v[k] <= GM_BLACK)
            continue;
        x = GM_BLACK + ((v[k] - GM_BLACK) << n);
        lim = k & 1 ? co : ce;
        if (x > lim) {
            x = lim;
            c++;
        }
        v[k] = x;
    }
    gw[0] = v[0] | v[1] << 12 | v[2] << 24;
    gw[1] = v[2] >> 8 | v[3] << 4 | v[4] << 16 | v[5] << 28;
    gw[2] = v[5] >> 4 | v[6] << 8 | v[7] << 20;
    gw[3] = v[8] | v[9] << 12 | (w3 & 0xff000000u);
    return c;
}

/* The gain map on the picture in buffer id (ISEQ task, CPU 0; the firmware has not seen the picture yet) */
static void gm_run(volatile ndp_t *p, u32 id)
{
    volatile u32 *gm = p->gm, *r;
    gm_win m = {0, 0, 0, 0, 0};
    s32 halfq = p->g_half * GM_Q, dx = p->g_dx, d0, d1, da, db;
    u32 bus = drv_fw_buf_addr(id), n = p->gnd, rcp = (1u << 30) / (u32)(2 * halfq), g[10], clip[4], y, i, k, t, c = 0,
        since = 0, ce, co, groups = 0, full = 256u << n, gr;

    for (i = 0; i < GM_WORDS; i++)
        gm[i] = 0;
    for (i = 0; i < 4; i++)
        clip[i] = p->rect[i] && p->rect[i] < GM_MAX ? p->rect[i] : GM_MAX;
    t = drv_ticks();
    for (y = 0; y < GM_ROWS; y++) {
        d0 = -p->g_cx * dx + ((s32)y - p->g_cy) * p->g_dy;
        d1 = d0 + (s32)(GM_WIDTH - 1) * dx;
        if ((d0 > d1 ? d0 : d1) <= -halfq) {  /* the dark side: as merged; test: every 64th row's mean */
            if (!(y & 63) && (r = gm_at(&m, bus + y * GM_PITCH)) != 0)
                for (i = 0; i < GM_GROUPS; i += 8) {
                    gm[GM_DARK_SUM] += r[4u * i] & 0xfffu;
                    gm[GM_DARK_N]++;
                }
            continue;
        }
        if (!(since++ % GM_CHUNK))
            gm_unmap(&m);
        r = gm_at(&m, bus + y * GM_PITCH);
        if (!r) {
            gm[GM_SKIP]++;
            continue;
        }
        ce = clip[(y & 1) << 1];
        co = clip[(y & 1) << 1 | 1];
        if (!(y & 63))                      /* test: the mean code before the gain */
            for (i = 0; i < GM_GROUPS; i += 8) {
                gm[GM_LIT_SUM] += r[4u * i] & 0xfffu;
                gm[GM_LIT_N]++;
            }
        if (!dx) {                          /* a level line: one gain for the row */
            gr = gm_gain(d0, halfq, rcp, n);
            if (gr == full)
                for (i = 0; i < GM_GROUPS; i++)
                    c += gm_group_full(r + 4u * i, n, ce, co);
            else if (gr != 256u) {
                for (k = 0; k < 10; k++)
                    g[k] = gr;
                for (i = 0; i < GM_GROUPS; i++)
                    c += gm_group(r + 4u * i, g, ce, co);
            }
            groups += GM_GROUPS;
            gm[GM_ROWS_DONE]++;
            continue;
        }
        for (i = 0, da = d0; i < GM_GROUPS; i++, da += 10 * dx) {
            db = da + 9 * dx;
            if ((da > db ? da : db) <= -halfq)
                continue;
            if ((da < db ? da : db) >= halfq) {
                c += gm_group_full(r + 4u * i, n, ce, co);
            } else {
                for (k = 0; k < 10; k++)
                    g[k] = gm_gain(da + (s32)k * dx, halfq, rcp, n);
                c += gm_group(r + 4u * i, g, ce, co);
            }
            groups++;
        }
        gm[GM_ROWS_DONE]++;
    }
    gm_unmap(&m);
    gm[GM_US] = drv_ticks_since(t);
    gm[GM_MAPS] = m.maps;
    gm[GM_MAP_US] = m.map_us;
    gm[GM_NOMAP] = m.nomap;
    gm[GM_CLIP] = c;
    gm[GM_GROUPS_DONE] = groups;
    gm[GM_BUS] = bus;
}

/* At the firmware's light request q (its list: frame 0 alone): ours finished into one picture, handed to the list as its
 * 2nd entry, and q changed to it twice */
static void ndp_take_end(volatile ndp_t *p, volatile u32 *q)
{
    volatile ndp_item *f;
    volatile u16 *e;
    u32 i, n, guard;

    p->take = 0;
    for (guard = 0; guard < 2 * NDP_PEND + NDP_RES; guard++) {
        if (p->busy && !ndp_wait(p))
            break;
        ndp_pump(p, 0);                     /* the exposure over: every frame written */
        if (!p->busy)
            break;
    }
    if (p->busy || p->bad || !ndp_finish(p))
        goto fail;
    f = &p->res[0];
    if (p->gnd) {
        gm_run(p, f->id);                   /* Live GND: the gain map, before the firmware sees the picture */
        p->gm[GM_F0] = f->id == p->f0.id;
    }
    if (f->id != p->f0.id) {                /* the firmware's list: frame 0 and our picture, both freed by it */
        e = (volatile u16 *)(NDP_ENTRY + 10);
        e[0] = f->id;
        for (i = 0; i < 4; i++)
            e[1 + i] = f->w[i];
        *(volatile u16 *)NDP_COUNT = 2;
    }
    for (i = 0; i < NDP_P_OUT; i++)
        q[i] = 0;
    for (i = 0; i < 2; i++) {
        q[3 * i] = drv_fw_buf_addr(f->id);
        ((volatile u16 *)q)[6 * i + 2] = f->w[0];
        ((volatile u16 *)q)[6 * i + 3] = f->w[1];
        ((volatile u16 *)q)[6 * i + 4] = f->w[2];
        ((volatile u16 *)q)[6 * i + 5] = f->w[3];
    }
    q[NDP_P_N] = 2;
    ndp_task(p, EV_TAKEN, f->n, f->id, p->frames);
    ndp_summary(p, OUT_MERGED, f->n);
    p->npend = p->nres = 0;                 /* the picture is the firmware's now */
    return;
fail:
    n = ndp_give_back(p);
    ndp_task(p, EV_FAIL, p->stuck, n, p->bad);
    ndp_summary(p, p->stuck ? OUT_STUCK : OUT_FAILED, 0);
}

u32 drv_ndp_frame(u32 type, u32 id, u32 ctx)
{
    volatile ndp_t *p = ndp;
    u32 idx;

    if (!p || drv_cpu())
        return 0;
    if (type) {
        if (ndp_log)
            ndp_task(p, EV_DARK, p->dark, id, drv_fw_buf_free(NDP_POOL));
        p->dark++;
        return 0;
    }
    if (!*(volatile u16 *)NDP_COUNT)        /* a new composition */
        p->frames = p->dark = 0;
    idx = p->frames++;
    if (ndp_log)
        ndp_task(p, EV_LIGHT, idx, id, drv_fw_buf_free(NDP_POOL));
    return ndp_take_frame(p, idx, id, ctx);
}

void drv_ndp_req(u32 req)
{
    volatile ndp_t *p = ndp;
    volatile u32 *r = (volatile u32 *)req, *q;
    volatile u16 *q16;
    u32 i;

    if (!p || drv_cpu() || !r || !r[2])
        return;
    q = (volatile u32 *)r[2];
    q16 = (volatile u16 *)q;
    if (r[0] != NDP_LIGHT_CB) {
        if (ndp_log)
            ndp_task(p, EV_REQ, 1, q[NDP_P_N], (u32)q);
        return;
    }
    ndp_task(p, EV_REQ, 0, q[NDP_P_N], (u32)q);
    i = q16[NDP_P_RECT16 + 1] > q16[NDP_P_RECT16 + 2] ? q16[NDP_P_RECT16 + 1] : q16[NDP_P_RECT16 + 2];
    if (i && i < 0x4000)                    /* the green of min(g1, g2): the level >> 2 */
        p->lvl = i << 2 | 2;
    if (!p->take)
        return;
    if (ndp_log) {                          /* ours against the firmware's */
        ndp_task(p, EV_LIMITS, 4, p->rect[0], p->rect[1] | (u32)p->rect[2] << 16);
        ndp_task(p, EV_LIMITS, 5, p->rect[3], p->k[0] | p->k[2] << 16);
        ndp_task(p, EV_LIMITS, 6, q16[NDP_P_RECT16], q16[NDP_P_RECT16 + 1] | (u32)q16[NDP_P_RECT16 + 2] << 16);
        ndp_task(p, EV_LIMITS, 7, q16[NDP_P_RECT16 + 3], q[NDP_P_K] | q[NDP_P_K + 2] << 16);
    }
    ndp_take_end(p, q);
}

void drv_ndp_fwdone(u32 result, u32 dark)
{
    if (ndp && !drv_cpu())
        ndp_put(ndp->iev, &ndp->niev, NDP_IEV, EV_FWDONE, dark, 0, result);
}

/* Any CPU, any task: the pointer is set once before the hooks, so a CPU that does not see it yet only misses the record;
 * two CPUs at once may write the same entry */
void drv_ndp_alloc(u32 pool, u32 caller)
{
    volatile ndp_t *p = ndp;

    if (p && (pool & 0xff00) == NDP_POOL)
        ndp_put(p->aev, &p->naev, NDP_AEV, EV_ALLOC, drv_cpu(), pool, caller);
}

void drv_ndp_done(u32 result)
{
    volatile ndp_t *p = ndp;

    if (!p || drv_cpu())
        return;
    if (result)
        p->failed++;
    p->ended++;
    if (ndp_log)
        ndp_put(p->iev, &p->niev, NDP_IEV, EV_DONE, 0, 0, result);
}

/* The merge's hooks in, once (and the log's, once asked for): 0, or as drv_nd_install (1 unexpected bytes, 2), -1 no
 * memory. Core task */
static int ndp_install(u32 log)
{
    static const u8 frame[5] = {0x93, 0x86, 0x83, 0x9a, 0x00};
    static const u8 req[5] = {0x93, 0x0c, 0x00, 0x42, 0x04};
    static const u8 done[5] = {0xcf, 0xe0, 0xf8, 0xfe, 0xb0};
    static const u8 alloc[5] = {0x43, 0x18, 0xfc, 0xcf, 0x02};
    volatile ndp_t *p = ndp;
    u32 i;
    int rc = 0;

    if (!p) {
        p = mem_alloc(sizeof(ndp_t));
        if (!p)
            return -1;
        for (i = 0; i < sizeof(ndp_t) / 4; i++)
            ((volatile u32 *)p)[i] = 0;
        ndp = p;                            /* before the hooks: they look at it */
    }
    if (log && !p->logged) {                /* these only record */
        rc = drv_code_jump(NDP_LDONE_SITE, done, (void *)drv_tramp_ndp_ldone);
        if (!rc)
            rc = drv_code_jump(NDP_DDONE_SITE, done, (void *)drv_tramp_ndp_ddone);
        if (!rc)
            rc = drv_code_jump(NDP_ALLOC_SITE, alloc, (void *)drv_tramp_ndp_alloc);
        if (rc)
            return rc == 1 ? 1 : 2;
        p->logged = 1;
        ndp_log = 1;
    }
    if (!p->hooks) {
        rc = drv_code_jump(NDP_REQ_SITE, req, (void *)drv_tramp_ndp_req);
        if (!rc)                            /* the frame's last: until it is in, the request's hook sees no shot of ours */
            rc = drv_code_jump(NDP_FRAME_SITE, frame, (void *)drv_tramp_ndp_frame);
        if (rc)
            return rc == 1 ? 1 : 2;         /* those in stay: without the frame's they do nothing */
        p->hooks = 1;
    }
    return 0;
}

/* Every frame of ND32 and ND64 merged; log: every event of those shots (and of Live GND's) to the log, the end callbacks
 * and the pool's allocations too (0, or as ndp_install; -1 also: ND32 and ND64 not installed) */
int drv_nd_merge(u32 log)
{
    int rc;

    if (!max)
        return -1;
    rc = ndp_install(log);
    if (rc || ndp->merge)
        return rc;
    ndp->merge = 1;
    nd_long_set(1);
    log_printf(OMK_LOG_INFO, "live nd: every frame of %s merged by OMKit, frames up to %s (60 s in all)%s",
               max > 5 ? "ND32 and ND64" : "ND32", max > 5 ? "2 s at ND32, 1 s at ND64" : "2 s",
               log ? "; every shot's events to the log" : "");
    return 0;
}

/* Live GND: on - GND2 and GND4 in the CP strip (and the CP Button Settings), their shots made from the next one, with the
 * line through the area's centre at position per mille of its height from the top, turned by angle degrees clockwise,
 * its transition width per mille of the height (core checked them); off - the cells out again. 0, or as ndp_install
 * (1 - 2228's record not as expected, 2 - the shot kind's guard or a call's jump not in: the force never set) */
int drv_nd_gnd(u32 on, u32 position, s32 angle, u32 width)
{
    u32 i;
    int rc = ndp_install(0);

    if (rc)
        return rc;
    if (on && !ndp->prop) {                 /* in once, idle until the service sets the word */
        if (!cp_rec_ok())
            return 1;
        if (!gnd_guard_in)                  /* the shot kind must follow the force: core's start put it in */
            return 2;
        gnd_force_set(0);                   /* each trampoline is the firmware's call while the word is 0 */
        for (i = 0; i < sizeof(gnd_sites) / sizeof(gnd_sites[0]); i++) {
            rc = drv_code_jump(gnd_sites[i].site, gnd_sites[i].before, (void *)gnd_sites[i].tramp);
            if (rc && !(rc == 1 && gnd_sites[i].before[0] != *(volatile u8 *)(gnd_sites[i].site + UNCACHED) &&
                        *(volatile u8 *)(gnd_sites[i].site + UNCACHED) == 0xdc))
                return 2;                   /* (a site already ours, from an earlier call, is fine) */
        }
        ndp->prop = 1;
    }
    if (!on)
        gnd_force_set(0);
    if (gnd_cp != on && cp_rec_ok()) {
        gnd_cp = on;
        cp_apply();
    }
    ndp->gnd_pos = position;
    ndp->gnd_angle = angle;
    ndp->gnd_width = width;
    ndp->gnd_on = on;                       /* last: the ISEQ task takes the rest at a shot's frame 0 */
    return 0;
}

/* Live GND: the force word from the CP choice (2228 at GND2 or GND4), the camera's GND setting, its Live ND (1709) and the
 * mode dial, logged at each change. 1709 on is required: the camera sets its memory up for a Live ND shot only then (in
 * S and M the strip's GND leaves it on when reached from a Live ND step; A and P always clear it). A shot made with 1709
 * off took a buffer something else wrote too: the picture in bands of garbage, and the freezes in A after the shot.
 * Core loop */
void drv_nd_gnd_service(void)
{
    volatile ndp_t *p = ndp;
    u32 mode, nd_on, nd_n, cp, on, number, filter, force = 0, state;

    if (!p || !p->prop)
        return;
    mode = drv_setting_read(ID_EXPOSE);
    nd_on = drv_setting_read(ID_ND_ON);
    nd_n = drv_setting_read(ID_ND);
    cp = drv_setting_read(ID_CP);
    on = drv_setting_read(ID_GND_ON);
    number = drv_setting_read(ID_GND_NUMBER);
    filter = drv_setting_read(ID_GND_FILTER);
    if (p->gnd_on && (cp == CP_GND2 || cp == CP_GND4) && on == 1 && (number == 1 || number == 2) && nd_on == 1 &&
        mode >= EXPOSE_P && mode <= EXPOSE_M)
        force = number;
    if (*(volatile u32 *)((u32)drv_gnd_force + UNCACHED) != force)
        gnd_force_set(force);
    state = (mode & 0xff) | (nd_on & 1) << 8 | (on & 0xf) << 12 | (number & 0xf) << 16 | (filter & 0xf) << 20 |
            force << 24 | (cp & 0xf) << 28;
    state ^= (nd_n & 0xf) << 9;
    if (p->seen == state + 1)
        return;
    p->seen = state + 1;
    log_printf(OMK_LOG_INFO, "live gnd: mode %u (P3 A4 S5 M6), CP %u (GND2 9, GND4 10), GND %s (%u), number %u, filter %u, "
               "Live ND %s, step %u: %s", mode, cp,
               on == 1 ? "on" : "off", on, number, filter, nd_on == 1 ? "on" : "off", nd_n,
               force ? (force == 1 ? "GND2, 2 frames" : "GND4, 4 frames") :
               cp != CP_GND2 && cp != CP_GND4 ? "no GND (not chosen in the CP strip)" :
               on != 1 ? "no GND (2166 off)" :
               number != 1 && number != 2 ? "no GND (only GND2 and GND4)" :
               nd_on != 1 ? "no GND: the camera's Live ND off (reach GND from a Live ND step, S or M)" :
               "no GND in this mode (P, A, S and M only)");
}

static const char *const ndp_outcomes[] = {"?", "merged", "the camera's own merge: a job of ours never ended (until the "
                                           "camera restarts; frames of 1/8 s at most again)",
                                           "the camera's own merge: no white balance at frame 1",
                                           "our merge failed: the picture holds the first frame alone",
                                           "the shot ended before its merge"};

static void ndp_line(const volatile ndp_ev *e, u32 t0)
{
    u32 us = (e->t - t0) & DRV_TICKS_MASK, ms = us / 1000, f = us % 1000;

    switch (e->kind) {
    case EV_LIGHT:
    case EV_DARK:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms %s %u, buffer %04x, pool free %u", ms, f,
                   e->kind == EV_LIGHT ? "light" : "dark", e->a, e->b, e->c);
        break;
    case EV_TAKE:
        if (e->c & 0x40)
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms ND%u, frame 0 in buffer %04x: the camera's own merge (ND16 "
                       "and below)", ms, f, 1u << (e->c & 0x3f), e->b);
        else if (e->c & 0x80)
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms ND%u, frame 1 (buffer %04x): no white balance and no shot "
                       "before: the camera's own merge from here", ms, f, 1u << (e->c & 0x7f), e->b);
        else
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms ND%u, frame 0 in buffer %04x: %s", ms, f, 1u << e->c, e->b,
                       e->a ? "ours" : "the camera's own (a job of ours never ended)");
        break;
    case EV_LIMITS:
        if (!e->a)
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms no white balance words at frame 1 (level word %u, red %u "
                       "blue %u): %s", ms, f, e->b, e->c & 0xffff, e->c >> 16, ndp->have ? "the shot before's words" : "-");
        else if (e->a < 4)
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms level %u (%s), white balance words x2 red %u blue %u", ms,
                       f, e->b, e->a & 2 ? "not the firmware's: the last seen" : "the firmware's", e->c & 0xffff,
                       e->c >> 16);
        else if (e->a == 4 || e->a == 6)
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms clip levels %s: %u %u %u", ms, f, e->a == 6 ?
                       "the firmware's" : "ours          ", e->b, e->c & 0xffff, e->c >> 16);
        else
            log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms   ... and %u; words %u, %u", ms, f, e->b, e->c & 0xffff,
                       e->c >> 16);
        break;
    case EV_RETIRE:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms ours ended: %u inputs, the result in %04x, pool free %u", ms, f,
                   e->a, e->b, e->c);
        break;
    case EV_NOALLOC:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms no buffer for our job of %u (pool free %u): later", ms, f, e->a,
                   e->c);
        break;
    case EV_DROP:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms frame %u (buffer %04x) lost: %s", ms, f, e->a, e->b,
                   e->c ? "a failure before" : "our list full");
        break;
    case EV_LEFT:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms %u buffers of the shot before given back", ms, f, e->c);
        break;
    case EV_TAKEN:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms the camera's request changed: our merge of %u of %u frames, "
                   "buffer %04x", ms, f, e->a, e->c, e->b);
        break;
    case EV_FAIL:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms our merge failed (%s): %u buffers given back, the request as it "
                   "was", ms, f, e->a ? "a job never ended" : e->c ? "a job failed" : "no buffer", e->b);
        break;
    case EV_ALLOC:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms allocation from %04x by %08x (CPU %u)", ms, f, e->b, e->c, e->a);
        break;
    case EV_REQ:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms request (%s), %u inputs, parameters %08x", ms, f,
                   e->a ? "dark" : "light", e->b, e->c);
        break;
    case EV_SUBMIT:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms ours: %u inputs (the first buffer %04x) into buffer %04x, post %x",
                   ms, f, e->a, e->c >> 16, e->b, e->c & 0xffff);
        break;
    case EV_WAIT:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms waited %u us for our jobs: %s", ms, f, e->c,
                   e->a ? "ended" : "NOT ended");
        break;
    default:
        log_printf(OMK_LOG_INFO, "live nd log: %6u.%03u ms %s%s, result %x", ms, f,
                   e->kind == EV_FWDONE ? "done" : "ours done", e->kind == EV_FWDONE ? (e->a ? " (dark)" : " (light)") : "",
                   e->c);
    }
}

/* Core loop: once the camera has been quiet a while after a shot, its summary (ND32 and ND64) and, with log, its events,
 * in time order */
void drv_nd_merge_service(void)
{
    volatile ndp_t *p = ndp;
    const volatile ndp_ev *list[3], *e, *best;
    volatile ndp_sum *s;
    u32 n[3], at[3] = {0, 0, 0}, t0 = 0, quiet, k, b, first = 1;

    if (!p || (!p->ntev && !p->niev && !p->naev && p->shead == p->stail))
        return;
    quiet = drv_ticks_since(p->last);
    if (quiet < NDP_QUIET_US || (ndp_log && !p->niev && quiet < NDP_WAIT_US))
        return;
    if (ndp_log && (p->ntev || p->niev || p->naev)) {
        list[0] = p->tev;
        list[1] = p->iev;
        list[2] = p->aev;
        n[0] = p->ntev < NDP_TEV ? p->ntev : NDP_TEV;
        n[1] = p->niev < NDP_IEV ? p->niev : NDP_IEV;
        n[2] = p->naev < NDP_AEV ? p->naev : NDP_AEV;
        for (k = 0; k < 3; k++)             /* the earliest event: the start */
            if (n[k] && (first || ((list[k][0].t - t0) & DRV_TICKS_MASK) > DRV_TICKS_MASK / 2)) {
                t0 = list[k][0].t;
                first = 0;
            }
        p->shots++;
        log_printf(OMK_LOG_INFO, "live nd log: shot %u, from %u us: %u task events, %u end callbacks, %u allocations from "
                   "%04x%s", p->shots, t0, p->ntev, p->niev, p->naev, NDP_POOL,
                   p->ntev > NDP_TEV || p->niev > NDP_IEV || p->naev > NDP_AEV ? " (not all kept)" : "");
        for (;;) {
            best = 0;
            b = 0;
            for (k = 0; k < 3; k++) {
                if (at[k] >= n[k])
                    continue;
                e = &list[k][at[k]];
                if (!best || ((e->t - t0) & DRV_TICKS_MASK) < ((best->t - t0) & DRV_TICKS_MASK)) {
                    best = e;
                    b = k;
                }
            }
            if (!best)
                break;
            at[b]++;
            ndp_line(best, t0);
        }
    }
    p->ntev = p->niev = p->naev = 0;
    while (p->stail != p->shead) {
        s = &p->sums[p->stail % NDP_SUMS];
        if (s->outcome == OUT_MERGED && s->gnd)
            log_printf(s->skip ? OMK_LOG_WARN : OMK_LOG_INFO, "live gnd: GND%u shot, %u of %u frames merged%s, the gain "
                       "map on %u rows in %u ms, %u codes clipped (mean %u lit, %u dark; %08x, %s)%s", 1u << s->gnd, s->merged, s->frames,
                       s->merged == s->frames ? "" : " (some lost)", s->rows, s->ms, s->clip, s->lit, s->dark, s->bus,
                       s->f0 ? "frame 0" : "merge",
                       s->skip ? " - SOME ROWS NOT REACHED: the gain missing there" : "");
        else if (s->outcome == OUT_MERGED)
            log_printf(OMK_LOG_INFO, "live nd: ND%u shot, %u of %u frames merged%s", 1u << s->nd, s->merged, s->frames,
                       s->merged == s->frames ? "" : " (some lost)");
        else if (s->gnd)
            log_printf(OMK_LOG_WARN, "live gnd: GND%u shot, %u frames: %s; no gain map", 1u << s->gnd, s->frames,
                       ndp_outcomes[s->outcome < sizeof(ndp_outcomes) / sizeof(ndp_outcomes[0]) ? s->outcome : 0]);
        else
            log_printf(OMK_LOG_WARN, "live nd: ND%u shot, %u frames: %s", 1u << s->nd, s->frames,
                       ndp_outcomes[s->outcome < sizeof(ndp_outcomes) / sizeof(ndp_outcomes[0]) ? s->outcome : 0]);
        p->stail++;
    }
}
