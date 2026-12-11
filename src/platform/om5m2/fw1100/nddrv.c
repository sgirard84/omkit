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
 *    up to 960 to our 240; at ND32 5 s both give 151, so not the cause). So the frames are held at 1/8 s at the longest
 *    above ND16. The exposure's own limit: rule 26 (Live ND on) of the Tv limit table 0x6058aa88 calls 0x6023bcc4, the
 *    slowest frame by number (ND2 32 s, ND4 16 s, ND8 8 s, any other 4 s; the OM-3 has ND32 2 s, ND64 1 s): there
 *    drv_tramp_nd_slow gives 5 and 6 1/8 s, so the program stops the aperture (A) or the shutter at ND32 4 s, ND64 8 s,
 *    as at ND16 60 s. Besides, drv_tramp_nd_total / drv_tramp_nd_frame in the lookups of frame -> total 0x6023c899 and
 *    total -> frame 0x6023c902 (the shutter speed shown, 0x614ba17d; call 131367) keep the same limit. ND2..ND16
 *    unchanged.
 * The values the firmware keeps (1710 = 5 or 6, the CP mode 7 or 8) outlive the module: without it the popup has an empty
 * row and the selector gives no ND (log 2319). Used on the camera (0.4.0 test release): the menus, the CP button, the
 * exposure. Not tried there yet: many 64-frame compositions (this camera has 3 DIGITAL_ND_9BIT_BAYER buffers, the OM-1 6),
 * the live view simulation (1711); the pictures below (emulator only) */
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
    static const u8 lookup[5] = {0x5c, 0x10, 0x15, 0xe5, 0xf4};
    static const u8 slow[5] = {0xf8, 0x40, 0x1d, 0xa0, 0x01};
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
    rec_put(REC_CP, cp_values[m - 5], CP_STOCK_VALUES + m - ND_STOCK_MAX, 2);
    if (cp_entry_stock())
        cp_entry_put();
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
#define PICS 4

typedef struct {
    u16 pic;                                /* the source; 0 - clear the rectangle */
    u8 sx0, sy0, sx1, sy1;                  /* its rectangle (the canvas's for a clear) */
    u8 dx, dy;
} pic_op;

typedef struct {
    u16 number, w, h;
    u8 sign;                                /* 1 - the shooting screen's outline */
    u8 nops;
    const pic_op *ops;
} pic_def;

static const pic_op strip64[] = {{9047, 0, 0, 79, 29, 0, 0}, {9047, 40, 31, 50, 52, 29, 31}, {9045, 35, 31, 46, 52, 43, 31}};
static const pic_op strip32[] = {{9047, 0, 0, 79, 29, 0, 0}, {9046, 36, 31, 46, 52, 30, 31}, {9044, 35, 31, 44, 52, 44, 31},
                                 {0, 30, 37, 33, 39, 0, 0},  {0, 30, 40, 32, 42, 0, 0},     {0, 30, 43, 34, 43, 0, 0},
                                 {0, 30, 44, 33, 46, 0, 0}};
static const pic_op sign64[] = {{8289, 2, 0, 30, 27, 0, 0}, {8289, 43, 0, 53, 27, 30, 0}, {8287, 42, 0, 52, 27, 43, 0}};
static const pic_op sign32[] = {{8289, 0, 0, 30, 27, 0, 0}, {8288, 43, 0, 52, 27, 32, 0}, {8286, 44, 0, 53, 27, 44, 0},
                                {0, 32, 8, 36, 10, 0, 0},   {0, 32, 11, 35, 11, 0, 0},   {0, 32, 12, 34, 14, 0, 0},
                                {0, 32, 15, 36, 18, 0, 0}};
/* ND32's first: with max 5 only those */
static const pic_def pic_defs[PICS] = {{9048, 80, 60, 0, 7, strip32}, {8290, 56, 28, 1, 7, sign32},
                                       {11396, 80, 60, 0, 3, strip64}, {11005, 56, 28, 1, 3, sign64}};

static u32 pic_obj[PICS];                   /* our objects (arena); 0 - not built */
static u8 pics_state;                       /* 0 not tried yet, 1 built, 2 given up */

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
        if (op->pic && pic_decode(op->pic, d->w, d->h, src))
            return 0;
        for (y = op->sy0; y <= op->sy1; y++)
            for (x = op->sx0; x <= op->sx1; x++)
                if (!op->pic)
                    cv[y * d->w + x] = 0;
                else if (src[y * d->w + x])
                    cv[(y - op->sy0 + op->dy) * d->w + x - op->sx0 + op->dx] = src[y * d->w + x];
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

static u32 pics_n(void)
{
    return max == ND_MAX ? PICS : PICS / 2;
}

/* Once, when the table is there: all of ours built, the table's numbers still the stub; otherwise none, given up */
static void pics_build(void)
{
    volatile const u32 *t = (volatile const u32 *)IMG_TABLE;
    u8 *cv, *src;
    u32 i;

    if (!table_ok())
        return;
    pics_state = 2;
    for (i = 0; i < pics_n(); i++)
        if (t[pic_defs[i].number] != IMG_STUB) {
            log_printf(OMK_LOG_WARN, "live nd: picture %u not the stub, no ND32/ND64 pictures", pic_defs[i].number);
            return;
        }
    cv = mem_alloc(2 * PIC_MAX);
    if (!cv)
        return;
    src = cv + PIC_MAX;
    for (i = 0; i < pics_n(); i++)
        if (!(pic_obj[i] = pic_build(&pic_defs[i], cv, src))) {
            log_printf(OMK_LOG_WARN, "live nd: picture %u could not be made, no ND32/ND64 pictures", pic_defs[i].number);
            mem_free(cv);
            for (i = 0; i < PICS; i++)
                pic_obj[i] = 0;             /* what was built stays in the arena: never in the table */
            return;
        }
    mem_free(cv);
    pics_state = 1;
}

/* Ours into the table where the stub is, the sign list's ND32 and ND64 choices at our numbers while they are the stub's
 * (GUI overlay data, CPU 0: ordinary writes). Count of words written */
static u32 pics_put(void)
{
    volatile u32 *t = (volatile u32 *)IMG_TABLE, *l = (volatile u32 *)LV_LIST;
    u32 i, n = 0;

    if (pics_state != 1 || !table_ok())
        return 0;
    for (i = 0; i < pics_n(); i++)
        if (t[pic_defs[i].number] == IMG_STUB) {
            t[pic_defs[i].number] = pic_obj[i];
            n++;
        }
    for (i = 0; i < 4; i++)
        if (l[4 * i] != 0xffff || l[4 * i + 3] != 8286 + i)
            return n;                       /* not the list we know */
    for (i = 4; i < 4 + pics_n() / 2; i++)
        if (l[4 * i] == 0xffff && l[4 * i + 3] == LV_STOCK_PIC) {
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

    if (!max)
        return 0;
    if (!pics_state)
        pics_build();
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
