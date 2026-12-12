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

/* The probe ([LIVEND] probe, core/nd.c): how the capture's composition (ISEQ, iseq_nd*) goes, to learn whether frames can
 * be merged while they come in (the way past the 16 frames of a composition). The ISEQ task (CPU 0) adds every frame with
 * 0x6067c8c9 (d0 0 light / 1 dark, d1 its buffer id; the light one at index (0xa273f7ee), entries {u16 id, x, y, w, h} at
 * 0xa273f7f0, the output's id at 0xa273f7ec, all set from the shot's start 0x6067c0e4); after the last frame 0x6067c9f2
 * builds the parameters of job 11 (0xa273f898 for light: per input {u32 address, u16 x, y, w, h}, +384 the output's
 * address, +396 the count, +400..408 three words, +412 four more) and asks for it with 0x6067ceea {callback, context,
 * parameters}; the engine ends in 0x6067cda6 (light) or 0x6067ce45 (dark), which set the ISEQ's event flag.
 * On the camera (ND16, 3 s: 16 frames 193 ms apart): every frame has a buffer of its own (17 with the output, about
 * 32.8 MB each), the firmware's job of 16 inputs takes 137 ms, one of ours of 2 inputs during the frames 30 ms.
 * Modes (all from the second shot on for our jobs: they take the three words and the four of the firmware's last light
 * request, and before that are skipped):
 *  - log: those four hooks record times and values; the core loop writes them to the log once the camera is quiet;
 *  - merge: also, as the 9th light frame comes in, a job of ours merges frames 0 and 1 into the composition's output
 *    buffer (the firmware writes it again from all frames at the end);
 *  - group: a composition of 16 light frames made in two levels, as it would be beyond 16: as the 9th frame comes in,
 *    frames 0..7 merged into frame 0's buffer (in place); at the firmware's request, frames 8..15 into frame 8's buffer,
 *    both waited for, and the firmware's request changed to those 2 inputs (its output, words as they are). Should either
 *    job fail, the firmware's request goes as it was. On the camera: all jobs ended with 0 and the exposure was right,
 *    but the light trail was lost: a job whose output is one of its inputs does not give the merge;
 *  - chain: the same two levels with no job writing over one of its inputs: as the 9th frame comes in, frames 0..7 into
 *    the composition's output buffer; at the request, frames 8..15 into frame 0's buffer, those two results into frame
 *    1's, and the firmware's request changed to frame 1's buffer twice into its output. On the camera: the light trail
 *    and the exposure as the firmware's own (8 inputs 76 ms, 2 inputs 30 ms): a merged image is a good input again.
 * In every mode, the allocations from the frames' pool 0x6b00 (the buffer manager: 0x604125b2 allocates, d0 the pool, a0
 * where the id goes; 0x6041271e frees; 0x60412c0d a pool's free buffers) with their callers, and the pool's free buffers
 * as every frame comes in. On the camera at ND32 4 s and ND64 8 s: 16 frames 120 ms apart, then none until the request
 * at the end of the exposure (the picture is the first 2 s). The pool has 19 buffers; the capture allocates one per frame
 * about 3 ms before it comes in, 4 ahead, and once the pool is empty asks again every 240 ms until the exposure ends:
 * frames past 16 are lost for want of a buffer.
 *  - takeover: the composition made by us, buffers given back as it goes, for any number of frames. The firmware keeps
 *    frame 0 in its list (it frees it at the end); every later frame is taken from 0x6067c8c9 (it returns 0 at once,
 *    the ISEQ has taken its reference already) into our list. Every 4 frames merged into a buffer of the pool and, once
 *    the job ended, those frames given back (0x6041271e); two results of the same number of frames merged in turn, so
 *    every frame weighs the same. At the firmware's request (its list: frame 0 alone): the jobs finished, the results
 *    merged into one, that one copied into frame 0's buffer (2 inputs, itself twice: no job writes over one of its
 *    inputs), given back, and the request changed to frame 0's buffer twice. On any failure every buffer of ours is
 *    given back and the request goes as it is (the picture wrong, never the pool).
 *    On the camera (ND16 3 s, ND32 4 s): every frame taken, every job 0, the pool never short (32 of 32 frames), the
 *    exposure right but no light trail. A frame's message (its capture slot, 0x602bc414 -> its 0x6b00 buffer; the slot
 *    holds a 0x0100 buffer too) may come before its data is in the 0x6b00 buffer: the first group jobs ran at the hook
 *    of their 4th frame (chain's, which worked, a frame or more after). Not that: with the jobs 1 or 2 frames later, the
 *    same (and the last group, merged at the request, brought no trail either). The add itself (0x6067c8c9) only writes
 *    the entry and the count. So the test now: the variants of NDP_VAR_*, shot by shot (a group's job a frame later):
 *    the result handed to the firmware's list as entry 1 (count 2; the firmware gives it back) or copied into frame 0's
 *    (count 1), from groups as the frames come in or one job of all at the request.
 *    The flashlight trail proved too hard to judge (even the firmware's own shots lost it); with a running stopwatch on a
 *    phone instead (the seconds digit shows the span merged) every variant matches the firmware's own composition, and
 *    variant a (NDP_VAR_TREE, now on every shot) merges 32 of 32 frames at ND32 4 s and 64 of 64 at ND64 8 s, the pool
 *    never below 4 free, the picture covering the whole exposure (the firmware's own: 16 frames, the first 2 s).
 *    The parameters' words no longer come from a light request before (none after power-on, and the white balance of the
 *    shot before): made at frame 1 the way the merge handler makes them (ndp_limits). The white balance words (0x6068574c's
 *    block) and the context's level word are in by frame 1, not at frame 0; 0x605a4671 then gives the firmware's own level.
 *    Ours matched the firmware's exactly, the first shot after power-on included and after a white balance change.
 *    Left: counts not a power of two (weights), the 4 s / 8 s cap.
 * Everything the hooks touch is in arena memory (uncached); they do nothing off CPU 0, but for the allocation's record */
#define NDP_FRAME_SITE 0x6067c8c9u
#define NDP_REQ_SITE 0x6067ceeau
#define NDP_LDONE_SITE 0x6067cda6u
#define NDP_DDONE_SITE 0x6067ce45u
#define NDP_LIGHT_CB 0x6067cda6u            /* a request's word 0 for light */
#define NDP_OUT_ID 0xa273f7ecu              /* u16 */
#define NDP_COUNT 0xa273f7eeu               /* u16: light frames in */
#define NDP_ENTRY 0xa273f7f0u               /* 16 x {u16 id, x, y, w, h} */
#define NDP_MERGE_AT 8                      /* our first job as the frame of this index comes in */
#define NDP_GROUP 8                         /* group: frames per job */
#define NDP_FULL 16
#define NDP_WAIT_MS 1000                    /* group: our jobs waited for this long at the most */
#define NDP_QUIET_US 5000000u               /* the log written this long after the last event... */
#define NDP_WAIT_US 70000000u               /* ...if the composition ended (or after this long anyway) */
#define NDP_TEV 200
#define NDP_IEV 48
#define NDP_AEV 200
#define NDP_TAKE_G 4                        /* takeover: frames per first-level job */
#define NDP_PEND 24                         /* takeover: frames waiting for their job */
#define NDP_RES 8                           /* takeover: results waiting for their pair */
#define NDP_CTX_WORDS 28620                 /* the ISEQ context's four words of the frame (x, y, w, h of an entry) */
#define NDP_POOL 0x6b00u                    /* the frames' (PRIM_DIGITAL_ND_BAYER) */
#define NDP_ALLOC_SITE 0x604125b2u
#define NDP_PARAM_WORDS 105                 /* 420 bytes */
#define NDP_P_OUT 96                        /* words */
#define NDP_P_N 99
#define NDP_P_K 100
#define NDP_P_RECT16 206                    /* u16 */
#define NDP_WB 0xa27403ccu                  /* 0x6068574c's: +50, +52, +54, +56 the white balance words the clip levels use */
#define NDP_CTX_LEVEL 6708                  /* the ISEQ context's word of the clip level's block (<< 2) */
#define NDP_HCTX 0xa273f598u                /* the merge handler's context pointer (0x6067d6f8) */
#define NDP_LEVEL 15350u                    /* the level (0x605a4671's) of every shot logged: green's clip level 3837 = it >> 2 */

enum { MODE_LOG = 1, MODE_MERGE, MODE_GROUP, MODE_CHAIN, MODE_TAKE };
/* takeover's variants, shot by shot: groups of 4 as the frames come in, the result handed to the firmware's list as its
 * 2nd entry; all frames in one job at the request, copied into frame 0's buffer; the same, handed */
enum { NDP_VAR_TREE, NDP_VAR_WHOLE_COPY, NDP_VAR_WHOLE_HAND, NDP_VAR_KEEP_CTX, NDP_VAR_KEEP_ENTRY };
/* (all three without a trail: so now no frame taken, the firmware's list whole, and our one job of the 16 at the request
 * with the four words of each frame read at its hook (ctx) or from the firmware's list (entry), both logged; the result
 * copied into frame 1's buffer and the request changed to it twice, as chain did) */
enum { EV_LIGHT = 1, EV_DARK, EV_REQ, EV_SUBMIT, EV_SKIP, EV_WAIT, EV_CHANGED, EV_FWDONE, EV_DONE, EV_ALLOC, EV_TAKE, EV_RETIRE, EV_NOALLOC,
       EV_DROP, EV_LEFT, EV_TAKEN, EV_WORDS, EV_LIMITS, EV_WATCH };
enum { SKIP_NOREQ = 1, SKIP_BUSY, SKIP_NOTDONE, SKIP_FAILED, SKIP_COUNT, SKIP_TAKE, SKIP_STUCK };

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
    u32 param[NDP_PARAM_WORDS];             /* ours, first: 16-aligned */
    u32 rec[19];
    u32 ntev, niev, naev, last, dark, have, shots;
    u32 posted, ended, failed;              /* our jobs in this composition: posted, ended (callbacks), not 0 among them */
    u32 k[3];                               /* +400..408 of the firmware's last light request */
    u16 rect[4];                            /* +412 */
    u16 blk[10];                            /* the clip level's block (0x605a4671) */
    u16 mine[4];                            /* +412 as we made them at frame 0 */
    u16 seen[5];                            /* the watch: the white balance words and the context's +6708 last logged */
    u32 wctx;                               /* the context of the last frame */
    u32 lvl;                                /* the level of the firmware's last light request (its green << 2 | 2), 0 none */
    u32 req[8];                             /* that request: input 0 {address, x y, w h}, input 1's address, output, count */
    ndp_ev tev[NDP_TEV];                    /* the task's (ISEQ, CPU 0) */
    ndp_ev iev[NDP_IEV];                    /* the interrupts' (end callbacks) */
    ndp_ev aev[NDP_AEV];                    /* the frames' pool's allocations (any CPU) */
    /* takeover */
    u32 frames;                             /* light frames of this composition */
    u32 take, bad, busy, stuck;             /* taken over; something failed; a job of ours running; one never ended */
    u32 lag, tshots;                        /* frames that must have come in after a group's last before its job; shots */
    u32 var;                                /* the test's variant of this shot (NDP_VAR_*) */
    u32 npend, nres, jn, freed, dropped;
    ndp_item f0, jout;                      /* frame 0; the running job's output */
    ndp_item pend[NDP_PEND], res[NDP_RES], jin[NDP_FULL];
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

static volatile ndp_t *ndp;                 /* set once, before the hooks */
static u32 ndp_mode;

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

static u16 ndp_id(u32 entry)
{
    return *(volatile u16 *)(NDP_ENTRY + 10 * entry);
}

/* Input i of parameters q: buffer id with the four words of light entry `entry` */
static void ndp_input_id(volatile u32 *q, u32 i, u32 id, u32 entry)
{
    volatile u16 *e = (volatile u16 *)(NDP_ENTRY + 10 * entry), *q16 = (volatile u16 *)q;
    u32 k;

    q[3 * i] = drv_fw_buf_addr(id);
    for (k = 0; k < 4; k++)
        q16[6 * i + 2 + k] = e[1 + k];
}

/* The light entry `entry` itself (its buffer and its words) */
static void ndp_input(volatile u32 *q, u32 i, u32 entry)
{
    ndp_input_id(q, i, ndp_id(entry), entry);
}

/* Our job: n inputs, buffers ids[i] (0: light entry words[i]'s own) with the four words of light entry words[i], into
 * buffer out, with the words of the last light request. 1 posted */
static int ndp_job_ids(volatile ndp_t *p, u32 n, const u16 *ids, const u8 *words, u32 out)
{
    volatile u16 *q16 = (volatile u16 *)p->param;
    u32 i, rc, first = ids[0] ? ids[0] : ndp_id(words[0]);

    if (!p->have) {
        ndp_task(p, EV_SKIP, SKIP_NOREQ, first, 0);
        return 0;
    }
    if (p->ended != p->posted) {            /* our parameters still in use */
        ndp_task(p, EV_SKIP, SKIP_BUSY, first, 0);
        return 0;
    }
    for (i = 0; i < NDP_PARAM_WORDS; i++)
        p->param[i] = 0;
    for (i = 0; i < n; i++)
        ndp_input_id(p->param, i, ids[i] ? ids[i] : ndp_id(words[i]), words[i]);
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
    ndp_task(p, EV_SUBMIT, n, out, first << 16 | rc);
    if (rc)
        return 0;
    p->posted++;
    return 1;
}

/* Light entries first..first+n-1 into buffer out */
static int ndp_job(volatile ndp_t *p, u32 first, u32 n, u32 out)
{
    u16 ids[NDP_FULL];
    u8 words[NDP_FULL];
    u32 i;

    for (i = 0; i < n; i++) {
        ids[i] = 0;
        words[i] = first + i;
    }
    return ndp_job_ids(p, n, ids, words, out);
}

/* group: our jobs ended (callbacks counted) within NDP_WAIT_MS; 1 all ended */
static int ndp_wait(volatile ndp_t *p)
{
    u32 t = drv_ticks();

    while (p->ended != p->posted && drv_ticks_since(t) < NDP_WAIT_MS * 1000u)
        drv_sleep(1);
    ndp_task(p, EV_WAIT, p->ended == p->posted, 0, drv_ticks_since(t));
    return p->ended == p->posted;
}

/* takeover */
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

/* Our job of n items into buffer out (the words of the last light request). 1 posted */
static int ndp_post(volatile ndp_t *p, const volatile ndp_item *in, u32 n, u32 out)
{
    volatile u16 *q16 = (volatile u16 *)p->param;
    u32 i, k, rc;

    if (!p->have || p->ended != p->posted || !n || n > NDP_FULL)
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

static void list_drop(volatile ndp_item *l, volatile u32 *n, u32 at, u32 count)
{
    u32 i;

    for (i = at; i + count < *n; i++)
        item_copy(&l[i], &l[i + count]);
    *n -= count;
}

/* Task (ISEQ): the ended job retired (its inputs given back, its output a result), then the next one started: two results
 * of the same frames first, else the first NDP_TAKE_G frames waiting */
static void ndp_pump(volatile ndp_t *p, u32 lag)
{
    u32 i, j;

    if (p->busy) {
        if (p->ended != p->posted)
            return;
        p->busy = 0;
        if (p->failed) {                    /* ended, but no merge: its inputs and output back, the picture lost */
            p->bad = 1;
            for (i = 0; i < p->jn; i++)
                item_release(p, &p->jin[i]);
            item_release(p, &p->jout);
            return;
        }
        for (i = 0; i < p->jn; i++)
            item_release(p, &p->jin[i]);
        if (p->nres < NDP_RES)
            item_copy(&p->res[p->nres++], &p->jout);
        else {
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
    if (p->npend >= NDP_TAKE_G + lag) {   /* the newest frames waiting: maybe not written yet */
        for (i = 0; i < NDP_TAKE_G; i++)
            item_copy(&p->jin[i], &p->pend[i]);
        if (ndp_start(p, NDP_TAKE_G, NDP_TAKE_G))
            list_drop(p->pend, &p->npend, 0, NDP_TAKE_G);
    }
}

/* Every buffer of ours given back (not while a job of ours may still write); count. A posted job owns its inputs jin[0..jn)
 * (out of the lists) and its output jout */
static u32 ndp_give_back(volatile ndp_t *p)
{
    u32 i, n = p->freed;

    if (p->busy && p->ended != p->posted) {
        p->stuck = 1;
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

/* The parameters' words of a light composition the way the merge handler (0x6067c33a) makes them, so our jobs need no
 * request of the firmware's before: +400..408 constants of the builder (0x6067c9f2); +412 the four clip levels, each
 * (level * min(g1, g2) / gi) >> 2 with g the white balance words x2 and the level from 0x605a4671 (from them, the frame's
 * four words and the context's +6708). 1 made */
static u32 ndp_hctx(u32 ctx)                /* the merge handler's context (0x6067d6f8), else the frame's */
{
    u32 h = *(volatile u32 *)NDP_HCTX;

    return h ? h : ctx;
}

static int ndp_limits(volatile ndp_t *p, u32 ctx)
{
    volatile u16 *wb = (volatile u16 *)(NDP_WB + 50), *w;
    u32 g[4], m, x, i, rc, h = ndp_hctx(ctx), lw;

    w = (volatile u16 *)(h + NDP_CTX_WORDS);
    lw = *(volatile u16 *)(h + NDP_CTX_LEVEL);
    for (i = 0; i < 4; i++)
        g[i] = 2u * wb[i];                  /* +50, +52, +54, +56 */
    p->blk[0] = g[0];
    p->blk[1] = g[3];
    p->blk[2] = g[1];
    p->blk[3] = g[2];
    for (i = 0; i < 4; i++)
        p->blk[4 + i] = w[i];
    p->blk[8] = lw << 2;
    p->blk[9] = 0;
    rc = lw ? drv_fw_nd_limit(p->blk) : 1;  /* the context's level word is in by frame 1 (0 at frame 0) */
    ndp_task(p, EV_LIMITS, 4, rc, p->blk[9] | lw << 16);
    if (!rc && p->blk[9])
        x = p->blk[9];                      /* the firmware's own: what its merge handler will make */
    else
        x = p->lvl ? p->lvl : NDP_LEVEL;    /* the level of the firmware's last light request, else the one seen always */
    ndp_task(p, EV_LIMITS, 5, x, g[0] | g[3] << 16);
    if (!g[0] || !g[1] || !g[2] || !g[3])
        return 0;
    m = g[1] < g[2] ? g[1] : g[2];
    for (i = 0; i < 4; i++)
        p->mine[i] = p->rect[i] = (x * m / g[i]) >> 2;
    p->k[0] = p->k[1] = 5240;
    p->k[2] = 3912;
    return 1;
}

/* The watch: when the inputs of the clip levels come during a shot (the white balance words at frame 0 were the shot
 * before's, 0 after power-on; the level its default). Logged at frame 0 and at each change; at = 0x3f: the request */
static void ndp_watch(volatile ndp_t *p, u32 at, u32 ctx)
{
    volatile u16 *wb = (volatile u16 *)(NDP_WB + 50);
    u16 v[5];
    u32 i, ch = !at;

    for (i = 0; i < 4; i++)
        v[i] = wb[i];
    ctx = ndp_hctx(ctx);
    v[4] = ctx ? *(volatile u16 *)(ctx + NDP_CTX_LEVEL) : 0;
    for (i = 0; i < 5; i++) {
        ch |= v[i] != p->seen[i];
        p->seen[i] = v[i];
    }
    if (!ch)
        return;
    ndp_task(p, EV_WATCH, at, v[0], v[1] | (u32)v[2] << 16);
    ndp_task(p, EV_WATCH, at | 0x40, v[3], v[4]);
}

static u32 ndp_take_frame(volatile ndp_t *p, u32 idx, u32 id, u32 ctx)
{
    const volatile u16 *w = (const volatile u16 *)(ctx + NDP_CTX_WORDS);
    u32 n;

    if (!idx) {
        if (p->take && (n = ndp_give_back(p)))       /* a composition before that never came to its request */
            ndp_task(p, EV_LEFT, 0, 0, n);
        p->take = !p->stuck;                /* the clip levels at frame 1: the white balance words come between */
        p->have = p->take || p->have;
        p->bad = p->busy = 0;
        p->npend = p->nres = p->freed = p->dropped = 0;
        if (p->take) {                      /* the test: the variants by turns */
            p->var = NDP_VAR_TREE;         /* a (works: the stopwatch test); b, c: p->tshots++ % 3; d, e: NDP_VAR_KEEP_CTX + p->tshots++ % 2 */
            p->tshots++;
            p->lag = 1;
        }
        ndp_task(p, EV_TAKE, p->take, id, (p->stuck ? 1 : 2) | p->lag << 8 | p->var << 16);
        if (!p->take)
            return 0;
        item_set(&p->f0, id, w, 0, 1);
        item_copy(&p->pend[p->npend++], &p->f0);
        return 0;                           /* the firmware's own list: frame 0 alone */
    }
    if (!p->take)
        return 0;
    if (idx == 1 && !ndp_limits(p, ctx)) { /* nothing taken yet: the firmware's composition from here, as without us */
        p->take = 0;
        p->npend = 0;
        ndp_task(p, EV_TAKE, 0, id, 3);
        return 0;
    }
    if (p->var >= NDP_VAR_KEEP_CTX) {      /* the firmware keeps it: only its words and buffer noted */
        if (p->npend < NDP_PEND)
            item_set(&p->pend[p->npend++], id, w, 0, 1);
        return 0;
    }
    if (p->bad || p->npend >= NDP_PEND) {
        drv_fw_buf_release(id);             /* the frame lost, its buffer back in the pool */
        p->dropped++;
        ndp_task(p, EV_DROP, idx, id, p->bad);
    } else {
        item_set(&p->pend[p->npend++], id, w, 1, 1);
    }
    if (p->var == NDP_VAR_TREE)
        ndp_pump(p, p->lag);
    return 1;
}

/* keep, at the firmware's light request q of 16: the words logged, our job of the 16 into a new buffer, copied into frame
 * 1's, q changed to frame 1's twice */
static void ndp_keep_end(volatile ndp_t *p, volatile u32 *q)
{
    volatile u16 *e;
    u16 f1;
    u32 i, k, entry = p->var == NDP_VAR_KEEP_ENTRY;

    if (q[NDP_P_N] != NDP_FULL || *(volatile u16 *)NDP_COUNT != NDP_FULL || p->npend != NDP_FULL) {
        ndp_task(p, EV_SKIP, SKIP_COUNT, q[NDP_P_N], p->npend);
        return;
    }
    for (i = 0; i < NDP_FULL; i++) {
        e = (volatile u16 *)(NDP_ENTRY + 10 * i);
        ndp_task(p, EV_WORDS, i, p->pend[i].id, p->pend[i].w[0] | (u32)p->pend[i].w[1] << 16);
        ndp_task(p, EV_WORDS, i | 0x80, p->pend[i].w[2], p->pend[i].w[3]);
        ndp_task(p, EV_WORDS, i | 0x40, e[0], e[1] | (u32)e[2] << 16);
        ndp_task(p, EV_WORDS, i | 0xc0, e[3], e[4]);
        item_copy(&p->jin[i], &p->pend[i]);
        if (entry) {
            p->jin[i].id = e[0];
            for (k = 0; k < 4; k++)
                p->jin[i].w[k] = e[1 + k];
        }
    }
    p->npend = 0;
    if (!ndp_start(p, NDP_FULL, NDP_FULL))
        goto keep;
    if (!ndp_wait(p))
        return;                             /* stuck: its output never given back */
    p->busy = 0;
    if (p->failed)
        goto out;
    f1 = ndp_id(1);
    item_copy(&p->jin[0], &p->jout);
    item_copy(&p->jin[1], &p->jout);
    if (!ndp_post(p, p->jin, 2, f1))
        goto out;
    if (!ndp_wait(p))
        return;
    if (p->failed)
        goto out;
    item_release(p, &p->jout);
    for (i = 0; i < NDP_P_OUT; i++)
        q[i] = 0;
    ndp_input_id(q, 0, f1, 1);
    ndp_input_id(q, 1, f1, 1);
    q[NDP_P_N] = 2;
    ndp_task(p, EV_CHANGED, 2, f1, f1);
    return;
out:
    item_release(p, &p->jout);
keep:
    ndp_task(p, EV_SKIP, SKIP_FAILED, p->posted, p->failed);
}

/* At the firmware's light request q (its list: frame 0 alone): ours finished into one picture, copied into frame 0's buffer,
 * and q changed to that buffer twice */
static void ndp_take_end(volatile ndp_t *p, volatile u32 *q)
{
    volatile ndp_item *f, *s;
    volatile u16 *e;
    u32 i, n, frames = 0, guard, hand = p->var != NDP_VAR_WHOLE_COPY;

    p->take = 0;
    if (p->var >= NDP_VAR_KEEP_CTX) {
        ndp_keep_end(p, q);
        return;
    }
    for (guard = 0; p->var == NDP_VAR_TREE && guard < 2 * NDP_PEND + NDP_RES; guard++) {
        if (p->busy && !ndp_wait(p))
            break;
        ndp_pump(p, 0);                     /* the exposure over: every frame written */
        if (!p->busy)
            break;
    }
    if (p->busy || p->bad)
        goto fail;
    n = p->nres + p->npend;
    if (!n || n > NDP_FULL)
        goto fail;
    if (n == 1) {
        f = p->nres ? &p->res[0] : &p->pend[0];
    } else {                                /* the rest into one (equal weights when all frames came in groups) */
        for (i = 0; i < p->nres; i++)
            item_copy(&p->jin[i], &p->res[i]);
        for (i = 0; i < p->npend; i++)
            item_copy(&p->jin[p->nres + i], &p->pend[i]);
        for (i = 0; i < n; i++)
            frames += p->jin[i].n;
        if (!ndp_start(p, n, frames))
            goto fail;
        p->npend = p->nres = 0;             /* the job owns them now */
        if (!ndp_wait(p) || p->failed)
            goto fail;
        p->busy = 0;
        for (i = 0; i < n; i++)
            item_release(p, &p->jin[i]);
        item_copy(&p->res[p->nres++], &p->jout);
        ndp_task(p, EV_RETIRE, n, p->jout.id, drv_fw_buf_free(NDP_POOL));
        f = &p->res[0];
    }
    frames = f->n;
    s = &p->f0;
    if (hand && f->id != p->f0.id) {        /* the firmware's list: frame 0 and our result, both given back by it */
        e = (volatile u16 *)(NDP_ENTRY + 10);
        e[0] = f->id;
        for (i = 0; i < 4; i++)
            e[1 + i] = f->w[i];
        *(volatile u16 *)NDP_COUNT = 2;
        item_copy(&p->jout, f);             /* its own copy: the lists cleared below */
        s = &p->jout;
    } else if (f->id != p->f0.id) {         /* into frame 0's buffer, the one the firmware merges and gives back */
        item_copy(&p->jin[0], f);
        item_copy(&p->jin[1], f);
        item_copy(&p->jout, &p->f0);        /* the output, the firmware's: f stays in its list until the job ended */
        if (!ndp_post(p, p->jin, 2, p->f0.id))
            goto fail;
        p->busy = 1;
        p->jn = 0;
        if (!ndp_wait(p) || p->failed)
            goto fail;
        p->busy = 0;
        item_release(p, f);
    }
    p->npend = p->nres = 0;
    for (i = 0; i < NDP_P_OUT; i++)
        q[i] = 0;
    for (i = 0; i < 2; i++) {
        q[3 * i] = drv_fw_buf_addr(s->id);
        ((volatile u16 *)q)[6 * i + 2] = s->w[0];
        ((volatile u16 *)q)[6 * i + 3] = s->w[1];
        ((volatile u16 *)q)[6 * i + 4] = s->w[2];
        ((volatile u16 *)q)[6 * i + 5] = s->w[3];
    }
    q[NDP_P_N] = 2;
    ndp_task(p, EV_TAKEN, frames, s->id, p->frames | (s != &p->f0) << 16);
    return;
fail:
    n = ndp_give_back(p);
    ndp_task(p, EV_SKIP, p->stuck ? SKIP_STUCK : SKIP_TAKE, n, p->bad);
}

u32 drv_ndp_frame(u32 type, u32 id, u32 ctx)
{
    volatile ndp_t *p = ndp;
    u32 idx;

    if (!p || drv_cpu())
        return 0;
    if (!type) {
        if (!*(volatile u16 *)NDP_COUNT) {  /* a new composition */
            p->dark = p->posted = p->ended = p->failed = 0;
            p->frames = 0;
        }
        idx = p->frames++;
    } else {
        idx = p->dark++;
    }
    ndp_task(p, type ? EV_DARK : EV_LIGHT, idx, id, drv_fw_buf_free(NDP_POOL));
    if (!type) {
        p->wctx = ctx;
        ndp_watch(p, idx < 0x3f ? idx : 0x3e, ctx);
    }
    if (!type && ndp_mode == MODE_TAKE)
        return ndp_take_frame(p, idx, id, ctx);
    if (type || idx != NDP_MERGE_AT || p->posted)
        return 0;
    if (ndp_mode == MODE_MERGE)
        ndp_job(p, 0, 2, *(volatile u16 *)NDP_OUT_ID);
    else if (ndp_mode == MODE_CHAIN)
        ndp_job(p, 0, NDP_GROUP, *(volatile u16 *)NDP_OUT_ID);
    else if (ndp_mode == MODE_GROUP)
        ndp_job(p, 0, NDP_GROUP, ndp_id(0));
    return 0;
}

/* group, at the firmware's light request q of 16 inputs: the second group, then q changed to the two groups */
static void ndp_group(volatile ndp_t *p, volatile u32 *q)
{
    u32 i;

    if (q[NDP_P_N] != NDP_FULL || *(volatile u16 *)NDP_COUNT != NDP_FULL) {
        ndp_task(p, EV_SKIP, SKIP_COUNT, q[NDP_P_N], 0);
        return;
    }
    if (p->posted != 1) {                   /* the first group was not posted: the firmware's request as it is */
        ndp_task(p, EV_SKIP, SKIP_NOTDONE, 0, 0);
        return;
    }
    if (!ndp_wait(p) || p->failed)
        goto keep;
    if (!ndp_job(p, NDP_GROUP, NDP_GROUP, ndp_id(NDP_GROUP)))
        goto keep;
    if (!ndp_wait(p) || p->failed)
        goto keep;
    for (i = 0; i < NDP_P_OUT; i++)
        q[i] = 0;
    ndp_input(q, 0, 0);
    ndp_input(q, 1, NDP_GROUP);
    q[NDP_P_N] = 2;
    ndp_task(p, EV_CHANGED, 2, ndp_id(0), ndp_id(NDP_GROUP));
    return;
keep:
    /* frame 0's buffer may hold part of the first group's result already: the picture can be off, never the camera */
    ndp_task(p, EV_SKIP, SKIP_FAILED, p->posted, p->failed);
}

/* chain, at the firmware's light request q of 16 inputs: no job's output among its inputs (see above) */
static void ndp_chain(volatile ndp_t *p, volatile u32 *q)
{
    u16 out = *(volatile u16 *)NDP_OUT_ID, f0 = ndp_id(0), f1 = ndp_id(1);
    u16 ids[2] = {out, f0};
    u8 words[2] = {0, NDP_GROUP};
    u32 i;

    if (q[NDP_P_N] != NDP_FULL || *(volatile u16 *)NDP_COUNT != NDP_FULL) {
        ndp_task(p, EV_SKIP, SKIP_COUNT, q[NDP_P_N], 0);
        return;
    }
    if (p->posted != 1) {
        ndp_task(p, EV_SKIP, SKIP_NOTDONE, 0, 0);
        return;
    }
    if (!ndp_wait(p) || p->failed)
        goto keep;
    if (!ndp_job(p, NDP_GROUP, NDP_GROUP, f0) || !ndp_wait(p) || p->failed)
        goto keep;
    if (!ndp_job_ids(p, 2, ids, words, f1) || !ndp_wait(p) || p->failed)
        goto keep;
    for (i = 0; i < NDP_P_OUT; i++)
        q[i] = 0;
    ndp_input_id(q, 0, f1, 0);
    ndp_input_id(q, 1, f1, 0);
    q[NDP_P_N] = 2;
    ndp_task(p, EV_CHANGED, 2, f1, f1);
    return;
keep:
    /* the output and frame 0's buffer may hold our results: the picture can be off, never the camera */
    ndp_task(p, EV_SKIP, SKIP_FAILED, p->posted, p->failed);
}

void drv_ndp_req(u32 req)
{
    volatile ndp_t *p = ndp;
    volatile u32 *r = (volatile u32 *)req, *q;
    volatile u16 *q16;
    u32 i, light;

    if (!p || drv_cpu() || !r || !r[2])
        return;
    q = (volatile u32 *)r[2];
    q16 = (volatile u16 *)q;
    light = r[0] == NDP_LIGHT_CB;
    ndp_task(p, EV_REQ, !light, q[NDP_P_N], (u32)q);
    if (!light)
        return;
    ndp_watch(p, 0x3f, p->wctx);
    i = q16[NDP_P_RECT16 + 1] > q16[NDP_P_RECT16 + 2] ? q16[NDP_P_RECT16 + 1] : q16[NDP_P_RECT16 + 2];
    if (i && i < 0x4000)                    /* the green of min(g1, g2): its level >> 2 */
        p->lvl = i << 2 | 2;
    if (ndp_mode == MODE_TAKE && p->take) { /* ours against the firmware's */
        ndp_task(p, EV_LIMITS, 0, p->mine[0], p->mine[1] | (u32)p->mine[2] << 16);
        ndp_task(p, EV_LIMITS, 1, p->mine[3], q[NDP_P_K] | q[NDP_P_K + 2] << 16);
        ndp_task(p, EV_LIMITS, 2, q16[NDP_P_RECT16], q16[NDP_P_RECT16 + 1] | (u32)q16[NDP_P_RECT16 + 2] << 16);
        ndp_task(p, EV_LIMITS, 3, q16[NDP_P_RECT16 + 3], q[NDP_P_K + 1]);
    }
    for (i = 0; i < 3; i++)
        p->k[i] = q[NDP_P_K + i];
    for (i = 0; i < 4; i++)
        p->rect[i] = q16[NDP_P_RECT16 + i];
    p->req[0] = q[0];
    p->req[1] = q[1];
    p->req[2] = q[2];
    p->req[3] = q[3];
    p->req[4] = q[NDP_P_OUT];
    p->req[5] = q[NDP_P_N];
    p->have = 1;
    if (ndp_mode == MODE_GROUP)
        ndp_group(p, q);
    else if (ndp_mode == MODE_CHAIN)
        ndp_chain(p, q);
    else if (ndp_mode == MODE_TAKE && p->take)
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
    ndp_put(p->iev, &p->niev, NDP_IEV, EV_DONE, 0, 0, result);
}

static const char *const ndp_mode_names[] = {"off", "log", "merge", "group", "chain", "takeover"};

/* mode 1 log, 2 merge, 3 group, 4 chain, 5 takeover: the hooks in, once (0, or as drv_nd_install: 1 unexpected bytes, 2; -1 no memory or bad
 * mode) */
int drv_nd_probe(u32 mode)
{
    static const u8 frame[5] = {0x93, 0x86, 0x83, 0x9a, 0x00};
    static const u8 req[5] = {0x93, 0x0c, 0x00, 0x42, 0x04};
    static const u8 done[5] = {0xcf, 0xe0, 0xf8, 0xfe, 0xb0};
    static const u8 alloc[5] = {0x43, 0x18, 0xfc, 0xcf, 0x02};
    volatile ndp_t *p;
    u32 i;
    int rc;

    if (ndp)
        return 0;
    if (mode < MODE_LOG || mode > MODE_TAKE)
        return -1;
    p = mem_alloc(sizeof(ndp_t));
    if (!p)
        return -1;
    for (i = 0; i < sizeof(ndp_t) / 4; i++)
        ((volatile u32 *)p)[i] = 0;
    ndp_mode = mode;
    ndp = p;                                /* before the hooks: they look at it */
    rc = drv_code_jump(NDP_LDONE_SITE, done, (void *)drv_tramp_ndp_ldone);
    if (!rc)
        rc = drv_code_jump(NDP_DDONE_SITE, done, (void *)drv_tramp_ndp_ddone);
    if (!rc)
        rc = drv_code_jump(NDP_REQ_SITE, req, (void *)drv_tramp_ndp_req);
    if (!rc)
        rc = drv_code_jump(NDP_FRAME_SITE, frame, (void *)drv_tramp_ndp_frame);
    if (!rc)
        rc = drv_code_jump(NDP_ALLOC_SITE, alloc, (void *)drv_tramp_ndp_alloc);
    if (rc)
        return rc == 1 ? 1 : 2;             /* those in stay: they only record */
    log_printf(OMK_LOG_INFO, "live nd probe: %s, data %08x", ndp_mode_names[mode], (u32)p);
    return 0;
}

static const char *const ndp_skips[] = {"?", "no light request seen yet (take another shot)", "our previous job not ended",
                                        "the first group was not posted", "a job of ours failed or did not end: the "
                                        "firmware's request as it was", "not a composition of 16",
                                        "takeover failed: our buffers given back, the request as it was (the picture "
                                        "wrong)", "a job of ours never ended: no takeover again until the camera restarts"};

static void ndp_line(const volatile ndp_ev *e, u32 t0)
{
    u32 us = (e->t - t0) & DRV_TICKS_MASK, ms = us / 1000, f = us % 1000;

    switch (e->kind) {
    case EV_LIGHT:
    case EV_DARK:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms %s %u, buffer %04x, pool %04x free %u", ms, f,
                   e->kind == EV_LIGHT ? "light" : "dark", e->a, e->b, NDP_POOL, e->c);
        break;
    case EV_TAKE:
        if (!e->a && (e->c & 0xff) == 3) {
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms takeover off at frame 1 (buffer %04x): no white balance "
                       "words, the firmware's composition from here", ms, f, e->b);
            break;
        }
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms takeover %s (frame 0 in buffer %04x), variant %s", ms, f,
                   e->a ? "on" : (e->c & 0xff) == 1 ? "off: a job of ours never ended" : "off: no clip levels", e->b, !e->a ? "-" : e->c >> 16 == NDP_VAR_TREE ? "a (groups of 4 as frames come in, "
                   "handed)" : e->c >> 16 == NDP_VAR_WHOLE_COPY ? "b (one job at the end, copied into frame 0)" :
                   e->c >> 16 == NDP_VAR_WHOLE_HAND ? "c (one job at the end, handed)" : e->c >> 16 == NDP_VAR_KEEP_CTX ?
                   "d (no frame taken; one job at the end, the words read at each frame's hook)" :
                   "e (no frame taken; one job at the end, the words from the firmware's list)");
        break;
    case EV_LIMITS:
        if (e->a == 4)
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms 0x605a4671's level %u (rc %u), the handler context's level "
                       "word %u", ms, f, e->c & 0xffff, e->b, e->c >> 16);
        else if (e->a == 5)
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms our level %u, white balance words x2 red %u blue %u", ms,
                       f, e->b, e->c & 0xffff, e->c >> 16);
        else if (e->a == 0 || e->a == 2)
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms clip levels %s: %u %u %u", ms, f, e->a ? "the firmware's" :
                       "ours          ", e->b, e->c & 0xffff, e->c >> 16);
        else if (e->a == 1)
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms   ... and %u; the firmware's words %u, %u", ms, f, e->b,
                       e->c & 0xffff, e->c >> 16);
        else
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms   ... and %u; %u", ms, f, e->b, e->c);
        break;
    case EV_WATCH:
        if ((e->a & 0x7f) == 0x3f)
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms watch at the request: white balance words %u %u %u", ms,
                       f, e->b, e->c & 0xffff, e->c >> 16);
        else if (!(e->a & 0x40))
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms watch at frame %u: white balance words %u %u %u", ms, f,
                       e->a & 0x3f, e->b, e->c & 0xffff, e->c >> 16);
        else
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms   ... and %u, the context's level word %u", ms, f, e->b,
                       e->c);
        break;
    case EV_WORDS:
        if (!(e->a & 0x80))
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms frame %u %s: buffer %04x, words %04x %04x", ms, f,
                       e->a & 0x3f, e->a & 0x40 ? "list " : "hook ", e->b, e->c & 0xffff, e->c >> 16);
        else
            log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms frame %u %s: words %04x %04x", ms, f, e->a & 0x3f,
                       e->a & 0x40 ? "list " : "hook ", e->b, e->c);
        break;
    case EV_RETIRE:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms ours retired: %u inputs given back, result in %04x, pool free %u",
                   ms, f, e->a, e->b, e->c);
        break;
    case EV_NOALLOC:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms no buffer for our job of %u (pool free %u): later", ms, f, e->a,
                   e->c);
        break;
    case EV_DROP:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms frame %u (buffer %04x) dropped: %s", ms, f, e->a, e->b,
                   e->c ? "a failure before" : "our list full");
        break;
    case EV_LEFT:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms %u buffers of the composition before given back", ms, f, e->c);
        break;
    case EV_TAKEN:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms the firmware's request changed: our merge of %u of %u frames, "
                   "from buffer %04x (%s)", ms, f, e->a, e->c & 0xffff, e->b, e->c >> 16 ?
                   "its list's 2nd entry, count 2" : "frame 0's, count 1");
        break;
    case EV_ALLOC:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms allocation from %04x by %08x (CPU %u)", ms, f, e->b, e->c,
                   e->a);
        break;
    case EV_REQ:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms request (%s), %u inputs, parameters %08x", ms, f,
                   e->a ? "dark" : "light", e->b, e->c);
        break;
    case EV_SUBMIT:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms ours: %u inputs (the first buffer %04x) into buffer %04x, post %x",
                   ms, f, e->a, e->c >> 16, e->b, e->c & 0xffff);
        break;
    case EV_SKIP:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms ours skipped (%u %x): %s", ms, f, e->b, e->c,
                   ndp_skips[e->a < sizeof(ndp_skips) / sizeof(ndp_skips[0]) ? e->a : 0]);
        break;
    case EV_WAIT:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms waited %u us for our jobs: %s", ms, f, e->c,
                   e->a ? "ended" : "NOT ended");
        break;
    case EV_CHANGED:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms the firmware's request changed: %u inputs, buffers %04x and "
                   "%04x", ms, f, e->a, e->b, e->c);
        break;
    default:
        log_printf(OMK_LOG_INFO, "live nd probe: %6u.%03u ms %s%s, result %x", ms, f,
                   e->kind == EV_FWDONE ? "done" : "ours done", e->kind == EV_FWDONE ? (e->a ? " (dark)" : " (light)") : "",
                   e->c);
    }
}

/* Core loop: once the camera has been quiet a while after a composition, its events to the log, in time order */
void drv_nd_probe_service(void)
{
    volatile ndp_t *p = ndp;
    const volatile ndp_ev *list[3], *e, *best;
    u32 n[3], at[3] = {0, 0, 0}, t0 = 0, quiet, k, b, first = 1;

    if (!p || (!p->ntev && !p->niev && !p->naev))
        return;
    quiet = drv_ticks_since(p->last);
    if (quiet < NDP_QUIET_US || (!p->niev && quiet < NDP_WAIT_US))
        return;
    list[0] = p->tev;
    list[1] = p->iev;
    list[2] = p->aev;
    n[0] = p->ntev < NDP_TEV ? p->ntev : NDP_TEV;
    n[1] = p->niev < NDP_IEV ? p->niev : NDP_IEV;
    n[2] = p->naev < NDP_AEV ? p->naev : NDP_AEV;
    for (k = 0; k < 3; k++)                 /* the earliest event: the start */
        if (n[k] && (first || ((list[k][0].t - t0) & DRV_TICKS_MASK) > DRV_TICKS_MASK / 2)) {
            t0 = list[k][0].t;
            first = 0;
        }
    p->shots++;
    log_printf(OMK_LOG_INFO, "live nd probe: composition %u (%s), from %u us: %u task events, %u end callbacks, %u "
               "allocations from %04x%s", p->shots, ndp_mode_names[ndp_mode], t0, p->ntev, p->niev, p->naev, NDP_POOL,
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
    if (p->have)
        log_printf(OMK_LOG_INFO, "live nd probe: last light request: input 0 %08x %08x %08x, input 1 %08x, output %08x, %u "
                   "inputs, words %x %x %x, %u %u %u %u", p->req[0], p->req[1], p->req[2], p->req[3], p->req[4],
                   p->req[5], p->k[0], p->k[1], p->k[2], p->rect[0], p->rect[1], p->rect[2], p->rect[3]);
    p->ntev = p->niev = p->naev = 0;
}
