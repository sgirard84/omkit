/* Live ND beyond the camera's own steps (API 22): one module asks for them from module_init, the driver puts them in the
 * firmware (platform nddrv.c - for OM-5 Mark II 1.1 ND32 and ND64 in the Live ND menu, the CP button's settings and its
 * cycle, the exposure) and the core loop keeps them there (the firmware unpacks its GUI data again after a sleep or a
 * change of language). Once in, they stay for the run: the firmware's own lists are never put back, so that a value 5 or
 * 6 the user chose stays valid while the camera is on. */
#include "omk_core.h"
#include "omk_log.h"
#include "omk_mod.h"
#include "omk_drv.h"
#include "omk_nd.h"

#define CHECK_MS 1000                       /* the GUI data looked at about this often */

static struct {
    omk_mod *owner;
    u32 max, last;
} nd;

static struct {
    omk_mod *owner;                         /* Live GND's module */
    u32 on;
} gnd;

/* [module] merge = on | off: every frame of the steps beyond the camera's own merged by OMKit (off: the camera's own
 * merge, its first 16 frames, the frames held at 1/8 s); log = off | on: every event of those shots to the log. Platform
 * nddrv.c, docs/modules/livend/README.md */
static void merge_setup(omk_mod *m)
{
    int on = cfg_bool(m->name, "merge", 1), log = cfg_bool(m->name, "log", 0), rc;

    if (cfg_str(m->name, "probe", 0))
        log_printf(OMK_LOG_WARN, "live nd: probe is gone: merge = on (the default) and log = on take its place");
    if (!on) {
        log_printf(OMK_LOG_INFO, "live nd: merge = off: the camera's own merge (16 frames), frames of 1/8 s at most");
        return;
    }
    rc = drv_nd_merge(log ? 1 : 0);
    if (rc)
        log_printf(OMK_LOG_WARN, "live nd: merge not installed (%d): the camera's own (16 frames), frames of 1/8 s at most",
                   rc);
}

int nd_steps(omk_mod *m, u32 max)
{
    u32 top = drv_nd_supported();
    int rc;

    if (!m || m->state != MOD_LOADING || (nd.owner && nd.owner != m)) {
        log_printf(OMK_LOG_ERROR, "%s: nd_steps only from module_init, one module", m ? m->name : "?");
        return -3;
    }
    if (!top)
        return 0;
    if (max > top)
        max = top;
    if (nd.max)
        return nd.max;
    if (max <= OMK_ND_STOCK)
        return OMK_ND_STOCK;
    rc = drv_nd_install(max);
    if (rc) {
        log_printf(OMK_LOG_WARN, "live nd: not installed (%d): the firmware is not as expected", rc);
        return rc < 0 ? -1 : -2;
    }
    nd.owner = m;
    nd.max = max;
    merge_setup(m);
    return max;
}

const char *nd_owner(void)
{
    return nd.owner ? nd.owner->name : 0;
}

/* Live GND (API 23): GND2 and GND4 in the CP strip, their shots made by OMKit while g->on; one module (the first to ask),
 * at any time (its later calls move the line: the next shot takes it). Checked here, kept by the driver */
int nd_gnd(omk_mod *m, const omk_gnd *g)
{
    s32 a;
    int rc;

    if (!m || !g || g->on > 1 || g->position > 1000 || !g->width || g->width > 1000 || g->angle < -36000 ||
        g->angle > 36000)
        return -1;
    if (gnd.owner && gnd.owner != m)
        return -3;
    if (!drv_nd_supported())
        return -2;
    a = g->angle % 360;
    if (a > 180)
        a -= 360;
    else if (a <= -180)
        a += 360;
    rc = drv_nd_gnd(g->on, g->position, a, g->width);
    if (rc) {
        log_printf(OMK_LOG_WARN, "live gnd: not installed (%d): the firmware is not as expected", rc);
        return rc < 0 ? -1 : -2;
    }
    if (!gnd.owner || gnd.on != g->on)
        log_printf(OMK_LOG_INFO, "live gnd: %s", g->on ? "GND2 and GND4 in the CP strip (S and M, from a Live ND step)" :
                   "off: GND2 and GND4 out of the CP strip");
    gnd.owner = m;
    gnd.on = g->on;
    return 0;
}

const char *nd_gnd_owner(void)
{
    return gnd.owner ? gnd.owner->name : 0;
}

void nd_service(u32 now)
{
    u32 max, number, put;

    if (nd.max || gnd.owner)
        drv_nd_merge_service();
    if (gnd.owner)
        drv_nd_gnd_service();               /* every pass: a shot can follow the dial or the CP button at once */
    if ((!nd.max && !gnd.owner) || now - nd.last < CHECK_MS)
        return;
    nd.last = now;
    if (drv_nd_service()) {
        drv_nd_state(&max, &number, &put);
        log_printf(OMK_LOG_DEBUG, "live nd: GUI data put back (%u), ND number %u", put, number);
    }
}
