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

/* [module] probe = off | log | merge | group | chain | takeover: platform nddrv.c, docs/modules/livend/README.md */
static void probe_setup(omk_mod *m)
{
    const char *v = cfg_str(m->name, "probe", "off");
    u32 mode = str_ieq(v, "log") ? 1 : str_ieq(v, "merge") ? 2 : str_ieq(v, "group") ? 3 : str_ieq(v, "chain") ? 4 :
               str_ieq(v, "takeover") ? 5 : 0;
    int rc;

    if (!mode) {
        if (!str_ieq(v, "off"))
            log_printf(OMK_LOG_WARN, "live nd: probe = %s: off, log, merge, group, chain or takeover, taking off", v);
        return;
    }
    rc = drv_nd_probe(mode);
    if (rc)
        log_printf(OMK_LOG_WARN, "live nd: probe not installed (%d)", rc);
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
    probe_setup(m);
    return max;
}

const char *nd_owner(void)
{
    return nd.owner ? nd.owner->name : 0;
}

void nd_service(u32 now)
{
    u32 max, number, put;

    if (nd.max)
        drv_nd_probe_service();
    if (!nd.max || now - nd.last < CHECK_MS)
        return;
    nd.last = now;
    if (drv_nd_service()) {
        drv_nd_state(&max, &number, &put);
        log_printf(OMK_LOG_DEBUG, "live nd: GUI data put back (%u), ND number %u", put, number);
    }
}
