/* LIVEGND: Live GND2 and GND4 on the OM-5 Mark II, after the OM-3's Live GND. Core's Live GND service (API 23) puts GND2
 * and GND4 in the camera's CP strip and makes their shots: the frames are merged, then the picture is brightened by 1
 * (GND2) or 2 stops (GND4) on the foreground's side of a line, with a soft transition, before the camera makes its JPEG
 * and RAW. Settings [LIVEGND]: position = 50 (the line's height, percent from the top), angle = 0 (degrees, clockwise;
 * 0 - the dark side above), transition = medium (soft | medium | hard). docs/modules/livegnd/README.md */
#include "omk_api.h"

static const omk_api *api;
static omk_mod *self;

static int same(const char *a, const char *b)
{
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}

int module_init(const omk_api *a, omk_mod *m)
{
    static const char *const names[] = {"soft", "medium", "hard"};
    static const u32 widths[] = {500, 250, 60};  /* per mille of the height */
    omk_gnd g;
    const char *t;
    int pos, angle, rc;
    u32 k;

    if (a->version < OMK_API_VERSION || a->size < sizeof(*a))
        return 1;
    api = a;
    self = m;
    OMK_MODULE_KIND(api, self);
    pos = api->cfg_int(self, "position", 50);
    if (pos < 0 || pos > 100) {
        api->log(self, OMK_LOG_WARN, "position = %d: 0..100, taking 50", pos);
        pos = 50;
    }
    angle = api->cfg_int(self, "angle", 0);
    if (angle < -180 || angle > 180) {
        api->log(self, OMK_LOG_WARN, "angle = %d: -180..180, taking 0", angle);
        angle = 0;
    }
    t = api->cfg_str(self, "transition", "medium");
    for (k = 0; k < 3 && !same(t, names[k]); k++)
        ;
    if (k == 3) {
        api->log(self, OMK_LOG_WARN, "transition = %s: soft, medium or hard, taking medium", t);
        k = 1;
    }
    g.on = 1;
    g.position = (u32)pos * 10u;
    g.angle = angle;
    g.width = widths[k];
    rc = api->nd_gnd(self, &g);
    if (rc) {
        api->log(self, OMK_LOG_ERROR, "Live GND not available (%d)%s", rc,
                 rc == -2 ? ": not on this firmware, or the firmware is not as expected" : "");
        return 2;
    }
    api->log(self, OMK_LOG_INFO, "GND2 and GND4 in the CP strip: the line at %d percent, %d degrees, %s transition",
             pos, angle, names[k]);
    return 0;
}
