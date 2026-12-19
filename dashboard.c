#include "common.h"

const char *state_name(veh_state_t st)
{
    switch (st) {
        case ST_CRUISE:  return "CRUISE";
        case ST_BRAKE:   return "BRAKE";
        case ST_STOPPED: return "STOPPED";
        case ST_SLOW:
        default:         return "SLOW";
    }
}

void dashboard_task(vehicle_t *v)
{
    logf_t(v,
           "[DASH t=%2us] speed=%5.1f km/h | pwm=%5.1f%% | soc=%6.2f%% | state=%-7s | media=%-5s | warn=%s (arb=%s)\n",
           v->t,
           v->speed_kmh,
           v->duty_pct,
           v->soc_pct,
           state_name(v->state),
           v->media_muted ? "MUTED" : "ON",
           (v->warnings == 0U) ? "NONE" : "ACTIVE",
           reason_name(v->reason));
}
