#include "common.h"

const char *reason_name(arb_reason_t reason)
{
    switch (reason) {
        case REASON_BATT_FAULT: return "BATT_FAULT";
        case REASON_OBSTACLE:   return "OBSTACLE";
        case REASON_V2V:        return "V2V";
        case REASON_LOW_BATT:   return "LOW_BATT";
        case REASON_DRIVER:
        default:                return "DRIVER";
    }
}

void state_arbitrate(vehicle_t *v)
{
    if ((v->warnings & W_BATT_FAULT) != 0U) {
        v->reason = REASON_BATT_FAULT;
        v->state = ST_STOPPED;
        v->target_kmh = 0.0f;
        return;
    }

    if ((v->warnings & W_OBSTACLE) != 0U) {
        v->reason = REASON_OBSTACLE;
        v->state = (v->speed_kmh <= 0.05f) ? ST_STOPPED : ST_BRAKE;
        return;
    }

    if (v->soc_pct < 20.0f) {
        v->warnings |= W_LOW_BATT;
        v->reason = REASON_LOW_BATT;
        v->state = ST_SLOW;
        v->target_kmh = 30.0f;
        return;
    }

    v->warnings &= ~W_LOW_BATT;
    v->reason = REASON_DRIVER;
    v->state = (v->target_kmh >= 60.0f) ? ST_CRUISE : ST_SLOW;
    v->target_kmh = v->driver_req_kmh;
}
