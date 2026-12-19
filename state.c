#include "common.h"

const char *state_name(veh_state_t s)
{
    switch (s) {
        case ST_CRUISE:  return "CRUISE";
        case ST_SLOW:    return "SLOW";
        case ST_BRAKE:   return "BRAKE";
        case ST_STOPPED: return "STOPPED";
        default:         return "UNKNOWN";
    }
}

const char *reason_name(arb_reason_t r)
{
    switch (r) {
        case REASON_DRIVER:     return "DRIVER";
        case REASON_LOW_BATT:   return "LOW_BATT";
        case REASON_V2V:        return "V2V";
        case REASON_OBSTACLE:   return "OBSTACLE";
        case REASON_BATT_FAULT: return "BATT_FAULT";
        default:                return "UNKNOWN";
    }
}

void state_arbitrate(vehicle_t *v)
{
    bool batt_fault = dtc_has(v->dtcs, DTC_BATT_OVERTEMP) ||
                      ((v->warnings & W_BATT_FAULT) != 0u) ||
                      (v->batt_c > BATT_FAULT_C);
    bool obstacle   = (v->warnings & W_OBSTACLE) != 0u;
    bool v2v_active = (v->t < v->v2v_until) || ((v->warnings & W_V2V_BRAKE) != 0u);
    bool low_batt   = (v->soc_pct < SOC_LOW_PCT);

    if (low_batt) {
        v->warnings |= W_LOW_BATT;
    } else {
        v->warnings &= (warn_flags_t)~W_LOW_BATT;
    }

    if (v->speed_kmh > OVERSPEED_KMH) {
        v->warnings |= W_OVERSPEED;
    } else {
        v->warnings &= (warn_flags_t)~W_OVERSPEED;
    }

    if (batt_fault) {
        v->reason      = REASON_BATT_FAULT;
        v->target_kmh  = 0.0f;
        v->state       = ST_STOPPED;
        v->media_muted = false;
        return;
    }

    if (obstacle) {
        v->reason      = REASON_OBSTACLE;
        v->target_kmh  = 0.0f;
        v->state       = ST_BRAKE;
        v->media_muted = true;
        return;
    }

    v->media_muted = false;

    if (v2v_active) {
        v->reason     = REASON_V2V;
        v->target_kmh = V2V_SPEED_KMH;
        v->state      = (v->target_kmh <= 0.5f) ? ST_STOPPED : ST_SLOW;
        return;
    }

    if (low_batt) {
        v->reason     = REASON_LOW_BATT;
        v->target_kmh = (v->driver_req_kmh < LOW_BATT_SPEED_KMH)
                            ? v->driver_req_kmh
                            : LOW_BATT_SPEED_KMH;
        v->state      = (v->target_kmh <= 0.5f) ? ST_STOPPED : ST_SLOW;
        return;
    }

    v->reason     = REASON_DRIVER;
    v->target_kmh = v->driver_req_kmh;
    if (v->target_kmh <= 0.5f && v->speed_kmh <= 0.5f) {
        v->state = ST_STOPPED;
    } else if (v->target_kmh < 45.0f) {
        v->state = ST_SLOW;
    } else {
        v->state = ST_CRUISE;
    }
}
