/*
 * stubs_b.c - TEMPORARY stand-ins for Person B's modules
 * ------------------------------------------------------------------
 * Only here so Person A's half compiles and runs end to end today.
 * DELETE this file once state.c, pid.c, battery.c, fusion.c, astar.c
 * and dashboard.c exist (run.sh compiles every .c in the folder, so
 * keeping both gives "multiple definition" link errors).
 *
 * These are deliberately crude: no PID, no A*, no gps.csv.
 * ------------------------------------------------------------------
 */
#include "common.h"
#include <stdio.h>
#include <string.h>

char grid[GRID_ROWS][GRID_COLS + 1] = {
    "........",
    ".####...",
    "....#...",
    "..#.#.#.",
    "..#...#.",
    "..####..",
    "......#.",
    "...#....",
};

const char *state_name(veh_state_t s)
{
    static const char *n[] = { "CRUISE", "SLOW", "BRAKE", "STOPPED" };
    return (s <= ST_STOPPED) ? n[s] : "?";
}

const char *reason_name(arb_reason_t r)
{
    static const char *n[] = { "driver", "low battery", "V2V", "obstacle", "battery fault" };
    return (r <= REASON_BATT_FAULT) ? n[r] : "?";
}

/* priority: battery fault > obstacle > V2V > low battery > driver */
void state_arbitrate(vehicle_t *v)
{
    float target = v->driver_req_kmh;
    veh_state_t st = ST_CRUISE;
    arb_reason_t why = REASON_DRIVER;

    if (v->warnings & W_BATT_FAULT)      { target = 0;  st = ST_BRAKE;   why = REASON_BATT_FAULT; }
    else if (v->warnings & W_OBSTACLE)   { target = 0;  st = ST_BRAKE;   why = REASON_OBSTACLE; }
    else if (v->warnings & W_V2V_BRAKE)  { target = V2V_SPEED_KMH; st = ST_SLOW; why = REASON_V2V; }
    else if (v->warnings & W_LOW_BATT) {
        if (target > LOW_BATT_SPEED_KMH) target = LOW_BATT_SPEED_KMH;
        st = ST_SLOW; why = REASON_LOW_BATT;
    }
    if (target <= 0 && v->speed_kmh <= 0) st = ST_STOPPED;

    if (st != v->state || why != v->reason)
        logf_t(v, "STATE %s -> %s (%s)\n", state_name(v->state), state_name(st), reason_name(why));
    v->target_kmh  = target;
    v->state       = st;
    v->reason      = why;
    v->media_muted = (st == ST_BRAKE);
}

void pid_task(vehicle_t *v)          /* stub: jumps up to 10 km/h per tick */
{
    float before = v->speed_kmh, d = v->target_kmh - v->speed_kmh;
    if (d > 10) d = 10;
    if (d < -10) d = -10;
    v->speed_kmh += d;
    v->duty_pct = v->target_kmh > 0 ? v->target_kmh : 0;
    if (v->speed_kmh < before) battery_regen(v, before - v->speed_kmh);
    if (v->speed_kmh > OVERSPEED_KMH) v->warnings |= W_OVERSPEED;
    else v->warnings &= (warn_flags_t)~W_OVERSPEED;
}

void battery_regen(vehicle_t *v, float kmh_lost)
{
    v->soc_pct += kmh_lost * REGEN_PCT_PER_KMH;
    if (v->soc_pct > 100) v->soc_pct = 100;
}

void battery_task(vehicle_t *v)
{
    if (v->speed_kmh > 0)
        v->soc_pct -= BATT_DRIVE_CURRENT_A * BATT_SECONDS_PER_TICK / 3600.0f
                      / BATT_CAPACITY_AH * 100.0f;
    if (v->soc_pct < SOC_LOW_PCT) v->warnings |= W_LOW_BATT;
}

void fusion_task(vehicle_t *v)
{
    v->warnings &= (warn_flags_t)~W_OBSTACLE;
    if (v->lidar_m < 0 || v->camera_m < 0) { v->fused_m = v->ttc_s = -1; return; }
    float w1 = 1 / LIDAR_VAR, w2 = 1 / CAMERA_VAR;
    v->fused_m   = (w1 * v->lidar_m + w2 * v->camera_m) / (w1 + w2);
    v->fused_var = 1 / (w1 + w2);
    v->ttc_s     = v->closing_mps > 0 ? v->fused_m / v->closing_mps : -1;
    if (v->ttc_s >= 0 && v->ttc_s < TTC_BRAKE_S) v->warnings |= W_OBSTACLE;
}

bool astar_plan(cell_t start, cell_t goal, route_t *out)
{
    (void)goal;
    out->cells[0] = start;
    out->len = 1;
    out->idx = 0;
    return true;
}

void route_task(vehicle_t *v)
{
    if (v->replan_needed) {
        v->replan_needed = false;
        logf_t(v, "ROUTE (stub) replan requested - A* comes from Person B\n");
    }
}

void gps_task(vehicle_t *v) { (void)v; }

void dashboard_task(vehicle_t *v)
{
    char w[128] = "";
    static const struct { warn_flags_t bit; const char *name; } f[] = {
        { W_OVERSPEED, "OVERSPEED " }, { W_LOW_BATT, "LOW_BATT " }, { W_OBSTACLE, "OBSTACLE " },
        { W_V2V_BRAKE, "V2V " }, { W_COOLANT_HOT, "FAN " }, { W_BATT_FAULT, "BATT_FAULT " },
        { W_CAN_ATTACK, "CAN_ATTACK " }, { W_CAN_FLOOD, "CAN_FLOOD " }, { W_ROUTE_REPLAN, "REPLAN " },
    };
    for (size_t i = 0; i < sizeof f / sizeof f[0]; i++)
        if (v->warnings & f[i].bit) snprintf(w + strlen(w), sizeof w - strlen(w), "%s", f[i].name);
    logf_t(v, "DASH speed %5.1f km/h | duty %5.1f %% | charge %6.2f %% | %-7s | media %s | warn: %s\n",
           v->speed_kmh, v->duty_pct, v->soc_pct, state_name(v->state),
           !v->media_on ? "off" : (v->media_muted ? "MUTED" : "on"), w[0] ? w : "none");
}
