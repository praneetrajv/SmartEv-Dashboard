/*
 * can.c - frame validation (Mission 7) and the handler table
 * Owner: Person A
 *
 * Validation order for every frame (first failure wins):
 *   1. ID known?            -> else CAN_ERR_ID     (0x666 at 15 s)
 *   2. length == expected?  -> else CAN_ERR_LEN    (bad DLC at 15 s)
 *   3. checksum correct?    -> else CAN_ERR_CHK    (17 s)
 *   4. <= 5 of this ID this tick? -> else CAN_ERR_FLOOD (16 s: 8 frames)
 */
#include "common.h"
#include <stdio.h>

/* ------------------------------------------------------------------
 * Frame handlers: each one decodes one ID into the vehicle state.
 * They only store values; decisions happen in the scheduler tasks.
 * ------------------------------------------------------------------ */
static void h_speed_req(vehicle_t *v, const can_frame_t *f)
{
    float req = (float)f->data[0];
    if (req != v->driver_req_kmh)
        logf_t(v, "CAN  0x100 driver requests %.0f km/h\n", req);
    v->driver_req_kmh = req;
}

static void h_media(vehicle_t *v, const can_frame_t *f)
{
    v->media_on = (f->data[0] != 0);
    logf_t(v, "CAN  0x101 media %s\n", v->media_on ? "ON" : "OFF");
}

static void h_lidar(vehicle_t *v, const can_frame_t *f)
{
    uint16_t cm = get_u16(&f->data[0]);
    v->lidar_m     = (cm == DIST_NO_OBJECT) ? -1.0f : (float)cm / 100.0f;
    v->closing_mps = (float)get_u16(&f->data[2]) / 100.0f;
}

static void h_camera(vehicle_t *v, const can_frame_t *f)
{
    uint16_t cm = get_u16(&f->data[0]);
    v->camera_m = (cm == DIST_NO_OBJECT) ? -1.0f : (float)cm / 100.0f;
}

static void h_coolant(vehicle_t *v, const can_frame_t *f)
{
    v->coolant_c = (int16_t)f->data[0] - 40;
}

static void h_batt_temp(vehicle_t *v, const can_frame_t *f)
{
    v->batt_c = (int16_t)f->data[0] - 40;
}

static void h_fault_clear(vehicle_t *v, const can_frame_t *f)
{
    if (f->data[0] == 1) {
        v->fault_clear_req = true;
        logf_t(v, "CAN  0x150 driver requests fault clear\n");
    }
}

static void h_road_closed(vehicle_t *v, const can_frame_t *f)
{
    uint8_t r = f->data[0], c = f->data[1];
    if (r >= GRID_ROWS || c >= GRID_COLS) {
        logf_t(v, "CAN  0x160 ignored: cell (%u,%u) outside map\n", r, c);
        return;
    }
    grid[r][c] = '#';
    v->replan_needed = true;
    v->warnings |= W_ROUTE_REPLAN;
    logf_t(v, "CAN  0x160 road closed at row %u col %u -> replan\n", r, c);
}

static void h_obd_req(vehicle_t *v, const can_frame_t *f)
{
    obd_handle(v, f);
}

/* ------------------------------------------------------------------
 * The function-pointer table. Adding a new frame = adding one line.
 * ------------------------------------------------------------------ */
static const frame_handler_t handlers[] = {
    { ID_SPEED_REQ,    DLC_SPEED_REQ,    h_speed_req,   "SPEED_REQ"   },
    { ID_MEDIA,        DLC_MEDIA,        h_media,       "MEDIA"       },
    { ID_LIDAR,        DLC_LIDAR,        h_lidar,       "LIDAR"       },
    { ID_CAMERA,       DLC_CAMERA,       h_camera,      "CAMERA"      },
    { ID_COOLANT_TEMP, DLC_COOLANT_TEMP, h_coolant,     "COOLANT"     },
    { ID_BATT_TEMP,    DLC_BATT_TEMP,    h_batt_temp,   "BATT_TEMP"   },
    { ID_FAULT_CLEAR,  DLC_FAULT_CLEAR,  h_fault_clear, "FAULT_CLEAR" },
    { ID_ROAD_CLOSED,  DLC_ROAD_CLOSED,  h_road_closed, "ROAD_CLOSED" },
    { ID_OBD_REQ,      DLC_OBD_REQ,      h_obd_req,     "OBD_REQ"     },
};
#define N_HANDLERS (sizeof handlers / sizeof handlers[0])

_Static_assert(sizeof handlers / sizeof handlers[0] <= MAX_TRACKED_IDS,
               "flood counter array too small for handler table");

static int find_handler(uint16_t id)
{
    for (size_t i = 0; i < N_HANDLERS; i++)
        if (handlers[i].id == id)
            return (int)i;
    return -1;
}

static void reject(vehicle_t *v, const can_frame_t *f, const char *why)
{
    v->frames_rejected++;
    v->warnings |= W_CAN_ATTACK;
    logf_t(v, "SEC  REJECT id=0x%03X len=%u chk=0x%02X : %s\n",
           (unsigned)f->id, (unsigned)f->len, (unsigned)f->chk, why);
}

int can_validate(vehicle_t *v, const can_frame_t *f)
{
    int i = find_handler(f->id);
    if (i < 0) {
        reject(v, f, "unknown ID");
        return CAN_ERR_ID;
    }

    if (f->len != handlers[i].dlc) {
        char why[64];
        snprintf(why, sizeof why, "wrong length (expected %u for %s)",
                 (unsigned)handlers[i].dlc, handlers[i].name);
        reject(v, f, why);
        return CAN_ERR_LEN;
    }

    uint8_t expect = can_checksum(f);
    if (expect != f->chk) {
        char why[64];
        snprintf(why, sizeof why, "bad checksum (expected 0x%02X)", (unsigned)expect);
        reject(v, f, why);
        return CAN_ERR_CHK;
    }

    if (v->id_count_this_tick[i] < UINT8_MAX)
        v->id_count_this_tick[i]++;
    if (v->id_count_this_tick[i] > FLOOD_LIMIT_PER_TICK) {
        v->frames_rejected++;
        v->warnings |= W_CAN_FLOOD;
        return CAN_ERR_FLOOD;          /* reported once in can_new_tick() */
    }
    return CAN_OK;
}

void can_dispatch(vehicle_t *v, const can_frame_t *f)
{
    int i = find_handler(f->id);
    if (i >= 0)
        handlers[i].handler(v, f);
}

/* Called at the end of every tick: report floods, reset counters,
 * clear the per-tick security flags (the log keeps the history). */
void can_new_tick(vehicle_t *v)
{
    for (size_t i = 0; i < N_HANDLERS; i++) {
        uint8_t n = v->id_count_this_tick[i];
        if (n > FLOOD_LIMIT_PER_TICK)
            logf_t(v, "SEC  FLOOD id=0x%03X (%s): %u frames in one tick, "
                      "first %u accepted, %u dropped\n",
                   (unsigned)handlers[i].id, handlers[i].name, (unsigned)n,
                   (unsigned)FLOOD_LIMIT_PER_TICK,
                   (unsigned)(n - FLOOD_LIMIT_PER_TICK));
        v->id_count_this_tick[i] = 0;
    }
    v->warnings &= (warn_flags_t)~(W_CAN_ATTACK | W_CAN_FLOOD);
}
