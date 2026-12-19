/*
 * obd.c - OBD-II style diagnostic requests (Mission 6)
 * Owner: Person A
 *
 * Request  0x7DF: [0] byte count, [1] mode, [2] PID
 * Response 0x7E8: [0] byte count, [1] mode + 0x40, [2] PID, [3..] data
 *
 *   Mode 01 PID 0x0D speed   : A = km/h
 *   Mode 01 PID 0x05 coolant : A = degC + 40
 *   Mode 01 PID 0x5B HV SoC  : A = percent * 255 / 100
 *   Mode 03 (read DTCs)      : 0x43, count, then 2 bytes per code
 *   Mode 04 (clear DTCs)     : only granted if battery <= 60 degC
 *   Unsupported              : negative response 0x7F, mode, 0x12
 */
#include "common.h"
#include <stdio.h>
#include <string.h>

/* "P0A7E" -> 0x0A 0x7E (SAE J2012 two-byte encoding) */
static void dtc_encode(const char *code, uint8_t *out)
{
    uint8_t type;
    switch (code[0]) {
    case 'C': type = 1; break;
    case 'B': type = 2; break;
    case 'U': type = 3; break;
    default:  type = 0; break;   /* 'P' powertrain */
    }
    uint8_t nib[4];
    for (int i = 0; i < 4; i++) {
        char ch = code[i + 1];
        nib[i] = (uint8_t)((ch >= 'A') ? (ch - 'A' + 10) : (ch - '0'));
    }
    out[0] = (uint8_t)((type << 6) | ((nib[0] & 0x3u) << 4) | (nib[1] & 0xFu));
    out[1] = (uint8_t)(((nib[2] & 0xFu) << 4) | (nib[3] & 0xFu));
}

static void print_response(const vehicle_t *v, const uint8_t *d, const char *meaning)
{
    logf_t(v, "OBD  0x7E8 resp: %02X %02X %02X %02X %02X %02X %02X %02X  -> %s\n",
           d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], meaning);
}

void obd_handle(vehicle_t *v, const can_frame_t *req)
{
    uint8_t mode = req->data[1];
    uint8_t pid  = req->data[2];
    uint8_t r[8] = { 0 };
    char    meaning[80];

    if (mode == OBD_MODE_CURRENT) {
        logf_t(v, "OBD  0x7DF req : mode 01 PID 0x%02X\n", pid);
        r[1] = (uint8_t)(mode + 0x40);
        r[2] = pid;
        switch (pid) {
        case OBD_PID_SPEED: {
            float s = v->speed_kmh < 0 ? 0 : (v->speed_kmh > 255 ? 255 : v->speed_kmh);
            r[0] = 3;
            r[3] = (uint8_t)(s + 0.5f);
            snprintf(meaning, sizeof meaning, "speed %u km/h", r[3]);
            break;
        }
        case OBD_PID_COOLANT:
            r[0] = 3;
            r[3] = (uint8_t)(v->coolant_c + 40);
            snprintf(meaning, sizeof meaning, "coolant %d C", r[3] - 40);
            break;
        case OBD_PID_HV_SOC:
            r[0] = 3;
            r[3] = (uint8_t)(v->soc_pct * 255.0f / 100.0f + 0.5f);
            snprintf(meaning, sizeof meaning, "charge %.1f %% (raw %u)",
                     r[3] * 100.0f / 255.0f, r[3]);
            break;
        default:
            r[0] = 3; r[1] = 0x7F; r[2] = mode; r[3] = 0x12;
            snprintf(meaning, sizeof meaning, "negative: PID not supported");
            break;
        }
        print_response(v, r, meaning);
        return;
    }

    if (mode == OBD_MODE_DTC) {
        logf_t(v, "OBD  0x7DF req : mode 03 (read fault codes)\n");
        r[1] = 0x43;
        uint8_t count = 0, pos = 3;
        meaning[0] = '\0';
        for (const dtc_node_t *n = v->dtcs; n != NULL; n = n->next) {
            if (pos + 1 < 8) {                 /* 2 codes fit in one frame */
                dtc_encode(n->code, &r[pos]);
                pos += 2;
                strncat(meaning, n->code, sizeof meaning - strlen(meaning) - 2);
                strncat(meaning, " ", sizeof meaning - strlen(meaning) - 1);
            }
            count++;
        }
        r[2] = count;
        r[0] = (uint8_t)(pos - 1);
        if (count == 0)
            snprintf(meaning, sizeof meaning, "no fault codes");
        print_response(v, r, meaning);
        return;
    }

    if (mode == OBD_MODE_CLEAR) {
        logf_t(v, "OBD  0x7DF req : mode 04 (clear fault codes)\n");
        v->fault_clear_req = true;   /* thermal_task decides if it is safe */
        return;
    }

    r[0] = 3; r[1] = 0x7F; r[2] = mode; r[3] = 0x11;
    print_response(v, r, "negative: mode not supported");
}
