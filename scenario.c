/*
 * scenario.c - load the drive from a text file (bonus: 4 points)
 * Owner: Person A
 *
 * Format, one event per line ('#' starts a comment):
 *     <time s>  <EVENT>  [values]
 *
 *     SPEED_REQ   km/h                 MEDIA       0|1
 *     OBSTACLE    lidar_m camera_m closing_mps   (repeats every second)
 *     OBSTACLE_CLEAR                   ROAD_CLOSED row col
 *     COOLANT     degC  (holds)        BATT_TEMP   degC  (holds)
 *     V2V         word                 OBD_READ
 *     FAULT_CLEAR                      SENSOR_SILENT seconds
 *     ATTACK      BAD_ID | BAD_LEN | BAD_CHK | FLOOD count
 *
 * The whole file is checked before the drive starts. Any bad line stops
 * the program with "file:line: reason", so a typo can never half-run.
 * Events are sorted by time; lines with the same time keep file order.
 */
#define _POSIX_C_SOURCE 200809L
#include "common.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_TOKENS 5        /* time + EVENT + up to 3 values */

typedef struct {
    const char  *name;
    event_kind_t kind;
} event_name_t;

static const event_name_t event_names[] = {
    { "SPEED_REQ",      EV_SPEED_REQ      },
    { "MEDIA",          EV_MEDIA          },
    { "OBSTACLE",       EV_OBSTACLE       },
    { "OBSTACLE_CLEAR", EV_OBSTACLE_CLEAR },
    { "COOLANT",        EV_COOLANT        },
    { "BATT_TEMP",      EV_BATT_TEMP      },
    { "ROAD_CLOSED",    EV_ROAD_CLOSED    },
    { "V2V",            EV_V2V            },
    { "OBD_READ",       EV_OBD_READ       },
    { "FAULT_CLEAR",    EV_FAULT_CLEAR    },
    { "ATTACK",         EV_ATTACK         },
    { "SENSOR_SILENT",  EV_SENSOR_SILENT  },
};

/* ---------- number parsing: the whole token must be a number ---------- */
static bool parse_long(const char *tok, long lo, long hi, long *out)
{
    char *end;
    errno = 0;
    long val = strtol(tok, &end, 10);
    if (errno != 0 || end == tok || *end != '\0' || val < lo || val > hi)
        return false;
    *out = val;
    return true;
}

static bool parse_float(const char *tok, float lo, float hi, float *out)
{
    char *end;
    errno = 0;
    float val = strtof(tok, &end);
    if (errno != 0 || end == tok || *end != '\0' || !(val >= lo && val <= hi))
        return false;
    *out = val;
    return true;
}

/* Fills ev from the value tokens. Returns NULL if fine, else the reason. */
static const char *parse_values(scenario_event_t *ev, char **tok, int ntok)
{
    long  n1, n2;
    /* distances travel as centimetres in a uint16 (0xFFFF = no object) */
    const float max_m = (float)(DIST_NO_OBJECT - 1u) / 100.0f;

    switch (ev->kind) {
    case EV_SPEED_REQ:
        if (ntok != 1 || !parse_long(tok[0], 0, 255, &n1))
            return "SPEED_REQ needs one speed, 0-255 km/h";
        ev->a = (int)n1;
        return NULL;

    case EV_MEDIA:
        if (ntok != 1 || !parse_long(tok[0], 0, 1, &n1))
            return "MEDIA needs 0 (off) or 1 (on)";
        ev->a = (int)n1;
        return NULL;

    case EV_OBSTACLE:
        if (ntok != 3 ||
            !parse_float(tok[0], 0.0f, max_m, &ev->x) ||
            !parse_float(tok[1], 0.0f, max_m, &ev->y) ||
            !parse_float(tok[2], 0.0f, max_m, &ev->z))
            return "OBSTACLE needs lidar_m camera_m closing_mps (0-655 each)";
        return NULL;

    case EV_COOLANT:
    case EV_BATT_TEMP:
        if (ntok != 1 || !parse_long(tok[0], -40, 215, &n1))
            return "temperature must be -40 to 215 degC";
        ev->a = (int)n1;
        return NULL;

    case EV_ROAD_CLOSED:
        if (ntok != 2 || !parse_long(tok[0], 0, GRID_ROWS - 1, &n1) ||
            !parse_long(tok[1], 0, GRID_COLS - 1, &n2))
            return "ROAD_CLOSED needs row col inside the 8x8 map (0-7)";
        ev->a = (int)n1;
        ev->b = (int)n2;
        return NULL;

    case EV_V2V:
        if (ntok != 1 || strlen(tok[0]) >= V2V_MSG_MAX)
            return "V2V needs one word, at most 15 characters";
        snprintf(ev->msg, sizeof ev->msg, "%s", tok[0]);
        return NULL;

    case EV_ATTACK:
        if (ntok == 1 && strcmp(tok[0], "BAD_ID") == 0)  { ev->a = ATK_BAD_ID;  return NULL; }
        if (ntok == 1 && strcmp(tok[0], "BAD_LEN") == 0) { ev->a = ATK_BAD_LEN; return NULL; }
        if (ntok == 1 && strcmp(tok[0], "BAD_CHK") == 0) { ev->a = ATK_BAD_CHK; return NULL; }
        if (ntok == 2 && strcmp(tok[0], "FLOOD") == 0 && parse_long(tok[1], 1, 50, &n1)) {
            ev->a = ATK_FLOOD;
            ev->b = (int)n1;
            return NULL;
        }
        return "ATTACK needs BAD_ID, BAD_LEN, BAD_CHK or FLOOD <1-50>";

    case EV_SENSOR_SILENT:
        if (ntok != 1 || !parse_long(tok[0], 1, SIM_DURATION_S, &n1))
            return "SENSOR_SILENT needs a number of seconds (1-70)";
        ev->a = (int)n1;
        return NULL;

    case EV_OBSTACLE_CLEAR:
    case EV_OBD_READ:
    case EV_FAULT_CLEAR:
        return (ntok == 0) ? NULL : "this event takes no values";
    }
    return "unknown event";
}

static bool fail(const char *path, int line, const char *why)
{
    fprintf(stderr, "%s:%d: %s\n", path, line, why);
    return false;
}

bool scenario_load(const char *path, scenario_t *out)
{
    FILE *fp = fopen(path, "r");
    if (fp == NULL) {
        fprintf(stderr, "%s: %s\n", path, strerror(errno));
        return false;
    }

    out->n = 0;
    char buf[256];
    int  line = 0;
    bool ok = true;

    while (ok && fgets(buf, sizeof buf, fp) != NULL) {
        line++;
        if (strchr(buf, '\n') == NULL && !feof(fp)) {
            ok = fail(path, line, "line longer than 255 characters");
            break;
        }
        char *hash = strchr(buf, '#');
        if (hash != NULL)
            *hash = '\0';

        char *tok[MAX_TOKENS], *save = NULL;
        int ntok = 0;
        for (char *w = strtok_r(buf, " \t\r\n", &save); w != NULL;
             w = strtok_r(NULL, " \t\r\n", &save)) {
            if (ntok == MAX_TOKENS) { ntok++; break; }   /* one too many: report it */
            tok[ntok++] = w;
        }
        if (ntok == 0)
            continue;                              /* blank or comment line */
        if (ntok > MAX_TOKENS) { ok = fail(path, line, "too many values"); break; }
        if (ntok < 2)          { ok = fail(path, line, "expected: <time> <EVENT> [values]"); break; }

        scenario_event_t ev;
        memset(&ev, 0, sizeof ev);
        long t;
        if (!parse_long(tok[0], 0, SIM_DURATION_S, &t)) {
            ok = fail(path, line, "time must be a whole number of seconds, 0-70");
            break;
        }
        ev.t = (uint32_t)t;

        size_t k = 0;
        while (k < sizeof event_names / sizeof event_names[0] &&
               strcmp(event_names[k].name, tok[1]) != 0)
            k++;
        if (k == sizeof event_names / sizeof event_names[0]) {
            char why[96];
            snprintf(why, sizeof why, "unknown event \"%s\"", tok[1]);
            ok = fail(path, line, why);
            break;
        }
        ev.kind = event_names[k].kind;

        const char *why = parse_values(&ev, &tok[2], ntok - 2);
        if (why != NULL) { ok = fail(path, line, why); break; }

        if (out->n == MAX_SCENARIO_EVENTS) {
            ok = fail(path, line, "too many events (max 256)");
            break;
        }
        /* insertion keeps the list sorted by time, file order within a tick */
        size_t pos = out->n;
        while (pos > 0 && out->ev[pos - 1].t > ev.t) {
            out->ev[pos] = out->ev[pos - 1];
            pos--;
        }
        out->ev[pos] = ev;
        out->n++;
    }

    if (ok && ferror(fp)) {
        fprintf(stderr, "%s: read error\n", path);
        ok = false;
    }
    fclose(fp);
    return ok;
}
