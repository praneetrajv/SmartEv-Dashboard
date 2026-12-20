/*
 * sensors.c - the child process: plays every sensor for the 70 s drive
 * Owner: Person A
 *
 * The drive comes from the scenario file (scenario.c), loaded and checked
 * by the parent before fork(), so the child just plays it.
 *
 * Each tick the child writes that tick's frames into the pipe, then an
 * ID_TICK_SYNC marker. The parent processes frames as they arrive and
 * runs its scheduler when it sees the marker, so both sides stay in step
 * no matter how fast the program runs.
 *
 * Per tick:
 *   1. apply this tick's events to the "held" readings (temperatures,
 *      obstacle) and to the silence window;
 *   2. unless the sensors are silent, send the one-off events in file
 *      order, then the held readings (temperatures every tick, obstacle
 *      every tick while present);
 *   3. V2V messages go over UDP, a separate network, so silence does
 *      not stop them;
 *   4. the tick marker is always sent: it is the clock, not a sensor.
 */
#define _POSIX_C_SOURCE 200809L
#include "common.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int     g_fd;
static uint8_t g_t;
static bool    g_parent_gone;     /* write failed: controller has exited */

/* readings that stay until the scenario changes them */
static struct {
    int      coolant_c, batt_c;
    bool     obstacle, obstacle_cleared;
    float    lidar_m, camera_m, closing_mps;
    uint8_t  last_speed_req;      /* replayed by the FLOOD attack */
    uint32_t silent_until;        /* no sensor frames while t < this */
} held;

static int write_full(int fd, const void *buf, size_t n)
{
    const uint8_t *p = buf;
    while (n > 0) {
        ssize_t w = write(fd, p, n);
        if (w < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        p += w;
        n -= (size_t)w;
    }
    return 0;
}

/* Send a frame exactly as given (used for attack frames too). */
static void send_raw(can_frame_t *f)
{
    f->tick = g_t;
    if (g_parent_gone)
        return;
    if (write_full(g_fd, f, sizeof *f) < 0) {
        if (errno != EPIPE)
            perror("sensors: write");
        g_parent_gone = true;     /* nobody is listening: stop the drive */
    }
}

/* Build a correct frame: proper length and checksum. */
static void send_frame(uint16_t id, uint8_t len, const uint8_t *data)
{
    can_frame_t f;
    memset(&f, 0, sizeof f);
    f.id  = id;
    f.len = len;
    if (len > 0)
        memcpy(f.data, data, len);
    f.chk = can_checksum(&f);
    send_raw(&f);
}

static void send_u8(uint16_t id, uint8_t value)
{
    send_frame(id, 1, &value);
}

static uint16_t to_cm(float metres)
{
    return (uint16_t)(metres * 100.0f + 0.5f);
}

static void send_distances(uint16_t lidar_cm, uint16_t camera_cm, uint16_t closing_cms)
{
    uint8_t d[4];
    put_u16(&d[0], lidar_cm);
    put_u16(&d[2], closing_cms);
    send_frame(ID_LIDAR, DLC_LIDAR, d);
    put_u16(&d[0], camera_cm);
    send_frame(ID_CAMERA, DLC_CAMERA, d);
}

static void send_obd_request(uint8_t mode, uint8_t pid)
{
    uint8_t d[8] = { 0 };
    d[0] = (mode == OBD_MODE_CURRENT) ? 2 : 1;   /* number of meaningful bytes */
    d[1] = mode;
    d[2] = pid;
    send_frame(ID_OBD_REQ, DLC_OBD_REQ, d);
}

/* ---------------- Mission 7 attacks ---------------- */
static void send_attack(const scenario_event_t *ev)
{
    switch ((attack_kind_t)ev->a) {
    case ATK_BAD_ID: {
        uint8_t junk[2] = { 0xDE, 0xAD };
        send_frame(ID_ATTACK_UNKNOWN, 2, junk);        /* unknown ID 0x666    */
        break;
    }
    case ATK_BAD_LEN: {
        uint8_t bad[3] = { 120, 0, 0 };
        send_frame(ID_SPEED_REQ, 3, bad);              /* 0x100 must be DLC 1 */
        break;
    }
    case ATK_FLOOD:
        for (int i = 0; i < ev->b; i++)                /* replay the last request */
            send_u8(ID_SPEED_REQ, held.last_speed_req);
        break;
    case ATK_BAD_CHK: {
        can_frame_t f;
        memset(&f, 0, sizeof f);
        f.id      = ID_SPEED_REQ;
        f.len     = DLC_SPEED_REQ;
        f.data[0] = 150;                               /* attacker wants 150  */
        f.chk     = (uint8_t)(can_checksum(&f) ^ 0x5A);/* corrupted           */
        send_raw(&f);
        break;
    }
    }
}

/* ---------------- one tick ---------------- */
static void update_held(const scenario_event_t *ev)
{
    switch (ev->kind) {
    case EV_COOLANT:   held.coolant_c = ev->a; break;
    case EV_BATT_TEMP: held.batt_c    = ev->a; break;
    case EV_OBSTACLE:
        held.obstacle    = true;
        held.lidar_m     = ev->x;
        held.camera_m    = ev->y;
        held.closing_mps = ev->z;
        break;
    case EV_OBSTACLE_CLEAR:
        held.obstacle         = false;
        held.obstacle_cleared = true;            /* send "no object" once */
        break;
    case EV_SENSOR_SILENT:
        held.silent_until = ev->t + (uint32_t)ev->a;
        break;
    default:
        break;                                   /* one-off events: see send_event */
    }
}

static void send_event(const scenario_event_t *ev)
{
    switch (ev->kind) {
    case EV_SPEED_REQ:
        held.last_speed_req = (uint8_t)ev->a;
        send_u8(ID_SPEED_REQ, (uint8_t)ev->a);
        break;
    case EV_MEDIA:
        send_u8(ID_MEDIA, (uint8_t)ev->a);
        break;
    case EV_ROAD_CLOSED: {
        uint8_t rc[2] = { (uint8_t)ev->a, (uint8_t)ev->b };
        send_frame(ID_ROAD_CLOSED, DLC_ROAD_CLOSED, rc);
        break;
    }
    case EV_OBD_READ:
        send_obd_request(OBD_MODE_CURRENT, OBD_PID_SPEED);
        send_obd_request(OBD_MODE_CURRENT, OBD_PID_COOLANT);
        send_obd_request(OBD_MODE_CURRENT, OBD_PID_HV_SOC);
        send_obd_request(OBD_MODE_DTC, 0);
        break;
    case EV_FAULT_CLEAR:
        send_u8(ID_FAULT_CLEAR, 1);
        break;
    case EV_ATTACK:
        send_attack(ev);
        break;
    default:
        break;                                   /* held readings and V2V: elsewhere */
    }
}

static void send_held(void)
{
    send_u8(ID_COOLANT_TEMP, (uint8_t)(held.coolant_c + 40));   /* OBD style offset */
    send_u8(ID_BATT_TEMP,    (uint8_t)(held.batt_c + 40));
    if (held.obstacle) {
        send_distances(to_cm(held.lidar_m), to_cm(held.camera_m), to_cm(held.closing_mps));
    } else if (held.obstacle_cleared) {
        send_distances(DIST_NO_OBJECT, DIST_NO_OBJECT, 0);
        held.obstacle_cleared = false;
    }
}

/* ---------------- main child loop ---------------- */
void sensors_run(int write_fd, const scenario_t *sc, uint32_t tick_ms)
{
    g_fd = write_fd;
    held.coolant_c = COOLANT_NORMAL_C;
    held.batt_c    = BATT_NORMAL_C;
    const struct timespec tick_sleep = { (time_t)(tick_ms / 1000u),
                                         (long)(tick_ms % 1000u) * 1000000L };
    size_t next = 0;                              /* events are sorted by time */

    for (uint32_t t = 0; t <= SIM_DURATION_S && !g_parent_gone; t++) {
        g_t = (uint8_t)t;
        size_t first = next;
        while (next < sc->n && sc->ev[next].t == t)
            update_held(&sc->ev[next++]);

        bool silent = t < held.silent_until;
        for (size_t i = first; i < next; i++) {
            if (sc->ev[i].kind == EV_V2V)
                v2v_send(sc->ev[i].msg);          /* separate network */
            else if (!silent)
                send_event(&sc->ev[i]);
        }
        if (!silent)
            send_held();

        send_u8(ID_TICK_SYNC, (uint8_t)t);        /* end of tick */
        nanosleep(&tick_sleep, NULL);
    }
}
