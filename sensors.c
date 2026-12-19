/*
 * sensors.c - the child process: plays every sensor for the 70 s drive
 * Owner: Person A
 *
 * Each tick the child writes that tick's frames into the pipe, then an
 * ID_TICK_SYNC marker. The parent processes frames as they arrive and
 * runs its scheduler when it sees the marker, so both sides stay in step
 * no matter how fast the program runs.
 *
 * Design decision (say this in the viva): during 20-29 s the sensors
 * report the scripted values from the brief (LiDAR 18.0 m, camera 19.0 m,
 * closing 10 m/s) every tick. At 30 s they report "no object".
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
    if (write_full(g_fd, f, sizeof *f) < 0)
        perror("sensors: write");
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

/* ---------------- scenario schedules ---------------- */
static int coolant_at(uint32_t t)
{
    if (t >= COOLANT_COOL_S) return COOLANT_COOL_C;
    if (t >= COOLANT_HOT_S)  return COOLANT_HOT_C;
    return COOLANT_NORMAL_C;
}

static int batt_temp_at(uint32_t t)
{
    if (t >= BATT_COOL_S) return BATT_COOL_C;
    if (t >= BATT_HOT_S)  return BATT_HOT_C;
    return BATT_NORMAL_C;
}

static void send_obstacle(uint32_t t)
{
    uint8_t d[4];
    if (t >= OBS_START_S && t < OBS_CLEAR_S) {
        put_u16(&d[0], (uint16_t)(LIDAR_DIST_M * 100.0f + 0.5f));
        put_u16(&d[2], (uint16_t)(CLOSING_SPEED_MPS * 100.0f + 0.5f));
        send_frame(ID_LIDAR, DLC_LIDAR, d);
        put_u16(&d[0], (uint16_t)(CAMERA_DIST_M * 100.0f + 0.5f));
        send_frame(ID_CAMERA, DLC_CAMERA, d);
    } else if (t == OBS_CLEAR_S) {
        put_u16(&d[0], DIST_NO_OBJECT);
        put_u16(&d[2], 0);
        send_frame(ID_LIDAR, DLC_LIDAR, d);
        send_frame(ID_CAMERA, DLC_CAMERA, d);
    }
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
static void attack_bad_id_and_length(void)
{
    uint8_t junk[2] = { 0xDE, 0xAD };
    send_frame(ID_ATTACK_UNKNOWN, 2, junk);          /* unknown ID 0x666    */

    uint8_t bad[3] = { 120, 0, 0 };
    send_frame(ID_SPEED_REQ, 3, bad);                /* 0x100 must be DLC 1 */
}

static void attack_flood(void)
{
    for (uint32_t i = 0; i < ATTACK_FLOOD_COUNT; i++)
        send_u8(ID_SPEED_REQ, DRIVER_SPEED_T10);     /* 8 speed frames      */
}

static void attack_bad_checksum(void)
{
    can_frame_t f;
    memset(&f, 0, sizeof f);
    f.id      = ID_SPEED_REQ;
    f.len     = DLC_SPEED_REQ;
    f.data[0] = 150;                                 /* attacker wants 150  */
    f.chk     = (uint8_t)(can_checksum(&f) ^ 0x5A);  /* corrupted           */
    send_raw(&f);
}

/* ---------------- main child loop ---------------- */
void sensors_run(int write_fd)
{
    g_fd = write_fd;
    const struct timespec tick_sleep = { 0, (long)TICK_REAL_US * 1000L };

    for (uint32_t t = 0; t <= SIM_DURATION_S; t++) {
        g_t = (uint8_t)t;

        /* Mission 1 / 2: driver */
        if (t == 0) {
            send_u8(ID_SPEED_REQ, DRIVER_SPEED_T0);
            send_u8(ID_MEDIA, 1);
        }
        if (t == 10)
            send_u8(ID_SPEED_REQ, DRIVER_SPEED_T10);

        /* temperatures every tick (offset +40, OBD style) */
        send_u8(ID_COOLANT_TEMP, (uint8_t)(coolant_at(t) + 40));
        send_u8(ID_BATT_TEMP,    (uint8_t)(batt_temp_at(t) + 40));

        /* Mission 3: obstacle */
        send_obstacle(t);

        /* Mission 4: road closed */
        if (t == ROAD_CLOSED_S) {
            uint8_t rc[2] = { ROAD_CLOSED_ROW, ROAD_CLOSED_COL };
            send_frame(ID_ROAD_CLOSED, DLC_ROAD_CLOSED, rc);
        }

        /* Mission 5: V2V over UDP. A junk packet first, then BRAKE. */
        if (t == V2V_S) {
            v2v_send("ACCEL");
            v2v_send(V2V_MSG_BRAKE);
        }

        /* Mission 6: OBD read and fault clear attempts */
        if (t == OBD_QUERY_S) {
            send_obd_request(OBD_MODE_CURRENT, OBD_PID_SPEED);
            send_obd_request(OBD_MODE_CURRENT, OBD_PID_COOLANT);
            send_obd_request(OBD_MODE_CURRENT, OBD_PID_HV_SOC);
            send_obd_request(OBD_MODE_DTC, 0);
            send_u8(ID_FAULT_CLEAR, 1);   /* battery still 65 C: refused */
        }
        if (t == FAULT_CLEAR_S)
            send_u8(ID_FAULT_CLEAR, 1);   /* battery 40 C: accepted      */

        /* Mission 7: attacks */
        if (t == ATTACK_BADID_S)  attack_bad_id_and_length();
        if (t == ATTACK_FLOOD_S)  attack_flood();
        if (t == ATTACK_BADCHK_S) attack_bad_checksum();

        /* end of tick */
        send_u8(ID_TICK_SYNC, (uint8_t)t);
        nanosleep(&tick_sleep, NULL);
    }
}
