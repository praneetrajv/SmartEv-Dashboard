#ifndef SMARTEV_COMMON_H
#define SMARTEV_COMMON_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define SIM_DURATION_S        70u
#define TICK_S                1u
#define TICK_REAL_US          100000u

#define DASH_PERIOD_S         5u
#define GPS_PERIOD_S          5u
#define MOVE_PERIOD_S         5u

#define CAN_MAX_DLC           8u

typedef struct {
    uint16_t id;
    uint8_t  len;
    uint8_t  data[CAN_MAX_DLC];
    uint8_t  chk;
    uint8_t  tick;
} can_frame_t;

static inline uint8_t can_checksum(const can_frame_t *f)
{
    uint8_t c = (uint8_t)(f->id >> 8) ^ (uint8_t)(f->id & 0xFFu) ^ f->len;
    for (uint8_t i = 0; i < f->len && i < CAN_MAX_DLC; i++)
        c ^= f->data[i];
    return c;
}

static inline void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline uint16_t get_u16(const uint8_t *p)   { return (uint16_t)((p[0] << 8) | p[1]); }

#define ID_SPEED_REQ      0x100u
#define DLC_SPEED_REQ     1u
#define ID_MEDIA          0x101u
#define DLC_MEDIA         1u
#define ID_LIDAR          0x120u
#define DLC_LIDAR         4u
#define ID_CAMERA         0x121u
#define DLC_CAMERA        2u
#define ID_COOLANT_TEMP   0x130u
#define DLC_COOLANT_TEMP  1u
#define ID_BATT_TEMP      0x131u
#define DLC_BATT_TEMP     1u
#define ID_FAULT_CLEAR    0x150u
#define DLC_FAULT_CLEAR   1u
#define ID_ROAD_CLOSED    0x160u
#define DLC_ROAD_CLOSED   2u
#define ID_OBD_REQ        0x7DFu
#define DLC_OBD_REQ       8u
#define ID_OBD_RESP       0x7E8u

#define DIST_NO_OBJECT    0xFFFFu
#define ID_ATTACK_UNKNOWN 0x666u

#define OBD_MODE_CURRENT  0x01u
#define OBD_MODE_DTC      0x03u
#define OBD_MODE_CLEAR    0x04u
#define OBD_PID_COOLANT   0x05u
#define OBD_PID_SPEED     0x0Du
#define OBD_PID_HV_SOC    0x5Bu

struct vehicle;
typedef void (*frame_handler_fn)(struct vehicle *v, const can_frame_t *f);

typedef struct {
    uint16_t         id;
    uint8_t          dlc;
    frame_handler_fn handler;
    const char      *name;
} frame_handler_t;

#define FLOOD_LIMIT_PER_TICK  5u
#define MAX_TRACKED_IDS       16u

#define W_OVERSPEED     (1u << 0)
#define W_LOW_BATT      (1u << 1)
#define W_OBSTACLE      (1u << 2)
#define W_V2V_BRAKE     (1u << 3)
#define W_COOLANT_HOT   (1u << 4)
#define W_BATT_FAULT    (1u << 5)
#define W_CAN_ATTACK    (1u << 6)
#define W_CAN_FLOOD     (1u << 7)
#define W_ROUTE_REPLAN  (1u << 8)

typedef uint16_t warn_flags_t;

typedef enum { ST_CRUISE = 0, ST_SLOW, ST_BRAKE, ST_STOPPED } veh_state_t;

typedef enum {
    REASON_DRIVER = 0,
    REASON_LOW_BATT,
    REASON_V2V,
    REASON_OBSTACLE,
    REASON_BATT_FAULT
} arb_reason_t;

#define DRIVER_SPEED_T0          40u
#define DRIVER_SPEED_T10         90u
#define OVERSPEED_KMH            80.0f

#define PID_KP                   2.0f
#define PID_KI                   0.3f
#define PID_KD                   0.5f
#define DUTY_MIN                 0.0f
#define DUTY_MAX                 100.0f

#define K_ACCEL                  0.40f
#define K_DRAG                   0.05f
#define BRAKE_DECEL_KMH          20.0f

#define BATT_CAPACITY_AH         50.0f
#define BATT_DRIVE_CURRENT_A     100.0f
#define BATT_SECONDS_PER_TICK    10.0f
#define SOC_DEFAULT_PCT          80.0f
#define SOC_LOW_PCT              20.0f
#define LOW_BATT_SPEED_KMH       30.0f

#define OBS_START_S              20u
#define OBS_CLEAR_S              30u
#define LIDAR_DIST_M             18.0f
#define CAMERA_DIST_M            19.0f
#define CLOSING_SPEED_MPS        10.0f
#define LIDAR_VAR                0.04f
#define CAMERA_VAR               0.16f
#define TTC_BRAKE_S              2.0f
#define REGEN_PCT_PER_KMH        0.02f

#define ROAD_CLOSED_S            25u
#define ROAD_CLOSED_ROW          4u
#define ROAD_CLOSED_COL          7u

#define V2V_S                    35u
#define V2V_PORT                 5005u
#define V2V_ADDR                 "127.0.0.1"
#define V2V_MSG_BRAKE            "BRAKE"
#define V2V_SPEED_KMH            20.0f
#define V2V_HOLD_S               5u

#define COOLANT_HOT_S            45u
#define COOLANT_HOT_C            95
#define COOLANT_COOL_S           50u
#define COOLANT_COOL_C           78
#define BATT_HOT_S               55u
#define BATT_HOT_C               65
#define BATT_COOL_S              65u
#define BATT_COOL_C              40
#define COOLANT_NORMAL_C         70
#define BATT_NORMAL_C            35
#define FAN_ON_C                 90
#define FAN_OFF_C                80
#define BATT_FAULT_C             60
#define OBD_QUERY_S              60u
#define FAULT_CLEAR_S            65u
#define DTC_BATT_OVERTEMP        "P0A7E"

#define ATTACK_BADID_S           15u
#define ATTACK_FLOOD_S           16u
#define ATTACK_FLOOD_COUNT       8u
#define ATTACK_BADCHK_S          17u

#define GRID_ROWS   8
#define GRID_COLS   8
#define START_ROW   0
#define START_COL   0
#define GOAL_ROW    7
#define GOAL_COL    7
#define MAX_PATH    (GRID_ROWS * GRID_COLS)

#define LAT_BASE    12.9340
#define LON_BASE    77.5340
#define LATLON_STEP 0.0005

extern char grid[GRID_ROWS][GRID_COLS + 1];

typedef struct { int8_t row, col; } cell_t;

typedef struct {
    cell_t  cells[MAX_PATH];
    uint8_t len;
    uint8_t idx;
} route_t;

typedef struct dtc_node {
    char             code[6];
    uint8_t          t_s;
    struct dtc_node *next;
} dtc_node_t;

typedef struct vehicle {
    uint32_t     t;
    float        speed_kmh;
    float        driver_req_kmh;
    float        target_kmh;
    float        duty_pct;
    veh_state_t  state;
    arb_reason_t reason;

    float        pid_integral;
    float        pid_prev_err;
    float        soc_pct;

    float        lidar_m, camera_m;
    float        closing_mps;
    float        fused_m, fused_var, ttc_s;

    int16_t      coolant_c, batt_c;
    bool         fan_on;

    uint32_t     v2v_until;
    bool         media_on;
    bool         media_muted;

    route_t      route;
    uint32_t     last_move_t;

    warn_flags_t warnings;
    dtc_node_t  *dtcs;
    uint8_t      id_count_this_tick[MAX_TRACKED_IDS];
    uint16_t     id_seen[MAX_TRACKED_IDS];
    uint32_t     frames_rejected;
} vehicle_t;

typedef void (*task_fn)(vehicle_t *v);

typedef struct {
    const char *name;
    task_fn     fn;
    uint32_t    period_s;
} task_t;

void  sensors_run(int write_fd);
int   can_validate(vehicle_t *v, const can_frame_t *f);
void  can_dispatch(vehicle_t *v, const can_frame_t *f);
void  can_new_tick(vehicle_t *v);
int   v2v_open_rx(void);
void  v2v_poll(vehicle_t *v, int fd);
void  v2v_send(const char *msg);
void  dtc_add(dtc_node_t **head, const char *code, uint8_t t);
bool  dtc_has(const dtc_node_t *head, const char *code);
void  dtc_print(const dtc_node_t *head);
void  dtc_clear(dtc_node_t **head);
void  obd_handle(vehicle_t *v, const can_frame_t *req);
void  thermal_task(vehicle_t *v);

void  state_arbitrate(vehicle_t *v);
const char *state_name(veh_state_t s);
const char *reason_name(arb_reason_t r);
void  pid_task(vehicle_t *v);
void  battery_task(vehicle_t *v);
void  battery_regen(vehicle_t *v, float kmh_lost);
void  fusion_task(vehicle_t *v);
bool  astar_plan(cell_t start, cell_t goal, route_t *out);
void  route_task(vehicle_t *v);
void  gps_task(vehicle_t *v);
void  dashboard_task(vehicle_t *v);

void  logf_t(const vehicle_t *v, const char *fmt, ...)
      __attribute__((format(printf, 2, 3)));

#endif
