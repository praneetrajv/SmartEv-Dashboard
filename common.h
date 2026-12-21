/*
 * common.h - SmartEV shared contract
 * ------------------------------------------------------------------
 * The ONE header both team members agree on before splitting work.
 *   Person A (comms & safety): sensors.c can.c v2v.c dtc.c obd.c thermal.c
 *                              controller.c run.sh
 *   Person B (control & plan): state.c pid.c battery.c
 *                              fusion.c astar.c dashboard.c
 *
 * Rule: every scenario number lives here as a #define, so in the
 * surprise round you change ONE line and can predict the result.
 * ------------------------------------------------------------------
 */
#ifndef SMARTEV_COMMON_H
#define SMARTEV_COMMON_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ================================================================
 * 1. Simulation timing
 * ================================================================ */
#define SIM_DURATION_S        70u     /* total drive length (ticks)            */
#define TICK_S                1u      /* 1 tick = 1 s of vehicle time          */
#define TICK_MS_DEFAULT       100u    /* real time per tick (program may run faster) */
#define TICK_MS_LIVE          500u    /* slower default with the live dashboard (-l) */

#define DASH_PERIOD_S         5u      /* dashboard print period                */
#define GPS_PERIOD_S          5u      /* gps.csv log period                    */
#define MOVE_PERIOD_S         5u      /* move one grid cell every 5 s if moving */

/* ================================================================
 * 2. CAN-style frame
 * ================================================================ */
#define CAN_MAX_DLC           8u

typedef struct {
    uint16_t id;                      /* 11-bit standard ID (0x000-0x7FF)      */
    uint8_t  len;                     /* data length code, 0..8                */
    uint8_t  data[CAN_MAX_DLC];
    uint8_t  chk;                     /* XOR checksum, see can_checksum()      */
    uint8_t  tick;                    /* sim second the child sent it (debug)  */
} can_frame_t;

/* Checksum = XOR of ID bytes (hi, lo), length, and all data bytes.
 * static inline so sender (child) and receiver (parent) use identical code. */
static inline uint8_t can_checksum(const can_frame_t *f)
{
    uint8_t c = (uint8_t)(f->id >> 8) ^ (uint8_t)(f->id & 0xFFu) ^ f->len;
    for (uint8_t i = 0; i < f->len && i < CAN_MAX_DLC; i++)
        c ^= f->data[i];
    return c;
}

/* Big-endian helpers for multi-byte signals */
static inline void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline uint16_t get_u16(const uint8_t *p)   { return (uint16_t)((p[0] << 8) | p[1]); }

/* ----------------------------------------------------------------
 * Frame IDs and payload layout (DLC = expected length; any other
 * length is rejected - Mission 7)
 * ---------------------------------------------------------------- */
#define ID_TICK_SYNC     0x001u  /* DLC 1: internal end-of-tick marker child->parent  */
#define DLC_TICK_SYNC    1u
#define ID_SPEED_REQ     0x100u  /* DLC 1: [0] driver target km/h                     */
#define DLC_SPEED_REQ    1u
#define ID_MEDIA         0x101u  /* DLC 1: [0] 0 = off, 1 = on                         */
#define DLC_MEDIA        1u
#define ID_LIDAR         0x120u  /* DLC 4: [0..1] dist cm, [2..3] closing speed cm/s   */
#define DLC_LIDAR        4u
#define ID_CAMERA        0x121u  /* DLC 2: [0..1] dist cm                              */
#define DLC_CAMERA       2u
#define ID_COOLANT_TEMP  0x130u  /* DLC 1: [0] temp degC + 40 (OBD style offset)       */
#define DLC_COOLANT_TEMP 1u
#define ID_BATT_TEMP     0x131u  /* DLC 1: [0] temp degC + 40                          */
#define DLC_BATT_TEMP    1u
#define ID_FAULT_CLEAR   0x150u  /* DLC 1: [0] 1 = driver requests DTC clear           */
#define DLC_FAULT_CLEAR  1u
#define ID_ROAD_CLOSED   0x160u  /* DLC 2: [0] row, [1] col                            */
#define DLC_ROAD_CLOSED  2u
#define ID_OBD_REQ       0x7DFu  /* DLC 8: [0] nbytes, [1] mode, [2] PID (ISO 15765)   */
#define DLC_OBD_REQ      8u
#define ID_OBD_RESP      0x7E8u  /* controller's reply (printed / logged)              */

#define DIST_NO_OBJECT   0xFFFFu /* LiDAR/camera "nothing ahead" (obstacle cleared)    */
#define ID_ATTACK_UNKNOWN 0x666u /* injected unknown ID at 15 s                        */

/* OBD-II modes / PIDs (Mission 6) */
#define OBD_MODE_CURRENT 0x01u
#define OBD_MODE_DTC     0x03u
#define OBD_MODE_CLEAR   0x04u
#define OBD_PID_COOLANT  0x05u   /* A - 40                  */
#define OBD_PID_SPEED    0x0Du   /* A km/h                  */
#define OBD_PID_HV_SOC   0x5Bu   /* A * 100 / 255 percent   */

/* ================================================================
 * 3. Frame handler table (function pointers)
 * ================================================================ */
struct vehicle;                                   /* forward declaration */
typedef void (*frame_handler_fn)(struct vehicle *v, const can_frame_t *f);

typedef struct {
    uint16_t         id;
    uint8_t          dlc;                         /* expected length          */
    frame_handler_fn handler;
    const char      *name;
} frame_handler_t;

/* Security limits (Mission 7) */
#define FLOOD_LIMIT_PER_TICK  5u                  /* >5 frames of one ID = flood */

/* can_validate() return codes */
typedef enum {
    CAN_OK          =  0,
    CAN_ERR_ID      = -1,                         /* unknown ID            */
    CAN_ERR_LEN     = -2,                         /* wrong length for ID   */
    CAN_ERR_CHK     = -3,                         /* bad checksum          */
    CAN_ERR_FLOOD   = -4                          /* > limit in one tick   */
} can_result_t;
#define MAX_TRACKED_IDS       16u

/* ================================================================
 * 4. Warning bit flags
 * ================================================================ */
#define W_OVERSPEED     (1u << 0)   /* speed > 80 km/h                 */
#define W_LOW_BATT      (1u << 1)   /* SoC < 20 %                      */
#define W_OBSTACLE      (1u << 2)   /* TTC < 2.0 s                     */
#define W_V2V_BRAKE     (1u << 3)   /* V2V BRAKE active                */
#define W_COOLANT_HOT   (1u << 4)   /* fan on                          */
#define W_BATT_FAULT    (1u << 5)   /* battery > 60 degC, P0A7E stored */
#define W_CAN_ATTACK    (1u << 6)   /* bad ID / length / checksum      */
#define W_CAN_FLOOD     (1u << 7)   /* flood detected                  */
#define W_ROUTE_REPLAN  (1u << 8)   /* road closure, route replanned   */
#define W_SENSOR_STALE  (1u << 9)   /* bonus: no sensor frame for 2 s  */
#define W_SENSOR_LOST   (1u << 10)  /* bonus: no sensor frame for 4 s  */
#define W_SENSOR_DISAGREE (1u << 11)/* bonus: LiDAR vs camera > 3 sigma */

typedef uint16_t warn_flags_t;

/* ================================================================
 * 5. States and arbitration
 * Priority (highest first). The brief's five rules, plus two bonus
 * safety rules (marked *) slotted in where they belong:
 *   battery fault > *sensors lost > obstacle > V2V > *sensors stale
 *   > *sensors disagree > low battery > driver request
 * ================================================================ */
typedef enum { ST_CRUISE = 0, ST_SLOW, ST_BRAKE, ST_STOPPED } veh_state_t;

typedef enum {
    REASON_DRIVER = 0,
    REASON_LOW_BATT,
    REASON_V2V,
    REASON_OBSTACLE,
    REASON_BATT_FAULT,
    REASON_SENSOR_DISAGREE,          /* bonus: plausibility check */
    REASON_SENSOR_STALE,             /* bonus: watchdog, slow     */
    REASON_SENSOR_LOST               /* bonus: watchdog, stop     */
} arb_reason_t;                     /* which rule won this tick (log it!) */

/* ================================================================
 * 6. Controller constants
 * WHAT happens WHEN (speeds, distances, temperatures, attacks) is in
 * scenario.txt. The rules the controller applies are defined here.
 * ================================================================ */
#define OVERSPEED_KMH            80.0f

/* PID speed controller: output is PWM duty, clamped 0..100 %.
 * Derivative acts on measured speed (no kick when the driver changes
 * the request). Integral pauses while the output is saturated
 * (anti-windup). Duty is also capped so the model never passes the target.
 * Tuned on the model below: 0 -> 40 -> 90 km/h with no overshoot. */
#define PID_KP                   3.0f
#define PID_KI                   0.1f
#define PID_KD                   0.5f
#define DUTY_MIN                 0.0f
#define DUTY_MAX                 100.0f

/* Vehicle model, per tick:  v += K_ACCEL * duty - K_DRAG * v
 *   100 % duty from rest = +10 km/h in one tick; steady 90 km/h needs 18 % duty.
 * Braking (motor off, regenerative): v -= min(BRAKE_DECEL_KMH, v - target).
 * The controller brakes when speed is more than BRAKE_MARGIN_KMH above target. */
#define K_ACCEL                  0.10f   /* km/h per tick per % duty */
#define K_DRAG                   0.02f   /* fraction of speed lost per tick */
#define BRAKE_DECEL_KMH          20.0f   /* km/h lost per tick while braking */
#define BRAKE_MARGIN_KMH         2.0f
#define STOPPED_EPS_KMH          0.05f   /* below this the car counts as stopped */

/* Mission 2: battery (coulomb counting) */
#define BATT_CAPACITY_AH         50.0f
#define BATT_DRIVE_CURRENT_A     100.0f
#define BATT_SECONDS_PER_TICK    10.0f   /* each tick counted as 10 s */
#define SOC_DEFAULT_PCT          80.0f   /* overridable by argv[1]    */
#define SOC_LOW_PCT              20.0f
#define LOW_BATT_SPEED_KMH       30.0f
/* => drain per driving tick = 100*10/3600/50*100 = 0.5556 % */

/* Mission 3: obstacle + fusion */
#define LIDAR_VAR                0.04f
#define CAMERA_VAR               0.16f
#define TTC_BRAKE_S              2.0f
#define REGEN_PCT_PER_KMH        0.02f   /* % SoC per km/h lost, cap 100 % */
/* => with 18.0 m / 19.0 m at 10 m/s: fused 18.2 m, var 0.032, TTC 1.82 s -> BRAKE */

/* Bonus: sensor plausibility. LiDAR and camera must agree within
 * 3 sigma of their combined spread: 3 * sqrt(0.04 + 0.16) = 1.34 m.
 * If not, the nearer reading is used for TTC and speed is capped. */
#define PLAUSIBILITY_SIGMA       3.0f
#define DISAGREE_SPEED_KMH       30.0f

/* Bonus: sensor watchdog. Seconds without any valid sensor frame: */
#define WATCHDOG_STALE_S         2u      /* -> SLOW, cap at 20 km/h */
#define WATCHDOG_LOST_S          4u      /* -> brake to a stop      */
#define STALE_SPEED_KMH          20.0f

/* Mission 5: V2V */
#define V2V_PORT                 5005u
#define V2V_ADDR                 "127.0.0.1"
#define V2V_MSG_BRAKE            "BRAKE"
#define V2V_SPEED_KMH            20.0f

/* Telemetry feed for a visual dashboard (-u) */
#define TELEMETRY_PORT           5006u
#define TELEMETRY_ADDR           "127.0.0.1"
#define V2V_HOLD_S               5u

/* Mission 6: thermal */
#define COOLANT_NORMAL_C         70      /* reading until the scenario sets one */
#define BATT_NORMAL_C            35
#define FAN_ON_C                 90
#define FAN_OFF_C                80
#define BATT_FAULT_C             60      /* > 60 stop; clear allowed at <= 60 */
#define DTC_BATT_OVERTEMP        "P0A7E"

/* ================================================================
 * 7. Route grid (Mission 4)
 * ================================================================ */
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

/* '#' = blocked. Defined once in astar.c: extern char grid[GRID_ROWS][GRID_COLS + 1]; */
extern char grid[GRID_ROWS][GRID_COLS + 1];

typedef struct { int8_t row, col; } cell_t;

typedef struct {
    cell_t  cells[MAX_PATH];
    uint8_t len;        /* number of cells incl. start           */
    uint8_t idx;        /* index of the car's current cell       */
} route_t;

/* ================================================================
 * 8. Fault codes (linked list)
 * ================================================================ */
typedef struct dtc_node {
    char             code[6];     /* "P0A7E" + '\0'          */
    uint8_t          t_s;         /* sim time stored         */
    struct dtc_node *next;
} dtc_node_t;

/* ================================================================
 * 9. Vehicle state (owned by the parent / controller)
 * ================================================================ */
typedef struct vehicle {
    /* time */
    uint32_t     t;                 /* current sim second             */

    /* motion */
    float        speed_kmh;
    float        driver_req_kmh;
    float        target_kmh;        /* after arbitration              */
    float        duty_pct;
    bool         braking;           /* brakes applied this tick       */
    veh_state_t  state;
    arb_reason_t reason;

    /* PID memory */
    float        pid_integral;
    float        pid_prev_speed;    /* for the D term (derivative on speed) */

    /* battery */
    float        soc_pct;

    /* obstacle */
    float        lidar_m, camera_m; /* < 0 means no object            */
    float        closing_mps;
    float        fused_m, fused_var, ttc_s;

    /* thermal */
    int16_t      coolant_c, batt_c;
    bool         fan_on;

    /* V2V */
    uint32_t     v2v_until;         /* sim second V2V hold ends       */
    uint32_t     v2v_dropped;       /* non-BRAKE packets dropped      */

    /* media */
    bool         media_on;          /* driver wants music             */
    bool         media_muted;       /* muted while braking            */

    /* route */
    route_t      route;
    uint32_t     last_move_t;
    bool         replan_needed;     /* set by 0x160 handler           */

    /* safety */
    warn_flags_t warnings;
    dtc_node_t  *dtcs;
    bool         fault_clear_req;   /* set by 0x150 / OBD mode 04     */
    uint8_t      id_count_this_tick[MAX_TRACKED_IDS]; /* by handler index */
    uint32_t     frames_rejected;
    uint32_t     last_frame_t;      /* last tick with a valid frame (watchdog) */
} vehicle_t;

/* ================================================================
 * 10. Cooperative scheduler
 * ================================================================ */
typedef void (*task_fn)(vehicle_t *v);

typedef struct {
    const char *name;
    task_fn     fn;
    uint32_t    period_s;           /* run when t % period == 0 */
} task_t;

/* ================================================================
 * 11. Scenario file (bonus: "read the scenario from a file")
 * One event per line:  <time s>  <EVENT>  [values]   # comment
 * COOLANT, BATT_TEMP and OBSTACLE hold until changed; the rest happen once.
 * ================================================================ */
#define SCENARIO_DEFAULT_PATH  "scenario.txt"
#define MAX_SCENARIO_EVENTS    256u
#define V2V_MSG_MAX            16u

typedef enum {
    EV_SPEED_REQ,       /* km/h                      */
    EV_MEDIA,           /* 0 | 1                     */
    EV_OBSTACLE,        /* lidar m, camera m, m/s    */
    EV_OBSTACLE_CLEAR,
    EV_COOLANT,         /* degC                      */
    EV_BATT_TEMP,       /* degC                      */
    EV_ROAD_CLOSED,     /* row, col                  */
    EV_V2V,             /* message word              */
    EV_OBD_READ,        /* speed, coolant, SoC, DTCs */
    EV_FAULT_CLEAR,
    EV_ATTACK,          /* BAD_ID | BAD_LEN | BAD_CHK | FLOOD n */
    EV_SENSOR_SILENT    /* seconds with no sensor frames (watchdog test) */
} event_kind_t;

typedef enum { ATK_BAD_ID, ATK_BAD_LEN, ATK_BAD_CHK, ATK_FLOOD } attack_kind_t;

typedef struct {
    uint32_t     t;
    event_kind_t kind;
    int          a, b;              /* integer values (speed, row/col, attack, count) */
    float        x, y, z;           /* real values (distances, closing speed)        */
    char         msg[V2V_MSG_MAX];  /* V2V payload                                   */
} scenario_event_t;

typedef struct {
    scenario_event_t ev[MAX_SCENARIO_EVENTS];
    size_t           n;             /* sorted by time, file order kept within a tick */
} scenario_t;

/* ================================================================
 * 12. Snapshot: what the dashboards show, taken once per tick
 * ================================================================ */
typedef struct {
    uint32_t     t;
    float        speed_kmh, target_kmh, duty_pct, soc_pct, ttc_s;
    veh_state_t  state;
    arb_reason_t reason;
    bool         braking, accelerating, media_on, media_muted, fan_on;
    int16_t      coolant_c, batt_c;
    warn_flags_t warnings;
    cell_t       cell;              /* car's position on the map */
} snapshot_t;

/* ================================================================
 * 13. Module interfaces
 * ================================================================ */
/* ---- Person A ---- */
bool  scenario_load(const char *path, scenario_t *out);      /* scenario.c: false + message on error */
void  sensors_run(int write_fd, const scenario_t *sc, uint32_t tick_ms); /* sensors.c (child) */
void  watchdog_task(vehicle_t *v);                            /* watchdog.c (bonus) */
snapshot_t snapshot_take(const vehicle_t *v);                 /* livedash.c */
void  livedash_enable(void);                                  /* livedash.c (bonus) */
void  livedash_note(const char *line);                        /* livedash.c: recent events */
void  livedash_task(vehicle_t *v);                            /* livedash.c */
void  livedash_finish(void);                                  /* livedash.c: restore terminal */
char  map_cell(const vehicle_t *v, int row, int col);         /* livedash.c: C G # * . */
bool  telemetry_open(void);                                   /* telemetry.c: UDP JSON feed (-u) */
void  telemetry_task(vehicle_t *v);
void  telemetry_close(void);
int   can_validate(vehicle_t *v, const can_frame_t *f);       /* can.c: 0 ok, <0 reject */
void  can_dispatch(vehicle_t *v, const can_frame_t *f);       /* can.c: handler table   */
void  can_new_tick(vehicle_t *v);                             /* can.c: reset flood counters */
int   v2v_open_rx(void);                                      /* v2v.c: nonblocking UDP fd */
void  v2v_poll(vehicle_t *v, int fd);                         /* v2v.c */
void  v2v_send(const char *msg);                              /* v2v.c (used by child)  */
void  dtc_add(dtc_node_t **head, const char *code, uint8_t t);/* dtc.c */
bool  dtc_has(const dtc_node_t *head, const char *code);
void  dtc_print(const dtc_node_t *head);
void  dtc_clear(dtc_node_t **head);
void  obd_handle(vehicle_t *v, const can_frame_t *req);       /* obd.c */
void  thermal_task(vehicle_t *v);                             /* thermal.c */

/* ---- Person B ---- */
void  state_arbitrate(vehicle_t *v);                          /* state.c */
const char *state_name(veh_state_t s);
const char *reason_name(arb_reason_t r);
void  pid_task(vehicle_t *v);                                 /* pid.c */
void  battery_task(vehicle_t *v);                             /* battery.c */
void  battery_regen(vehicle_t *v, float kmh_lost);
void  fusion_task(vehicle_t *v);                              /* fusion.c */
bool  astar_plan(cell_t start, cell_t goal, route_t *out);    /* astar.c */
void  route_task(vehicle_t *v);                               /* astar.c: move + replan */
void  gps_task(vehicle_t *v);                                 /* astar.c: gps.csv */
void  dashboard_task(vehicle_t *v);                           /* dashboard.c */
const char *warning_names(warn_flags_t w, char *buf, size_t len); /* dashboard.c */

/* Logging helper (controller.c): printf-style, prefixes [t=NN] */
void  logf_t(const vehicle_t *v, const char *fmt, ...)
      __attribute__((format(printf, 2, 3)));

#endif /* SMARTEV_COMMON_H */
