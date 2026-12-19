/*
 * controller.c - main(): starts the sensor child, runs the tick loop
 * Owner: Person A
 *
 *   parent                                child (sensors.c)
 *   ------                                -----------------
 *   bind UDP 127.0.0.1:5005
 *   pipe(), fork()  ------------------->  writes frames for tick t
 *   read frame                             ... then ID_TICK_SYNC(t)
 *     validate -> dispatch (handler table)
 *   on ID_TICK_SYNC: run scheduler table, reset per-tick counters
 *
 * Usage: ./smartev [start_charge_percent]     (default 80)
 */
#define _POSIX_C_SOURCE 200809L
#include "common.h"
#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static int   g_v2v_fd = -1;
static pid_t g_child  = -1;

void logf_t(const vehicle_t *v, const char *fmt, ...)
{
    va_list ap;
    printf("[t=%02u] ", (unsigned)v->t);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
}

/* ---------------- cooperative scheduler ---------------- */
static void v2v_task(vehicle_t *v) { v2v_poll(v, g_v2v_fd); }

/* Order matters: inputs -> decision -> actuation -> outputs */
static const task_t tasks[] = {
    { "v2v",       v2v_task,       1             },
    { "thermal",   thermal_task,   1             },
    { "fusion",    fusion_task,    1             },
    { "arbitrate", state_arbitrate,1             },
    { "pid",       pid_task,       1             },
    { "battery",   battery_task,   1             },
    { "route",     route_task,     1             },
    { "gps",       gps_task,       GPS_PERIOD_S  },
    { "dashboard", dashboard_task, DASH_PERIOD_S },
};
#define N_TASKS (sizeof tasks / sizeof tasks[0])

static void run_tick(vehicle_t *v)
{
    for (size_t i = 0; i < N_TASKS; i++)
        if (v->t % tasks[i].period_s == 0)
            tasks[i].fn(v);
}

/* ---------------- helpers ---------------- */
static ssize_t read_full(int fd, void *buf, size_t n)
{
    uint8_t *p = buf;
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, p + got, n - got);
        if (r < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (r == 0) break;              /* EOF: child closed the pipe */
        got += (size_t)r;
    }
    return (ssize_t)got;
}

static float parse_start_soc(int argc, char **argv)
{
    if (argc < 2)
        return SOC_DEFAULT_PCT;
    char *end = NULL;
    float soc = strtof(argv[1], &end);
    if (end == argv[1] || *end != '\0' || soc < 0.0f || soc > 100.0f) {
        fprintf(stderr, "usage: %s [start_charge 0-100]\n", argv[0]);
        exit(EXIT_FAILURE);
    }
    return soc;
}

static void on_signal(int sig)
{
    (void)sig;
    if (g_child > 0)
        kill(g_child, SIGTERM);        /* async-signal-safe */
    _exit(130);
}

static void vehicle_init(vehicle_t *v, float soc)
{
    memset(v, 0, sizeof *v);
    v->soc_pct   = soc;
    v->state     = ST_STOPPED;
    v->reason    = REASON_DRIVER;
    v->lidar_m   = -1.0f;
    v->camera_m  = -1.0f;
    v->fused_m   = -1.0f;
    v->ttc_s     = -1.0f;
    v->coolant_c = COOLANT_NORMAL_C;
    v->batt_c    = BATT_NORMAL_C;
}

/* ---------------- main ---------------- */
int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);  /* line-buffered so tee shows it live */

    static vehicle_t v;
    vehicle_init(&v, parse_start_soc(argc, argv));
    printf("SmartEV controller start: charge %.1f %%\n", v.soc_pct);

    cell_t start = { START_ROW, START_COL }, goal = { GOAL_ROW, GOAL_COL };
    if (!astar_plan(start, goal, &v.route))
        printf("WARNING: no initial route found\n");

    g_v2v_fd = v2v_open_rx();          /* bind before fork */
    if (g_v2v_fd < 0)
        return EXIT_FAILURE;

    int p[2];
    if (pipe(p) < 0) {
        perror("pipe");
        return EXIT_FAILURE;
    }

    g_child = fork();
    if (g_child < 0) {
        perror("fork");
        return EXIT_FAILURE;
    }
    if (g_child == 0) {                /* ----- child: sensors ----- */
        close(p[0]);
        close(g_v2v_fd);
        signal(SIGPIPE, SIG_IGN);
        sensors_run(p[1]);
        close(p[1]);
        _exit(EXIT_SUCCESS);
    }

    /* ----- parent: controller ----- */
    close(p[1]);
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    uint32_t frames_ok = 0;
    for (;;) {
        can_frame_t f;
        ssize_t n = read_full(p[0], &f, sizeof f);
        if (n == 0)
            break;                     /* drive finished */
        if (n != (ssize_t)sizeof f) {
            fprintf(stderr, "controller: short read (%zd bytes)\n", n);
            break;
        }
        v.t = f.tick;

        if (f.id == ID_TICK_SYNC) {
            run_tick(&v);
            can_new_tick(&v);
            continue;
        }
        if (can_validate(&v, &f) == CAN_OK) {
            can_dispatch(&v, &f);
            frames_ok++;
        }
    }

    close(p[0]);
    int status = 0;
    waitpid(g_child, &status, 0);
    close(g_v2v_fd);

    printf("\n=========== DRIVE SUMMARY ===========\n");
    printf("final speed      : %.1f km/h (%s)\n", v.speed_kmh, state_name(v.state));
    printf("final charge     : %.2f %%\n", v.soc_pct);
    printf("route position   : row %d col %d\n",
           v.route.cells[v.route.idx].row, v.route.cells[v.route.idx].col);
    printf("frames accepted  : %u\n", (unsigned)frames_ok);
    printf("frames rejected  : %u\n", (unsigned)v.frames_rejected);
    printf("V2V dropped      : %u\n", (unsigned)v.v2v_dropped);
    printf("fault codes      :\n");
    dtc_print(v.dtcs);
    dtc_clear(&v.dtcs);
    printf("sensor process   : exit %d\n", WIFEXITED(status) ? WEXITSTATUS(status) : -1);
    return EXIT_SUCCESS;
}
