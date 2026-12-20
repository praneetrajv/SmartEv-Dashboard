/*
 * fusion.c - LiDAR + camera fusion and time to collision (Mission 3)
 * Owner: Person B
 *
 * Inverse-variance weighting:
 *   w = 1/var;  fused = (wL*L + wC*C) / (wL + wC);  var = 1 / (wL + wC)
 *   wL = 25, wC = 6.25  ->  fused = 18.2 m, var = 0.032
 * TTC = fused / closing speed = 18.2 / 10 = 1.82 s  < 2.0 s  -> brake.
 * If only one sensor sees the object, that reading is used alone.
 *
 * Bonus - plausibility check: fusing only makes sense if both sensors
 * see the same thing. Their difference should stay within 3 sigma of
 * the combined spread: |L - C| <= 3 * sqrt(varL + varC) = 1.34 m.
 *   18.0 vs 19.0 -> differ by 1.0 m -> plausible, fuse as normal.
 * If they disagree, one sensor is wrong and we cannot tell which, so we
 * assume the worst: TTC uses the NEARER reading, and the speed is capped
 * (W_SENSOR_DISAGREE). The fused value is still computed and logged.
 */
#include "common.h"
#include <math.h>

void fusion_task(vehicle_t *v)
{
    bool has_lidar  = (v->lidar_m  >= 0.0f);
    bool has_camera = (v->camera_m >= 0.0f);
    bool was_obstacle = (v->warnings & W_OBSTACLE) != 0;
    bool was_disagree = (v->warnings & W_SENSOR_DISAGREE) != 0;

    if (!has_lidar && !has_camera) {
        v->fused_m   = -1.0f;
        v->fused_var = 0.0f;
        v->ttc_s     = -1.0f;
        v->warnings &= (warn_flags_t)~(W_OBSTACLE | W_SENSOR_DISAGREE);
        if (was_obstacle)
            logf_t(v, "FUSE obstacle cleared\n");
        return;
    }

    float decision_m;                         /* distance used for the TTC */
    bool  disagree = false;
    if (has_lidar && has_camera) {
        float w_lidar  = 1.0f / LIDAR_VAR;
        float w_camera = 1.0f / CAMERA_VAR;
        v->fused_var = 1.0f / (w_lidar + w_camera);
        v->fused_m   = (w_lidar * v->lidar_m + w_camera * v->camera_m) * v->fused_var;

        float limit = PLAUSIBILITY_SIGMA * sqrtf(LIDAR_VAR + CAMERA_VAR);
        disagree   = fabsf(v->lidar_m - v->camera_m) > limit;
        decision_m = disagree ? fminf(v->lidar_m, v->camera_m) : v->fused_m;

        if (disagree != was_disagree)
            logf_t(v, "PLAUS lidar %.2f m vs camera %.2f m differ by %.2f m %s limit %.2f m -> %s\n",
                   v->lidar_m, v->camera_m, fabsf(v->lidar_m - v->camera_m),
                   disagree ? ">" : "<=", limit,
                   disagree ? "DISAGREE, use nearer reading, slow down" : "agree again");
    } else if (has_lidar) {
        v->fused_var = LIDAR_VAR;
        v->fused_m   = v->lidar_m;
        decision_m   = v->lidar_m;
    } else {
        v->fused_var = CAMERA_VAR;
        v->fused_m   = v->camera_m;
        decision_m   = v->camera_m;
    }

    if (disagree)
        v->warnings |= W_SENSOR_DISAGREE;
    else
        v->warnings &= (warn_flags_t)~W_SENSOR_DISAGREE;

    v->ttc_s = (v->closing_mps > 0.0f) ? decision_m / v->closing_mps : -1.0f;

    bool obstacle = (v->ttc_s >= 0.0f && v->ttc_s < TTC_BRAKE_S);
    if (obstacle)
        v->warnings |= W_OBSTACLE;
    else
        v->warnings &= (warn_flags_t)~W_OBSTACLE;

    if (obstacle != was_obstacle)
        logf_t(v, "FUSE lidar %.2f m, camera %.2f m -> fused %.2f m (var %.3f), "
                  "TTC %.2f s %s %.1f s -> %s\n",
               v->lidar_m, v->camera_m, v->fused_m, v->fused_var, v->ttc_s,
               obstacle ? "<" : ">=", TTC_BRAKE_S, obstacle ? "BRAKE" : "no action");
}
