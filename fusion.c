#include "common.h"

void fusion_task(vehicle_t *v)
{
    bool has_lidar  = (v->lidar_m >= 0.0f);
    bool has_camera = (v->camera_m >= 0.0f);

    if (!has_lidar && !has_camera) {
        v->fused_m = -1.0f;
        v->fused_var = 0.0f;
        v->ttc_s = -1.0f;
        v->warnings &= (warn_flags_t)~W_OBSTACLE;
        return;
    }

    if (has_lidar && has_camera) {
        float w_lidar  = 1.0f / LIDAR_VAR;
        float w_camera = 1.0f / CAMERA_VAR;
        v->fused_var = 1.0f / (w_lidar + w_camera);
        v->fused_m   = (v->lidar_m * w_lidar + v->camera_m * w_camera) * v->fused_var;
    } else if (has_lidar) {
        v->fused_var = LIDAR_VAR;
        v->fused_m   = v->lidar_m;
    } else {
        v->fused_var = CAMERA_VAR;
        v->fused_m   = v->camera_m;
    }

    if (v->closing_mps > 0.001f) {
        v->ttc_s = v->fused_m / v->closing_mps;
    } else {
        v->ttc_s = -1.0f;
    }

    if (v->ttc_s >= 0.0f && v->ttc_s < TTC_BRAKE_S) {
        v->warnings |= W_OBSTACLE;
    } else {
        v->warnings &= (warn_flags_t)~W_OBSTACLE;
    }
}
