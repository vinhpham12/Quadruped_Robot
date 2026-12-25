/* STM32F723 C99 implementation matching simulation/env_v12.py SharedLogic + PPO actor. */
#include "v12_controller.h"

#include <math.h>
#include <string.h>

#ifndef V12_PI
#define V12_PI 3.14159265358979323846f
#endif

#define V12_TWO_PI (2.0f * V12_PI)

/* Gait phase offsets indexed by [FR, FL, BR, BL] matching MJCF joint order */
static const float V12_WALK4_OFFSETS[4] = {0.75f, 0.25f, 0.00f, 0.50f};
static const float V12_TROT_OFFSETS[4]  = {0.00f, 0.50f, 0.50f, 0.00f};

/* Physical self-righting keyframe poses matching env_v12.py::_GETUP_* */
static const float V12_GETUP_SIDE_L1[12] = {
    +0.00f, +0.91f, -0.61f, +0.05f, -1.08f, -0.49f, -0.09f, -0.85f, +1.38f, -0.06f, +1.17f, +0.39f
};
static const float V12_GETUP_SIDE_L2[12] = {
    +0.06f, +0.34f, +0.77f, -0.18f, -0.15f, -1.14f, -0.05f, -0.99f, +2.04f, -0.15f, +0.42f, -0.87f
};
static const float V12_GETUP_BRACE_L[12] = {
    +0.26f, -0.35f, -0.20f, -0.26f, +0.45f, +0.10f, +0.26f, -0.35f, -0.20f, -0.26f, +0.45f, +0.10f
};
static const float V12_GETUP_ARCH[12] = {
    -0.26f, -1.22f, -1.96f, +0.26f, -1.22f, -1.96f, -0.26f, -1.22f, -1.96f, +0.26f, -1.22f, -1.96f
};
static const float V12_GETUP_BACK_TWIST_L[12] = {
    +0.26f, +1.22f, -0.35f, -0.26f, -1.22f, +0.20f, +0.26f, +1.22f, -0.35f, -0.26f, -1.22f, +0.20f
};

static inline float v12_clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float v12_wrap_2pi(float ang) {
    float r = fmodf(ang, V12_TWO_PI);
    return (r < 0.0f) ? (r + V12_TWO_PI) : r;
}

static inline float v12_eluf(float x) {
    return (x >= 0.0f) ? x : (expf(x) - 1.0f);
}

static void v12_mirror_lr(const float src[12], float dst[12]) {
    int pairs[4][2] = {{0, 3}, {3, 0}, {6, 9}, {9, 6}};
    for (int l = 0; l < 4; ++l) {
        int dst_off = pairs[l][0];
        int src_off = pairs[l][1];
        dst[dst_off + 0] = -src[src_off + 0];
        dst[dst_off + 1] =  src[src_off + 1];
        dst[dst_off + 2] =  src[src_off + 2];
    }
}

static void v12_solve_leg_ik(float xf, float zd, float *out_hip, float *out_knee) {
    float r2 = v12_clampf(xf * xf + zd * zd, 0.105f * 0.105f, 0.199f * 0.199f);
    float cos_k = (r2 - V12_LEG_L1 * V12_LEG_L1 - V12_LEG_L2 * V12_LEG_L2)
                  / (2.0f * V12_LEG_L1 * V12_LEG_L2);
    cos_k = v12_clampf(cos_k, -0.99f, 0.99f);
    float k = -acosf(cos_k); /* ELBOW_SIGN = -1 for all 4 legs */
    float phi = -atan2f(xf, zd);
    float beta = atan2f(V12_LEG_L2 * sinf(k), V12_LEG_L1 + V12_LEG_L2 * cosf(k));
    float h = phi - beta;
    *out_hip  = v12_clampf(h, -1.2217f, 1.2217f);
    *out_knee = v12_clampf(k, -2.1817f, 2.1817f);
}

static void v12_classify_mode(
    const V12Controller *ctx,
    float *out_cmd_mag,
    uint8_t *out_moving,
    uint8_t *out_walk4,
    uint8_t *out_recovering
) {
    float vx = ctx->commands[0];
    float vy = ctx->commands[1];
    float wz = ctx->commands[2];
    float cmd_mag = sqrtf(vx * vx + vy * vy) + 0.35f * fabsf(wz);
    uint8_t standing_pose = (ctx->standup_progress >= 0.99f) && (!ctx->rest_target);
    uint8_t moving = (cmd_mag > 0.03f) && standing_pose;
    float walk4_thresh = ctx->climb_mode ? 0.125f : 0.145f;
    uint8_t walk4 = moving
        && (fabsf(vx) > 0.03f)
        && (fabsf(vx) <= walk4_thresh)
        && (fabsf(vy) < 0.04f)
        && (fabsf(wz) < 0.28f);
    uint8_t recovering = (ctx->recover_timer > 8) && (!ctx->climb_mode) && standing_pose;

    *out_cmd_mag = cmd_mag;
    *out_moving = moving ? 1U : 0U;
    *out_walk4 = walk4 ? 1U : 0U;
    *out_recovering = recovering ? 1U : 0U;
}

static float v12_gait_freq_hz(
    float cmd_mag,
    uint8_t is_moving,
    uint8_t is_walk4,
    uint8_t is_climb,
    uint8_t is_stepping_rec
) {
    if (is_walk4) {
        return 1.12f + 1.4f * v12_clampf(cmd_mag, 0.0f, 0.15f);
    }
    if (is_moving) {
        return is_climb
            ? (2.35f + 1.0f * v12_clampf(cmd_mag, 0.0f, 0.25f))
            : (2.20f + 1.8f * v12_clampf(cmd_mag, 0.0f, 0.35f));
    }
    return is_stepping_rec ? 2.95f : 0.0f;
}

static void v12_compute_reference(const V12Controller *ctx, float q_ref[12]) {
    float cmd_mag;
    uint8_t moving, walk4, recovering;
    v12_classify_mode(ctx, &cmd_mag, &moving, &walk4, &recovering);
    uint8_t climb = ctx->climb_mode ? 1U : 0U;
    uint8_t standing_pose = (ctx->standup_progress >= 0.99f) && (!ctx->rest_target);

    for (int i = 0; i < 12; ++i) {
        q_ref[i] = V12_Q_HOME[i];
    }

    uint8_t settle_rec = (ctx->recover_timer > 0) && (!climb) && standing_pose && (!moving);
    if (settle_rec) {
        float rec_w_all = v12_clampf((float)ctx->recover_timer / 10.0f, 0.0f, 1.0f);
        float crouch_all = 0.024f * rec_w_all;
        for (int leg = 0; leg < 4; ++leg) {
            float h, k;
            v12_solve_leg_ik(V12_LEG_XF0[leg], V12_LEG_ZD0[leg] - crouch_all, &h, &k);
            q_ref[3 * leg + 1] = h;
            q_ref[3 * leg + 2] = k;
        }
    }

    if (!moving && !recovering) {
        return;
    }

    uint8_t walk4_m = walk4 && moving;
    float freq_a = v12_gait_freq_hz(cmd_mag, moving, walk4, climb, (recovering && !moving) ? 1U : 0U);
    if (freq_a < 0.5f) {
        freq_a = 0.5f;
    }

    float swing_frac = walk4_m ? (climb ? 0.24f : 0.20f) : 0.44f;
    float stance_over_f = (1.0f - swing_frac) / freq_a;
    float comp_gain = walk4_m ? 1.30f : (climb ? 1.25f : 1.22f);
    float vx_eff = moving ? ctx->commands[0] : 0.0f;
    float vy_eff = moving ? ctx->commands[1] : 0.0f;
    float wz_eff = moving ? ctx->commands[2] : 0.0f;

    float stride_base = v12_clampf(0.5f * comp_gain * vx_eff * stance_over_f, -0.048f, 0.048f);
    float yaw_diff = v12_clampf(0.5f * 1.15f * wz_eff * 0.095f * stance_over_f, -0.022f, 0.022f);

    float rec_w = v12_clampf((float)ctx->recover_timer / 10.0f, 0.0f, 1.0f);
    float crouch_z = recovering ? (0.024f * rec_w) : 0.0f;

    float v_cap = v12_clampf(
        1.25f * (ctx->last_lin_vel_b[1] - ctx->commands[1]) + 0.55f * ctx->last_proj_grav[1],
        -0.28f,
        0.28f
    );
    float sh_step = 0.15f * v12_clampf(v_cap / 0.14f, -1.0f, 1.0f) * rec_w;
    float sh_lat_amp = v12_clampf(0.5f * 1.20f * vy_eff * stance_over_f / 0.175f, -0.10f, 0.10f);
    float sh_yaw_amp = v12_clampf(0.5f * 1.15f * wz_eff * 0.097f * stance_over_f / 0.175f, -0.09f, 0.09f);

    float u_base = ctx->gait_phase / V12_TWO_PI;
    float side_sign[4]    = {+1.0f, -1.0f, +1.0f, -1.0f};
    float yaw_arc_sign[4] = {+1.0f, +1.0f, -1.0f, -1.0f};
    float sway_4beat = 0.0f;

    float leg_u[4], leg_psh[4], leg_wave[4];
    uint8_t leg_sw[4];

    for (int leg = 0; leg < 4; ++leg) {
        float off = walk4_m ? V12_WALK4_OFFSETS[leg] : V12_TROT_OFFSETS[leg];
        float u = fmodf(u_base + off, 1.0f);
        if (u < 0.0f) u += 1.0f;
        uint8_t in_sw = (u < swing_frac) ? 1U : 0U;
        float p_sw = v12_clampf(u / swing_frac, 0.0f, 1.0f);
        float p_st = v12_clampf((u - swing_frac) / (1.0f - swing_frac), 0.0f, 1.0f);
        float p_sh = walk4_m ? powf(p_sw, 0.78f) : p_sw;
        float wave = in_sw ? (-cosf(V12_PI * p_sw)) : (1.0f - 2.0f * p_st);

        leg_u[leg] = u;
        leg_psh[leg] = p_sh;
        leg_wave[leg] = wave;
        leg_sw[leg] = in_sw;
        if (in_sw) {
            sway_4beat += -0.012f * side_sign[leg] * sinf(V12_PI * p_sh);
        }
    }

    for (int leg = 0; leg < 4; ++leg) {
        float stride = (leg == 0 || leg == 2) ? (stride_base + yaw_diff) : (stride_base - yaw_diff);
        float xf = V12_LEG_XF0[leg] + stride * leg_wave[leg];
        float hind_bonus;
        if (climb) {
            hind_bonus = (leg >= 2) ? 0.004f : 0.0f;
        } else if (walk4_m) {
            hind_bonus = (leg >= 2) ? 0.005f : 0.0f;
        } else {
            hind_bonus = (leg >= 2) ? 0.006f : 0.0f;
        }
        float lift_base = moving
            ? (climb ? (0.052f + hind_bonus) : ((walk4_m ? 0.030f : 0.029f) + hind_bonus))
            : 0.034f;
        float zd_base = V12_LEG_ZD0[leg] - crouch_z;
        float zd = zd_base;
        if (leg_sw[leg]) {
            float s = sinf(V12_PI * leg_psh[leg]);
            zd = zd_base - lift_base * (s * s);
        }

        float hip, knee;
        v12_solve_leg_ik(xf, zd, &hip, &knee);

        float sh_yaw_arc = (sh_yaw_amp * yaw_arc_sign[leg]) * leg_wave[leg];
        float sh_lat = sh_lat_amp * leg_wave[leg] + sh_yaw_arc;

        float p_sw = v12_clampf(leg_u[leg] / swing_frac, 0.0f, 1.0f);
        float p_st = v12_clampf((leg_u[leg] - swing_frac) / (1.0f - swing_frac), 0.0f, 1.0f);
        float sh_rec = sh_step * (
            leg_sw[leg]
                ? (0.2f + 0.8f * 0.5f * (1.0f - cosf(V12_PI * p_sw)))
                : (1.0f - 0.8f * p_st)
        );
        float sh_off = (moving ? (walk4_m ? (sway_4beat + sh_yaw_arc) : sh_lat) : 0.0f)
                     + (recovering ? sh_rec : 0.0f);

        q_ref[3 * leg + 0] += sh_off;
        q_ref[3 * leg + 1]  = hip;
        q_ref[3 * leg + 2]  = knee;
    }
}

static void v12_build_obs(V12Controller *ctx, const V12SensorInput *in) {
    float lv[3] = {
        in->has_lin_vel ? in->lin_vel_b[0] : 0.0f,
        in->has_lin_vel ? in->lin_vel_b[1] : 0.0f,
        in->has_lin_vel ? in->lin_vel_b[2] : 0.0f
    };
    float gb_norm = sqrtf(
        in->proj_grav[0] * in->proj_grav[0]
        + in->proj_grav[1] * in->proj_grav[1]
        + in->proj_grav[2] * in->proj_grav[2]
    );
    float inv_gn = (gb_norm > 1e-5f) ? (1.0f / gb_norm) : 0.0f;
    float gb[3] = {
        (gb_norm > 1e-5f) ? (in->proj_grav[0] * inv_gn) : 0.0f,
        (gb_norm > 1e-5f) ? (in->proj_grav[1] * inv_gn) : 0.0f,
        (gb_norm > 1e-5f) ? (in->proj_grav[2] * inv_gn) : -1.0f
    };

    for (int i = 0; i < 3; ++i) {
        ctx->last_lin_vel_b[i] = lv[i];
        ctx->last_ang_vel_b[i] = in->ang_vel_b[i];
        ctx->last_proj_grav[i] = gb[i];
    }

    float cmd_mag = sqrtf(ctx->commands[0] * ctx->commands[0] + ctx->commands[1] * ctx->commands[1])
                  + 0.35f * fabsf(ctx->commands[2]);
    uint8_t standing_pose = (ctx->standup_progress >= 0.99f) && (!ctx->rest_target);
    uint8_t is_rec = (ctx->recover_timer > 8) && (!ctx->climb_mode) && standing_pose;
    float active_phase = (((cmd_mag > 0.03f) && standing_pose) || is_rec) ? 1.0f : 0.0f;

    /* 0..2: lin_vel * 2.0 */
    ctx->obs[0] = lv[0] * 2.0f;
    ctx->obs[1] = lv[1] * 2.0f;
    ctx->obs[2] = lv[2] * 2.0f;
    /* 3..5: ang_vel * 0.25 */
    ctx->obs[3] = in->ang_vel_b[0] * 0.25f;
    ctx->obs[4] = in->ang_vel_b[1] * 0.25f;
    ctx->obs[5] = in->ang_vel_b[2] * 0.25f;
    /* 6..8: unit projected gravity */
    ctx->obs[6] = gb[0];
    ctx->obs[7] = gb[1];
    ctx->obs[8] = gb[2];
    /* 9..11: scaled commands */
    ctx->obs[9]  = ctx->commands[0] * 3.5f;
    ctx->obs[10] = ctx->commands[1] * 5.0f;
    ctx->obs[11] = ctx->commands[2] * 2.0f;
    /* 12..13: gait phase sin/cos */
    ctx->obs[12] = sinf(ctx->gait_phase) * active_phase;
    ctx->obs[13] = cosf(ctx->gait_phase) * active_phase;
    /* 14..25: q_rel, 26..37: qd * 0.15, 38..49: prev_actions */
    for (int i = 0; i < 12; ++i) {
        float q_i  = in->has_joint_fb ? in->joint_pos[i] : ctx->est_joint_pos[i];
        float qd_i = in->has_joint_fb ? in->joint_vel[i] : ctx->est_joint_vel[i];
        ctx->obs[14 + i] = (q_i - V12_Q_HOME[i]) * 2.0f;
        ctx->obs[26 + i] = qd_i * 0.15f;
        ctx->obs[38 + i] = ctx->prev_actions[i];
    }
    /* 50: climb_mode */
    ctx->obs[50] = ctx->climb_mode ? 1.0f : 0.0f;
}

static void v12_mlp_forward(V12Controller *ctx, float out_act[12]) {
    for (int i = 0; i < V12_H1_DIM; ++i) {
        const float *w_row = &v12_w0[i * V12_OBS_DIM];
        float acc = v12_b0[i];
        for (int j = 0; j < V12_OBS_DIM; ++j) {
            acc += w_row[j] * ctx->obs[j];
        }
        ctx->h1[i] = v12_eluf(acc);
    }

    for (int i = 0; i < V12_H2_DIM; ++i) {
        const float *w_row = &v12_w1[i * V12_H1_DIM];
        float acc = v12_b1[i];
        for (int j = 0; j < V12_H1_DIM; ++j) {
            acc += w_row[j] * ctx->h1[j];
        }
        ctx->h2[i] = v12_eluf(acc);
    }

    for (int i = 0; i < V12_ACT_DIM; ++i) {
        const float *w_row = &v12_w2[i * V12_H2_DIM];
        float acc = v12_b2[i];
        for (int j = 0; j < V12_H2_DIM; ++j) {
            acc += w_row[j] * ctx->h2[j];
        }
        out_act[i] = v12_clampf(acc, -1.0f, 1.0f);
    }
}

static void v12_getup_step(V12Controller *ctx, const V12SensorInput *in, float out_q[12]) {
    float gb_z = v12_clampf(-ctx->last_proj_grav[2], -1.0f, 1.0f);
    float tilt_deg = acosf(gb_z) * (180.0f / V12_PI);
    uint8_t left_down = (ctx->last_proj_grav[1] >= 0.0f) ? 1U : 0U;

    float qt[12];
    if (tilt_deg < 26.0f) {
        memcpy(qt, V12_Q_HOME, sizeof(qt));
    } else if (tilt_deg < 52.0f) {
        memcpy(qt, V12_Q_REST, sizeof(qt));
    } else if (tilt_deg <= 125.0f) {
        if (ctx->fall_tick <= 22) {
            if (left_down) memcpy(qt, V12_GETUP_BRACE_L, sizeof(qt));
            else v12_mirror_lr(V12_GETUP_BRACE_L, qt);
        } else {
            int32_t ph = (ctx->fall_tick - 23) % 70;
            if (ph < 35) {
                if (left_down) memcpy(qt, V12_GETUP_SIDE_L1, sizeof(qt));
                else v12_mirror_lr(V12_GETUP_SIDE_L1, qt);
            } else {
                if (left_down) memcpy(qt, V12_GETUP_SIDE_L2, sizeof(qt));
                else v12_mirror_lr(V12_GETUP_SIDE_L2, qt);
            }
        }
    } else {
        if (ctx->fall_tick <= 18) {
            for (int i = 0; i < 12; ++i) {
                qt[i] = in->has_joint_fb ? in->joint_pos[i] : ctx->ctrl_targets[i];
            }
        } else {
            int32_t t0 = ctx->fall_tick - 19;
            int32_t ph = t0 % 56;
            uint8_t side = (((t0 / 56) % 2) == 0) ? 1U : 0U;
            if (ph < 22) {
                memcpy(qt, V12_GETUP_ARCH, sizeof(qt));
            } else if (ph < 40) {
                if (side) memcpy(qt, V12_GETUP_BACK_TWIST_L, sizeof(qt));
                else v12_mirror_lr(V12_GETUP_BACK_TWIST_L, qt);
            } else {
                if (side) memcpy(qt, V12_GETUP_SIDE_L1, sizeof(qt));
                else v12_mirror_lr(V12_GETUP_SIDE_L1, qt);
            }
        }
    }

    for (int i = 0; i < 12; ++i) {
        float d = v12_clampf(qt[i] - ctx->ctrl_targets[i], -V12_MAX_CTRL_STEP, V12_MAX_CTRL_STEP);
        ctx->ctrl_targets[i] = v12_clampf(ctx->ctrl_targets[i] + d, V12_CTRL_LOW[i], V12_CTRL_HIGH[i]);
        out_q[i] = ctx->ctrl_targets[i];
    }
}

static void v12_advance_state(V12Controller *ctx, const float actions[12]) {
    float pitch_sq = ctx->last_proj_grav[0] * ctx->last_proj_grav[0];
    float roll_sq  = ctx->last_proj_grav[1] * ctx->last_proj_grav[1];
    float tilt_sq  = pitch_sq + roll_sq;

    float cmd_mag;
    uint8_t is_moving, is_walk4, rec_unused;
    v12_classify_mode(ctx, &cmd_mag, &is_moving, &is_walk4, &rec_unused);
    uint8_t is_climb = ctx->climb_mode ? 1U : 0U;
    uint8_t standing_pose = (ctx->standup_progress >= 0.99f) && (!ctx->rest_target);

    float eff_vy = standing_pose ? ctx->commands[1] : 0.0f;
    float vy_err_abs = fabsf(ctx->last_lin_vel_b[1] - eff_vy);
    float abs_wx = fabsf(ctx->last_ang_vel_b[0]);

    uint8_t init_stand_hit = (ctx->recover_timer == 0) && (ctx->recover_cooldown == 0) && (!is_moving)
        && ((vy_err_abs > 0.055f) || (tilt_sq > 0.012f) || (abs_wx > 0.45f));
    uint8_t heavy_hit = is_moving
        ? (((vy_err_abs > 0.22f) && (tilt_sq > 0.015f)) || (tilt_sq > 0.045f))
        : ((vy_err_abs > 0.22f) || (tilt_sq > 0.032f) || (abs_wx > 1.65f));
    uint8_t trigger_rec = (!is_climb) && standing_pose && (init_stand_hit || heavy_hit);

    int32_t prev_rec = ctx->recover_timer;
    ctx->recover_timer = trigger_rec ? 32 : ((ctx->recover_timer > 0) ? (ctx->recover_timer - 1) : 0);
    if (prev_rec > 0 && ctx->recover_timer == 0) {
        ctx->recover_cooldown = 20;
    } else if (ctx->recover_cooldown > 0) {
        ctx->recover_cooldown -= 1;
    }

    uint8_t is_stepping_rec = (ctx->recover_timer > 8) && (!is_climb) && standing_pose && (!is_moving);
    float freq_hz = v12_gait_freq_hz(cmd_mag, is_moving, is_walk4, is_climb, is_stepping_rec);
    if (is_moving || is_stepping_rec) {
        ctx->gait_phase = v12_wrap_2pi(ctx->gait_phase + V12_TWO_PI * freq_hz * V12_CONTROL_DT);
    } else {
        ctx->gait_phase = 0.0f;
    }

    for (int i = 0; i < 12; ++i) {
        ctx->prev_actions[i] = actions[i];
    }
}

static void v12_update_est_servos(V12Controller *ctx) {
    /* First-order MG996R servo dynamics fallback (~35 ms time constant at 50 Hz) when encoders absent */
    const float alpha = 0.44f;
    for (int i = 0; i < 12; ++i) {
        float prev_q = ctx->est_joint_pos[i];
        float next_q = prev_q + alpha * (ctx->ctrl_targets[i] - prev_q);
        ctx->est_joint_pos[i] = next_q;
        ctx->est_joint_vel[i] = (next_q - prev_q) / V12_CONTROL_DT;
    }
}

void v12_ctrl_init(V12Controller *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->rest_target = 1U;
    ctx->standup_progress = 0.0f;
    ctx->auto_getup = 1U;
    ctx->last_proj_grav[2] = -1.0f;
    memcpy(ctx->ctrl_targets, V12_Q_REST, sizeof(ctx->ctrl_targets));
    memcpy(ctx->est_joint_pos, V12_Q_REST, sizeof(ctx->est_joint_pos));
}

void v12_ctrl_reset_standing(V12Controller *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->rest_target = 0U;
    ctx->standup_progress = 1.0f;
    ctx->auto_getup = 1U;
    ctx->last_proj_grav[2] = -1.0f;
    memcpy(ctx->ctrl_targets, V12_Q_HOME, sizeof(ctx->ctrl_targets));
    memcpy(ctx->est_joint_pos, V12_Q_HOME, sizeof(ctx->est_joint_pos));
}

void v12_set_command(
    V12Controller *ctx,
    float vx_mps,
    float vy_mps,
    float wz_radps,
    uint8_t rest_mode,
    uint8_t climb_mode
) {
    ctx->commands[0] = v12_clampf(vx_mps, -0.15f, 0.28f);
    ctx->commands[1] = v12_clampf(vy_mps, -0.12f, 0.12f);
    ctx->commands[2] = v12_clampf(wz_radps, -0.45f, 0.45f);
    ctx->rest_target = rest_mode ? 1U : 0U;
    ctx->climb_mode = climb_mode ? 1U : 0U;
}

void v12_proj_gravity_from_rpy(float roll_rad, float pitch_rad, float out_gb[3]) {
    float sr = sinf(roll_rad),  cr = cosf(roll_rad);
    float sp = sinf(pitch_rad), cp = cosf(pitch_rad);
    /* Body-frame projection of world gravity [0, 0, -1] under standard Rz*Ry*Rx */
    out_gb[0] =  sp;
    out_gb[1] = -cp * sr;
    out_gb[2] = -cp * cr;
}

void v12_proj_gravity_from_quat(float qw, float qx, float qy, float qz, float out_gb[3]) {
    /* Rotate world vector [0, 0, -1] by conjugate(q) = [qw, -qx, -qy, -qz] */
    out_gb[0] = -2.0f * (qx * qz - qw * qy);
    out_gb[1] = -2.0f * (qy * qz + qw * qx);
    out_gb[2] = -(qw * qw - qx * qx - qy * qy + qz * qz);
}

int v12_ctrl_step(
    V12Controller *ctx,
    const V12SensorInput *in,
    float out_q_target[V12_ACT_DIM]
) {
    v12_build_obs(ctx, in);

    /* Optional safety self-righting fallback when tilt exceeds ~52 deg (cos(52 deg) = 0.6157) */
    if (ctx->auto_getup && (-ctx->last_proj_grav[2] < 0.6157f || (ctx->was_fallen && -ctx->last_proj_grav[2] < 0.90f))) {
        ctx->was_fallen = 1U;
        ctx->fall_tick += 1;
        v12_getup_step(ctx, in, out_q_target);
        memset(ctx->prev_actions, 0, sizeof(ctx->prev_actions));
        ctx->recover_timer = 0;
        ctx->gait_phase = 0.0f;
        v12_update_est_servos(ctx);
        return V12_MODE_AUTO_GETUP;
    }
    ctx->was_fallen = 0U;
    ctx->fall_tick = 0;

    float actions[12];
    v12_mlp_forward(ctx, actions);

    float step_up = 1.0f / (float)V12_STANDUP_STEPS;
    float step_dn = 1.0f / (float)V12_LIEDOWN_STEPS;
    if (ctx->rest_target) {
        ctx->standup_progress = v12_clampf(ctx->standup_progress - step_dn, 0.0f, 1.0f);
    } else {
        ctx->standup_progress = v12_clampf(ctx->standup_progress + step_up, 0.0f, 1.0f);
    }
    float w = 0.5f * (1.0f - cosf(V12_PI * ctx->standup_progress));

    float q_ref_stand[12];
    v12_compute_reference(ctx, q_ref_stand);

    for (int i = 0; i < 12; ++i) {
        float q_ref = (1.0f - w) * V12_Q_REST[i] + w * q_ref_stand[i];
        float raw = v12_clampf(q_ref + V12_ACTION_SCALE[i] * actions[i], V12_CTRL_LOW[i], V12_CTRL_HIGH[i]);
        float delta = v12_clampf(raw - ctx->ctrl_targets[i], -V12_MAX_CTRL_STEP, V12_MAX_CTRL_STEP);
        ctx->ctrl_targets[i] = v12_clampf(ctx->ctrl_targets[i] + delta, V12_CTRL_LOW[i], V12_CTRL_HIGH[i]);
        out_q_target[i] = ctx->ctrl_targets[i];
    }

    v12_advance_state(ctx, actions);
    v12_update_est_servos(ctx);

    return (ctx->recover_timer > 0) ? V12_MODE_PUSH_RECOVERY : V12_MODE_NORMAL;
}

void v12_servo_calib_init(V12ServoCalib *cal) {
    /* NOTE: Default assumes 180-deg MG996R (500..2500 us). If using 270-deg MG996R, set us_per_rad = 424.413f.
     * Calibrate dir[i] (+1/-1) and center_us[i] per horn on bench before connecting full linkage load!
     */
    const float rad_180_scale = 2000.0f / V12_PI; /* ~636.62 us/rad */
    for (int i = 0; i < 12; ++i) {
        cal->dir[i] = 1;
        cal->center_us[i] = 1500U;
        cal->us_per_rad[i] = rad_180_scale;
    }
    cal->min_us = 500U;
    cal->max_us = 2500U;
}

void v12_rad_to_pwm_us(
    const V12ServoCalib *cal,
    const float q_rad[V12_ACT_DIM],
    uint16_t out_pwm_us[V12_ACT_DIM]
) {
    for (int i = 0; i < V12_ACT_DIM; ++i) {
        float q = v12_clampf(q_rad[i], V12_CTRL_LOW[i], V12_CTRL_HIGH[i]);
        float us = (float)cal->center_us[i] + (float)cal->dir[i] * q * cal->us_per_rad[i];
        us = v12_clampf(us, (float)cal->min_us, (float)cal->max_us);
        out_pwm_us[i] = (uint16_t)(us + 0.5f);
    }
}

void v12_adc_to_joint_rad(
    const V12ServoCalib *cal,
    const uint16_t adc_raw[V12_ACT_DIM],
    const float adc_zero[V12_ACT_DIM],
    const float adc_rad_per_lsb[V12_ACT_DIM],
    float out_q_rad[V12_ACT_DIM]
) {
    for (int i = 0; i < V12_ACT_DIM; ++i) {
        out_q_rad[i] = ((float)adc_raw[i] - adc_zero[i]) * adc_rad_per_lsb[i] * (float)cal->dir[i];
    }
}

uint32_t v12_ctrl_struct_size(void) {
    return (uint32_t)sizeof(V12Controller);
}

void v12_ctrl_debug_last_obs(
    const V12Controller *ctx,
    float out_obs[V12_OBS_DIM],
    float out_act[V12_ACT_DIM]
) {
    memcpy(out_obs, ctx->obs, sizeof(float) * V12_OBS_DIM);
    memcpy(out_act, ctx->prev_actions, sizeof(float) * V12_ACT_DIM);
}
