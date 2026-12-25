#!/usr/bin/env python3
"""GPU-accelerated MuJoCo Warp & multi-robot CPU environments for quadruped_v12."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any
import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np
from stable_baselines3.common.vec_env import VecEnv

try:
    from simulation.terrain import (
        ARENA_ROBOTS,
        TerrainBox,
        TerrainHeightMap,
        arena_terrain_boxes,
        training_terrain_boxes,
    )
except ImportError:
    from terrain import (
        ARENA_ROBOTS,
        TerrainBox,
        TerrainHeightMap,
        arena_terrain_boxes,
        training_terrain_boxes,
    )


MODEL_PATH = Path(__file__).resolve().parent / "build" / "quadruped_v12.xml"
TERRAIN_MODEL_PATH = MODEL_PATH.parent / "quadruped_v12_terrain.xml"
ARENA_MODEL_PATH = MODEL_PATH.parent / "quadruped_v12_arena.xml"

LEGS = ("FR", "FL", "BR", "BL")
OBS_DIM = 51

# Analytic leg lengths (m) from URDF/MJCF: thigh=0.1000, lower_leg_to_foot=0.1034
LEG_L1 = 0.1000
LEG_L2 = 0.1034
# All 4 legs use identical backward-bending knees (+hip, -knee) like Unitree Go2 / Spot
ELBOW_SIGN = np.array([-1.0, -1.0, -1.0, -1.0], dtype=np.float32)
LEG_XF0 = np.array([-0.014, -0.014, -0.018, -0.018], dtype=np.float32)
LEG_ZD0 = np.array([0.180, 0.180, 0.181, 0.181], dtype=np.float32)
# 4-beat biological dog lateral-sequence walk (u = (u_base + offset) % 1): BR(0.0) -> FR(0.25) -> BL(0.50) -> FL(0.75)
WALK4_CYCLE_OFFSETS = np.array([0.75, 0.25, 0.0, 0.50], dtype=np.float32)
# 2-beat diagonal trot (cycles [0..1)): FR+BL(0.0) / FL+BR(0.50)
TROT_CYCLE_OFFSETS = np.array([0.0, 0.50, 0.50, 0.0], dtype=np.float32)


def solve_leg_ik(xf: np.ndarray, zd: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized 2-link sagittal inverse kinematics for all 4 legs -> (hip, knee)."""
    r2 = np.clip(xf * xf + zd * zd, 0.105 ** 2, 0.199 ** 2)
    cos_k = np.clip((r2 - LEG_L1 * LEG_L1 - LEG_L2 * LEG_L2) / (2.0 * LEG_L1 * LEG_L2), -0.99, 0.99)
    k = ELBOW_SIGN[None, :] * np.arccos(cos_k)
    phi = -np.arctan2(xf, zd)
    beta = np.arctan2(LEG_L2 * np.sin(k), LEG_L1 + LEG_L2 * np.cos(k))
    h = phi - beta
    return np.clip(h, -1.2217, 1.2217).astype(np.float32), np.clip(k, -2.1817, 2.1817).astype(np.float32)


_h0, _k0 = solve_leg_ik(LEG_XF0[None, :], LEG_ZD0[None, :])
Q_HOME = np.array([
    -0.065, float(_h0[0, 0]), float(_k0[0, 0]),
    +0.065, float(_h0[0, 1]), float(_k0[0, 1]),
    -0.065, float(_h0[0, 2]), float(_k0[0, 2]),
    +0.065, float(_h0[0, 3]), float(_k0[0, 3]),
], dtype=np.float32)

# Calm folded floor-resting crouch pose (z ~ 0.1065 m, torso clear of floor, all 4 feet flat)
Q_REST = np.array([
    -0.08, 1.10, -2.05,
    +0.08, 1.10, -2.05,
    -0.08, 1.10, -2.05,
    +0.08, 1.10, -2.05,
], dtype=np.float32)


def _mirror_lr(q: np.ndarray) -> np.ndarray:
    """Mirror 12-DOF joint vector across Left/Right sagittal plane."""
    qm = q.copy()
    fr, fl, br, bl = q[0:3].copy(), q[3:6].copy(), q[6:9].copy(), q[9:12].copy()
    fr[0] *= -1.0
    fl[0] *= -1.0
    br[0] *= -1.0
    bl[0] *= -1.0
    qm[0:3], qm[3:6], qm[6:9], qm[9:12] = fl, fr, bl, br
    return qm


# Verified symmetric physical self-righting keyframes within URDF joint/torque limits
_GETUP_SIDE_L1 = np.array([+0.00, +0.91, -0.61, +0.05, -1.08, -0.49, -0.09, -0.85, +1.38, -0.06, +1.17, +0.39], dtype=np.float32)
_GETUP_SIDE_L2 = np.array([+0.06, +0.34, +0.77, -0.18, -0.15, -1.14, -0.05, -0.99, +2.04, -0.15, +0.42, -0.87], dtype=np.float32)
_GETUP_SIDE_R1 = _mirror_lr(_GETUP_SIDE_L1)
_GETUP_SIDE_R2 = _mirror_lr(_GETUP_SIDE_L2)
_GETUP_BRACE_L = np.array([+0.26, -0.35, -0.20, -0.26, +0.45, +0.10, +0.26, -0.35, -0.20, -0.26, +0.45, +0.10], dtype=np.float32)
_GETUP_BRACE_R = _mirror_lr(_GETUP_BRACE_L)
_GETUP_ARCH = np.array([-0.26, -1.22, -1.96, +0.26, -1.22, -1.96, -0.26, -1.22, -1.96, +0.26, -1.22, -1.96], dtype=np.float32)
_GETUP_BACK_TWIST_L = np.array([+0.26, +1.22, -0.35, -0.26, -1.22, +0.20, +0.26, +1.22, -0.35, -0.26, -1.22, +0.20], dtype=np.float32)
_GETUP_BACK_TWIST_R = _mirror_lr(_GETUP_BACK_TWIST_L)

ACTION_SCALE = np.array([0.32, 0.42, 0.54] * 4, dtype=np.float32)
MAX_CTRL_STEP = 0.13  # rad per 0.02s step (6.5 rad/s smooth catch response)


@dataclass
class TaskConfig:
    episode_seconds: float = 10.0
    control_dt: float = 0.02        # 50 Hz RL control (10 substeps @ 0.002s)
    command_resample_s: float = 5.0 # switch stand/slow/fast/turn mid-episode
    enable_pushes: bool = True
    push_interval_min_s: float = 1.0
    push_interval_max_s: float = 2.1
    push_duration_s: float = 0.24   # 12 RL steps heavy lateral shove while standing
    push_force_min_n: float = 5.5
    push_force_max_n: float = 8.7
    stand_height_target: float = 0.1815
    min_base_height: float = 0.080
    max_tilt_rad: float = 0.85      # ~49 deg (supports climbing/slopes safely)
    domain_rand: bool = False       # Sim-to-Real hardware noise, 20ms lag & payload shifts


def world_to_body_vec(quat: np.ndarray, vec: np.ndarray) -> np.ndarray:
    """Rotate world-frame vector(s) into body frame using MuJoCo quaternion (w, x, y, z)."""
    w = quat[..., 0:1]
    u = -quat[..., 1:4]
    t = 2.0 * np.cross(u, vec)
    return vec + w * t + np.cross(u, t)


def body_to_world_vec(quat: np.ndarray, vec: np.ndarray) -> np.ndarray:
    """Rotate body-frame vector(s) into world frame using MuJoCo quaternion (w, x, y, z)."""
    w = quat[..., 0:1]
    u = quat[..., 1:4]
    t = 2.0 * np.cross(u, vec)
    return vec + w * t + np.cross(u, t)


def sample_commands(rng: np.random.Generator, n: int, climb_mask: np.ndarray | None = None) -> np.ndarray:
    """Sample diverse locomotion commands (and forward terrain traversal when climb_mask is set)."""
    cmds = np.zeros((n, 3), dtype=np.float32)
    modes = rng.random(n)
    # 30% stand, 20% slow walk4, 35% fast trot, 15% lateral/turn
    m_slow = (modes >= 0.30) & (modes < 0.50)
    cmds[m_slow, 0] = rng.uniform(0.07, 0.14, size=int(m_slow.sum()))
    cmds[m_slow, 2] = rng.uniform(-0.25, 0.25, size=int(m_slow.sum()))

    m_fast = (modes >= 0.50) & (modes < 0.85)
    cmds[m_fast, 0] = rng.uniform(0.15, 0.30, size=int(m_fast.sum()))
    cmds[m_fast, 2] = rng.uniform(-0.35, 0.35, size=int(m_fast.sum()))

    m_lat = modes >= 0.85
    cmds[m_lat, 0] = rng.uniform(0.0, 0.12, size=int(m_lat.sum()))
    cmds[m_lat, 1] = rng.choice([-1.0, 1.0], size=int(m_lat.sum())) * rng.uniform(0.05, 0.12, size=int(m_lat.sum()))
    cmds[m_lat, 2] = rng.uniform(-0.45, 0.45, size=int(m_lat.sum()))

    if climb_mask is not None and np.any(climb_mask):
        nc = int(climb_mask.sum())
        cmds[climb_mask, 0] = rng.uniform(0.12, 0.22, size=nc).astype(np.float32)
        cmds[climb_mask, 1] = 0.0
        cmds[climb_mask, 2] = rng.uniform(-0.10, 0.10, size=nc).astype(np.float32)
    return cmds


class SharedLogic:
    """Shared kinematics, terrain lookup, gait clock, observation (51-dim), reward, and termination."""

    def __init__(
        self,
        mj_model: mujoco.MjModel,
        n_envs: int,
        cfg: TaskConfig,
        seed: int = 0,
        terrain_boxes: list[TerrainBox] | None = None,
        prefixes: list[str] | None = None,
    ):
        self.m = mj_model
        self.n_envs = n_envs
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self.terrain = TerrainHeightMap(terrain_boxes or [])

        self.substeps = max(1, int(round(cfg.control_dt / mj_model.opt.timestep)))
        self.max_steps = max(1, int(round(cfg.episode_seconds / cfg.control_dt)))
        self.cmd_resample_steps = max(1, int(round(cfg.command_resample_s / cfg.control_dt)))

        self.prefixes = prefixes or [""]
        self.ctrl_low = mj_model.actuator_ctrlrange[:12, 0].astype(np.float32)
        self.ctrl_high = mj_model.actuator_ctrlrange[:12, 1].astype(np.float32)
        self.floor_geom_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, "floor")

        self.base_body_ids = [
            mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, f"{p}base_link")
            for p in self.prefixes
        ]
        self.base_body_id = self.base_body_ids[0]
        self.foot_geom_ids_mat = np.array(
            [
                [mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, f"{p}foot_{leg}") for leg in LEGS]
                for p in self.prefixes
            ],
            dtype=np.int32,
        )
        self.foot_radii_mat = mj_model.geom_size[self.foot_geom_ids_mat, 0].astype(np.float32)
        self.foot_geom_ids = self.foot_geom_ids_mat[0]
        self.foot_radii = self.foot_radii_mat[0]

        self.torso_geom_sets = [
            {
                mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, f"{p}{g}")
                for g in ("col_base_spine", "col_base_front", "col_base_rear")
            }
            for p in self.prefixes
        ]
        self.torso_geom_ids = self.torso_geom_sets[0]

        self.home_qpos = mj_model.key_qpos[0][:19].astype(np.float32).copy()
        self.home_qpos[0:2] = 0.0
        self.home_z = float(self.home_qpos[2])

        # Exact calm floor-resting qpos so feet touch ground cleanly at z ~ 0.1065 m
        d_tmp = mujoco.MjData(mj_model)
        d_tmp.qpos[:19] = self.home_qpos
        d_tmp.qpos[7:19] = Q_REST
        mujoco.mj_forward(mj_model, d_tmp)
        min_foot_bottom = float(np.min(d_tmp.geom_xpos[self.foot_geom_ids, 2] - self.foot_radii))
        self.rest_qpos = self.home_qpos.copy()
        self.rest_qpos[2] = float(self.home_qpos[2] - min_foot_bottom + 0.001)
        self.rest_qpos[7:19] = Q_REST
        self.rest_z = float(self.rest_qpos[2])

        # Per-env state buffers
        self.standup_steps = 65
        self.liedown_steps = 55
        self.standup_progress = np.ones(n_envs, dtype=np.float32)
        self.rest_target = np.zeros(n_envs, dtype=bool)
        self.climb_mode = np.zeros(n_envs, dtype=np.float32)
        self.commands = np.zeros((n_envs, 3), dtype=np.float32)
        self.gait_phase = np.zeros(n_envs, dtype=np.float32)
        self.prev_actions = np.zeros((n_envs, 12), dtype=np.float32)
        self.ctrl_targets = np.tile(Q_HOME, (n_envs, 1))
        self.step_count = np.zeros(n_envs, dtype=np.int32)
        self.prev_foot_contact = np.ones((n_envs, 4), dtype=bool)
        self.prev_foot_pos = np.zeros((n_envs, 4, 2), dtype=np.float32)
        self.foot_pos_valid = np.zeros(n_envs, dtype=bool)
        self.last_foot_slip = np.zeros((n_envs, 4), dtype=np.float32)
        self.foot_air_time = np.zeros((n_envs, 4), dtype=np.float32)
        self.dr_action_lag = np.zeros(n_envs, dtype=np.int32)
        self.dr_delayed_actions = np.zeros((n_envs, 12), dtype=np.float32)
        self.dr_servo_scale = np.ones((n_envs, 12), dtype=np.float32)
        self.dr_q_offset = np.zeros((n_envs, 12), dtype=np.float32)
        self.dr_vel_scale = np.ones(n_envs, dtype=np.float32)
        self.dr_vel_bias = np.zeros((n_envs, 3), dtype=np.float32)
        self.dr_gyro_bias = np.zeros((n_envs, 3), dtype=np.float32)
        self.dr_grav_bias = np.zeros((n_envs, 3), dtype=np.float32)
        self.dr_wrench_b = np.zeros((n_envs, 3), dtype=np.float32)
        self.push_timer = np.zeros(n_envs, dtype=np.int32)
        self.push_active_steps = np.zeros(n_envs, dtype=np.int32)
        self.push_force_body_y = np.zeros(n_envs, dtype=np.float32)
        self.push_cooldown = np.zeros(n_envs, dtype=np.int32)
        self.recover_timer = np.zeros(n_envs, dtype=np.int32)
        self.recover_cooldown = np.zeros(n_envs, dtype=np.int32)
        self.last_lin_vel_b = np.zeros((n_envs, 3), dtype=np.float32)
        self.last_ang_vel_b = np.zeros((n_envs, 3), dtype=np.float32)
        self.last_proj_grav = np.tile(np.array([0.0, 0.0, -1.0], dtype=np.float32), (n_envs, 1))

        self.reset_state(np.ones(n_envs, dtype=bool))

    def _schedule_push(self, mask: np.ndarray) -> None:
        cnt = int(mask.sum())
        if cnt == 0:
            return
        lo = int(self.cfg.push_interval_min_s / self.cfg.control_dt)
        hi = int(self.cfg.push_interval_max_s / self.cfg.control_dt)
        self.push_timer[mask] = self.rng.integers(lo, hi + 1, size=cnt)

    def reset_state(
        self,
        mask: np.ndarray,
        rest_mask: np.ndarray | None = None,
        climb_mask: np.ndarray | None = None,
    ) -> None:
        cnt = int(mask.sum())
        if cnt == 0:
            return
        cm = np.zeros(self.n_envs, dtype=bool)
        if climb_mask is not None:
            cm = mask & climb_mask
        self.climb_mode[mask] = 0.0
        self.climb_mode[cm] = 1.0
        self.commands[mask] = sample_commands(self.rng, cnt, climb_mask=cm[mask])
        self.gait_phase[mask] = 0.0
        self.prev_actions[mask] = 0.0
        self.ctrl_targets[mask] = Q_HOME
        self.standup_progress[mask] = 1.0
        self.rest_target[mask] = False
        self.step_count[mask] = 0
        self.prev_foot_contact[mask] = True
        self.prev_foot_pos[mask] = 0.0
        self.foot_pos_valid[mask] = False
        self.last_foot_slip[mask] = 0.0
        self.foot_air_time[mask] = 0.0
        self.dr_delayed_actions[mask] = 0.0
        if self.cfg.domain_rand:
            # Sim-to-Real hardware variance: 0/20ms PWM lag, battery droop, horn spline offset, blind vel & LiPo shift
            self.dr_action_lag[mask] = (self.rng.random(cnt) < 0.50).astype(np.int32)
            self.dr_servo_scale[mask] = self.rng.uniform(0.84, 1.06, size=(cnt, 12)).astype(np.float32)
            self.dr_q_offset[mask] = self.rng.uniform(-0.018, 0.018, size=(cnt, 12)).astype(np.float32)
            blind_v = self.rng.random(cnt) < 0.14
            v_sc = self.rng.uniform(0.60, 1.25, size=cnt).astype(np.float32)
            self.dr_vel_scale[mask] = np.where(blind_v, 0.0, v_sc).astype(np.float32)
            self.dr_vel_bias[mask] = self.rng.uniform(-0.025, 0.025, size=(cnt, 3)).astype(np.float32)
            self.dr_gyro_bias[mask] = self.rng.uniform(-0.04, 0.04, size=(cnt, 3)).astype(np.float32)
            self.dr_grav_bias[mask] = self.rng.uniform(-0.015, 0.015, size=(cnt, 3)).astype(np.float32)
            self.dr_wrench_b[mask] = np.column_stack([
                self.rng.uniform(-0.32, 0.32, size=cnt),
                self.rng.uniform(-0.22, 0.22, size=cnt),
                self.rng.uniform(-0.65, 0.40, size=cnt),
            ]).astype(np.float32)
        else:
            self.dr_action_lag[mask] = 0
            self.dr_servo_scale[mask] = 1.0
            self.dr_q_offset[mask] = 0.0
            self.dr_vel_scale[mask] = 1.0
            self.dr_vel_bias[mask] = 0.0
            self.dr_gyro_bias[mask] = 0.0
            self.dr_grav_bias[mask] = 0.0
            self.dr_wrench_b[mask] = 0.0
        self.push_active_steps[mask] = 0
        self.push_force_body_y[mask] = 0.0
        self.push_cooldown[mask] = 0
        self.recover_timer[mask] = 0
        self.recover_cooldown[mask] = 0
        self.last_lin_vel_b[mask] = 0.0
        self.last_ang_vel_b[mask] = 0.0
        self.last_proj_grav[mask] = np.array([0.0, 0.0, -1.0], dtype=np.float32)
        self._schedule_push(mask)
        if rest_mask is not None:
            r_m = mask & rest_mask
            if np.any(r_m):
                self.commands[r_m] = 0.0
                self.climb_mode[r_m] = 0.0
                self.ctrl_targets[r_m] = Q_REST
                self.standup_progress[r_m] = 0.0
                self.rest_target[r_m] = False
                self.push_cooldown[r_m] = self.standup_steps + 20

    def _standup_weight(self) -> np.ndarray:
        p = np.clip(self.standup_progress, 0.0, 1.0)
        return (0.5 * (1.0 - np.cos(np.pi * p))).astype(np.float32)

    def _gait_mode(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Classify active locomotion mode: (cmd_mag, is_moving, is_walk4, is_recovering)."""
        cmd_mag = np.linalg.norm(self.commands[:, :2], axis=1) + 0.35 * np.abs(self.commands[:, 2])
        is_standing_pose = (self.standup_progress >= 0.99) & (~self.rest_target)
        is_moving = (cmd_mag > 0.03) & is_standing_pose
        is_climb = self.climb_mode > 0.5
        walk4_thresh = np.where(is_climb, 0.125, 0.145)
        is_walk4 = (
            is_moving
            & (np.abs(self.commands[:, 0]) > 0.03)
            & (np.abs(self.commands[:, 0]) <= walk4_thresh)
            & (np.abs(self.commands[:, 1]) < 0.04)
            & (np.abs(self.commands[:, 2]) < 0.28)
        )
        is_recovering = (self.recover_timer > 8) & (~is_climb) & is_standing_pose
        return cmd_mag, is_moving, is_walk4, is_recovering

    def _gait_freq_hz(
        self,
        cmd_mag: np.ndarray,
        is_moving: np.ndarray,
        is_walk4: np.ndarray,
        is_climb: np.ndarray,
        is_stepping_rec: np.ndarray,
    ) -> np.ndarray:
        """Compute active cycle frequency (Hz) consistently for both IK reference and clock update."""
        freq_walk = 1.12 + 1.4 * np.clip(cmd_mag, 0.0, 0.15)
        freq_trot = np.where(is_climb, 2.35 + 1.0 * np.clip(cmd_mag, 0.0, 0.25), 2.20 + 1.8 * np.clip(cmd_mag, 0.0, 0.35))
        return np.where(is_walk4, freq_walk, np.where(is_moving, freq_trot, np.where(is_stepping_rec, 2.95, 0.0))).astype(np.float32)

    def _trot_reference(self) -> np.ndarray:
        """Compute ground-speed-matched 2-link analytic IK gait with yaw-arc shoulder sweep."""
        cmd_mag, moving, walk4, recovering = self._gait_mode()
        is_climb = self.climb_mode > 0.5
        is_standing_pose = (self.standup_progress >= 0.99) & (~self.rest_target)
        settle_rec = (self.recover_timer > 0) & (~is_climb) & is_standing_pose & (~moving)
        if np.any(settle_rec):
            rec_w_all = np.clip(self.recover_timer / 10.0, 0.0, 1.0).astype(np.float32)
            crouch_all = np.where(settle_rec, 0.024 * rec_w_all, 0.0)[:, None]
            h_s, k_s = solve_leg_ik(LEG_XF0[None, :], LEG_ZD0[None, :] - crouch_all)
            q_ref = np.tile(Q_HOME, (self.n_envs, 1))
            for leg_i in range(4):
                q_ref[settle_rec, 3 * leg_i + 1] = h_s[settle_rec, leg_i]
                q_ref[settle_rec, 3 * leg_i + 2] = k_s[settle_rec, leg_i]
        else:
            q_ref = np.tile(Q_HOME, (self.n_envs, 1))

        active = moving | recovering
        if not np.any(active):
            return q_ref

        cmd_m = self.commands[active]
        moving_a = moving[active]
        rec_a = recovering[active]
        walk4_m = walk4[active] & moving_a
        climb_m = is_climb[active]
        freq_all = self._gait_freq_hz(cmd_mag, moving, walk4, is_climb, recovering & (~moving))
        freq_a = np.maximum(freq_all[active], 0.5)

        u_base = (self.gait_phase[active] / (2.0 * np.pi))[:, None]
        cycle_off = np.where(walk4_m[:, None], WALK4_CYCLE_OFFSETS[None, :], TROT_CYCLE_OFFSETS[None, :])
        u = (u_base + cycle_off) % 1.0

        walk_swf = np.where(climb_m, 0.24, 0.20)
        swing_frac = np.where(walk4_m, walk_swf, 0.44)[:, None]
        in_swing = u < swing_frac
        p_sw = np.clip(u / swing_frac, 0.0, 1.0)
        p_st = np.clip((u - swing_frac) / (1.0 - swing_frac), 0.0, 1.0)

        # Ground-speed-matched X stride & differential yaw stride with compliant kp=15 compensation
        stance_over_f = (1.0 - swing_frac[:, 0]) / freq_a
        comp_gain = np.where(walk4_m, 1.30, np.where(climb_m, 1.25, 1.22))
        vx_eff = np.where(moving_a, cmd_m[:, 0], 0.0)
        vy_eff = np.where(moving_a, cmd_m[:, 1], 0.0)
        wz_eff = np.where(moving_a, cmd_m[:, 2], 0.0)
        stride_base = np.clip(0.5 * comp_gain * vx_eff * stance_over_f, -0.048, 0.048)
        yaw_diff = np.clip(0.5 * 1.15 * wz_eff * 0.095 * stance_over_f, -0.022, 0.022)
        stride = np.column_stack([
            stride_base + yaw_diff,
            stride_base - yaw_diff,
            stride_base + yaw_diff,
            stride_base - yaw_diff,
        ]).astype(np.float32)

        xf = LEG_XF0[None, :] + stride * np.where(
            in_swing,
            -np.cos(np.pi * p_sw),
            1.0 - 2.0 * p_st,
        )

        # Flat mode: 30/29 mm with crisp hind clearance; Climb: 52 mm
        flat_walk_hind = np.array([[0.0, 0.0, 0.005, 0.005]], dtype=np.float32)
        flat_trot_hind = np.array([[0.0, 0.0, 0.006, 0.006]], dtype=np.float32)
        flat_lift = np.where(walk4_m, 0.030, 0.029)[:, None] + np.where(walk4_m[:, None], flat_walk_hind, flat_trot_hind)
        climb_lift = np.full((len(cmd_m), 1), 0.052, dtype=np.float32) + np.array([[0.0, 0.0, 0.004, 0.004]], dtype=np.float32)
        rec_lift = np.full((len(cmd_m), 1), 0.034, dtype=np.float32)
        lift_base = np.where(moving_a[:, None], np.where(climb_m[:, None], climb_lift, flat_lift), rec_lift)

        rec_w = np.clip(self.recover_timer[active] / 10.0, 0.0, 1.0).astype(np.float32)
        crouch_z = np.where(rec_a, 0.024 * rec_w, 0.0)[:, None]
        zd_base = LEG_ZD0[None, :] - crouch_z
        p_shape = np.where(walk4_m[:, None], np.power(p_sw, 0.78), p_sw)
        zd = np.where(
            in_swing,
            zd_base - lift_base * (np.sin(np.pi * p_shape) ** 2.0),
            zd_base,
        )
        hips, knees = solve_leg_ik(xf, zd)

        side_sign = np.array([+1.0, -1.0, +1.0, -1.0], dtype=np.float32)[None, :]
        sway_4beat = -0.012 * np.sum(side_sign * np.sin(np.pi * p_shape) * in_swing, axis=1, keepdims=True)
        # Tangential yaw-arc shoulder sweep (+Y front, -Y rear for wz > 0) + lateral vy sweep
        yaw_arc_sign = np.array([[+1.0, +1.0, -1.0, -1.0]], dtype=np.float32)
        sh_lat_amp = np.clip(0.5 * 1.20 * vy_eff * stance_over_f / 0.175, -0.10, 0.10)[:, None]
        sh_yaw_amp = np.clip(0.5 * 1.15 * wz_eff * 0.097 * stance_over_f / 0.175, -0.09, 0.09)[:, None]
        sh_wave = np.where(in_swing, -np.cos(np.pi * p_sw), 1.0 - 2.0 * p_st)
        sh_yaw_arc = (sh_yaw_amp * yaw_arc_sign) * sh_wave
        sh_lat = sh_lat_amp * sh_wave + sh_yaw_arc

        # Raibert capture-point lateral catch step when pushed sideways
        v_cap = np.clip(
            1.25 * (self.last_lin_vel_b[active, 1] - cmd_m[:, 1]) + 0.55 * self.last_proj_grav[active, 1],
            -0.28,
            0.28,
        )
        sh_step = (0.15 * np.clip(v_cap / 0.14, -1.0, 1.0) * rec_w)[:, None]
        sh_rec = sh_step * np.where(
            in_swing,
            0.2 + 0.8 * 0.5 * (1.0 - np.cos(np.pi * p_sw)),
            1.0 - 0.8 * p_st,
        )
        sh_off = np.where(moving_a[:, None], np.where(walk4_m[:, None], sway_4beat + sh_yaw_arc, sh_lat), 0.0) + np.where(
            rec_a[:, None], sh_rec, 0.0
        )

        for leg_i in range(4):
            q_ref[active, 3 * leg_i + 0] += sh_off[:, leg_i]
            q_ref[active, 3 * leg_i + 1] = hips[:, leg_i]
            q_ref[active, 3 * leg_i + 2] = knees[:, leg_i]
        return q_ref

    def compute_ctrl(self, actions: np.ndarray) -> np.ndarray:
        actions = np.clip(np.asarray(actions, dtype=np.float32), -1.0, 1.0)
        if self.cfg.domain_rand:
            exec_actions = np.where(self.dr_action_lag[:, None] > 0, self.dr_delayed_actions, actions)
            self.dr_delayed_actions = actions.copy()
        else:
            exec_actions = actions
        step_up = 1.0 / float(self.standup_steps)
        step_down = 1.0 / float(self.liedown_steps)
        self.standup_progress = np.where(
            self.rest_target,
            np.maximum(0.0, self.standup_progress - step_down),
            np.minimum(1.0, self.standup_progress + step_up),
        ).astype(np.float32)
        w = self._standup_weight()[:, None]
        q_ref_stand = self._trot_reference()
        q_ref = (1.0 - w) * Q_REST[None, :] + w * q_ref_stand
        raw_target = np.clip(q_ref + ACTION_SCALE * exec_actions - self.dr_q_offset, self.ctrl_low, self.ctrl_high)
        delta = np.clip(raw_target - self.ctrl_targets, -MAX_CTRL_STEP, MAX_CTRL_STEP) * self.dr_servo_scale
        self.ctrl_targets = np.clip(self.ctrl_targets + delta, self.ctrl_low, self.ctrl_high)
        return self.ctrl_targets

    def compute_getup_ctrl(self, idx: int, qpos_row: np.ndarray, fall_tick: int) -> np.ndarray:
        """Real physical fall-to-standup controller: lateral brace catch -> sideways torso twist -> stand."""
        quat = qpos_row[3:7][None, :].astype(np.float32)
        gb = world_to_body_vec(quat, np.array([[0.0, 0.0, -1.0]], dtype=np.float32))[0]
        tilt_deg = float(np.degrees(np.arccos(np.clip(-gb[2], -1.0, 1.0))))
        left_down = gb[1] >= 0.0

        if tilt_deg < 26.0:
            qt = Q_HOME
        elif tilt_deg < 52.0:
            qt = Q_REST
        elif tilt_deg <= 125.0:
            # Mid-fall brace prevents angular velocity from rolling past ~110deg onto the flat back,
            # then diagonal/lateral twist (_GETUP_SIDE_*) levers onto belly and stands upright.
            if fall_tick <= 22:
                qt = _GETUP_BRACE_L if left_down else _GETUP_BRACE_R
            else:
                ph = (fall_tick - 23) % 70
                qt = (_GETUP_SIDE_L1 if left_down else _GETUP_SIDE_R1) if ph < 35 else (_GETUP_SIDE_L2 if left_down else _GETUP_SIDE_R2)
        else:
            # Upside-down on back (>125°): settle briefly, arch off spine, then twist/whip sideways L/R
            if fall_tick <= 18:
                qt = qpos_row[7:19].astype(np.float32)
            else:
                t0 = fall_tick - 19
                ph = t0 % 56
                side = ((t0 // 56) % 2 == 0)
                if ph < 22:
                    qt = _GETUP_ARCH
                elif ph < 40:
                    qt = _GETUP_BACK_TWIST_L if side else _GETUP_BACK_TWIST_R
                else:
                    qt = _GETUP_SIDE_L1 if side else _GETUP_SIDE_R1
        delta = np.clip(qt - self.ctrl_targets[idx], -MAX_CTRL_STEP, MAX_CTRL_STEP)
        self.ctrl_targets[idx] = np.clip(self.ctrl_targets[idx] + delta, self.ctrl_low, self.ctrl_high)
        return self.ctrl_targets[idx]

    def build_obs(
        self,
        qpos: np.ndarray,
        qvel: np.ndarray,
        actions: np.ndarray | None = None,
    ) -> np.ndarray:
        quat = qpos[:, 3:7]
        lin_vel_raw = world_to_body_vec(quat, qvel[:, 0:3])
        ang_vel_raw = qvel[:, 3:6]
        grav_w = np.broadcast_to(np.array([0.0, 0.0, -1.0], dtype=np.float32), (self.n_envs, 3))
        proj_grav = world_to_body_vec(quat, grav_w)
        self.last_lin_vel_b = lin_vel_raw.astype(np.float32)
        self.last_ang_vel_b = ang_vel_raw.astype(np.float32)
        self.last_proj_grav = proj_grav.astype(np.float32)
        if self.cfg.domain_rand:
            # Realistic hardware sensor corruption: no Vicon lin_vel, noisy IMU & quantized servo feedback
            lv_obs = lin_vel_raw * self.dr_vel_scale[:, None] + self.dr_vel_bias + self.rng.normal(0.0, 0.030, size=(self.n_envs, 3)).astype(np.float32)
            av_obs = ang_vel_raw + self.dr_gyro_bias + self.rng.normal(0.0, 0.06, size=(self.n_envs, 3)).astype(np.float32)
            gv_obs = proj_grav + self.dr_grav_bias + self.rng.normal(0.0, 0.012, size=(self.n_envs, 3)).astype(np.float32)
            q_obs = qpos[:, 7:19] + self.dr_q_offset + self.rng.normal(0.0, 0.012, size=(self.n_envs, 12)).astype(np.float32)
            qd_obs = qvel[:, 6:18] + self.rng.normal(0.0, 0.25, size=(self.n_envs, 12)).astype(np.float32)
        else:
            lv_obs, av_obs, gv_obs = lin_vel_raw, ang_vel_raw, proj_grav
            q_obs, qd_obs = qpos[:, 7:19], qvel[:, 6:18]
        lin_vel_b = lv_obs * 2.0
        ang_vel_b = av_obs * 0.25
        proj_grav_obs = gv_obs
        cmd_scaled = self.commands * np.array([3.5, 5.0, 2.0], dtype=np.float32)

        cmd_mag = np.linalg.norm(self.commands[:, :2], axis=1) + 0.35 * np.abs(self.commands[:, 2])
        is_standing_pose = (self.standup_progress >= 0.99) & (~self.rest_target)
        is_recovering = (self.recover_timer > 8) & (self.climb_mode <= 0.5) & is_standing_pose
        is_active = (((cmd_mag > 0.03) & is_standing_pose) | is_recovering).astype(np.float32)
        phase_feats = np.column_stack([
            np.sin(self.gait_phase) * is_active,
            np.cos(self.gait_phase) * is_active,
        ]).astype(np.float32)

        q_rel = (q_obs - Q_HOME) * 2.0
        q_vel = qd_obs * 0.15
        prev_act = self.prev_actions if actions is None else actions
        climb_col = self.climb_mode[:, None]
        return np.concatenate(
            [lin_vel_b, ang_vel_b, proj_grav_obs, cmd_scaled, phase_feats, q_rel, q_vel, prev_act, climb_col],
            axis=1,
        ).astype(np.float32)

    def step_rewards_and_dones(
        self,
        qpos: np.ndarray,
        qvel: np.ndarray,
        actuator_force: np.ndarray,
        foot_contact: np.ndarray,
        torso_contact: np.ndarray,
        foot_pos: np.ndarray,
        actions: np.ndarray,
        foot_radii_override: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray, list[dict[str, Any]], np.ndarray]:
        self.step_count += 1
        quat = qpos[:, 3:7]
        lin_vel_b = world_to_body_vec(quat, qvel[:, 0:3])
        ang_vel_b = qvel[:, 3:6]
        grav_w = np.broadcast_to(np.array([0.0, 0.0, -1.0], dtype=np.float32), (self.n_envs, 3))
        proj_grav = world_to_body_vec(quat, grav_w)

        pitch_sq = proj_grav[:, 0] ** 2
        roll_sq = proj_grav[:, 1] ** 2
        tilt_sq = pitch_sq + roll_sq

        cmd_mag, is_moving, is_walk4, _ = self._gait_mode()
        is_climb = self.climb_mode > 0.5
        is_standing_pose = (self.standup_progress >= 0.99) & (~self.rest_target)
        eff_cmd = np.where(is_standing_pose[:, None], self.commands, 0.0)
        vy_err_abs = np.abs(lin_vel_b[:, 1] - eff_cmd[:, 1])

        init_stand_hit = (self.recover_timer == 0) & (self.recover_cooldown == 0) & (~is_moving) & (
            (vy_err_abs > 0.055) | (tilt_sq > 0.012) | (np.abs(ang_vel_b[:, 0]) > 0.45)
        )
        heavy_hit = np.where(
            is_moving,
            ((vy_err_abs > 0.22) & (tilt_sq > 0.015)) | (tilt_sq > 0.045),
            (vy_err_abs > 0.22) | (tilt_sq > 0.032) | (np.abs(ang_vel_b[:, 0]) > 1.65),
        )
        trigger_rec = (~is_climb) & is_standing_pose & (init_stand_hit | heavy_hit)
        prev_rec = self.recover_timer.copy()
        self.recover_timer = np.where(trigger_rec, 32, np.maximum(0, self.recover_timer - 1)).astype(np.int32)
        just_finished = (prev_rec > 0) & (self.recover_timer == 0)
        self.recover_cooldown = np.where(just_finished, 20, np.maximum(0, self.recover_cooldown - 1)).astype(np.int32)
        is_stepping_rec = (self.recover_timer > 8) & (~is_climb) & is_standing_pose & (~is_moving)
        is_recovering = (self.recover_timer > 0) & (~is_climb) & is_standing_pose & ((~is_moving) | (tilt_sq > 0.015))
        disturbed = is_recovering | ((~is_climb) & (((vy_err_abs > 0.14) & (tilt_sq > 0.015)) | (tilt_sq > 0.025)))
        is_standing = (~is_moving) & (~is_recovering) & (~disturbed)

        # Advance gait clock (active during moving commands AND stepping phase of push recovery)
        freq_hz = self._gait_freq_hz(cmd_mag, is_moving, is_walk4, is_climb, is_stepping_rec)
        gait_active = is_moving | is_stepping_rec
        self.gait_phase = (self.gait_phase + 2.0 * np.pi * freq_hz * self.cfg.control_dt) % (2.0 * np.pi)
        self.gait_phase = np.where(gait_active, self.gait_phase, 0.0).astype(np.float32)

        # Terrain-relative heights for base and 4 feet
        if self.terrain.empty:
            gz_base = np.zeros(self.n_envs, dtype=np.float32)
            gz_feet = np.zeros((self.n_envs, 4), dtype=np.float32)
        else:
            gz_base = self.terrain.height_at(qpos[:, 0:2])
            gz_feet = self.terrain.height_at(foot_pos[:, :, 0:2])

        rel_base_z = qpos[:, 2] - gz_base
        radii = foot_radii_override if foot_radii_override is not None else self.foot_radii[None, :]
        rel_foot_clear = foot_pos[:, :, 2] - gz_feet - radii

        # 1. Velocity tracking
        vx_err_sq = (lin_vel_b[:, 0] - eff_cmd[:, 0]) ** 2
        vy_err_sq = (lin_vel_b[:, 1] - eff_cmd[:, 1]) ** 2
        vy_weight = np.where(is_recovering & (~is_moving), 0.04, np.where((~is_moving) & disturbed, 0.15, 1.0))
        vel_err_sq = vx_err_sq + vy_weight * vy_err_sq
        r_lin_vel = 3.5 * np.exp(-vel_err_sq / 0.020) - 5.5 * np.sqrt(vel_err_sq + 1e-6)
        yaw_err_sq = (ang_vel_b[:, 2] - eff_cmd[:, 2]) ** 2
        r_ang_vel = 1.6 * np.exp(-yaw_err_sq / 0.04) - 0.8 * np.sqrt(yaw_err_sq + 1e-6)

        # 2. Posture & terrain-relative height (crouch shock absorption during active push recovery)
        w_su = self._standup_weight()
        rec_w = np.clip(self.recover_timer / 10.0, 0.0, 1.0).astype(np.float32)
        rec_crouch = np.where(is_recovering & (~is_moving), 0.024 * rec_w, 0.0)
        target_z = (1.0 - w_su) * self.rest_z + w_su * (self.cfg.stand_height_target - rec_crouch)
        r_orient_flat = np.where(disturbed, -11.0, -18.0) * tilt_sq - np.where(disturbed, 0.0, 4.0) * np.sqrt(tilt_sq + 1e-4)
        # In climb mode, keep roll strictly flat while allowing natural uphill/downhill pitch along stairs/ramps
        r_orient_climb = -18.0 * roll_sq - 4.0 * np.abs(proj_grav[:, 1]) - 3.5 * pitch_sq
        r_orient = np.where(is_climb, r_orient_climb, r_orient_flat)
        r_height = -28.0 * (rel_base_z - target_z) ** 2
        r_vz = np.where(is_climb, -0.8, np.where(is_recovering, -0.6, -2.0)) * (lin_vel_b[:, 2] ** 2)
        r_ang_rp = np.where(disturbed, -0.08, -0.35) * (ang_vel_b[:, 0] ** 2 + ang_vel_b[:, 1] ** 2)

        # 3. Pose & smoothness regularization (keep standing calm, symmetric & low-current)
        target_q = (1.0 - w_su[:, None]) * Q_REST[None, :] + w_su[:, None] * Q_HOME[None, :]
        q_err_sq = np.sum((qpos[:, 7:19] - target_q) ** 2, axis=1)
        r_pose = np.where(is_standing, -2.8 * q_err_sq, -0.015 * q_err_sq)
        r_res = np.where(disturbed, -0.005, np.where(is_standing, -0.35, np.where(is_climb, -0.03, -0.06))) * np.sum(actions ** 2, axis=1)
        r_act_rate = -0.042 * np.sum((actions - self.prev_actions) ** 2, axis=1)
        r_torque = np.where(is_standing, -0.012, -0.0015) * np.sum(actuator_force ** 2, axis=1)
        qvel_j_sq = np.sum(qvel[:, 6:18] ** 2, axis=1)
        r_qvel = np.where(is_standing, -0.06 * qvel_j_sq, -0.0004 * qvel_j_sq)

        # Anti-slip stance paw grip penalty (prevents foot dragging/scuffing on stand, walk4 & turns)
        planted_both = foot_contact & self.prev_foot_contact & self.foot_pos_valid[:, None]
        foot_vxy = np.linalg.norm((foot_pos[:, :, :2] - self.prev_foot_pos) / self.cfg.control_dt, axis=2)
        self.last_foot_slip = np.where(planted_both, foot_vxy, 0.0).astype(np.float32)
        self.prev_foot_pos = foot_pos[:, :, :2].copy()
        self.foot_pos_valid[:] = True
        slip_sq = np.minimum(self.last_foot_slip ** 2, 0.35)
        r_slip = np.where(is_standing, -3.5, np.where(is_climb, -0.45, -0.80)) * np.sum(slip_sq, axis=1)

        # 4. Crisp 4-paw terrain-relative clearance & active sidestep recovery
        max_clr = np.where(is_climb, 0.048, 0.032)[:, None]
        first_contact = (~self.prev_foot_contact) & foot_contact
        swing_reward = np.sum(np.clip(self.foot_air_time - 0.04, 0.0, 0.22) * first_contact, axis=1)
        swing_clear = np.sum(np.clip(rel_foot_clear, 0.0, max_clr) * (~foot_contact), axis=1)
        hind_clear = np.sum(np.clip(rel_foot_clear[:, 2:4], 0.0, max_clr) * (~foot_contact[:, 2:4]), axis=1)
        trot_pair = (
            (foot_contact[:, 0] == foot_contact[:, 3])
            & (foot_contact[:, 1] == foot_contact[:, 2])
            & (foot_contact[:, 0] != foot_contact[:, 1])
        ).astype(np.float32)
        three_foot_support = (np.sum(foot_contact, axis=1) == 3).astype(np.float32)

        airborne_count = np.sum(~foot_contact, axis=1).astype(np.float32)
        all_planted = np.all(foot_contact, axis=1).astype(np.float32)
        walk4_two_air = np.maximum(0.0, airborne_count - 1.0)
        r_gait = np.where(
            is_walk4,
            1.8 * swing_reward + 2.4 * swing_clear + 2.2 * hind_clear + 0.90 * three_foot_support + 0.35 * all_planted - 1.35 * walk4_two_air,
            np.where(
                is_moving,
                1.8 * swing_reward + 3.5 * swing_clear + 2.0 * hind_clear + 0.55 * trot_pair,
                np.where(
                    is_stepping_rec,
                    1.6 * swing_reward + 2.8 * swing_clear + np.where(tilt_sq > 0.03, 0.0, 0.45) * trot_pair,
                    np.where(disturbed, 0.0, 1.20 * all_planted - 2.00 * airborne_count),
                ),
            ),
        )

        self.foot_air_time = np.where(foot_contact, 0.0, self.foot_air_time + self.cfg.control_dt)
        self.prev_foot_contact = foot_contact.copy()
        self.prev_actions = actions.copy()

        r_alive = np.full(self.n_envs, 0.15, dtype=np.float32)
        rewards = (
            r_alive + r_lin_vel + r_ang_vel + r_orient + r_height
            + r_vz + r_ang_rp + r_pose + r_res + r_act_rate + r_torque + r_qvel + r_slip + r_gait
        ).astype(np.float32)

        bad_state = (
            np.isnan(qpos).any(axis=1)
            | np.isnan(qvel).any(axis=1)
            | (rel_base_z < self.cfg.min_base_height)
            | (proj_grav[:, 2] > -np.cos(self.cfg.max_tilt_rad))
            | torso_contact
        )
        timeouts = self.step_count >= self.max_steps
        dones = bad_state | timeouts
        rewards = np.where(bad_state, rewards - 8.0, rewards) * 0.15

        resample_mask = (~dones) & ((self.step_count % self.cmd_resample_steps) == 0)
        if np.any(resample_mask):
            self.commands[resample_mask] = sample_commands(
                self.rng, int(resample_mask.sum()), climb_mask=is_climb[resample_mask]
            )

        self.push_cooldown = np.maximum(0, self.push_cooldown - 1)
        infos: list[dict[str, Any]] = [{} for _ in range(self.n_envs)]
        for idx in np.flatnonzero(timeouts & (~bad_state)):
            infos[idx]["TimeLimit.truncated"] = True
        return rewards, dones, infos, bad_state

    def next_push_force_world(self, quat: np.ndarray) -> np.ndarray:
        """Update push state and return (n_envs, 3) external world force (pushes + DR load wrench)."""
        forces_w = np.zeros((self.n_envs, 3), dtype=np.float32)
        if self.cfg.enable_pushes:
            self.push_timer -= 1
            trigger = (self.push_timer <= 0) & (self.push_active_steps <= 0) & (self.push_cooldown <= 0)
            cnt = int(trigger.sum())
            if cnt > 0:
                signs = self.rng.choice([-1.0, 1.0], size=cnt).astype(np.float32)
                cmd_m = np.linalg.norm(self.commands[trigger, :2], axis=1) + 0.35 * np.abs(self.commands[trigger, 2])
                is_stand_t = cmd_m <= 0.03
                mags_walk = self.rng.uniform(4.5, 7.2, size=cnt).astype(np.float32)
                mags_stand = self.rng.uniform(self.cfg.push_force_min_n, self.cfg.push_force_max_n, size=cnt).astype(np.float32)
                self.push_force_body_y[trigger] = signs * np.where(is_stand_t, mags_stand, mags_walk)
                dur_stand = max(1, int(round(self.cfg.push_duration_s / self.cfg.control_dt)))
                dur_walk = max(1, int(round(0.20 / self.cfg.control_dt)))
                self.push_active_steps[trigger] = np.where(is_stand_t, dur_stand, dur_walk)
                self.push_cooldown[trigger] = int(round(1.6 / self.cfg.control_dt))
                self._schedule_push(trigger)

            active = self.push_active_steps > 0
            if np.any(active):
                f_body = np.zeros((int(active.sum()), 3), dtype=np.float32)
                f_body[:, 1] = self.push_force_body_y[active]
                forces_w[active] = body_to_world_vec(quat[active], f_body)
                self.push_active_steps[active] -= 1
        if self.cfg.domain_rand:
            forces_w += body_to_world_vec(quat, self.dr_wrench_b)
        return forces_w


class WarpQuadrupedEnv(VecEnv):
    """SB3-compatible VecEnv running parallel MuJoCo worlds on GPU across Flat, Stairs, Uneven & Ramps."""

    def __init__(self, n_envs: int = 1536, cfg: TaskConfig | None = None, seed: int = 42, terrain: bool = True):
        import mujoco_warp as mjw
        import warp as wp

        self.mjw = mjw
        self.wp = wp
        wp.init()

        self.cfg = cfg or TaskConfig()
        self.use_terrain = bool(terrain and TERRAIN_MODEL_PATH.exists())
        xml_path = TERRAIN_MODEL_PATH if self.use_terrain else MODEL_PATH
        t_boxes = training_terrain_boxes() if self.use_terrain else []

        self.mj_model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.logic = SharedLogic(self.mj_model, n_envs=n_envs, cfg=self.cfg, seed=seed, terrain_boxes=t_boxes)

        self.mw = mjw.put_model(self.mj_model)
        self.dw = mjw.make_data(self.mj_model, nworld=n_envs)

        obs_space = spaces.Box(low=-np.inf, high=np.inf, shape=(OBS_DIM,), dtype=np.float32)
        act_space = spaces.Box(low=-1.0, high=1.0, shape=(12,), dtype=np.float32)
        super().__init__(num_envs=n_envs, observation_space=obs_space, action_space=act_space)
        self._actions = np.zeros((n_envs, 12), dtype=np.float32)

    def _reset_worlds(self, mask: np.ndarray) -> None:
        if not np.any(mask):
            return
        cnt = int(mask.sum())
        idxs = np.flatnonzero(mask)
        rest_mask = np.zeros(self.num_envs, dtype=bool)
        climb_mask = np.zeros(self.num_envs, dtype=bool)
        spawn_xy = np.zeros((cnt, 2), dtype=np.float32)
        spawn_yaw = np.zeros(cnt, dtype=np.float32)
        protect_push = np.zeros(cnt, dtype=bool)

        if self.use_terrain:
            zones = self.logic.rng.random(cnt)
            # 60% flat (prevents forgetting stand_fc & speed accuracy), 18% stairs, 12% uneven, 10% ramp
            z_flat = zones < 0.60
            z_stairs = (zones >= 0.60) & (zones < 0.78)
            z_uneven = (zones >= 0.78) & (zones < 0.90)
            z_ramp = zones >= 0.90

            if np.any(z_flat):
                nf = int(z_flat.sum())
                spawn_xy[z_flat, 0] = self.logic.rng.uniform(-0.2, 0.2, size=nf)
                spawn_xy[z_flat, 1] = self.logic.rng.uniform(-0.2, 0.2, size=nf)
                is_r = self.logic.rng.random(nf) < 0.15
                rest_mask[idxs[z_flat][is_r]] = True
                climb_mask[idxs[z_flat][(~is_r) & (self.logic.rng.random(nf) < 0.15)]] = True
            if np.any(z_stairs):
                ns = int(z_stairs.sum())
                spawn_xy[z_stairs, 0] = self.logic.rng.uniform(0.0, 0.30, size=ns)
                spawn_xy[z_stairs, 1] = 3.5 + self.logic.rng.uniform(-0.20, 0.20, size=ns)
                spawn_yaw[z_stairs] = self.logic.rng.uniform(-0.07, 0.07, size=ns)
                climb_mask[idxs[z_stairs]] = True
                protect_push[z_stairs] = True
            if np.any(z_uneven):
                nu = int(z_uneven.sum())
                spawn_xy[z_uneven, 0] = self.logic.rng.uniform(0.0, 0.30, size=nu)
                spawn_xy[z_uneven, 1] = -3.5 + self.logic.rng.uniform(-0.12, 0.12, size=nu)
                spawn_yaw[z_uneven] = self.logic.rng.uniform(-0.07, 0.07, size=nu)
                climb_mask[idxs[z_uneven]] = True
            if np.any(z_ramp):
                nr = int(z_ramp.sum())
                spawn_xy[z_ramp, 0] = self.logic.rng.uniform(0.0, 0.30, size=nr)
                spawn_xy[z_ramp, 1] = 7.0 + self.logic.rng.uniform(-0.20, 0.20, size=nr)
                spawn_yaw[z_ramp] = self.logic.rng.uniform(-0.07, 0.07, size=nr)
                climb_mask[idxs[z_ramp]] = True
                protect_push[z_ramp] = True
        else:
            rest_mask[mask] = self.logic.rng.random(cnt) < 0.15

        self.logic.reset_state(mask, rest_mask=rest_mask, climb_mask=climb_mask)
        if np.any(protect_push):
            self.logic.push_cooldown[idxs[protect_push]] = 999999

        mask_wp = self.wp.array(mask, dtype=bool)
        self.mjw.reset_data(self.mw, self.dw, reset=mask_wp)

        qpos = self.dw.qpos.numpy()
        qvel = self.dw.qvel.numpy()
        ctrl = self.dw.ctrl.numpy()
        home_m = mask & (~rest_mask)
        rest_m = mask & rest_mask
        if np.any(home_m):
            hc = int(home_m.sum())
            qpos[home_m] = self.logic.home_qpos
            qpos[home_m, 2] += self.logic.rng.uniform(0.0, 0.008, size=hc).astype(np.float32)
        if np.any(rest_m):
            rc = int(rest_m.sum())
            qpos[rest_m] = self.logic.rest_qpos
            qpos[rest_m, 2] += self.logic.rng.uniform(0.0, 0.004, size=rc).astype(np.float32)

        gz = self.logic.terrain.height_at(spawn_xy)
        qpos[mask, 0:2] = spawn_xy
        qpos[mask, 2] += gz
        qpos[mask, 3] = np.cos(0.5 * spawn_yaw).astype(np.float32)
        qpos[mask, 4:6] = 0.0
        qpos[mask, 6] = np.sin(0.5 * spawn_yaw).astype(np.float32)

        qpos[mask, 7:19] += self.logic.rng.uniform(-0.04, 0.04, size=(cnt, 12)).astype(np.float32)
        qpos[mask, 7:19] = np.clip(qpos[mask, 7:19], self.logic.ctrl_low, self.logic.ctrl_high)
        qvel[mask] = self.logic.rng.uniform(-0.05, 0.05, size=(cnt, 18)).astype(np.float32)
        ctrl[mask] = self.logic.ctrl_targets[mask]
        self.dw.qpos.assign(qpos)
        self.dw.qvel.assign(qvel)
        self.dw.ctrl.assign(ctrl)

    def _extract_contacts(self) -> tuple[np.ndarray, np.ndarray]:
        nacon = int(self.dw.nacon.numpy()[0])
        foot_contact = np.zeros((self.num_envs, 4), dtype=bool)
        torso_contact = np.zeros(self.num_envs, dtype=bool)
        if nacon == 0:
            return foot_contact, torso_contact
        wids = self.dw.contact.worldid.numpy()[:nacon]
        geoms = self.dw.contact.geom.numpy()[:nacon]
        dists = self.dw.contact.dist.numpy()[:nacon]
        valid = dists < 0.004
        if not np.any(valid):
            return foot_contact, torso_contact
        wids = wids[valid]
        geoms = geoms[valid]
        # Any geom on terrain/floor (contype=1 -> floor_geom_id or obs_* geom, i.e., NOT a robot geom)
        robot_geoms = set(self.logic.foot_geom_ids.tolist()) | self.logic.torso_geom_ids
        is_g0_robot = np.isin(geoms[:, 0], list(robot_geoms))
        is_g1_robot = np.isin(geoms[:, 1], list(robot_geoms))
        robot_g = np.where(is_g0_robot, geoms[:, 0], np.where(is_g1_robot, geoms[:, 1], -1))
        valid_r = robot_g >= 0
        if not np.any(valid_r):
            return foot_contact, torso_contact
        wids = wids[valid_r]
        robot_g = robot_g[valid_r]
        for fi, fgid in enumerate(self.logic.foot_geom_ids):
            hit = robot_g == fgid
            if np.any(hit):
                foot_contact[wids[hit], fi] = True
        for tgid in self.logic.torso_geom_ids:
            hit = robot_g == tgid
            if np.any(hit):
                torso_contact[wids[hit]] = True
        return foot_contact, torso_contact

    def reset(self) -> np.ndarray:
        self._reset_worlds(np.ones(self.num_envs, dtype=bool))
        self.mjw.step(self.mw, self.dw)
        self.wp.synchronize()
        return self.logic.build_obs(self.dw.qpos.numpy(), self.dw.qvel.numpy())

    def step_async(self, actions: np.ndarray) -> None:
        self._actions = np.clip(np.asarray(actions, dtype=np.float32), -1.0, 1.0)
        ctrl = self.logic.compute_ctrl(self._actions)
        self.dw.ctrl.assign(ctrl)
        if self.cfg.enable_pushes or self.cfg.domain_rand:
            qpos = self.dw.qpos.numpy()
            f_w = self.logic.next_push_force_world(qpos[:, 3:7])
            xfrc = np.zeros((self.num_envs, self.mj_model.nbody, 6), dtype=np.float32)
            xfrc[:, self.logic.base_body_id, 0:3] = f_w
            self.dw.xfrc_applied.assign(xfrc)

    def step_wait(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[dict[str, Any]]]:
        for _ in range(self.logic.substeps):
            self.mjw.step(self.mw, self.dw)
        self.wp.synchronize()

        qpos = self.dw.qpos.numpy()
        qvel = self.dw.qvel.numpy()
        forces = self.dw.actuator_force.numpy()
        geom_xpos = self.dw.geom_xpos.numpy()
        foot_pos = geom_xpos[:, self.logic.foot_geom_ids, :]
        foot_contact, torso_contact = self._extract_contacts()

        rewards, dones, infos, _ = self.logic.step_rewards_and_dones(
            qpos, qvel, forces, foot_contact, torso_contact, foot_pos, self._actions
        )

        if np.any(dones):
            term_obs = self.logic.build_obs(qpos, qvel)
            for idx in np.flatnonzero(dones):
                infos[idx]["terminal_observation"] = term_obs[idx]
            self._reset_worlds(dones)
            qpos = self.dw.qpos.numpy()
            qvel = self.dw.qvel.numpy()

        return self.logic.build_obs(qpos, qvel), rewards, dones, infos

    def close(self) -> None:
        pass

    def env_is_wrapped(self, wrapper_class, indices=None):
        return [False] * self.num_envs

    def env_method(self, method_name, *method_args, indices=None, **method_kwargs):
        return [None] * self.num_envs

    def get_attr(self, attr_name, indices=None):
        count = self.num_envs if indices is None else len(indices)
        if attr_name == "render_mode":
            return [None] * count
        return [getattr(self, attr_name, None)] * count

    def set_attr(self, attr_name, value, indices=None):
        pass


class CpuQuadrupedEnv(gym.Env):
    """Single-robot CPU MuJoCo environment for exact evaluation on flat ground or terrain."""

    def __init__(
        self,
        cfg: TaskConfig | None = None,
        seed: int = 0,
        model_path: Path | None = None,
        terrain_boxes: list[TerrainBox] | None = None,
    ):
        super().__init__()
        self.cfg = cfg or TaskConfig()
        path = model_path or MODEL_PATH
        if terrain_boxes is None and path == TERRAIN_MODEL_PATH:
            terrain_boxes = training_terrain_boxes()
        self.mj_model = mujoco.MjModel.from_xml_path(str(path))
        self.mj_data = mujoco.MjData(self.mj_model)
        self.logic = SharedLogic(self.mj_model, n_envs=1, cfg=self.cfg, seed=seed, terrain_boxes=terrain_boxes)
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(OBS_DIM,), dtype=np.float32)
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(12,), dtype=np.float32)

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        if seed is not None:
            self.logic.rng = np.random.default_rng(seed)
        mujoco.mj_resetDataKeyframe(self.mj_model, self.mj_data, 0)
        rest = bool(options.get("rest", False)) if options else False
        climb = bool(options.get("climb", False)) if options else False
        self.logic.reset_state(
            np.ones(1, dtype=bool),
            rest_mask=np.array([rest], dtype=bool),
            climb_mask=np.array([climb], dtype=bool),
        )
        if rest:
            self.mj_data.qpos[:] = self.logic.rest_qpos
        if options and "pos_xy" in options:
            xy = np.asarray(options["pos_xy"], dtype=np.float32)
            self.mj_data.qpos[0:2] = xy
            self.mj_data.qpos[2] += float(self.logic.terrain.height_at(xy[None, :])[0])
        if options and "command" in options:
            self.logic.commands[0] = np.asarray(options["command"], dtype=np.float32)
        self.mj_data.ctrl[:] = self.logic.ctrl_targets[0]
        if options and abs(float(options.get("roll_deg", 0.0))) > 1e-3:
            rad = np.radians(float(options["roll_deg"]))
            self.mj_data.qpos[2] = 0.11 + float(self.logic.terrain.height_at(self.mj_data.qpos[0:2][None, :])[0])
            self.mj_data.qpos[3:7] = [np.cos(0.5 * rad), np.sin(0.5 * rad), 0.0, 0.0]
            self.mj_data.qvel[:] = 0.0
            for _ in range(30):
                for _ in range(self.logic.substeps):
                    mujoco.mj_step(self.mj_model, self.mj_data)
        mujoco.mj_forward(self.mj_model, self.mj_data)
        obs = self.logic.build_obs(
            self.mj_data.qpos[None, :].astype(np.float32),
            self.mj_data.qvel[None, :].astype(np.float32),
        )[0]
        return obs, {}

    def step(self, action: np.ndarray, ctrl_override: np.ndarray | None = None):
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)[None, :]
        ctrl = self.logic.compute_ctrl(act)[0] if ctrl_override is None else np.asarray(ctrl_override, dtype=np.float32)
        self.mj_data.ctrl[:] = ctrl
        if self.cfg.enable_pushes or self.cfg.domain_rand:
            f_w = self.logic.next_push_force_world(self.mj_data.qpos[3:7][None, :].astype(np.float32))[0]
            self.mj_data.xfrc_applied[self.logic.base_body_id, 0:3] = f_w
        for _ in range(self.logic.substeps):
            mujoco.mj_step(self.mj_model, self.mj_data)

        qpos = self.mj_data.qpos[None, :].astype(np.float32)
        qvel = self.mj_data.qvel[None, :].astype(np.float32)
        forces = self.mj_data.actuator_force[None, :].astype(np.float32)
        foot_pos = self.mj_data.geom_xpos[self.logic.foot_geom_ids][None, :, :].astype(np.float32)

        foot_contact = np.zeros((1, 4), dtype=bool)
        torso_contact = np.zeros(1, dtype=bool)
        foot_set = {int(g): fi for fi, g in enumerate(self.logic.foot_geom_ids)}
        for ci in range(self.mj_data.ncon):
            c = self.mj_data.contact[ci]
            if c.dist >= 0.004:
                continue
            for g in (c.geom1, c.geom2):
                if g in foot_set:
                    foot_contact[0, foot_set[g]] = True
                elif g in self.logic.torso_geom_ids:
                    torso_contact[0] = True

        rewards, dones, infos, bad_state = self.logic.step_rewards_and_dones(
            qpos, qvel, forces, foot_contact, torso_contact, foot_pos, act
        )
        obs = self.logic.build_obs(qpos, qvel)[0]
        terminated = bool(bad_state[0])
        truncated = bool(dones[0] and not terminated)
        return obs, float(rewards[0]), terminated, truncated, infos[0]


class MultiRobotArenaEnv:
    """Simultaneous 15-robot turning & multi-terrain arena environment on CPU MuJoCo."""

    def __init__(self, cfg: TaskConfig | None = None, seed: int = 7):
        self.specs = ARENA_ROBOTS
        self.n_robots = len(self.specs)
        self.cfg = cfg or TaskConfig(episode_seconds=9999.0, command_resample_s=9999.0, enable_pushes=False)
        self.mj_model = mujoco.MjModel.from_xml_path(str(ARENA_MODEL_PATH))
        self.mj_data = mujoco.MjData(self.mj_model)
        prefixes = [s.prefix for s in self.specs]
        self.logic = SharedLogic(
            self.mj_model,
            n_envs=self.n_robots,
            cfg=self.cfg,
            seed=seed,
            terrain_boxes=arena_terrain_boxes(),
            prefixes=prefixes,
        )
        mujoco.mj_resetDataKeyframe(self.mj_model, self.mj_data, 0)
        mujoco.mj_forward(self.mj_model, self.mj_data)

    def _gather_qpos_qvel(self) -> tuple[np.ndarray, np.ndarray]:
        qpos = self.mj_data.qpos.reshape(self.n_robots, 19).astype(np.float32)
        qvel = self.mj_data.qvel.reshape(self.n_robots, 18).astype(np.float32)
        return qpos, qvel

    def get_obs(self) -> np.ndarray:
        qpos, qvel = self._gather_qpos_qvel()
        return self.logic.build_obs(qpos, qvel)

    def reset_all(
        self,
        rest_flags: list[bool] | None = None,
        climb_flags: list[bool] | None = None,
        commands: list[list[float]] | None = None,
    ) -> np.ndarray:
        mujoco.mj_resetDataKeyframe(self.mj_model, self.mj_data, 0)
        for i in range(self.n_robots):
            self.reset_robot(
                i,
                rest=bool(rest_flags[i]) if rest_flags else False,
                climb=bool(climb_flags[i]) if climb_flags else False,
                cmd=commands[i] if commands else None,
            )
        mujoco.mj_forward(self.mj_model, self.mj_data)
        return self.get_obs()

    def reset_robot(
        self,
        idx: int,
        *,
        rest: bool = False,
        climb: bool = False,
        cmd: list[float] | None = None,
        x0: float | None = None,
        y0: float | None = None,
        yaw: float = 0.0,
        roll_deg: float = 0.0,
    ) -> None:
        spec = self.specs[idx]
        mask = np.zeros(self.n_robots, dtype=bool)
        mask[idx] = True
        self.logic.reset_state(
            mask,
            rest_mask=np.array([i == idx and rest for i in range(self.n_robots)], dtype=bool),
            climb_mask=np.array([i == idx and climb for i in range(self.n_robots)], dtype=bool),
        )
        qs, qe = 19 * idx, 19 * (idx + 1)
        vs, ve = 18 * idx, 18 * (idx + 1)
        cs, ce = 12 * idx, 12 * (idx + 1)
        base_q = self.logic.rest_qpos.copy() if rest else self.logic.home_qpos.copy()
        base_q[0] = float(spec.x0 if x0 is None else x0)
        base_q[1] = float(spec.y0 if y0 is None else y0)
        gz = float(self.logic.terrain.height_at(base_q[0:2][None, :])[0])
        base_q[2] += gz
        if abs(roll_deg) > 1e-3:
            rad = np.radians(roll_deg)
            base_q[2] = 0.11 + gz
            base_q[3:7] = [float(np.cos(0.5 * rad)), float(np.sin(0.5 * rad)), 0.0, 0.0]
        else:
            base_q[3] = float(np.cos(0.5 * yaw))
            base_q[4:6] = 0.0
            base_q[6] = float(np.sin(0.5 * yaw))
        self.mj_data.qpos[qs:qe] = base_q
        self.mj_data.qvel[vs:ve] = 0.0
        self.mj_data.ctrl[cs:ce] = self.logic.ctrl_targets[idx]
        self.mj_data.xfrc_applied[self.logic.base_body_ids[idx], :] = 0.0
        if cmd is not None:
            self.logic.commands[idx] = np.asarray(cmd, dtype=np.float32)

    def apply_push(self, idx: int, push_fy: float) -> None:
        if abs(push_fy) < 1e-6:
            self.mj_data.xfrc_applied[self.logic.base_body_ids[idx], 0:3] = 0.0
        else:
            qs = 19 * idx
            quat = self.mj_data.qpos[qs + 3 : qs + 7][None, :].astype(np.float32)
            self.mj_data.xfrc_applied[self.logic.base_body_ids[idx], 0:3] = body_to_world_vec(
                quat, np.array([[0.0, push_fy, 0.0]], dtype=np.float32)
            )[0]

    def step(
        self,
        actions: np.ndarray,
        fall_ticks: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        act = np.clip(np.asarray(actions, dtype=np.float32), -1.0, 1.0)
        prev_targets = self.logic.ctrl_targets.copy() if (fall_ticks is not None and np.any(fall_ticks > 0)) else None
        ctrl = self.logic.compute_ctrl(act)
        if prev_targets is not None:
            q_pre, _ = self._gather_qpos_qvel()
            for ri in np.flatnonzero(fall_ticks > 0):
                self.logic.ctrl_targets[ri] = prev_targets[ri]
                ctrl[ri] = self.logic.compute_getup_ctrl(int(ri), q_pre[ri], int(fall_ticks[ri]))
        self.mj_data.ctrl[:] = ctrl.ravel()
        for _ in range(self.logic.substeps):
            mujoco.mj_step(self.mj_model, self.mj_data)

        qpos, qvel = self._gather_qpos_qvel()
        forces = self.mj_data.actuator_force.reshape(self.n_robots, 12).astype(np.float32)
        foot_pos = self.mj_data.geom_xpos[self.logic.foot_geom_ids_mat].astype(np.float32)

        foot_contact = np.zeros((self.n_robots, 4), dtype=bool)
        torso_contact = np.zeros(self.n_robots, dtype=bool)
        foot_lookup: dict[int, tuple[int, int]] = {}
        torso_lookup: dict[int, int] = {}
        for ri in range(self.n_robots):
            for fi, gid in enumerate(self.logic.foot_geom_ids_mat[ri]):
                foot_lookup[int(gid)] = (ri, fi)
            for gid in self.logic.torso_geom_sets[ri]:
                torso_lookup[int(gid)] = ri

        for ci in range(self.mj_data.ncon):
            c = self.mj_data.contact[ci]
            if c.dist >= 0.004:
                continue
            for g in (int(c.geom1), int(c.geom2)):
                if g in foot_lookup:
                    ri, fi = foot_lookup[g]
                    foot_contact[ri, fi] = True
                elif g in torso_lookup:
                    torso_contact[torso_lookup[g]] = True

        rewards, _, _, bad_state = self.logic.step_rewards_and_dones(
            qpos, qvel, forces, foot_contact, torso_contact, foot_pos, act,
            foot_radii_override=self.logic.foot_radii_mat,
        )
        obs = self.logic.build_obs(qpos, qvel)
        return obs, rewards, bad_state, foot_contact
