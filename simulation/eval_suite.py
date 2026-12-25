#!/usr/bin/env python3
"""Comprehensive 16-scenario verification suite for quadruped_v12 checkpoints."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np
from stable_baselines3 import PPO
import torch

from env_v12 import (
    MODEL_PATH,
    TERRAIN_MODEL_PATH,
    CpuQuadrupedEnv,
    TaskConfig,
    body_to_world_vec,
    world_to_body_vec,
)

torch.set_num_threads(1)


def run_episode(
    model: PPO,
    cmd: list[float],
    seconds: float = 6.0,
    push_times: tuple[float, ...] = (),
    push_fy: float = 0.0,
    push_dur_s: float = 0.20,
    transitions: list[tuple[float, list[float]]] | None = None,
    rest: bool = False,
    climb: bool = False,
    pos_xy: list[float] | None = None,
    model_path: Path = MODEL_PATH,
    seed: int = 42,
    mu: float = 0.95,
    lag_steps: int = 0,
    blind_vx: bool = False,
    noise: float = 0.0,
) -> dict:
    env = CpuQuadrupedEnv(
        TaskConfig(episode_seconds=seconds, command_resample_s=999.0, enable_pushes=False),
        seed=seed,
        model_path=model_path,
    )
    if abs(mu - 0.95) > 1e-4:
        env.mj_model.geom_friction[:, 0] = mu
    opts: dict = {"command": cmd, "rest": rest, "climb": climb}
    if pos_xy is not None:
        opts["pos_xy"] = pos_xy
    obs, _ = env.reset(seed=seed, options=opts)
    start_x = float(env.mj_data.qpos[0])
    start_y = float(env.mj_data.qpos[1])
    n_steps = int(round(seconds / env.cfg.control_dt))
    p_steps = max(1, int(round(push_dur_s / env.cfg.control_dt)))
    pw = [(int(round(t / env.cfg.control_dt)), 1.0 if i % 2 == 0 else -1.0) for i, t in enumerate(push_times)]

    vxs, vys, wzs, tilts, zs, lat_disps, fcs, taus, slips = [], [], [], [], [], [], [], [], []
    fc_per_leg = np.zeros(4, dtype=np.float32)
    qd_max = 0.0
    clears_m = np.zeros((n_steps, 4), dtype=np.float32)
    max_q_ratio = 0.0
    q_lim = np.maximum(np.abs(env.logic.ctrl_low), np.abs(env.logic.ctrl_high))
    act_q = [np.zeros(12, dtype=np.float32)] * max(0, int(lag_steps))
    rng = np.random.default_rng(seed)

    fell = False
    for s in range(n_steps):
        if transitions:
            t_cur = s * env.cfg.control_dt
            for t_trig, c_new in transitions:
                if abs(t_cur - t_trig) < 1e-6:
                    env.logic.commands[0] = np.array(c_new, dtype=np.float32)

        fy = 0.0
        for st, sg in pw:
            if st <= s < st + p_steps:
                fy = sg * push_fy
        if fy != 0.0:
            env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = body_to_world_vec(
                env.mj_data.qpos[3:7][None, :].astype(np.float32),
                np.array([[0.0, fy, 0.0]], dtype=np.float32),
            )[0]
        else:
            env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = 0.0

        obs_in = obs.copy()
        if blind_vx:
            obs_in[0:3] = 0.0
        if noise > 0.0:
            obs_in[3:6] += rng.normal(0.0, noise * 0.15, 3).astype(np.float32)
            obs_in[6:9] += rng.normal(0.0, noise * 0.02, 3).astype(np.float32)
            obs_in[14:26] += rng.normal(0.0, noise * 0.03, 12).astype(np.float32)
            obs_in[26:38] += rng.normal(0.0, noise * 0.15, 12).astype(np.float32)
        act, _ = model.predict(obs_in, deterministic=True)
        act_q.append(act)
        obs, _, term, _, _ = env.step(act_q.pop(0))

        qpos, qvel = env.mj_data.qpos, env.mj_data.qvel
        vb = world_to_body_vec(qpos[3:7][None, :], qvel[0:3][None, :])[0]
        gb = world_to_body_vec(qpos[3:7][None, :], np.array([[0.0, 0.0, -1.0]]))[0]
        tilt = float(np.degrees(np.arccos(np.clip(-gb[2], -1.0, 1.0))))
        foot_set = {int(g): fi for fi, g in enumerate(env.logic.foot_geom_ids)}
        touching = np.zeros(4, dtype=bool)
        for ci in range(env.mj_data.ncon):
            c = env.mj_data.contact[ci]
            if c.dist < 0.004:
                if c.geom1 in foot_set:
                    touching[foot_set[c.geom1]] = True
                if c.geom2 in foot_set:
                    touching[foot_set[c.geom2]] = True
        fc_per_leg += touching.astype(np.float32)
        fc = int(np.sum(touching))
        if np.any(touching) and np.any(env.logic.last_foot_slip[0] > 0.0):
            slips.append(float(np.mean(env.logic.last_foot_slip[0, touching])))
        qd_max = max(qd_max, float(np.max(np.abs(qvel[6:18]))))
        max_q_ratio = max(max_q_ratio, float(np.max(np.abs(qpos[7:19]) / q_lim)))
        fp = env.mj_data.geom_xpos[env.logic.foot_geom_ids]
        gz_f = env.logic.terrain.height_at(fp[:, 0:2])
        clears_m[s] = fp[:, 2] - gz_f - env.logic.foot_radii
        vxs.append(float(vb[0]))
        vys.append(float(vb[1]))
        wzs.append(float(qvel[5]))
        tilts.append(tilt)
        zs.append(float(qpos[2]))
        lat_disps.append(abs(float(qpos[1]) - start_y))
        fcs.append(fc / 4.0)
        taus.append(float(np.max(np.abs(env.mj_data.actuator_force))))
        if term:
            fell = True
            break

    n_ok = max(1, len(vxs))
    vc = clears_m[:n_ok]
    return {
        "fell": fell,
        "t": round(len(vxs) * env.cfg.control_dt, 2),
        "vx": round(float(np.mean(vxs)), 4),
        "vy": round(float(np.mean(vys)), 4),
        "wz": round(float(np.mean(wzs)), 4),
        "dist_m": round(float(env.mj_data.qpos[0] - start_x), 3),
        "tilt_max": round(float(np.max(tilts)), 2),
        "z": round(float(np.mean(zs)), 4),
        "z_min": round(float(np.min(zs)), 4),
        "z_max": round(float(np.max(zs)), 4),
        "z_end": round(float(zs[-1]), 4),
        "lat_step_mm": round(float(np.max(lat_disps) * 1000.0), 1),
        "fc": round(float(np.mean(fcs)), 3),
        "fc_legs": [round(float(v / n_ok), 2) for v in fc_per_leg],
        "slip_mm": round(float(np.mean(slips) * 1000.0) if slips else 0.0, 1),
        "qd_max": round(qd_max, 2),
        "clear_mm": [round(float(np.max(vc[:, fi]) * 1000.0), 1) for fi in range(4)],
        "tau_max": round(float(np.max(taus)), 3),
        "q_lim_ratio": round(max_q_ratio, 3),
    }


def run_getup_test(
    model: PPO,
    *,
    roll_deg: float = 0.0,
    rest: bool = False,
    knock_fy: float = 0.0,
    seconds: float = 5.0,
    seed: int = 42,
) -> dict:
    """Test full physical fall-to-floor followed by self-righting recovery (zero teleport)."""
    env = CpuQuadrupedEnv(TaskConfig(episode_seconds=seconds + 2.0, command_resample_s=999.0, enable_pushes=False), seed=seed)
    opts: dict = {"command": [0.0, 0.0, 0.0], "rest": rest, "roll_deg": roll_deg}
    obs, _ = env.reset(seed=seed, options=opts)
    fall_tick = 1 if abs(roll_deg) > 1.0 else (26 if rest else 0)
    n_steps = int(round(seconds / env.cfg.control_dt))
    peak_tilt = 0.0
    min_z = 9.0
    recovered = False
    rec_time = None

    for s in range(n_steps):
        fy = knock_fy if (abs(knock_fy) > 0.1 and fall_tick == 0 and 15 <= s < 28) else 0.0
        env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = [0.0, fy, 0.0]
        act, _ = model.predict(obs, deterministic=True)
        ctrl_ov = env.logic.compute_getup_ctrl(0, env.mj_data.qpos, fall_tick) if fall_tick > 0 else None
        obs, _, term, _, _ = env.step(act, ctrl_override=ctrl_ov)
        gb = world_to_body_vec(env.mj_data.qpos[3:7][None, :], np.array([[0.0, 0.0, -1.0]], dtype=np.float32))[0]
        tilt = float(np.degrees(np.arccos(np.clip(-gb[2], -1.0, 1.0))))
        peak_tilt = max(peak_tilt, tilt)
        min_z = min(min_z, float(env.mj_data.qpos[2]))
        if fall_tick == 0 and term:
            fall_tick = 1
        elif fall_tick > 0:
            fall_tick += 1
            if fall_tick > 35 and tilt < 16.0 and float(env.mj_data.qpos[2]) > 0.165:
                recovered = True
                rec_time = round((s + 1) * env.cfg.control_dt, 2)
                fall_tick = 0
                env.logic.recover_timer[0] = 0
                env.logic.recover_cooldown[0] = 25
                env.logic.prev_actions[0] = 0.0

    gb = world_to_body_vec(env.mj_data.qpos[3:7][None, :], np.array([[0.0, 0.0, -1.0]], dtype=np.float32))[0]
    end_tilt = float(np.degrees(np.arccos(np.clip(-gb[2], -1.0, 1.0))))
    return {
        "recovered": recovered or (end_tilt < 16.0 and float(env.mj_data.qpos[2]) > 0.165),
        "rec_time_s": rec_time,
        "peak_tilt": round(peak_tilt, 1),
        "z_min": round(min_z, 4),
        "z_end": round(float(env.mj_data.qpos[2]), 4),
        "end_tilt": round(end_tilt, 1),
    }


def evaluate_all(model_path: Path) -> dict:
    model = PPO.load(model_path, device="cpu")
    tests = [
        ("stand_up", dict(cmd=[0.0, 0.0, 0.0], seconds=4.0, rest=True)),
        ("stand_10s", dict(cmd=[0.0, 0.0, 0.0], seconds=10.0)),
        ("slow_0.08", dict(cmd=[0.08, 0.0, 0.0], seconds=6.0)),
        ("slow_0.10", dict(cmd=[0.10, 0.0, 0.0], seconds=6.0)),
        ("slow_0.13", dict(cmd=[0.13, 0.0, 0.0], seconds=6.0)),
        ("fast_0.20", dict(cmd=[0.20, 0.0, 0.0], seconds=6.0)),
        ("fast_0.24", dict(cmd=[0.24, 0.0, 0.0], seconds=6.0)),
        ("fast_0.28", dict(cmd=[0.28, 0.0, 0.0], seconds=6.0)),
        ("turn_L", dict(cmd=[0.10, 0.0, 0.30], seconds=6.0)),
        ("turn_R", dict(cmd=[0.10, 0.0, -0.30], seconds=6.0)),
        ("turn_L_sharp", dict(cmd=[0.14, 0.0, 0.55], seconds=6.0)),
        ("turn_R_sharp", dict(cmd=[0.14, 0.0, -0.55], seconds=6.0)),
        ("lat_L", dict(cmd=[0.0, 0.08, 0.0], seconds=6.0)),
        ("lat_R", dict(cmd=[0.0, -0.08, 0.0], seconds=6.0)),
        ("push_5.5N_x3", dict(cmd=[0.0, 0.0, 0.0], seconds=8.0, push_times=(1.5, 3.8, 6.0), push_fy=5.5)),
        ("push_6.5N_0.24s", dict(cmd=[0.0, 0.0, 0.0], seconds=6.0, push_times=(1.5, 3.8), push_fy=6.5, push_dur_s=0.24)),
        ("push_7.6N_0.24s", dict(cmd=[0.0, 0.0, 0.0], seconds=6.0, push_times=(1.5, 3.8), push_fy=7.6, push_dur_s=0.24)),
        ("push_5.0N_walk_slow", dict(cmd=[0.10, 0.0, 0.0], seconds=6.0, push_times=(1.5, 3.8), push_fy=5.0)),
        ("push_5.5N_walk_fast", dict(cmd=[0.22, 0.0, 0.0], seconds=6.0, push_times=(1.5, 3.8), push_fy=5.5)),
        (
            "seq_demo_18s",
            dict(
                cmd=[0.0, 0.0, 0.0],
                seconds=18.0,
                push_times=(14.5,),
                push_fy=7.4,
                push_dur_s=0.24,
                transitions=[(3.0, [0.10, 0.0, 0.0]), (7.0, [0.24, 0.0, 0.0]), (11.5, [0.0, 0.0, 0.0])],
            ),
        ),
        ("stairs_up_down", dict(cmd=[0.16, 0.0, 0.0], seconds=12.0, climb=True, pos_xy=[0.0, 3.5], model_path=TERRAIN_MODEL_PATH)),
        ("uneven_blocks", dict(cmd=[0.16, 0.0, 0.0], seconds=10.0, climb=True, pos_xy=[0.0, -3.5], model_path=TERRAIN_MODEL_PATH)),
        ("ramp_slope_7.5", dict(cmd=[0.16, 0.0, 0.0], seconds=12.0, climb=True, pos_xy=[0.0, 7.0], model_path=TERRAIN_MODEL_PATH)),
        ("real_walk_tile_lag", dict(cmd=[0.10, 0.0, 0.0], seconds=6.0, mu=0.50, lag_steps=1, blind_vx=True, noise=1.0)),
        ("real_trot_tile_lag", dict(cmd=[0.22, 0.0, 0.0], seconds=6.0, mu=0.50, lag_steps=1, blind_vx=True, noise=1.0)),
        ("real_stairs_mu0.55", dict(cmd=[0.16, 0.0, 0.0], seconds=12.0, mu=0.55, lag_steps=1, climb=True, pos_xy=[0.0, 3.5], model_path=TERRAIN_MODEL_PATH)),
    ]
    out = {}
    for name, kw in tests:
        out[name] = run_episode(model, **kw)
    out["getup_side_L90"] = run_getup_test(model, roll_deg=-90.0, seconds=4.5)
    out["getup_side_R90"] = run_getup_test(model, roll_deg=+90.0, seconds=4.5)
    out["getup_belly_rest"] = run_getup_test(model, rest=True, seconds=4.0)
    out["fall_knock_9.5N"] = run_getup_test(model, knock_fy=9.5, seconds=5.0)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="17-scenario verification suite for quadruped_v12")
    parser.add_argument(
        "--model",
        type=Path,
        default=Path(__file__).resolve().parent / "runs" / "v12_locomotion" / "best_model.zip",
    )
    parser.add_argument("--json-out", type=Path, default=None)
    args = parser.parse_args()

    res = evaluate_all(args.model)
    for name, r in res.items():
        print(f"{name:22s}: {r}")
    if args.json_out:
        args.json_out.write_text(json.dumps(res, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
