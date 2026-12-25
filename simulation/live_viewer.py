#!/usr/bin/env python3
"""Live interactive MuJoCo 3D viewer: 5-robot obstacle arena + single-robot mode with checkpoint hot-reload."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
import mujoco
import mujoco.viewer
import numpy as np
from stable_baselines3 import PPO
import torch

from env_v12 import (
    MODEL_PATH,
    OBS_DIM,
    TERRAIN_MODEL_PATH,
    CpuQuadrupedEnv,
    MultiRobotArenaEnv,
    TaskConfig,
    body_to_world_vec,
    world_to_body_vec,
)

torch.set_num_threads(1)

SIM_DIR = Path(__file__).resolve().parent
DEFAULT_RUN_DIR = SIM_DIR / "runs" / "v12_locomotion"

REWARD_HUD_LEFT = (
    "=== REWARD / DAMPING / RECOVERY & GET-UP (50 Hz, V12 - 15 ROBOTS) ===\n"
    "15 Robots | Col A: Turn L/R & Slalom | Col B/C: Stairs, Uneven, Ramps\n"
    "Compliant PD: kp=15/19, kv=0.9/1.1, damp=0.08 | 60% Flat / 40% Terrain\n"
    "PUSH RECOVERY: Tilt-gated 2.95Hz Raibert Sidestep (-2.4cm crouch, 0 false trig)\n"
    "FALL->GETUP: No mid-air reset! Hits floor -> Side-flip / Belly-tuck / Arch\n"
    "+0.15 Alive | +3.5*exp-5.5|e| Vel | -18*roll^2-4|roll| | -8.0 Fall\n"
    "STAND UP: Q_REST(0.107m) -> Q_HOME(0.182m) 1.3s | L/R Turn Symmetry\n"
    "Controls: Mouse drag=Rotate/Pan | Scroll=Zoom | DoubleClick=Follow | Tab=UI"
)


def _pick_model(run_dir: Path, explicit_model: Path | None) -> Path | None:
    if explicit_model and explicit_model.exists():
        return explicit_model
    for cand in (run_dir / "best_model.zip", run_dir / "latest.zip"):
        if cand.exists():
            return cand
    return None


def _try_load_compatible(model_path: Path) -> PPO | None:
    try:
        m = PPO.load(model_path, device="cpu")
        if getattr(m.observation_space, "shape", None) != (OBS_DIM,):
            return None
        return m
    except Exception:
        return None


def _latest_eval_line(run_dir: Path) -> str:
    hist_path = run_dir / "eval_history.jsonl"
    if not hist_path.exists():
        return "Training V10: waiting first 51-dim terrain eval (~393k steps)..."
    lines = [ln.strip() for ln in hist_path.read_text(encoding="utf-8", errors="ignore").splitlines() if ln.strip()]
    if not lines:
        return "Training V10: initializing..."
    try:
        d = json.loads(lines[-1])
        st = d.get("stairs", {})
        return (
            f"Train: {d.get('steps', 0):,} steps | {d.get('steps_per_s', 0):,} sps | "
            f"score={d.get('score', 0.0):.2f} | stairs={st.get('dist_m', 0.0):.2f}m"
        )
    except json.JSONDecodeError:
        return "Training V10: reading eval..."


def _open_maximized_viewer(mj_model: mujoco.MjModel, mj_data: mujoco.MjData):
    """Launch maximized MuJoCo passive viewer with side panels hidden by default (Tab toggles them)."""
    try:
        import glfw
        if glfw.init():
            glfw.window_hint(glfw.MAXIMIZED, glfw.TRUE)
    except Exception:
        pass
    return mujoco.viewer.launch_passive(
        mj_model, mj_data, show_left_ui=False, show_right_ui=False
    )


def _lane_yaw_cmd(qpos_r: np.ndarray, target_y: float, gain_wz: float = 0.95) -> float:
    w, x, y, z = float(qpos_r[3]), float(qpos_r[4]), float(qpos_r[5]), float(qpos_r[6])
    yaw = float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    y_err = float(qpos_r[1]) - target_y
    return float(np.clip(-0.80 * y_err - gain_wz * yaw, -0.45, 0.45))


def _run_arena_viewer(args, model, loaded_path, loaded_mtime) -> None:
    arena = MultiRobotArenaEnv()
    n = arena.n_robots
    # Start R9 (index 9, Violet Showcase) folded in Q_REST; obstacle runners (5,6,7,8,10,11,12,13) in climb mode
    climb_init = [i in (5, 6, 7, 8, 10, 11, 12, 13) for i in range(n)]
    rest_init = [i == 9 for i in range(n)]
    obs = arena.reset_all(rest_flags=rest_init, climb_flags=climb_init)

    last_reload_check = time.monotonic()
    eval_summary = _latest_eval_line(args.run_dir)
    fall_ticks = np.zeros(n, dtype=np.int32)
    r9_cycle_step = 0
    step = 0

    with _open_maximized_viewer(arena.mj_model, arena.mj_data) as viewer:
        viewer.cam.azimuth = 140.0
        viewer.cam.elevation = -32.0
        viewer.cam.distance = 5.8
        viewer.cam.lookat[:] = [1.45, 0.0, 0.14]

        while viewer.is_running():
            t0 = time.perf_counter()
            now_mono = time.monotonic()
            if now_mono - last_reload_check >= 2.0:
                last_reload_check = now_mono
                eval_summary = _latest_eval_line(args.run_dir)
                cand = _pick_model(args.run_dir, args.model)
                if cand is not None:
                    try:
                        mtime = cand.stat().st_mtime
                        if loaded_path != cand or mtime > loaded_mtime:
                            maybe = _try_load_compatible(cand)
                            if maybe is not None:
                                model, loaded_path, loaded_mtime = maybe, cand, mtime
                                print(f"[t={step * 0.02:.1f}s] Hot-reloaded V10: {cand.name} ({eval_summary})", flush=True)
                    except OSError:
                        pass

            q_all = arena.mj_data.qpos.reshape(n, 19)
            v_all = arena.mj_data.qvel.reshape(n, 18)
            t = step * 0.02

            for ri in range(n):
                if ri != 9:
                    arena.logic.rest_target[ri] = False
                arena.apply_push(ri, 0.0)

            # Column A: Turning & Slalom robots (R0..R4)
            arena.logic.climb_mode[0:5] = 0.0
            arena.logic.commands[0] = [0.13, 0.0, +0.52]  # R0 Continuous Left Turn circle
            arena.logic.commands[1] = [0.13, 0.0, -0.52]  # R1 Continuous Right Turn circle

            # R2 Slalom Left <-> Right around the 3 visual cones at X=-2.25, -1.65, -1.05
            phase2 = 2.0 * np.pi * ((float(q_all[2, 0]) + 2.55) / 1.20)
            target_y2 = 0.22 * np.sin(phase2)
            wz2 = _lane_yaw_cmd(q_all[2], target_y2, gain_wz=0.75) + 0.35 * float(np.cos(phase2))
            arena.logic.commands[2] = [0.15, 0.0, float(np.clip(wz2, -0.60, 0.60))]

            # R3 Spin Left <-> Spin Right + Lateral Sidestep
            t3 = t % 10.0
            if t3 < 3.0:
                arena.logic.commands[3] = [0.04, 0.0, +0.62]
            elif t3 < 6.0:
                arena.logic.commands[3] = [0.04, 0.0, -0.62]
            elif t3 < 8.0:
                arena.logic.commands[3] = [0.0, +0.08, 0.0]
            else:
                arena.logic.commands[3] = [0.0, -0.08, 0.0]

            # R4 Patrol Rectangle (Straight -> Turn Right -> Straight -> Turn Left)
            t4p = t % 12.0
            if t4p < 2.2:
                arena.logic.commands[4] = [0.14, 0.0, 0.0]
            elif t4p < 5.0:
                arena.logic.commands[4] = [0.10, 0.0, -0.55]
            elif t4p < 7.2:
                arena.logic.commands[4] = [0.14, 0.0, 0.0]
            elif t4p < 10.0:
                arena.logic.commands[4] = [0.10, 0.0, +0.55]
            else:
                arena.logic.commands[4] = [0.08, 0.0, -0.58]

            # Column B: Primary Parkour (R5..R8) + Full Showcase with L/R Turns (R9)
            arena.logic.climb_mode[5] = 1.0
            arena.logic.commands[5] = [0.16, 0.0, _lane_yaw_cmd(q_all[5], arena.specs[5].y0)]
            arena.logic.climb_mode[6] = 1.0
            arena.logic.commands[6] = [0.16, 0.0, _lane_yaw_cmd(q_all[6], arena.specs[6].y0)]

            wz7 = _lane_yaw_cmd(q_all[7], arena.specs[7].y0)
            if q_all[7, 0] < 2.20:
                arena.logic.climb_mode[7] = 1.0
                arena.logic.commands[7] = [0.16, 0.0, wz7]
            else:
                arena.logic.climb_mode[7] = 0.0
                arena.logic.commands[7] = [0.10, 0.0, wz7]
                if 30 <= (step % 120) < 40:
                    arena.apply_push(7, (1.0 if ((step // 120) % 2 == 0) else -1.0) * 5.8)

            arena.logic.climb_mode[8] = 1.0
            arena.logic.commands[8] = [0.22, 0.0, _lane_yaw_cmd(q_all[8], arena.specs[8].y0)]

            r9_cyc_len = 1550  # 31.0s @ 50Hz
            r9_step = r9_cycle_step % r9_cyc_len
            r9_cyc = r9_cycle_step // r9_cyc_len
            t9 = r9_step * 0.02
            arena.logic.climb_mode[9] = 0.0
            if r9_step < 150:
                r9_mode, cmd9, arena.logic.rest_target[9] = "UP   ", [0.0, 0.0, 0.0], False
            elif r9_step < 250:
                r9_mode, cmd9, arena.logic.rest_target[9] = "STAND", [0.0, 0.0, 0.0], False
            elif r9_step < 425:
                r9_mode, cmd9, arena.logic.rest_target[9] = "WALK4", [0.10, 0.0, 0.0], False
            elif r9_step < 550:
                r9_mode, cmd9, arena.logic.rest_target[9] = "TURN_L", [0.12, 0.0, +0.55], False
            elif r9_step < 675:
                r9_mode, cmd9, arena.logic.rest_target[9] = "TURN_R", [0.12, 0.0, -0.55], False
            elif r9_step < 850:
                r9_mode, cmd9, arena.logic.rest_target[9] = "TROT ", [0.24, 0.0, 0.0], False
            elif r9_step < 1050:
                r9_mode, cmd9, arena.logic.rest_target[9] = "PUSH ", [0.0, 0.0, 0.0], False
                if 900 <= r9_step < 912:
                    sg = 1.0 if (r9_cyc % 2 == 0) else -1.0
                    arena.apply_push(9, sg * args.push_force)
            elif r9_step < 1400:
                r9_mode, cmd9, arena.logic.rest_target[9] = ("GETUP" if fall_ticks[9] > 0 else "FALL "), [0.0, 0.0, 0.0], False
                if (r9_cyc % 2) == 0:
                    # Even cycle: heavy 9.5N knockdown shove -> falls all the way to floor & struggles to flip up
                    if 1060 <= r9_step < 1073:
                        arena.apply_push(9, 9.5)
                else:
                    # Odd cycle: drop onto Left/Right side (-90/+90 deg) -> hits floor -> flips back onto 4 feet & stands
                    if r9_step == 1060:
                        r_side = -90.0 if ((r9_cyc // 2) % 2 == 0) else 90.0
                        arena.reset_robot(9, roll_deg=r_side, cmd=[0.0, 0.0, 0.0])
                        fall_ticks[9] = 1
            else:
                r9_mode, cmd9, arena.logic.rest_target[9] = "LIE  ", [0.0, 0.0, 0.0], True
            arena.logic.commands[9] = cmd9

            # Column C: Extended Obstacles & Combined Turns (R10..R14)
            arena.logic.climb_mode[10] = 1.0
            arena.logic.commands[10] = [0.16, 0.0, _lane_yaw_cmd(q_all[10], arena.specs[10].y0)]
            arena.logic.climb_mode[11] = 1.0
            arena.logic.commands[11] = [0.16, 0.0, _lane_yaw_cmd(q_all[11], arena.specs[11].y0)]

            wz12 = _lane_yaw_cmd(q_all[12], arena.specs[12].y0)
            if q_all[12, 0] < 5.45:
                arena.logic.climb_mode[12] = 1.0
                arena.logic.commands[12] = [0.16, 0.0, wz12]
            else:
                arena.logic.climb_mode[12] = 0.0
                arena.logic.commands[12] = [0.10, 0.0, wz12]
                if 40 <= (step % 120) < 50:
                    arena.apply_push(12, (1.0 if ((step // 120) % 2 == 0) else -1.0) * 6.0)

            arena.logic.climb_mode[13] = 1.0
            tgt_y13 = arena.specs[13].y0 + 0.14 * float(np.sin((q_all[13, 0] - 3.90) * np.pi / 0.42))
            arena.logic.commands[13] = [0.21, 0.0, _lane_yaw_cmd(q_all[13], tgt_y13)]

            # R14: Slow 4-beat Walk + Turn Left / Turn Right + Lateral Push
            arena.logic.climb_mode[14] = 0.0
            t14 = t % 11.0
            if t14 < 3.5:
                arena.logic.commands[14] = [0.11, 0.0, 0.0]
            elif t14 < 6.0:
                arena.logic.commands[14] = [0.10, 0.0, +0.50]
            elif t14 < 8.5:
                arena.logic.commands[14] = [0.10, 0.0, -0.50]
            else:
                arena.logic.commands[14] = [0.0, 0.0, 0.0]
                if 9.20 <= t14 < 9.44:
                    arena.apply_push(14, (1.0 if (int(t // 11.0) % 2 == 0) else -1.0) * 7.4)

            if model is not None:
                actions, _ = model.predict(obs, deterministic=True)
            else:
                actions = np.zeros((n, 12), dtype=np.float32)

            obs, _, bad, _ = arena.step(actions, fall_ticks=fall_ticks)

            # Real fall-all-the-way + self-righting recovery (never teleport mid-fall!)
            q_all = arena.mj_data.qpos.reshape(n, 19)
            for ri, spec in enumerate(arena.specs):
                out_cell = (
                    q_all[ri, 0] < spec.x_min
                    or q_all[ri, 0] > spec.x_max
                    or abs(q_all[ri, 1] - spec.y0) > 0.43
                )
                if out_cell:
                    fall_ticks[ri] = 0
                    if ri == 9:
                        arena.reset_robot(9, rest=(t9 < 3.0), climb=False, cmd=cmd9)
                    else:
                        arena.reset_robot(ri, rest=False, climb=(ri in (5, 6, 7, 8, 10, 11, 12, 13)))
                    continue

                if fall_ticks[ri] == 0:
                    if bad[ri]:
                        fall_ticks[ri] = 1
                else:
                    fall_ticks[ri] += 1
                    gb_r = world_to_body_vec(q_all[ri, 3:7][None, :], np.array([[0.0, 0.0, -1.0]], dtype=np.float32))[0]
                    tilt_r = float(np.degrees(np.arccos(np.clip(-gb_r[2], -1.0, 1.0))))
                    gz_r = float(arena.logic.terrain.height_at(q_all[ri, 0:2][None, :])[0])
                    rel_z_r = float(q_all[ri, 2]) - gz_r
                    if fall_ticks[ri] > 35 and tilt_r < 16.0 and rel_z_r > 0.165:
                        fall_ticks[ri] = 0
                        arena.logic.recover_timer[ri] = 0
                        arena.logic.recover_cooldown[ri] = 25
                        arena.logic.prev_actions[ri] = 0.0
                        arena.logic.standup_progress[ri] = 1.0
                    elif fall_ticks[ri] > 195:
                        fall_ticks[ri] = 0
                        if ri == 9:
                            arena.reset_robot(9, rest=(t9 < 3.0), climb=False, cmd=cmd9)
                        else:
                            arena.reset_robot(ri, rest=False, climb=(ri in (5, 6, 7, 8, 10, 11, 12, 13)))

            if (step % 6) == 0:
                ckpt_label = f"{loaded_path.parent.name}/{loaded_path.name}" if loaded_path else "Canine-IK-V12"
                rows = [f"15-ROBOT ARENA (TURNS + STAIRS + UNEVEN + RAMPS + FALL->GETUP) | Ckpt: {ckpt_label}", eval_summary]
                for ri, spec in enumerate(arena.specs):
                    vb = world_to_body_vec(q_all[ri, 3:7][None, :], v_all[ri, 0:3][None, :])[0]
                    if fall_ticks[ri] > 0:
                        tag = f" | FALL->{ 'SETTLE' if fall_ticks[ri] <= 25 else 'GETUP' }({fall_ticks[ri]*0.02:.1f}s)"
                    else:
                        tag = f" | {r9_mode}" if ri == 9 else f" | wz={v_all[ri, 5]:+.2f}"
                    rows.append(f"{spec.label} x={q_all[ri, 0]:+5.2f} z={q_all[ri, 2]:.3f} vx={vb[0]:+.2f}{tag}")
                viewer.set_texts([
                    (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_TOPLEFT, "\n".join(rows), ""),
                    (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, REWARD_HUD_LEFT, ""),
                ])

            viewer.sync()
            dt_left = arena.cfg.control_dt - (time.perf_counter() - t0)
            if dt_left > 0:
                time.sleep(dt_left)
            step += 1
            r9_cycle_step += 1


def _run_single_viewer(args, model, loaded_path, loaded_mtime) -> None:
    use_terrain = args.scenario in ("stairs", "uneven", "ramp")
    mpath = TERRAIN_MODEL_PATH if use_terrain else MODEL_PATH
    env = CpuQuadrupedEnv(
        TaskConfig(episode_seconds=9999.0, command_resample_s=9999.0, enable_pushes=False),
        seed=7,
        model_path=mpath,
    )
    init_xy = {"stairs": [0.0, 3.5], "uneven": [0.0, -3.5], "ramp": [0.0, 7.0]}.get(args.scenario)
    opts = {"command": [0.16 if use_terrain else 0.0, 0.0, 0.0], "rest": args.scenario == "demo", "climb": use_terrain}
    if init_xy is not None:
        opts["pos_xy"] = init_xy
    obs, _ = env.reset(seed=7, options=opts)

    last_reload_check = time.monotonic()
    eval_summary = _latest_eval_line(args.run_dir)
    fall_tick = 0
    getup_phase = 0
    if args.scenario == "getup":
        obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "roll_deg": -90.0})
        fall_tick = 1
    with _open_maximized_viewer(env.mj_model, env.mj_data) as viewer:
        step = 0
        while viewer.is_running():
            t0 = time.perf_counter()
            t = step * env.cfg.control_dt
            if time.monotonic() - last_reload_check >= 2.0:
                last_reload_check = time.monotonic()
                eval_summary = _latest_eval_line(args.run_dir)
                cand = _pick_model(args.run_dir, args.model)
                if cand is not None:
                    try:
                        mtime = cand.stat().st_mtime
                        if loaded_path != cand or mtime > loaded_mtime:
                            maybe = _try_load_compatible(cand)
                            if maybe is not None:
                                model, loaded_path, loaded_mtime = maybe, cand, mtime
                    except OSError:
                        pass

            push_fy = 0.0
            if use_terrain:
                mode_name = f"TERRAIN: {args.scenario.upper()}"
                cmd = [0.16, 0.0, 0.0]
            elif args.scenario == "stand":
                mode_name, cmd = "STAND (4-Leg Hold)", [0.0, 0.0, 0.0]
            elif args.scenario == "slow":
                mode_name, cmd = "SLOW WALK4 (0.10 m/s)", [0.10, 0.0, 0.0]
            elif args.scenario == "fast":
                mode_name, cmd = "FAST TROT (0.24 m/s)", [0.24, 0.0, 0.0]
            elif args.scenario == "getup":
                cycle_g = getup_phase % 4
                sub_t = step * env.cfg.control_dt
                lbls = ["SIDE-FALL LEFT (-90°)", "SIDE-FALL RIGHT (+90°)", "BELLY COLLAPSE", "9.5N KNOCKDOWN CRASH"]
                mode_name = f"FALL->GETUP {cycle_g+1}/4: {lbls[cycle_g]}"
                cmd = [0.10, 0.0, 0.0] if (fall_tick == 0) else [0.0, 0.0, 0.0]
                if cycle_g == 3 and fall_tick == 0 and 15 <= (step % 250) < 28:
                    push_fy = 9.5
            elif args.scenario == "push":
                mode_name, cmd = "LATERAL PUSH RECOVERY", [0.0, 0.0, 0.0]
                mod = step % 200
                if 75 <= mod < 87:
                    push_fy = (1.0 if ((step // 200) % 2 == 0) else -1.0) * args.push_force
            else:
                cycle = t % 24.0
                if cycle < 3.2:
                    mode_name, cmd, env.logic.rest_target[0] = "1/6 STAND UP", [0.0, 0.0, 0.0], False
                elif cycle < 6.5:
                    mode_name, cmd, env.logic.rest_target[0] = "2/6 STAND", [0.0, 0.0, 0.0], False
                elif cycle < 12.0:
                    mode_name, cmd, env.logic.rest_target[0] = "3/6 SLOW WALK4", [0.10, 0.0, 0.0], False
                elif cycle < 17.5:
                    mode_name, cmd, env.logic.rest_target[0] = "4/6 FAST TROT", [0.24, 0.0, 0.0], False
                elif cycle < 22.2:
                    mode_name, cmd, env.logic.rest_target[0] = "5/6 LATERAL PUSH", [0.0, 0.0, 0.0], False
                    if 19.20 <= cycle < 19.40:
                        push_fy = (1.0 if (int(t // 24.0) % 2 == 0) else -1.0) * args.push_force
                else:
                    mode_name, cmd, env.logic.rest_target[0] = "6/6 LIE DOWN", [0.0, 0.0, 0.0], True

            if push_fy != 0.0:
                f_w = body_to_world_vec(env.mj_data.qpos[3:7][None, :].astype(np.float32), np.array([[0.0, push_fy, 0.0]], dtype=np.float32))[0]
                env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = f_w
            else:
                env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = 0.0

            env.logic.commands[0] = np.asarray(cmd, dtype=np.float32)
            action = model.predict(obs, deterministic=True)[0] if model is not None else np.zeros(12, dtype=np.float32)
            ctrl_ov = env.logic.compute_getup_ctrl(0, env.mj_data.qpos, fall_tick) if fall_tick > 0 else None
            obs, _, term, _, _ = env.step(action, ctrl_override=ctrl_ov)

            qpos, qvel = env.mj_data.qpos, env.mj_data.qvel
            viewer.cam.lookat[0] += 0.12 * (float(qpos[0]) - float(viewer.cam.lookat[0]))
            viewer.cam.lookat[1] += 0.12 * (float(qpos[1]) - float(viewer.cam.lookat[1]))

            if (step % 5) == 0:
                v_b = world_to_body_vec(qpos[3:7][None, :], qvel[0:3][None, :])[0]
                gb_s = world_to_body_vec(qpos[3:7][None, :], np.array([[0.0, 0.0, -1.0]], dtype=np.float32))[0]
                tilt_s = float(np.degrees(np.arccos(np.clip(-gb_s[2], -1.0, 1.0))))
                ftag = f" | FALL->GETUP({fall_tick*0.02:.1f}s)" if fall_tick > 0 else ""
                top_left = (
                    f"Mode: {mode_name}{ftag} | vx={v_b[0]:+.3f}, vy={v_b[1]:+.3f} m/s | z={qpos[2]:.3f}m tilt={tilt_s:.1f}deg\n"
                    f"Ckpt: {loaded_path.name if loaded_path else 'Canine-IK-Zero'}\n{eval_summary}"
                )
                viewer.set_texts([
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, top_left, ""),
                    (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, REWARD_HUD_LEFT, ""),
                ])

            viewer.sync()
            if fall_tick == 0 and term:
                fall_tick = 1
            elif fall_tick > 0:
                fall_tick += 1
                gb_s = world_to_body_vec(qpos[3:7][None, :], np.array([[0.0, 0.0, -1.0]], dtype=np.float32))[0]
                tilt_s = float(np.degrees(np.arccos(np.clip(-gb_s[2], -1.0, 1.0))))
                gz_s = float(env.logic.terrain.height_at(qpos[0:2][None, :])[0])
                if fall_tick > 35 and tilt_s < 16.0 and (float(qpos[2]) - gz_s) > 0.165:
                    fall_tick = 0
                    env.logic.recover_timer[0] = 0
                    env.logic.recover_cooldown[0] = 25
                    env.logic.prev_actions[0] = 0.0
                    env.logic.standup_progress[0] = 1.0
                elif fall_tick > 195:
                    fall_tick = 0
                    if args.scenario == "getup":
                        getup_phase += 1
                        nxt = getup_phase % 4
                        if nxt == 0:
                            obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "roll_deg": -90.0}); fall_tick = 1
                        elif nxt == 1:
                            obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "roll_deg": +90.0}); fall_tick = 1
                        elif nxt == 2:
                            obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "rest": True}); fall_tick = 26
                        else:
                            obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0]})
                    else:
                        obs, _ = env.reset(seed=7, options=opts)
            if args.scenario == "getup" and fall_tick == 0 and (step % 250) == 249:
                getup_phase += 1
                nxt = getup_phase % 4
                if nxt == 0:
                    obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "roll_deg": -90.0}); fall_tick = 1
                elif nxt == 1:
                    obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "roll_deg": +90.0}); fall_tick = 1
                elif nxt == 2:
                    obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0], "rest": True}); fall_tick = 26
                else:
                    obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0]})
            elif use_terrain and float(qpos[0]) > 2.85:
                obs, _ = env.reset(seed=7, options=opts)
            dt_left = env.cfg.control_dt - (time.perf_counter() - t0)
            if dt_left > 0:
                time.sleep(dt_left)
            step += 1


def main() -> None:
    parser = argparse.ArgumentParser(description="Live MuJoCo 3D multi-robot & terrain viewer for quadruped_v12")
    parser.add_argument("--run-dir", type=Path, default=DEFAULT_RUN_DIR)
    parser.add_argument("--model", type=Path, default=None)
    parser.add_argument(
        "--scenario", type=str, default="arena",
        choices=["arena", "demo", "getup", "stairs", "uneven", "ramp", "stand", "slow", "fast", "push"],
    )
    parser.add_argument("--push-force", type=float, default=7.6)
    args = parser.parse_args()

    model_path = _pick_model(args.run_dir, args.model)
    model = None
    loaded_path = None
    loaded_mtime = 0.0
    if model_path is not None:
        loaded = _try_load_compatible(model_path)
        if loaded is not None:
            model, loaded_path, loaded_mtime = loaded, model_path, model_path.stat().st_mtime
            print(f"Loaded checkpoint: {loaded_path}", flush=True)
    if model is None:
        print(f"Running Canine-IK V10 baseline while waiting for 51-dim checkpoint in {args.run_dir}...", flush=True)

    if args.scenario == "arena":
        _run_arena_viewer(args, model, loaded_path, loaded_mtime)
    else:
        _run_single_viewer(args, model, loaded_path, loaded_mtime)


if __name__ == "__main__":
    main()
