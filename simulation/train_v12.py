#!/usr/bin/env python3
"""Train, evaluate, and view MuJoCo RL locomotion for quadruped_v12."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
import mujoco
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
import torch

from env_v12 import (
    MODEL_PATH,
    TERRAIN_MODEL_PATH,
    CpuQuadrupedEnv,
    TaskConfig,
    WarpQuadrupedEnv,
    body_to_world_vec,
    world_to_body_vec,
)


RUN_DIR = Path(__file__).resolve().parent / "runs" / "v12_locomotion"


def evaluate_scenarios(model: PPO, push_forces=(5.5, 6.5, 7.6)) -> dict:
    """Evaluate stand-up, stand, walk4, trot, lateral push + lethal shove recovery, stairs, uneven, ramps."""
    results = {}

    def run_episode(
        cmd,
        seconds: float,
        push_times=(),
        push_force_n: float = 0.0,
        push_dur_s: float = 0.20,
        rest: bool = False,
        climb: bool = False,
        pos_xy: list[float] | None = None,
        model_path: Path = MODEL_PATH,
    ):
        env = CpuQuadrupedEnv(
            TaskConfig(episode_seconds=seconds, command_resample_s=999.0, enable_pushes=False),
            seed=123,
            model_path=model_path,
        )
        opts: dict = {"command": cmd, "rest": rest, "climb": climb}
        if pos_xy is not None:
            opts["pos_xy"] = pos_xy
        obs, _ = env.reset(seed=123, options=opts)
        start_x = float(env.mj_data.qpos[0])
        start_y = float(env.mj_data.qpos[1])
        n_steps = int(round(seconds / env.cfg.control_dt))
        push_dur_steps = max(1, int(round(push_dur_s / env.cfg.control_dt)))
        push_windows = [(int(round(t / env.cfg.control_dt)), 1.0 if i % 2 == 0 else -1.0) for i, t in enumerate(push_times)]

        vxs, vys, wzs, tilts, heights, lat_disps, torques, foot_c_rates, slips = [], [], [], [], [], [], [], [], []
        fc_per_leg = np.zeros(4, dtype=np.float32)
        qd_max = 0.0
        paw_clears_m = np.zeros((n_steps, 4), dtype=np.float32)
        fell = False
        for step_idx in range(n_steps):
            f_y = 0.0
            for start_s, sign in push_windows:
                if start_s <= step_idx < start_s + push_dur_steps:
                    f_y = sign * push_force_n
                    env.logic.push_cooldown[0] = max(env.logic.push_cooldown[0], 5)
            if f_y != 0.0:
                f_w = body_to_world_vec(
                    env.mj_data.qpos[3:7][None, :].astype(np.float32),
                    np.array([[0.0, f_y, 0.0]], dtype=np.float32),
                )[0]
                env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = f_w
            else:
                env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = 0.0

            action, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, _ = env.step(action)

            qpos = env.mj_data.qpos
            qvel = env.mj_data.qvel
            v_b = world_to_body_vec(qpos[3:7][None, :], qvel[0:3][None, :])[0]
            g_b = world_to_body_vec(qpos[3:7][None, :], np.array([[0.0, 0.0, -1.0]]))[0]
            tilt_deg = float(np.degrees(np.arccos(np.clip(-g_b[2], -1.0, 1.0))))

            vxs.append(float(v_b[0]))
            vys.append(float(v_b[1]))
            wzs.append(float(qvel[5]))
            tilts.append(tilt_deg)
            heights.append(float(qpos[2]))
            lat_disps.append(abs(float(qpos[1]) - start_y))
            torques.append(float(np.mean(np.abs(env.mj_data.actuator_force))))
            fp = env.mj_data.geom_xpos[env.logic.foot_geom_ids]
            gz_f = env.logic.terrain.height_at(fp[:, 0:2])
            paw_clears_m[step_idx] = fp[:, 2] - gz_f - env.logic.foot_radii
            # Check distinct feet contacting terrain/floor (0..4)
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
            foot_c_rates.append(float(np.mean(touching)))
            if np.any(touching) and np.any(env.logic.last_foot_slip[0] > 0.0):
                slips.append(float(np.mean(env.logic.last_foot_slip[0, touching])))
            qd_max = max(qd_max, float(np.max(np.abs(qvel[6:18]))))

            if term:
                fell = True
                break

        dist_x = (
            float(env.mj_data.qpos[0] - start_x)
            if pos_xy is not None
            else float(np.hypot(env.mj_data.qpos[0] - start_x, env.mj_data.qpos[1] - start_y))
        )
        valid_steps = max(1, len(vxs))
        valid_clears = paw_clears_m[:valid_steps]
        paw_max_mm = [round(float(np.max(valid_clears[:, fi]) * 1000.0), 1) for fi in range(4)]
        return {
            "fell": fell,
            "survived_s": round(len(vxs) * env.cfg.control_dt, 2),
            "mean_vx": round(float(np.mean(vxs)) if vxs else 0.0, 4),
            "mean_vy": round(float(np.mean(vys)) if vys else 0.0, 4),
            "mean_wz": round(float(np.mean(wzs)) if wzs else 0.0, 4),
            "dist_m": round(dist_x, 3),
            "mean_z_m": round(float(np.mean(heights)) if heights else 0.0, 4),
            "min_z_m": round(float(np.min(heights)) if heights else 0.0, 4),
            "max_z_m": round(float(np.max(heights)) if heights else 0.0, 4),
            "end_z_m": round(float(heights[-1]) if heights else 0.0, 4),
            "max_lat_disp_mm": round(float(np.max(lat_disps) * 1000.0) if lat_disps else 0.0, 1),
            "max_tilt_deg": round(float(np.max(tilts)) if tilts else 90.0, 2),
            "mean_tilt_deg": round(float(np.mean(tilts)) if tilts else 90.0, 2),
            "foot_contact_frac": round(float(np.mean(foot_c_rates)) if foot_c_rates else 0.0, 3),
            "fc_legs": [round(float(v / valid_steps), 2) for v in fc_per_leg],
            "slip_mm_s": round(float(np.mean(slips) * 1000.0) if slips else 0.0, 1),
            "qd_max": round(qd_max, 2),
            "paw_clear_mm": paw_max_mm,
            "min_paw_clear_mm": round(float(min(paw_max_mm)), 1),
            "mean_abs_tau": round(float(np.mean(torques)) if torques else 0.0, 4),
        }

    results["stand_up"] = run_episode([0.0, 0.0, 0.0], seconds=4.0, rest=True)
    results["stand"] = run_episode([0.0, 0.0, 0.0], seconds=5.0)
    results["slow_walk"] = run_episode([0.10, 0.0, 0.0], seconds=6.0)
    results["fast_walk"] = run_episode([0.24, 0.0, 0.0], seconds=6.0)
    results["turn_left"] = run_episode([0.10, 0.0, 0.30], seconds=6.0)
    results["turn_right"] = run_episode([0.10, 0.0, -0.30], seconds=6.0)
    results["lat_left"] = run_episode([0.0, 0.08, 0.0], seconds=6.0)
    results["lat_right"] = run_episode([0.0, -0.08, 0.0], seconds=6.0)
    for pf in push_forces:
        dur = 0.24 if pf >= 6.5 else 0.20
        results[f"push_{pf:.1f}N"] = run_episode([0.0, 0.0, 0.0], seconds=6.0, push_times=(1.5, 3.8), push_force_n=pf, push_dur_s=dur)
    results["push_5.0N_walk"] = run_episode([0.16, 0.0, 0.0], seconds=6.0, push_times=(1.5, 3.8), push_force_n=5.0)
    results["stairs"] = run_episode([0.16, 0.0, 0.0], seconds=12.0, climb=True, pos_xy=[0.0, 3.5], model_path=TERRAIN_MODEL_PATH)
    results["uneven"] = run_episode([0.16, 0.0, 0.0], seconds=10.0, climb=True, pos_xy=[0.0, -3.5], model_path=TERRAIN_MODEL_PATH)
    results["ramp"] = run_episode([0.16, 0.0, 0.0], seconds=12.0, climb=True, pos_xy=[0.0, 7.0], model_path=TERRAIN_MODEL_PATH)

    # Combined score: balanced accuracy, L/R symmetry, 4-paw clearance, anti-droop & push recovery
    score = 0.0
    for k, r in results.items():
        if k == "push_7.6N":
            score += 0.0 if r["fell"] else 1.2
        else:
            score += 0.0 if r["fell"] else 1.8
    score -= abs(results["stand_up"]["end_z_m"] - 0.181) * 12.0
    score -= abs(results["stand"]["mean_vx"]) * 6.0
    score -= max(0.0, 0.96 - results["stand"]["foot_contact_frac"]) * 4.0
    score -= abs(results["slow_walk"]["mean_vx"] - 0.10) * 12.0
    score -= abs(results["fast_walk"]["mean_vx"] - 0.24) * 12.0
    score -= abs(results["turn_left"]["mean_wz"] - 0.30) * 4.0
    score -= abs(results["turn_right"]["mean_wz"] + 0.30) * 4.0
    score -= abs(results["lat_left"]["mean_vy"] - 0.08) * 6.0
    score -= abs(results["lat_right"]["mean_vy"] + 0.08) * 6.0
    score -= max(0.0, 12.0 - results["slow_walk"]["min_paw_clear_mm"]) * 0.25
    score -= max(0.0, 14.0 - results["fast_walk"]["min_paw_clear_mm"]) * 0.25
    score -= max(0.0, 0.65 - min(results["slow_walk"]["fc_legs"])) * 3.5
    score -= abs(results["turn_left"]["mean_wz"] + results["turn_right"]["mean_wz"]) * 2.5
    for wk in ("slow_walk", "fast_walk", "turn_left", "turn_right"):
        score -= max(0.0, 0.178 - results[wk]["mean_z_m"]) * 25.0
        score -= max(0.0, results[wk]["slip_mm_s"] - 18.0) * 0.03
    score -= results["stand"]["mean_abs_tau"] * 1.5
    score -= max(0.0, results["stand"]["slip_mm_s"] - 3.0) * 0.05
    for tk in ("stairs", "uneven", "ramp"):
        score += min(2.3, max(0.0, results[tk]["dist_m"])) * 0.45
    for pk in ("push_5.5N", "push_6.5N", "push_7.6N"):
        if pk in results and not results[pk]["fell"]:
            score -= abs(results[pk]["end_z_m"] - 0.181) * 15.0
    if "push_6.5N" in results and not results["push_6.5N"]["fell"]:
        score -= max(0.0, results["push_6.5N"]["max_tilt_deg"] - 12.0) * 0.05
    if "push_7.6N" in results and not results["push_7.6N"]["fell"]:
        score -= max(0.0, results["push_7.6N"]["max_tilt_deg"] - 20.0) * 0.04
    results["score"] = round(score, 4)
    return results


class EvalAndSaveCallback(BaseCallback):
    """Periodically evaluate policy in CPU MuJoCo and save best/latest checkpoints."""

    def __init__(
        self,
        run_dir: Path,
        eval_every_steps: int = 983_040,
        start_time: float = 0.0,
        initial_steps: int = 0,
        initial_best_score: float = -1e9,
    ):
        super().__init__()
        self.run_dir = run_dir
        self.eval_every_steps = eval_every_steps
        self.initial_steps = initial_steps
        self.next_eval = initial_steps + eval_every_steps
        self.best_score = initial_best_score
        self.start_time = start_time or time.perf_counter()
        self.history_path = run_dir / "eval_history.jsonl"

    def _on_training_start(self) -> None:
        self.next_eval = int(self.model.num_timesteps) + self.eval_every_steps

    def _on_step(self) -> bool:
        if self.num_timesteps < self.next_eval:
            return True
        self.next_eval += self.eval_every_steps
        self.model.save(self.run_dir / "latest.zip")
        res = evaluate_scenarios(self.model)
        elapsed = time.perf_counter() - self.start_time
        rate = max(1, self.num_timesteps - self.initial_steps) / max(1e-6, elapsed)
        entry = {"steps": int(self.num_timesteps), "elapsed_s": round(elapsed, 1), "steps_per_s": round(rate), **res}
        with open(self.history_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(entry) + "\n")
        if res["score"] >= self.best_score:
            self.best_score = res["score"]
            self.model.save(self.run_dir / "best_model.zip")
        print(
            f"[{self.num_timesteps:>9,d} steps | {rate:,.0f} sps | {elapsed:.0f}s] "
            f"up(z={res['stand_up']['end_z_m']:.3f}) | "
            f"stand(fc={res['stand']['foot_contact_frac']:.2f}, vx={res['stand']['mean_vx']:+.3f}) | "
            f"slow(vx={res['slow_walk']['mean_vx']:+.3f}, clr={res['slow_walk']['paw_clear_mm']}) | "
            f"fast(vx={res['fast_walk']['mean_vx']:+.3f}, clr={res['fast_walk']['paw_clear_mm']}) | "
            f"turn(L={res['turn_left']['mean_wz']:+.2f},R={res['turn_right']['mean_wz']:+.2f}) | lat(vy={res['lat_left']['mean_vy']:+.3f}) | "
            f"push6.5N(fell={res['push_6.5N']['fell']}, tilt={res['push_6.5N']['max_tilt_deg']:.1f}, dy={res['push_6.5N'].get('max_lat_disp_mm', 0):.0f}mm) | "
            f"push7.6N(fell={res['push_7.6N']['fell']}, tilt={res['push_7.6N']['max_tilt_deg']:.1f}, dy={res['push_7.6N'].get('max_lat_disp_mm', 0):.0f}mm) | "
            f"stairs(x={res['stairs']['dist_m']:.2f},z={res['stairs']['max_z_m']:.3f},fell={res['stairs']['fell']}) | "
            f"uneven(x={res['uneven']['dist_m']:.2f},fell={res['uneven']['fell']}) | "
            f"ramp(x={res['ramp']['dist_m']:.2f},fell={res['ramp']['fell']}) | "
            f"score={res['score']:.3f}",
            flush=True,
        )
        return True


def _build_fresh_ppo(env: WarpQuadrupedEnv) -> PPO:
    policy_kwargs = dict(
        net_arch=dict(pi=[256, 128], vf=[256, 128]),
        activation_fn=torch.nn.ELU,
        log_std_init=-1.6,
    )
    return PPO(
        "MlpPolicy",
        env,
        learning_rate=lambda p: 3e-5 + (2.5e-4 - 3e-5) * p,
        n_steps=96,
        batch_size=16384,
        n_epochs=5,
        gamma=0.985,
        gae_lambda=0.95,
        clip_range=0.2,
        target_kl=0.02,
        ent_coef=0.0,
        vf_coef=0.25,
        max_grad_norm=1.0,
        policy_kwargs=policy_kwargs,
        verbose=0,
        device="cpu",
    )


def _transfer_weights_50_to_51(src_path: Path, dst_model: PPO) -> None:
    """Copy V9.1 50-dim policy/value weights into V10 51-dim policy (zero-init column 50 = climb_mode)."""
    old_model = PPO.load(src_path, device="cpu")
    old_sd = old_model.policy.state_dict()
    new_sd = dst_model.policy.state_dict()
    with torch.no_grad():
        for k, v in new_sd.items():
            if k not in old_sd:
                continue
            ov = old_sd[k]
            if ov.shape == v.shape:
                new_sd[k] = ov.clone()
            elif ov.ndim == 2 and v.ndim == 2 and ov.shape[0] == v.shape[0] and ov.shape[1] + 1 == v.shape[1]:
                w = torch.zeros_like(v)
                w[:, : ov.shape[1]] = ov
                new_sd[k] = w
    dst_model.policy.load_state_dict(new_sd)


def _make_chunk_schedule(p0: float, start_val: float, end_val: float):
    """Picklable monotonic schedule over one chunk without capturing PPO or env."""
    p0_safe = max(float(p0), 1e-8)
    s_val = float(start_val)
    e_val = float(end_val)

    def _sched(progress_remaining: float) -> float:
        t_round = min(1.0, max(0.0, (p0_safe - float(progress_remaining)) / p0_safe))
        return s_val + (e_val - s_val) * t_round

    return _sched


def _const_schedule(val: float):
    """Picklable constant schedule without capturing PPO or env."""
    v = float(val)

    def _sched(_progress_remaining: float) -> float:
        return v

    return _sched


def train(
    total_steps: int,
    n_envs: int,
    run_dir: Path,
    resume_path: Path | None = None,
    warm_start_path: Path | None = None,
    continuous: bool = False,
    chunk_steps: int = 2_000_000,
) -> None:
    torch.set_num_threads(6)
    run_dir.mkdir(parents=True, exist_ok=True)
    env = WarpQuadrupedEnv(n_envs=n_envs, cfg=TaskConfig(domain_rand=True), seed=42, terrain=True)

    loaded_or_warm = False
    if resume_path and resume_path.exists():
        probe = PPO.load(resume_path, device="cpu")
        if probe.observation_space.shape == env.observation_space.shape:
            print(f"Resuming 51-dim PPO from {resume_path}", flush=True)
            model = PPO.load(resume_path, env=env, device="cpu")
            # Re-evaluate baseline under current scoring function so score comparisons stay aligned
            global_best = evaluate_scenarios(model)["score"]
            loaded_or_warm = True
        else:
            print(f"Warm-starting 50->51 obs from {resume_path}", flush=True)
            model = _build_fresh_ppo(env)
            _transfer_weights_50_to_51(resume_path, model)
            global_best = -1e9
            loaded_or_warm = True
    elif warm_start_path and warm_start_path.exists():
        print(f"Warm-starting 50->51 obs from {warm_start_path}", flush=True)
        model = _build_fresh_ppo(env)
        _transfer_weights_50_to_51(warm_start_path, model)
        global_best = -1e9
        loaded_or_warm = True
    else:
        model = _build_fresh_ppo(env)
        global_best = -1e9

    eval_every = max(n_envs * 96 * 4, 393_216)
    t0 = time.perf_counter()

    if not continuous:
        init_steps = int(model.num_timesteps)
        cb = EvalAndSaveCallback(
            run_dir=run_dir,
            eval_every_steps=eval_every,
            start_time=t0,
            initial_steps=init_steps,
            initial_best_score=global_best,
        )
        print(f"Starting PPO training: total_steps={total_steps:,}, n_envs={n_envs}, eval_every={eval_every:,}", flush=True)
        model.learn(total_timesteps=total_steps, callback=cb, reset_num_timesteps=(init_steps == 0), progress_bar=False)
        model.save(run_dir / "latest.zip")
        final_res = evaluate_scenarios(model)
        print("\n=== Final Evaluation ===")
        print(json.dumps(final_res, indent=2))
        (run_dir / "final_eval.json").write_text(json.dumps(final_res, indent=2), encoding="utf-8")
        return

    print(
        f"Starting CONTINUOUS PPO training: chunk_steps={chunk_steps:,}, n_envs={n_envs}, eval_every={eval_every:,} (Ctrl+C to stop)",
        flush=True,
    )
    run_start_steps = int(model.num_timesteps)
    resumed = loaded_or_warm
    round_idx = 0
    try:
        while True:
            round_idx += 1
            if round_idx > 1 or resumed:
                # Monotonic global LR decay across rounds without capturing model/env in closures
                done = max(0, int(model.num_timesteps) - run_start_steps)
                frac0 = max(0.0, 1.0 - float(done) / 20_000_000.0)
                frac1 = max(0.0, 1.0 - float(done + chunk_steps) / 20_000_000.0)
                lr0 = 8.0e-6 + (4.5e-5 - 8.0e-6) * frac0
                lr1 = 8.0e-6 + (4.5e-5 - 8.0e-6) * frac1
                p0 = float(chunk_steps) / max(float(int(model.num_timesteps) + chunk_steps), 1.0)
                sched = _make_chunk_schedule(p0, lr0, lr1)
                model.learning_rate = sched
                model.lr_schedule = sched
                model.target_kl = 0.015
                model.clip_range = _const_schedule(0.15)
                model.ent_coef = 0.0
            cb = EvalAndSaveCallback(
                run_dir=run_dir,
                eval_every_steps=eval_every,
                start_time=t0,
                initial_steps=run_start_steps,
                initial_best_score=global_best,
            )
            print(f"\n--- Continuous Round {round_idx} (total_timesteps={int(model.num_timesteps):,}, best_score={global_best:.4f}) ---", flush=True)
            model.learn(total_timesteps=chunk_steps, callback=cb, reset_num_timesteps=False, progress_bar=False)
            global_best = max(global_best, cb.best_score)
            model.save(run_dir / "latest.zip")
            final_res = evaluate_scenarios(model)
            if final_res["score"] >= global_best:
                global_best = final_res["score"]
                model.save(run_dir / "best_model.zip")
            (run_dir / "final_eval.json").write_text(json.dumps(final_res, indent=2), encoding="utf-8")
    except KeyboardInterrupt:
        print("\nContinuous training stopped by user; saving latest.zip...", flush=True)
        model.save(run_dir / "latest.zip")


def view_demo(model_path: Path, scenario: str = "demo") -> None:
    import mujoco.viewer

    model = PPO.load(model_path, device="cpu")
    env = CpuQuadrupedEnv(TaskConfig(episode_seconds=999.0, command_resample_s=999.0, enable_pushes=False), seed=7)
    obs, _ = env.reset(seed=7, options={"command": [0.0, 0.0, 0.0]})

    # Demo sequence: 4s stand -> 5s slow walk -> 5s fast walk -> 4s stand + side push!
    with mujoco.viewer.launch_passive(env.mj_model, env.mj_data) as viewer:
        step = 0
        while viewer.is_running():
            t = step * env.cfg.control_dt
            if scenario == "stand":
                cmd = [0.0, 0.0, 0.0]
            elif scenario == "slow":
                cmd = [0.10, 0.0, 0.0]
            elif scenario == "fast":
                cmd = [0.24, 0.0, 0.0]
            elif scenario == "push":
                cmd = [0.0, 0.0, 0.0]
                mod = step % 180
                if 75 <= mod < 85:
                    sign = 1.0 if ((step // 180) % 2 == 0) else -1.0
                    f_w = body_to_world_vec(env.mj_data.qpos[3:7][None, :].astype(np.float32), np.array([[0.0, sign * 6.2, 0.0]], dtype=np.float32))[0]
                    env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = f_w
                    if mod == 75:
                        print(f"[t={t:.1f}s] Lateral push! Fy={sign * 6.2:+.1f} N (0.20s)", flush=True)
                else:
                    env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = 0.0
            else:
                cycle = t % 20.0
                if cycle < 4.0:
                    cmd = [0.0, 0.0, 0.0]
                elif cycle < 9.0:
                    cmd = [0.10, 0.0, 0.0]
                elif cycle < 14.0:
                    cmd = [0.24, 0.0, 0.0]
                else:
                    cmd = [0.0, 0.0, 0.0]
                if 16.0 <= cycle < 16.20:
                    f_w = body_to_world_vec(env.mj_data.qpos[3:7][None, :].astype(np.float32), np.array([[0.0, 6.2, 0.0]], dtype=np.float32))[0]
                    env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = f_w
                    if abs(cycle - 16.0) < 0.025:
                        print(f"[t={t:.1f}s] Demo lateral push +6.2 N (0.20s)!", flush=True)
                else:
                    env.mj_data.xfrc_applied[env.logic.base_body_id, 0:3] = 0.0

            env.logic.commands[0] = np.asarray(cmd, dtype=np.float32)
            action, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, _ = env.step(action)
            viewer.sync()
            time.sleep(env.cfg.control_dt)
            step += 1
            if term:
                print(f"[t={t:.1f}s] Robot fell; resetting.", flush=True)
                obs, _ = env.reset(seed=7, options={"command": cmd})


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo + Warp PPO training for quadruped_v12")
    parser.add_argument("--train", action="store_true", help="Run GPU Warp PPO training")
    parser.add_argument("--eval", action="store_true", help="Evaluate saved model on CPU MuJoCo")
    parser.add_argument("--view", action="store_true", help="Launch interactive MuJoCo viewer")
    parser.add_argument("--steps", type=int, default=8_000_000, help="Total RL timesteps to train")
    parser.add_argument("--continuous", action="store_true", help="Train continuously in chunks until stopped")
    parser.add_argument("--chunk-steps", type=int, default=2_000_000, help="Steps per continuous round")
    parser.add_argument("--worlds", type=int, default=1024, help="Parallel GPU worlds")
    parser.add_argument("--run-dir", type=Path, default=RUN_DIR, help="Output run directory")
    parser.add_argument("--model", type=Path, default=None, help="Path to PPO .zip for eval/view/resume")
    parser.add_argument("--warm-start", type=Path, default=None, help="50-dim V9.1 checkpoint to transfer into 51-dim V10")
    parser.add_argument("--scenario", type=str, default="demo", choices=["demo", "stand", "slow", "fast", "push"])
    args = parser.parse_args()

    if args.train:
        train(
            total_steps=args.steps,
            n_envs=args.worlds,
            run_dir=args.run_dir,
            resume_path=args.model,
            warm_start_path=args.warm_start,
            continuous=args.continuous,
            chunk_steps=args.chunk_steps,
        )
    elif args.eval:
        mpath = args.model or (args.run_dir / "best_model.zip")
        if not mpath.exists():
            mpath = args.run_dir / "latest.zip"
        model = PPO.load(mpath, device="cpu")
        res = evaluate_scenarios(model)
        print(json.dumps(res, indent=2))
    elif args.view:
        mpath = args.model or (args.run_dir / "best_model.zip")
        if not mpath.exists():
            mpath = args.run_dir / "latest.zip"
        view_demo(mpath, scenario=args.scenario)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
