#!/usr/bin/env python3
"""Live Training Monitor Web UI & Reward/Penalty Reference Server for quadruped_v12."""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import time
from typing import Any


SIM_DIR = Path(__file__).resolve().parent
DEFAULT_RUN_DIR = SIM_DIR / "runs" / "v12_locomotion"
FALLBACK_RUN_DIR = DEFAULT_RUN_DIR

_GPU_CACHE: dict[str, Any] = {"ts": 0.0, "text": "N/A", "is_training": False}


def _read_eval_history(run_dir: Path) -> list[dict[str, Any]]:
    hist_path = run_dir / "eval_history.jsonl"
    if not hist_path.exists():
        return []
    rows: list[dict[str, Any]] = []
    for line in hist_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return rows


def _read_runtime_status() -> tuple[bool, str]:
    now = time.monotonic()
    if now - _GPU_CACHE["ts"] < 2.5:
        return bool(_GPU_CACHE["is_training"]), str(_GPU_CACHE["text"])

    is_training = False
    gpu_text = "Unavailable"
    try:
        pg = subprocess.run(
            ["pgrep", "-af", "train_v12.py"],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=False,
        )
        lines = [ln for ln in pg.stdout.splitlines() if "--train" in ln]
        is_training = len(lines) > 0
    except Exception:
        pass

    try:
        smi = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=False,
        )
        if smi.returncode == 0 and smi.stdout.strip():
            parts = [p.strip() for p in smi.stdout.strip().splitlines()[0].split(",")]
            if len(parts) >= 5:
                gpu_text = f"{parts[0]} | Util {parts[1]}% | VRAM {parts[2]}/{parts[3]} MiB | {parts[4]}°C"
    except Exception:
        pass

    _GPU_CACHE["ts"] = now
    _GPU_CACHE["is_training"] = is_training
    _GPU_CACHE["text"] = gpu_text
    return is_training, gpu_text


def _checkpoint_info(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {"exists": False, "path": str(path)}
    st = path.stat()
    return {
        "exists": True,
        "path": str(path),
        "size_kb": round(st.st_size / 1024.0, 1),
        "mtime": time.strftime("%H:%M:%S", time.localtime(st.st_mtime)),
        "age_s": round(max(0.0, time.time() - st.st_mtime), 1),
    }


def collect_status(run_dir: Path, target_steps: int) -> dict[str, Any]:
    history = _read_eval_history(run_dir)
    source_dir = run_dir
    if not history and FALLBACK_RUN_DIR.exists():
        fallback_hist = _read_eval_history(FALLBACK_RUN_DIR)
        if fallback_hist:
            history = fallback_hist
            source_dir = FALLBACK_RUN_DIR

    best_entry = max(history, key=lambda r: float(r.get("score", -1e9)), default=None)
    latest_entry = history[-1] if history else None
    is_training, gpu_text = _read_runtime_status()

    final_eval_path = run_dir / "final_eval.json"
    final_eval = None
    if final_eval_path.exists():
        try:
            final_eval = json.loads(final_eval_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            final_eval = None

    return {
        "run_dir": str(run_dir),
        "source_dir": str(source_dir),
        "target_steps": target_steps,
        "is_training": is_training,
        "gpu": gpu_text,
        "checkpoints": {
            "best": _checkpoint_info(run_dir / "best_model.zip"),
            "latest": _checkpoint_info(run_dir / "latest.zip"),
            "fallback_best": _checkpoint_info(FALLBACK_RUN_DIR / "best_model.zip"),
        },
        "history": history,
        "latest": latest_entry,
        "best": best_entry,
        "final_eval": final_eval,
        "server_time": time.strftime("%Y-%m-%d %H:%M:%S"),
    }


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Quadruped v12 — Màn hình Training & Cơ chế Thưởng Phạt</title>
  <style>
    :root {
      --bg: #0b1020;
      --panel: #121a2e;
      --panel-2: #17213a;
      --border: #263456;
      --text: #e6edf7;
      --muted: #93a4c7;
      --accent: #38bdf8;
      --green: #22c55e;
      --amber: #f59e0b;
      --red: #ef4444;
      --violet: #a78bfa;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 18px 22px 32px;
      background: radial-gradient(circle at top right, #162344 0%, var(--bg) 55%);
      color: var(--text);
      font-family: Inter, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      line-height: 1.45;
    }
    .container { max-width: 1440px; margin: 0 auto; }
    .header {
      display: flex;
      flex-wrap: wrap;
      justify-content: space-between;
      align-items: center;
      gap: 14px;
      padding: 16px 20px;
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 14px;
      margin-bottom: 16px;
    }
    .title h1 { margin: 0; font-size: 21px; font-weight: 700; letter-spacing: -0.01em; }
    .title .sub { color: var(--muted); font-size: 13px; margin-top: 3px; }
    .badges { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
    .pill {
      padding: 6px 12px;
      border-radius: 999px;
      font-size: 12px;
      font-weight: 600;
      border: 1px solid var(--border);
      background: var(--panel-2);
    }
    .pill.live { border-color: rgba(34,197,94,0.45); color: #86efac; background: rgba(34,197,94,0.12); }
    .pill.idle { border-color: rgba(245,158,11,0.45); color: #fcd34d; background: rgba(245,158,11,0.12); }

    .grid-top {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(220px, 1fr));
      gap: 12px;
      margin-bottom: 16px;
    }
    .stat-card {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 12px;
      padding: 14px 16px;
    }
    .stat-label { color: var(--muted); font-size: 12px; text-transform: uppercase; letter-spacing: 0.05em; }
    .stat-val { font-size: 24px; font-weight: 700; margin-top: 4px; }
    .stat-sub { color: var(--muted); font-size: 12px; margin-top: 4px; }
    .progress-wrap {
      width: 100%; height: 8px; background: #0d1426; border-radius: 999px;
      overflow: hidden; margin-top: 8px; border: 1px solid var(--border);
    }
    .progress-bar { height: 100%; background: linear-gradient(90deg, #38bdf8, #22c55e); width: 0%; transition: width 0.4s; }

    .section-title {
      font-size: 15px; font-weight: 700; margin: 18px 0 10px;
      display: flex; align-items: center; justify-content: space-between;
      color: #dbeafe;
    }
    .scenario-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(215px, 1fr));
      gap: 12px;
      margin-bottom: 16px;
    }
    .sc-card {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 12px;
      padding: 13px 15px;
    }
    .sc-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; }
    .sc-name { font-weight: 700; font-size: 14px; }
    .tag-ok { color: #86efac; background: rgba(34,197,94,0.16); padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700; }
    .tag-bad { color: #fca5a5; background: rgba(239,68,68,0.18); padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700; }
    .kv { display: flex; justify-content: space-between; font-size: 12.5px; margin: 3px 0; color: var(--muted); }
    .kv strong { color: var(--text); font-family: "JetBrains Mono", monospace; font-size: 12.5px; }

    .charts-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(420px, 1fr));
      gap: 14px;
      margin-bottom: 18px;
    }
    .panel {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 14px;
      padding: 15px 17px;
    }
    .panel h3 { margin: 0 0 10px; font-size: 14.5px; color: #e2e8f0; }

    .two-col {
      display: grid;
      grid-template-columns: 1.45fr 1fr;
      gap: 14px;
      align-items: start;
    }
    @media (max-width: 1080px) { .two-col { grid-template-columns: 1fr; } }

    table { width: 100%; border-collapse: collapse; font-size: 12.8px; }
    th, td {
      padding: 8px 10px;
      border-bottom: 1px solid var(--border);
      text-align: left;
      vertical-align: top;
    }
    th { color: #93c5fd; font-weight: 600; background: rgba(23, 33, 58, 0.75); }
    code {
      background: #0d1426;
      padding: 2px 6px;
      border-radius: 5px;
      border: 1px solid #1e2b4a;
      color: #7dd3fc;
      font-family: "JetBrains Mono", monospace;
      font-size: 11.8px;
    }
    .rew { color: #86efac; font-weight: 700; }
    .pen { color: #fca5a5; font-weight: 700; }
    .cond { color: #fcd34d; font-weight: 600; }
    .posture-box {
      background: var(--panel-2);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 11px 13px;
      margin-bottom: 10px;
      font-size: 13px;
    }
    .posture-box h4 { margin: 0 0 5px; font-size: 13.5px; color: #7dd3fc; }
    .hist-wrap { max-height: 280px; overflow-y: auto; }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">
      <div class="title">
        <h1>Quadruped v12 — Màn hình Training MuJoCo Warp & PPO</h1>
        <div class="sub">Robot 1.12 kg (12 MG996R servo, GPU Warp 2048 worlds + CPU MuJoCo Eval) | Cập nhật mỗi 1.5s</div>
      </div>
      <div class="badges">
        <span id="status-pill" class="pill idle">Đang tải...</span>
        <span id="gpu-pill" class="pill">GPU: ...</span>
        <span id="ckpt-pill" class="pill">Checkpoint: ...</span>
      </div>
    </div>

    <div class="grid-top">
      <div class="stat-card">
        <div class="stat-label">Tổng bước RL (Steps)</div>
        <div class="stat-val" id="m-steps">0</div>
        <div class="progress-wrap"><div class="progress-bar" id="m-prog"></div></div>
        <div class="stat-sub" id="m-prog-txt">0% mục tiêu</div>
      </div>
      <div class="stat-card">
        <div class="stat-label">Tốc độ Simulation + PPO</div>
        <div class="stat-val" id="m-sps">0 sps</div>
        <div class="stat-sub" id="m-elapsed">Thời gian chạy: 0s</div>
      </div>
      <div class="stat-card">
        <div class="stat-label">Điểm Đánh giá Tốt nhất (Best Score)</div>
        <div class="stat-val" id="m-best-score">—</div>
        <div class="stat-sub" id="m-best-step">Tại step —</div>
      </div>
      <div class="stat-card">
        <div class="stat-label">Checkpoint Mới nhất</div>
        <div class="stat-val" id="m-latest-score">—</div>
        <div class="stat-sub" id="m-ckpt-time">best_model.zip: —</div>
      </div>
    </div>

    <div class="section-title">
      <span>Kết quả Đánh giá Thực tế trên CPU MuJoCo (Checkpoint Mới nhất)</span>
      <span id="eval-source" style="font-size:12px;color:#93a4c7;"></span>
    </div>
    <div class="scenario-grid" id="scenario-grid"></div>

    <div class="charts-grid">
      <div class="panel">
        <h3>Biểu đồ Tổng điểm & Độ nghiêng khi Đẩy ngang (Push Recovery Tilt °)</h3>
        <svg id="chart-score" viewBox="0 0 600 210" width="100%" height="210"></svg>
      </div>
      <div class="panel">
        <h3>Biểu đồ Bám vận tốc (Slow 0.10 / Fast 0.24 m/s) & Chân chạm đất khi Đứng (%)</h3>
        <svg id="chart-vel" viewBox="0 0 600 210" width="100%" height="210"></svg>
      </div>
    </div>

    <div class="two-col">
      <div class="panel">
        <h3>Cơ chế Thưởng & Phạt (Reward & Penalty — <code>simulation/env_v12.py</code>)</h3>
        <table>
          <thead>
            <tr>
              <th>Hạng mục</th>
              <th>Loại</th>
              <th>Công thức & Hệ số chính xác (50 Hz)</th>
              <th>Ý nghĩa hành vi</th>
            </tr>
          </thead>
          <tbody>
            <tr>
              <td><strong>Alive (giảm câu giờ)</strong></td>
              <td><span class="rew">+Thưởng</span></td>
              <td><code>+0.15</code> mỗi bước (tương phản <code>-8.0</code> khi ngã)</td>
              <td>Ngăn mánh "đi rề rề ăn điểm sống lâu", ép phải bám tốc độ thật</td>
            </tr>
            <tr>
              <td><strong>Bám vận tốc (vx, vy)</strong></td>
              <td><span class="rew">+Thưởng</span> / <span class="pen">-Phạt</span></td>
              <td><code>+3.5·exp(-e²/0.020) - 5.5·√(e²+10⁻⁶)</code></td>
              <td>Mở rộng vùng hút tốc độ &amp; kéo mạnh khi đi chậm/sai (60% mặt phẳng + 40% địa hình)</td>
            </tr>
            <tr>
              <td><strong>Bám xoay Yaw (ωz)</strong></td>
              <td><span class="rew">+Thưởng</span> / <span class="pen">-Phạt</span></td>
              <td><code>+1.6·exp(-(ωz - cmd_z)² / 0.04) - 0.8·|ωz - cmd_z|</code></td>
              <td>Giữ hướng thẳng hoặc rẽ trái/phải đúng lệnh</td>
            </tr>
            <tr>
              <td><strong>Chống nghiêng &amp; Giảm chấn thân</strong></td>
              <td><span class="pen">-Phạt</span></td>
              <td><code>-18·g² - 4|g|</code>, <code>-0.35·(ωx²+ωy²)</code>, <code>-2.0·vz²</code></td>
              <td>Khóa lưng phẳng, triệt tiêu lắc lư roll/pitch/nẩy mà vẫn giữ tốc độ chạy; nới khi bị đẩy</td>
            </tr>
            <tr>
              <td><strong>Giữ chiều cao &amp; Giảm chấn Servo</strong></td>
              <td><span class="pen">-Phạt</span></td>
              <td><code>-28.0·(z - z_ref)²</code> (<code>kp=15/19, kv=0.9/1.1, damp=0.08</code>)</td>
              <td>Nhún hấp thụ xung lực mềm mại như chó thật (hạ <code>2.4 cm</code> khi đỡ đẩy ngang)</td>
            </tr>
            <tr>
              <td><strong>Khóa tư thế (Q_REST → Q_HOME)</strong></td>
              <td><span class="pen">-Phạt</span></td>
              <td><code>-2.8·‖q - q_ref‖²</code> (đứng) | <code>-0.015</code> (đi/đỡ ngã)</td>
              <td>Đứng thẳng êm đúng <code>0.1815 m</code>, không gồng lệch gối/tiêu dòng chờ MG996R</td>
            </tr>
            <tr>
              <td><strong>Biên độ Action &amp; Chống trượt sàn</strong></td>
              <td><span class="pen">-Phạt</span></td>
              <td><code>-0.35·‖a‖²</code> (đứng) | <code>r_slip: {-3.5 | -0.80}·Σv_foot²</code></td>
              <td>Khóa 4 bàn chân bám chắc xuống đất, triệt tiêu kéo lê chân khi đi bộ &amp; quay vòng</td>
            </tr>
            <tr>
              <td><strong>Độ mượt, Dòng giữ &amp; Sim-to-Real</strong></td>
              <td><span class="pen">-Phạt</span></td>
              <td><code>-0.042·‖Δa‖² - {0.012|0.0015}·‖τ‖²</code> + <code>domain_rand</code></td>
              <td>Chịu trễ PWM 20ms, sai số horn ±1°, nhiễu IMU/khớp, sụt áp pin &amp; lệch tải pin</td>
            </tr>
            <tr>
              <td><strong>Đi bộ chậm 4 nhịp (Walk4 IK)</strong></td>
              <td><span class="rew">+Thưởng</span></td>
              <td><code>stride_matched</code> + <code>+0.90·3foot + 0.35·all4 - 1.35·≥2air</code></td>
              <td>Dáng chó 4 nhịp thực <code>BR→FR→BL→FL</code> (<code>fc ~75%</code>), bước khớp 1:1 tốc độ đất</td>
            </tr>
            <tr>
              <td><strong>Chạy nhanh &amp; Rẽ cung tròn (Trot + Yaw)</strong></td>
              <td><span class="rew">+Thưởng</span></td>
              <td><code>+1.8·swing + 3.5·clear + 0.55·trot_pair + sh_yaw</code></td>
              <td>Quét vai tiếp tuyến theo tâm xoay CoM giúp vào cua trái/phải mượt không cà chân</td>
            </tr>
            <tr>
              <td><strong>Đứng yên 4 chân</strong></td>
              <td><span class="rew">+Thưởng</span> / <span class="pen">-Phạt</span></td>
              <td><code>+1.20·all_4_planted - 2.00·airborne_feet</code></td>
              <td>Khóa 4 bàn chân chạm đất, dẹp dậm tại chỗ và giảm dòng giữ tĩnh về ~0.1–0.2 Nm</td>
            </tr>
            <tr>
              <td><strong>Khuỵu &amp; Đỡ ngã / Tự bật dậy (V12)</strong></td>
              <td><span class="cond">Phản xạ kép</span></td>
              <td><code>tilt-gated 2.95Hz sidestep</code> + <code>Fall→Floor→Getup</code></td>
              <td>Không kích nhầm khi đi bộ/rẽ; nếu ngã sẽ ngã hẳn xuống sàn rồi tự lật bên/khuỵu đứng dậy</td>
            </tr>
            <tr>
              <td><strong>Ngã / Kết thúc sớm</strong></td>
              <td><span class="pen">-Phạt nặng</span></td>
              <td><code>-8.0</code> nếu <code>z_rel &lt; 0.080m</code>, nghiêng <code>&gt; ~49°</code>, chạm bụng, hoặc NaN</td>
              <td>Tạo ranh giới phạt gắt hơn 50× thưởng <code>+0.15</code> mỗi bước sống sót</td>
            </tr>
          </tbody>
        </table>
      </div>

      <div class="panel">
        <h3>Tư thế Chuẩn, Giảm chấn &amp; Đấu trường 15 Robot (V10 Multi-Robot)</h3>
        <div class="posture-box">
          <h4>0. Nghỉ &amp; Đứng dậy (<code>Q_REST</code> → <code>Q_HOME</code>, <code>1.30 s</code>)</h4>
          Cả 4 chân cùng hướng gối sau (<code>hip ±70°, knee ±125°</code>), đứng dậy êm từ sàn <code>0.107 → 0.183 m</code> và cân chân đúng tâm khối (<code>-14 mm</code>).
        </div>
        <div class="posture-box">
          <h4>1–3. Đứng yên, Đi 4 nhịp, Trot Giảm chấn &amp; Rẽ Trái/Phải (<code>climb=0</code>)</h4>
          Quỹ đạo cycloid <code>sin²</code> + Trot gối đất <code>44%</code> + khớp giảm chấn (<code>d=0.12</code>, vai <code>kp=26/kv=1.5</code>) + xoay vòng <strong>Rẽ Trái / Rẽ Phải / Slalom</strong> mượt tới <code>±0.65 rad/s</code>.
        </div>
        <div class="posture-box">
          <h4>4. Leo Cầu Thang &amp; Địa hình Gồ Ghề (<code>climb=1</code>, 15-Robot Arena)</h4>
          15 robot chạy song song: nhóm rẽ trái/phải &amp; slalom, nhóm leo bậc thang <code>1.6–1.8 cm</code>, khối gồ ghề <code>1.9 cm</code> và dốc <code>±8.5°</code> với bước nhấc <code>+54–58 mm</code>.
        </div>
        <div class="posture-box">
          <h4>5. Chịu đẩy sườn (Lateral Push <code>4.5–7.2 N, 0.20 s</code>)</h4>
          Trạng thái <code>disturbed</code> nới khóa để bước ngang chống ngã kể cả khi đang đi hoặc sau khi xuống dốc.
        </div>

        <h3 style="margin-top:16px;">Lịch sử Các lần Đánh giá Gần đây</h3>
        <div class="hist-wrap">
          <table>
            <thead>
              <tr><th>Steps</th><th>SPS</th><th>Stand fc</th><th>Slow vx</th><th>Fast vx</th><th>Push 6.5N</th><th>Score</th></tr>
            </thead>
            <tbody id="hist-tbody"></tbody>
          </table>
        </div>
      </div>
    </div>
  </div>

  <script>
    function fmtNum(n) { return Number(n || 0).toLocaleString("en-US"); }

    function renderCard(title, sc, subtitle) {
      if (!sc) return "";
      const fell = Boolean(sc.fell);
      const badge = fell ? '<span class="tag-bad">NGÃ</span>' : '<span class="tag-ok">ĐẠT</span>';
      return `
        <div class="sc-card">
          <div class="sc-head">
            <div>
              <div class="sc-name">${title}</div>
              <div style="font-size:11.5px;color:#93a4c7;">${subtitle}</div>
            </div>
            ${badge}
          </div>
          <div class="kv"><span>Vận tốc TB (vx)</span><strong>${Number(sc.mean_vx).toFixed(4)} m/s</strong></div>
          <div class="kv"><span>Quãng đường</span><strong>${Number(sc.dist_m).toFixed(3)} m</strong></div>
          <div class="kv"><span>Nghiêng tối đa</span><strong>${Number(sc.max_tilt_deg).toFixed(2)}°</strong></div>
          <div class="kv"><span>Chân chạm đất</span><strong>${(Number(sc.foot_contact_frac)*100).toFixed(1)}%</strong></div>
          <div class="kv"><span>Chiều cao TB</span><strong>${Number(sc.mean_z_m).toFixed(4)} m</strong></div>
          <div class="kv"><span>Nhấc chân (mm)</span><strong>${sc.paw_clear_mm ? sc.paw_clear_mm.join("/") : "—"}</strong></div>
          <div class="kv"><span>Torque |τ| TB</span><strong>${Number(sc.mean_abs_tau).toFixed(3)} N·m</strong></div>
        </div>
      `;
    }

    function drawLineChart(svgId, seriesList, yLabel, refLines = []) {
      const svg = document.getElementById(svgId);
      const W = 600, H = 210, padL = 46, padR = 16, padT = 18, padB = 28;
      const plotW = W - padL - padR, plotH = H - padT - padB;
      const allPts = seriesList.flatMap(s => s.pts);
      if (allPts.length === 0) {
        svg.innerHTML = `<text x="${W/2}" y="${H/2}" text-anchor="middle" fill="#93a4c7" font-size="13">Đang chờ checkpoint đầu tiên (~786k steps)...</text>`;
        return;
      }
      const xs = allPts.map(p => p.x);
      let ys = allPts.map(p => p.y).concat(refLines.map(r => r.y));
      const minX = Math.min(...xs), maxX = Math.max(...xs) === minX ? minX + 1 : Math.max(...xs);
      let minY = Math.min(...ys), maxY = Math.max(...ys);
      if (maxY - minY < 1e-6) { minY -= 0.5; maxY += 0.5; }
      const marginY = (maxY - minY) * 0.12;
      minY -= marginY; maxY += marginY;

      const sx = x => padL + ((x - minX) / (maxX - minX)) * plotW;
      const sy = y => padT + plotH - ((y - minY) / (maxY - minY)) * plotH;

      let out = `<rect x="${padL}" y="${padT}" width="${plotW}" height="${plotH}" fill="#0d1426" stroke="#223051" rx="4"/>`;
      for (let i = 0; i <= 4; i++) {
        const yv = minY + (maxY - minY) * (i / 4);
        const yy = sy(yv);
        out += `<line x1="${padL}" y1="${yy}" x2="${padL+plotW}" y2="${yy}" stroke="#1c2745" stroke-dasharray="3,3"/>`;
        out += `<text x="${padL-6}" y="${yy+4}" text-anchor="end" fill="#93a4c7" font-size="10">${yv.toFixed(1)}</text>`;
      }
      for (const r of refLines) {
        const yy = sy(r.y);
        out += `<line x1="${padL}" y1="${yy}" x2="${padL+plotW}" y2="${yy}" stroke="${r.color}" stroke-width="1.2" stroke-dasharray="5,4"/>`;
      }
      seriesList.forEach((s, idx) => {
        if (!s.pts.length) return;
        const d = s.pts.map((p, i) => `${i===0?'M':'L'}${sx(p.x).toFixed(1)},${sy(p.y).toFixed(1)}`).join(" ");
        out += `<path d="${d}" fill="none" stroke="${s.color}" stroke-width="2.3"/>`;
        s.pts.forEach(p => {
          out += `<circle cx="${sx(p.x).toFixed(1)}" cy="${sy(p.y).toFixed(1)}" r="3.2" fill="${s.color}"/>`;
        });
        out += `<rect x="${padL + 8 + idx * 145}" y="4" width="10" height="10" rx="2" fill="${s.color}"/>`;
        out += `<text x="${padL + 22 + idx * 145}" y="13" fill="#cbd5e1" font-size="11">${s.label}</text>`;
      });
      out += `<text x="${padL}" y="${H-6}" fill="#93a4c7" font-size="10">${(minX/1e6).toFixed(2)}M</text>`;
      out += `<text x="${padL+plotW}" y="${H-6}" text-anchor="end" fill="#93a4c7" font-size="10">${(maxX/1e6).toFixed(2)}M steps</text>`;
      svg.innerHTML = out;
    }

    async function refresh() {
      try {
        const res = await fetch("/api/status", { cache: "no-store" });
        const data = await res.json();
        const pill = document.getElementById("status-pill");
        pill.textContent = data.is_training ? "TRAINING ĐANG CHẠY (GPU WARP)" : "ĐÃ XONG / TẠM DỪNG";
        pill.className = "pill " + (data.is_training ? "live" : "idle");

        document.getElementById("gpu-pill").textContent = "GPU: " + data.gpu;
        const bestCk = data.checkpoints.best.exists ? data.checkpoints.best : data.checkpoints.fallback_best;
        document.getElementById("ckpt-pill").textContent = bestCk.exists
          ? `Model: ${bestCk.path.split('/').slice(-2).join('/')} (${bestCk.mtime})`
          : "Model: Đang khởi tạo...";

        const latest = data.latest;
        const best = data.best;
        const curSteps = latest ? latest.steps : 0;
        const pct = Math.min(100, (curSteps / Math.max(1, data.target_steps)) * 100);
        document.getElementById("m-steps").textContent = fmtNum(curSteps);
        document.getElementById("m-prog").style.width = pct.toFixed(1) + "%";
        document.getElementById("m-prog-txt").textContent = `${pct.toFixed(1)}% / ${fmtNum(data.target_steps)} steps`;
        document.getElementById("m-sps").textContent = latest ? `${fmtNum(latest.steps_per_s)} sps` : "—";
        document.getElementById("m-elapsed").textContent = latest ? `Thời gian chạy: ${latest.elapsed_s}s` : "Đang chờ log...";
        document.getElementById("m-best-score").textContent = best ? Number(best.score).toFixed(4) : "—";
        document.getElementById("m-best-step").textContent = best ? `Tại ${fmtNum(best.steps)} steps` : "—";
        document.getElementById("m-latest-score").textContent = latest ? Number(latest.score).toFixed(4) : "—";
        document.getElementById("m-ckpt-time").textContent = data.checkpoints.best.exists
          ? `best_model.zip lúc ${data.checkpoints.best.mtime} (${data.checkpoints.best.age_s}s trước)`
          : "Đang chờ checkpoint mới...";

        document.getElementById("eval-source").textContent = `Nguồn: ${data.source_dir}`;
        const showEval = data.final_eval || latest;
        if (showEval) {
          document.getElementById("scenario-grid").innerHTML = [
            showEval.stand_up ? renderCard("0. Đứng dậy (Stand Up)", showEval.stand_up, `Nằm Q_REST → Đứng Q_HOME (z=${Number(showEval.stand_up.end_z_m||0).toFixed(3)} m)`) : "",
            renderCard("1. Đứng yên (Stand)", showEval.stand, `Mục tiêu vx=0, trượt=${showEval.stand.slip_mm_s ?? 0}mm/s`),
            renderCard("2. Đi chậm (Slow)", showEval.slow_walk, `Mục tiêu vx=0.10 | trượt=${showEval.slow_walk.slip_mm_s ?? 0}mm/s`),
            renderCard("3. Đi nhanh (Fast)", showEval.fast_walk, `Mục tiêu vx=0.24 | trượt=${showEval.fast_walk.slip_mm_s ?? 0}mm/s`),
            renderCard("4. Đẩy sườn 5.5 N", showEval["push_5.5N"], "Lực 5.5 N trong 0.20s"),
            renderCard("5. Đẩy sườn 6.5 N (0.24s)", showEval["push_6.5N"], `Đẩy mạnh 6.5 N (dịch ngang ${showEval["push_6.5N"].max_lat_disp_mm ?? 0} mm)`),
            showEval["push_7.6N"] ? renderCard("5b. Đẩy nặng 7.6 N (0.24s)", showEval["push_7.6N"], `Lực đánh đổ tượng gỗ (dịch ngang ${showEval["push_7.6N"].max_lat_disp_mm ?? 0} mm)`) : "",
            renderCard("6. Đẩy khi đang đi", showEval["push_5.0N_walk"], "Đi 0.16 m/s + đẩy 5.0 N"),
            showEval.turn_left ? renderCard("7. Rẽ trái (Turn L)", showEval.turn_left, `Mục tiêu wz=+0.30 (đạt ${(showEval.turn_left.mean_wz||0).toFixed(2)} rad/s)`) : "",
            showEval.turn_right ? renderCard("7b. Rẽ phải (Turn R)", showEval.turn_right, `Mục tiêu wz=-0.30 (đạt ${(showEval.turn_right.mean_wz||0).toFixed(2)} rad/s)`) : "",
            showEval.lat_left ? renderCard("8. Bước ngang (Lat L)", showEval.lat_left, `Mục tiêu vy=+0.08 (đạt ${(showEval.lat_left.mean_vy||0).toFixed(3)} m/s)`) : "",
            showEval.lat_right ? renderCard("8b. Bước ngang (Lat R)", showEval.lat_right, `Mục tiêu vy=-0.08 (đạt ${(showEval.lat_right.mean_vy||0).toFixed(3)} m/s)`) : "",
            showEval.stairs ? renderCard("9. Leo Bậc Thang (Stairs)", showEval.stairs, `5 bậc lên/xuống 1.6cm (z_max=${Number(showEval.stairs.max_z_m||0).toFixed(3)} m)`) : "",
            showEval.uneven ? renderCard("10. Địa hình Gồ Ghề (Uneven)", showEval.uneven, `Các khối so le 1.0–1.8 cm`) : "",
            showEval.ramp ? renderCard("11. Leo Dốc ±7.5° (Ramp)", showEval.ramp, `Lên & xuống dốc (z_max=${Number(showEval.ramp.max_z_m||0).toFixed(3)} m)`) : "",
          ].join("");
        }

        const hist = data.history || [];
        drawLineChart("chart-score", [
          { label: "Score", color: "#38bdf8", pts: hist.map(h => ({ x: h.steps, y: h.score })) },
          { label: "Push 6.5N Tilt (°)", color: "#f59e0b", pts: hist.map(h => ({ x: h.steps, y: h["push_6.5N"].max_tilt_deg })) },
        ], "Value");
        drawLineChart("chart-vel", [
          { label: "Slow vx (m/s)", color: "#22c55e", pts: hist.map(h => ({ x: h.steps, y: h.slow_walk.mean_vx })) },
          { label: "Fast vx (m/s)", color: "#a78bfa", pts: hist.map(h => ({ x: h.steps, y: h.fast_walk.mean_vx })) },
          { label: "Stand fc", color: "#38bdf8", pts: hist.map(h => ({ x: h.steps, y: h.stand.foot_contact_frac })) },
        ], "Val", [
          { y: 0.10, color: "#22c55e" },
          { y: 0.24, color: "#a78bfa" },
          { y: 1.00, color: "#38bdf8" },
        ]);

        const tbody = document.getElementById("hist-tbody");
        tbody.innerHTML = [...hist].reverse().map(h => `
          <tr>
            <td><strong>${fmtNum(h.steps)}</strong></td>
            <td>${fmtNum(h.steps_per_s)}</td>
            <td>${(h.stand.foot_contact_frac*100).toFixed(0)}%</td>
            <td>${h.slow_walk.mean_vx.toFixed(3)}</td>
            <td>${h.fast_walk.mean_vx.toFixed(3)}</td>
            <td>${h["push_6.5N"].fell ? '<span class="tag-bad">NGÃ</span>' : `${h["push_6.5N"].max_tilt_deg.toFixed(1)}°`}</td>
            <td><strong>${Number(h.score).toFixed(3)}</strong></td>
          </tr>
        `).join("");
      } catch (e) {
        console.error(e);
      }
    }
    refresh();
    setInterval(refresh, 1500);
  </script>
</body>
</html>
"""


class MonitorHandler(BaseHTTPRequestHandler):
    run_dir: Path = DEFAULT_RUN_DIR
    target_steps: int = 5_500_000

    def log_message(self, format: str, *args: Any) -> None:
        return

    def do_GET(self) -> None:
        if self.path.startswith("/api/status"):
            payload = json.dumps(collect_status(self.run_dir, self.target_steps)).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return

        body = HTML_PAGE.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main() -> None:
    parser = argparse.ArgumentParser(description="Live training monitor web server for quadruped_v12")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--run-dir", type=Path, default=DEFAULT_RUN_DIR)
    parser.add_argument("--target-steps", type=int, default=5_500_000)
    args = parser.parse_args()

    MonitorHandler.run_dir = args.run_dir
    MonitorHandler.target_steps = args.target_steps
    server = ThreadingHTTPServer((args.host, args.port), MonitorHandler)
    print(f"Training monitor live at http://{args.host}:{args.port} (run_dir={args.run_dir})", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
