# Hướng Dẫn Vận Hành & Huấn Luyện Robot 4 Chân (`quadruped_v12` - MuJoCo + GPU RL V12)

Tài liệu này tổng hợp cấu trúc mã nguồn, cách bật/tắt hệ thống huấn luyện liên tục trên GPU, cách mở lại màn hình 3D & Web Dashboard sau khi đóng máy, cũng như thông số vật lý và cơ chế thưởng/phạt hiện hành (**V12**).

---

## 1. Cấu trúc thư mục mô phỏng (`simulation/`)

| Thành phần | Đường dẫn | Vai trò |
|---|---|---|
| Python môi trường | `simulation/.venv-warp/bin/python` | Python venv cài sẵn `mujoco`, `mujoco_warp`, `warp`, `torch`, `stable-baselines3` |
| Build MJCF từ URDF | `simulation/build_mjcf.py` | Đọc `full_robot_servo_direct_v12/urdf/quadruped_v12.urdf`, tạo 3 file XML vào `simulation/build/` |
| Địa hình & 15 robot | `simulation/terrain.py` | Định nghĩa `TerrainBox`, `TerrainHeightMap`, danh sách 15 robot (`ARENA_ROBOTS`) |
| Môi trường RL & IK | `simulation/env_v12.py` | `WarpQuadrupedEnv` (GPU), `CpuQuadrupedEnv`, `MultiRobotArenaEnv` (15 robot), `SharedLogic` (`OBS_DIM=51`) |
| Huấn luyện PPO GPU | `simulation/train_v12.py` | Train liên tục theo chunk `2,000,000` steps, tự lưu `latest.zip` / `best_model.zip` & đánh giá |
| Trình xem 3D MuJoCo | `simulation/live_viewer.py` | Mở cửa sổ MuJoCo tối đa màn hình (mặc định Arena 15 robot), hot-reload model mới mỗi `2s` |
| Web Monitor Server | `simulation/monitor_server.py` | Server HTTP theo dõi biểu đồ, điểm số & trạng thái tại `http://127.0.0.1:8765` |
| Bộ kiểm tra 23 bài | `simulation/eval_suite.py` | Chạy đánh giá toàn diện 23 kịch bản (`--json-out` xuất kết quả JSON) |
| Script chạy gộp | `simulation/start_continuous_training.sh` | Bật đồng thời Monitor + Viewer + Training liên tục |

### Thư mục checkpoint (`simulation/runs/`)
- `simulation/runs/v12_locomotion/`: Thư mục chạy chính đang dùng:
  - `best_model.zip`: Checkpoint đạt `score` cao nhất (dùng cho Viewer & tiếp tục train).
  - `latest.zip`: Checkpoint lưu gần nhất mỗi kỳ eval (`>= 393,216` steps).
  - `eval_history.jsonl`: Lịch sử toàn bộ các mốc đánh giá (đọc bởi Web Monitor & Viewer).
  - `eval_suite_23.json`: Kết quả chạy `eval_suite.py`.
- `simulation/runs/v12_locomotion_v10_peak26/`: Bản sao lưu mốc đỉnh V10 (`393,216` steps, `score = 26.3207`).
- `simulation/runs/v12_locomotion_v10_1/`: Bản sao lưu đợt V10.1 trước khi nâng cấp sang V11.
- `simulation/runs/v12_locomotion_v11/`: Bản sao lưu đợt V11 (`6,389,760` steps, `score = 26.7284`) trước khi nâng cấp lên V12.

---

## 2. Cách bật lại toàn bộ hệ thống (sau khi đóng cửa sổ hoặc khởi động lại máy)

Chạy từ thư mục gốc `/home/vinh/Desktop/Quadruped_Robot` (mở các tab terminal riêng hoặc thêm `&` để chạy nền):

### Bước 1: Mở Web Dashboard (`http://127.0.0.1:8765`)
```bash
/home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python -u \
  /home/vinh/Desktop/Quadruped_Robot/simulation/monitor_server.py \
  --port 8765 \
  --run-dir /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion \
  --target-steps 10000000
```
Sau đó mở trình duyệt vào `http://127.0.0.1:8765` (tự động cập nhật mỗi 2 giây).

### Bước 2: Mở màn hình MuJoCo 3D Arena 15 robot
```bash
env -u WAYLAND_DISPLAY DISPLAY=:0 \
  /home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python -u \
  /home/vinh/Desktop/Quadruped_Robot/simulation/live_viewer.py \
  --run-dir /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion \
  --scenario arena
```
> **Lưu ý trên Ubuntu Wayland:** Luôn giữ `env -u WAYLAND_DISPLAY DISPLAY=:0` khi gọi `live_viewer.py` để GLFW mở cửa sổ qua X11/XWayland ổn định, tránh lỗi mất hiển thị hoặc crash Wayland. Nếu chạy qua script vòng lặp tự khởi động lại khi lỡ đóng cửa sổ:
> ```bash
> while true; do env -u WAYLAND_DISPLAY DISPLAY=:0 /home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python -u /home/vinh/Desktop/Quadruped_Robot/simulation/live_viewer.py --run-dir /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion --scenario arena; sleep 1; done
> ```

### Bước 3: Chạy tiếp GPU Training liên tục (nối từ checkpoint tốt nhất hiện có)
- Nếu muốn nối tiếp giữ điểm cao nhất ở **`best_model.zip`**:
```bash
/home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python -u \
  /home/vinh/Desktop/Quadruped_Robot/simulation/train_v12.py \
  --train --continuous --chunk-steps 2000000 --worlds 1024 \
  --model /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion/best_model.zip \
  --run-dir /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion
```
- Nếu muốn nối tiếp đúng trạng thái vừa dừng gần nhất, đổi `--model` sang `.../latest.zip`.
- Khi có `best_model.zip` mới tốt hơn, `live_viewer.py` sẽ tự động hot-reload trong vòng ~2 giây mà không cần tắt cửa sổ 3D.

### Chạy gộp bằng script có sẵn
```bash
cd /home/vinh/Desktop/Quadruped_Robot/simulation
./start_continuous_training.sh
```
*(Ghi chú: `start_continuous_training.sh` hiện đang truyền `--push-force 6.2` cho viewer; nếu muốn lực đẩy mặc định `7.6 N` của V11, hãy dùng lệnh ở Bước 2 hoặc chỉnh cờ `--push-force` trong script.)*

---

## 3. Cách dừng tiến trình an toàn

- Nếu chạy trong terminal tương tác: nhấn **`Ctrl + C`** (trình train sẽ lưu lại `latest.zip` trước khi thoát).
- Nếu các tiến trình đang chạy nền, dừng gọn bằng:
```bash
pkill -f "simulation/train_v12.py"
pkill -f "simulation/live_viewer.py"
pkill -f "simulation/monitor_server.py"
```
Toàn bộ checkpoint (`best_model.zip`, `latest.zip`, `eval_history.jsonl`) đều được giữ nguyên trong `simulation/runs/v12_locomotion/` để lần sau mở lại và chạy tiếp ngay.

---

## 4. Điều khiển Viewer 3D & Các chế độ xem / kiểm tra

### Thao tác trong cửa sổ MuJoCo 3D
- **Chuột trái kéo:** Xoay góc camera 3D.
- **Chuột phải kéo (hoặc `Shift` + kéo):** Di chuyển (pan) camera qua lại giữa 3 cột robot.
- **Cuộn chuột:** Phóng to / thu nhỏ.
- **Nháy đúp chuột vào một robot:** Khóa bám theo robot đó; nháy đúp ra nền để thả camera.
- **Phím `Tab`:** Ẩn / hiện bảng điều khiển 2 bên của MuJoCo (mặc định đang ẩn để khung nhìn 3D rộng tối đa).

### Xem riêng từng kịch bản (`live_viewer.py --scenario ...`)
Các giá trị `--scenario` hợp lệ: `arena` (mặc định, 15 robot), `demo`, `getup` (thả ngã bên trái/phải/bụng/đẩy ngã hẳn 9.5 N để xem cách tự bật dậy), `stairs`, `uneven`, `ramp`, `stand`, `slow`, `fast`, `push`.

Ví dụ xem riêng 1 robot ở bài đẩy ngang với lực `7.6 N`:
```bash
env -u WAYLAND_DISPLAY DISPLAY=:0 \
  /home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python \
  /home/vinh/Desktop/Quadruped_Robot/simulation/live_viewer.py \
  --scenario push --push-force 7.6
```

### Đánh giá định lượng model
- Chạy nhanh bộ đánh giá mặc định của trainer:
```bash
/home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python \
  /home/vinh/Desktop/Quadruped_Robot/simulation/train_v12.py \
  --eval --model /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion/best_model.zip
```
- Chạy đầy đủ **23 kịch bản** (`eval_suite.py`) và lưu JSON:
```bash
/home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python \
  /home/vinh/Desktop/Quadruped_Robot/simulation/eval_suite.py \
  --model /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion/best_model.zip \
  --json-out /home/vinh/Desktop/Quadruped_Robot/simulation/runs/v12_locomotion/eval_suite_23.json
```

### Build lại MJCF khi sửa URDF / độ cứng khớp / địa hình
Mỗi khi thay đổi `quadruped_v12.urdf`, `simulation/build_mjcf.py`, hoặc `simulation/terrain.py`, chạy lại:
```bash
/home/vinh/Desktop/Quadruped_Robot/simulation/.venv-warp/bin/python \
  /home/vinh/Desktop/Quadruped_Robot/simulation/build_mjcf.py
```

---

## 5. Bố trí Đấu trường 15 Robot (`arena`)

| Cột | Robot | Nhiệm vụ chính |
|---|---|---|
| **Cột A** (`X = -3.25 .. -0.30`) | `R0` Cyan | Rẽ trái liên tục (`vx=0.13, wz=+0.52`) |
| | `R1` Magenta | Rẽ phải liên tục (`vx=0.13, wz=-0.52`) |
| | `R2` Red | Slalom lách trái/phải quanh 3 cọc cam |
| | `R3` Teal | Xoay tại chỗ trái/phải + bước ngang trái/phải |
| | `R4` Lime | Tuần tra đi thẳng kết hợp rẽ phải/rẽ trái |
| **Cột B** (`X = -0.25 .. +3.05`) | `R5` Blue | Leo lên & bước xuống cầu thang 5 bậc (`1.6 cm/bậc`) |
| | `R6` Orange | Đi qua dải khối gồ ghề so le (`1.0–1.8 cm`) |
| | `R7` Green | Lên/xuống dốc `±7.5°` + chịu đẩy ngang `5.8 N` |
| | `R8` Gold | Chạy Trot `0.22 m/s` vượt gờ giảm tốc |
| | `R9` Violet | Trình diễn chu trình: `Q_REST` → Đứng dậy → Đứng → Walk4 → Rẽ L/R → Trot → Đẩy `7.6 N` → **Ngã hẳn xuống sàn & Bật dậy (`9.5 N` / nghiêng bên `±90°`)** → Nằm |
| **Cột C** (`X = +3.15 .. +6.35`) | `R10` Indigo | Cầu thang cao hơn (`1.8 cm/bậc`) |
| | `R11` Coral | Địa hình gồ ghề cao (`1.9 cm`) |
| | `R12` Emerald | Dốc lớn hơn (`8.5°`) + đẩy ngang `6.0 N` |
| | `R13` Pink | Chạy nhanh + uốn slalom |
| | `R14` Ice | Đi bộ 4 nhịp + rẽ Trái/Phải + đẩy ngang `7.4 N (0.24s)` |

---

## 6. Thông số Vật lý, Học máy & Cơ chế Thưởng/Phạt (V12)

- **Robot `quadruped_v12`:** Tổng khối lượng **`1.1206 kg`**, 12 khớp servo (3 khớp/chân `shoulder, hip, knee`, cả 4 chân gập gối về sau `+hip, -knee`), giới hạn góc URDF vai `±15°` (`±0.2618 rad`), đùi `±70°`, gối `±125°`, mô-men servo `±1.5 N·m`.
- **Độ đàn hồi & giảm chấn servo (`simulation/build_mjcf.py`):**
  - Khớp: `armature = 0.004`, `damping = 0.08`, `frictionloss = 0.02`.
  - Servo PD: đùi/gối `kp = 15.0, kv = 0.90`; vai `kp = 19.0, kv = 1.10`.
- **Tần số điều khiển & quan sát:** `50 Hz` (`control_dt = 0.02s`, `10` bước vật lý `0.002s`), observation `51` chiều, `ACTION_SCALE = [0.32, 0.42, 0.54]`, giới hạn bước lệnh servo `MAX_CTRL_STEP = 0.13 rad/step`.
- **Phân bổ kịch bản train GPU (`1024` worlds song song):** `60%` mặt phẳng / `18%` cầu thang / `12%` gồ ghề / `10%` dốc; lực đẩy ngang khi đứng **`5.2–8.4 N` trong `0.24s`**, khi đang đi **`4.5–7.2 N` trong `0.20s`**.
- **Sim-to-Real Domain Randomization (`domain_rand=True`):** Ngẫu nhiên độ trễ lệnh PWM `0 / 20 ms`, lệch spline horn servo `±1°`, sụt áp/tải servo (`0.84–1.06×`), lệch tải/pin trên thân (`Fx ±0.32N, Fy ±0.22N, Fz -0.65..+0.40N`), nhiễu IMU + góc khớp, và suy giảm/blind `lin_vel` (`14%` dropout) để không phụ thuộc Vicon ngoài đời thực.
- **Quỹ đạo IK & Chống trượt chân (`_trot_reference` + `r_slip`):** Bước chân `walk4`/`trot` khớp 1:1 tốc độ mặt sàn (`stride = 0.5·vx·(1-swf)/f`), quét vai tiếp tuyến khi quay (`sh_yaw`) tránh cà chân ngang, đứng yên khớp `stand_height_target = 0.1815 m`, cộng phạt `r_slip` tốc độ trượt bàn chân lúc chạm sàn.
- **Cơ chế chống đẩy ngang & Tự bật dậy sau khi ngã (`V12`):**
  - **Đỡ ngã chủ động (`tilt-gated`):** khi đang đi chỉ kích hoạt nếu thực sự nghiêng (`tilt² > 0.045` hoặc `|vy_err| > 0.22 & tilt² > 0.015`); khi đứng bị đẩy bật `recover_timer = 32` (`0.48s` khuỵu `-2.4 cm` + bước chéo `2.95 Hz` Raibert sidestep + `0.16s` thu 4 chân đứng yên).
  - **Nếu ngã hẳn (`tilt > 49°` hoặc chạm thân):** không teleport reset giữa chừng; trong khoảng `52°–125°` (`22` bước đầu) duỗi chống đỡ ngang (`_GETUP_BRACE`) chặn lăn ngửa lên `180°` (bắt được đẩy ngang tới `±7.5 N`), sau đó **vặn mình sang ngang** (`_GETUP_SIDE_*`) lật về sấp và đứng dậy (`~1.26–1.30s`); nếu ngửa phẳng lưng `>125°` sẽ ưỡn và vung chân vặn mình L/R (`_GETUP_ARCH → _GETUP_BACK_TWIST`).
- **Đánh giá công bằng (`evaluate_scenarios` & `eval_suite.py`):** Kiểm tra `26` kịch bản đi/xoay/đẩy/địa hình + stress-test phần cứng (`μ=0.50`, trễ PWM `20ms`, blind `lin_vel`, nhiễu IMU) + `4` bài ngã thật.
- **Tóm tắt Thưởng / Phạt & Siêu tham số PPO:**
  - `+0.15` alive mỗi bước; phạt ngã `-8.0` (khi `z_rel < 0.080 m`, nghiêng `> ~49°`, chạm thân hoặc `NaN`).
  - Bám vận tốc: `+3.5·exp(-e²/0.020) - 5.5·√(e²+10⁻⁶)`; bám xoay yaw: `+1.6·exp(-e_ω²/0.04) - 0.8·|e_ω|`.
  - Phạt nghiêng/chiều cao/trượt sàn: `-18·tilt² - 4·|tilt|`, `-28·(z_rel - 0.1815)²`, `-2.0·vz²`, phạt pose/torque lúc đứng (`-2.8·q_err²`, `-0.012·τ²`) & chống trượt sàn `r_slip`.
  - Thưởng dáng chó: đi chậm 4 nhịp `BR→FR→BL→FL` (`1.25–1.55 Hz`, `swf=0.24`, phạt `≥2` chân nhấc cùng lúc), chạy nhanh trot 2 nhịp (`2.2–2.8 Hz`), đứng im `1.20·all_4_planted - 2.00·airborne`.
  - Schedule PPO nối chunk: giảm LR từ `8.0e-5 → 8.0e-6` qua `20M` steps (`target_kl = 0.015`, `clip_range = 0.15`, `ent_coef = 0.0`).
