# STM32F723 Deployment Package (`firmware/stm32_policy`)

Gói mã nguồn C99 xuất trực tiếp từ mô hình PPO tốt nhất ([best_model.zip](../../simulation/runs/v12_locomotion/best_model.zip) — mốc `3,145,728` bước, `score = 25.9747`) tương thích thẳng với **STM32F723ZET6** (STM32CubeIDE `firmware/low_control` hoặc Zephyr `firmware/`).

## 1. Thành phần trong thư mục

| File | Vai trò | Dung lượng |
|---|---|---|
| `v12_policy_weights.h` | Trọng số Actor MLP (`51 -> 256 (ELU) -> 128 (ELU) -> 12`) + hằng số IK/URDF lưu hoàn toàn trong Flash `.rodata` | ~186.5 KB Flash (`47,756` float32), 0 B RAM |
| `v12_controller.h` / `v12_controller.c` | Bộ quan sát `51-dim`, IK 2 khâu + bù sai số tốc độ/nhấc chân + vung vai rẽ/chống đẩy + tự bật dậy + giới hạn vận tốc & góc | ~2.1 KB SRAM (`V12Controller`), `<128 B` Stack |
| `v12_example_stm32.c` | Mẫu vòng lặp `50 Hz` (`20 ms`) đọc IMU, chạy policy và xuất 12 kênh PWM MG996R | Tham chiếu |

> **Lưu ý quan trọng về Stack STM32 (`low_control.ioc` đặt `StackSize = 0x400 = 1 KB`):**
> Luôn khai báo `static V12Controller g_v12_ctrl;` làm biến toàn cục/`static` (trong `.bss`), **không** khai báo `V12Controller` làm biến cục bộ trong hàm.

## 2. Cấu hình biên dịch STM32F723

1. Thêm thư mục `firmware/stm32_policy` vào **Include Paths** và thêm `v12_controller.c` vào danh sách biên dịch (STM32CubeIDE hoặc `target_sources` trong `firmware/CMakeLists.txt`).
2. Bật Hardware FPU và tối ưu hóa:
   - Compiler flags: `-O2 -mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard`
   - Linker flag: `-lm` (cho `sinf`, `cosf`, `atan2f`, `acosf`, `sqrtf`, `powf`, `expf`).
   - Tại `216 MHz` với FPU cứng, mỗi lượt `v12_ctrl_step()` (~`47,616` phép nhân cộng) chạy hết dưới **~0.3 ms** (rất dư so với chu kỳ điều khiển `20 ms / 50 Hz`).

## 3. Thứ tự 12 khớp & hiệu chuẩn Servo MG996R

Thứ tự mảng `[0..11]` khớp đúng với MJCF/URDF (`[FR, FL, BR, BL]`):
- `0..2`: `V12_FR_SH`, `V12_FR_HIP`, `V12_FR_KNEE` (Trước Phải)
- `3..5`: `V12_FL_SH`, `V12_FL_HIP`, `V12_FL_KNEE` (Trước Trái)
- `6..8`: `V12_BR_SH`, `V12_BR_HIP`, `V12_BR_KNEE` (Sau Phải)
- `9..11`: `V12_BL_SH`, `V12_BL_HIP`, `V12_BL_KNEE` (Sau Trái)

**Quy trình cân servo an toàn trước khi đặt xuống sàn:**
1. Nhấc thân robot lên giá đỡ (chân thả tự do), gọi `v12_ctrl_init()` (`Q_REST`) rồi `v12_set_command(..., rest_mode=0, ...)` về `Q_HOME`.
2. Kiểm tra chiều quay khớp bằng `V12ServoCalib.dir[i]` (`+1` hoặc `-1`) theo quy ước URDF:
   - Vai (`shoulder`): `+rad` gạt bàn chân sang trái (`+Y`), `±0.2618 rad` (`±15°`).
   - Hông (`hip`): `Q_HOME ≈ +0.565 rad` đưa đùi hướng nhẹ về phía trước, giới hạn `±1.2217 rad` (`±70°`).
   - Gối (`knee`): `Q_HOME ≈ -0.957 rad` (gập gối về sau như chân chó), `Q_REST = -2.05 rad` (`-117.5°`), giới hạn `±2.1817 rad` (`±125°`).
   - Nếu dùng MG996R loại quay **270°** (`500..2500 us`), đặt `cal.us_per_rad[i] = 424.413f` (mặc định đang đặt cho loại **180°** `636.62 us/rad` — chú ý loại 180° chỉ đạt `±90°`, riêng tư thế gập sát đất `Q_REST = -2.05 rad` cần khớp gối cho phép hành trình >117° hoặc chỉnh cơ khí horn ở góc gập lệch trước).
3. Chế độ cảm biến:
   - Nếu **chỉ có IMU** (chưa có cảm biến vận tốc / chưa hàn dây ADC biến trở servo): đặt `has_lin_vel = 0`, `has_joint_fb = 0` — đã kiểm thử chạy thẳng/đứng/đi chậm/trot/chống đẩy `6.5N` hoạt động ổn định trong mô phỏng.
   - Nếu đã nối mạch đọc biến trở khớp (`hardware/pcb/ban_2/analog_read`): dùng `v12_adc_to_joint_rad()` và bật `has_joint_fb = 1`.

## 4. Xuất lại sau khi train mới

Nếu sau này train tiếp và muốn cập nhật sang checkpoint mới, chạy từ gốc repo:
```bash
./simulation/.venv-warp/bin/python ./simulation/export_stm32.py --verify
```
Lệnh sẽ tự trích xuất `best_model.zip`, xuất `v12_policy_weights.h`, biên dịch `gcc` và kiểm tra sai số khớp với MuJoCo/PyTorch.
