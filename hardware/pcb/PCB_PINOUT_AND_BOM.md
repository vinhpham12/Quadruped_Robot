# Đặc tả Ra chân (Pinout) & Danh sách Linh kiện (BOM) — Hệ thống 3 Bo Quadruped STM32F723

Tài liệu này tổng hợp sơ đồ phân tách nguồn, bảng phân bổ chân chi tiết cho từng IC/giắc cắm và BOM đầy đủ theo kiến trúc **3 bo chính (+ 4 bo cảm biến Hall bàn chân)**:
1. **Bo 1 — `servo_feedback` (×12 bo):** Op-Amp đệm tín hiệu biến trở gắn trực tiếp bên trong từng servo MG996R.
2. **Bo 2 — `motor_driver + analog_reader + power` (×1 bo):** Tích hợp khối nguồn (chống ngược cực + Buck Servo `6.8V 20A` + Buck Logic `5V 3A`), đo dòng 3 kênh `INA3221`, xuất 16 kênh PWM (`PCA9685` + `PCA9306`), đọc 16 kênh analog feedback (`74HC4067` + `AD8628` + `BAT54S`), và phân phối 12+4 giắc servo.
3. **Bo 3 — `main` (`STM32F723ZET6` LQFP-144, ×1 bo):** MCU điều khiển chính, `USB_HS` nối Raspberry Pi, `IMU`, `Loa I2S`, `CAN1`, `Màn hình TFT (có/không Touch)`, `4× Cảm biến Hall`, và `2× Cổng Camera SPI` *(xem lưu ý về `DCMI` bên dưới)*.

---

## 1. Sơ đồ khối & Phân tách Nguồn / Mass

```text
[Pin LiPo 3S: 11.1V–12.6V] ──(XT60)──► Bo 2 (Power + Motor Driver + Analog Reader)
   │
   ├── Chống ngược cực (2× LWP3005AD5) + Cầu chì 20A + Shunt CH1 INA3221 (2mΩ)
   │
   ├──► [Buck 1: LM5117 (20A)] ──► Shunt CH2 (2mΩ) ──► VCC = 6.8V / PW-GND
   │                                                      └── 3×1000µF ──► 12 giắc Servo chân (MG996R)
   │
   └──► [Buck 2: LMR33630 (3A+)] ─► Shunt CH3 (10mΩ) ─► +5V / GND (tụ 470µF)
          │
          ├── Nuôi PCA9685 (VDD=5V), 4 giắc Servo phụ (5V), phần 5V của PCA9306
          └── Truyền qua cáp 12P lên Bo 3 (Main)
                 ├── Amp Loa I2S NS4168 (+5V, tụ 470µF) + đèn nền TFT (nếu 5V)
                 ├── AMS1117-3.3 (#1, OR với 5V_USB qua 2× SS34) ──► +3.3V_MCU (STM32F723 + VDDA)
                 └── AMS1117-3.3 (#2, từ +5V) ─────────────────────► +3.3V_IO (IMU, CAN, TFT, Hall, Cam, Bo 2)
```

> **Quy tắc đi Mass bắt buộc:** `PW-GND` (mass công suất của 12 servo chân + 3 tụ `1000µF`) và `GND` (mass logic, ADC, I2C, Bo 3) tách riêng hoàn toàn trên đường dây/lớp đồng, chỉ nối gặp nhau tại **đúng 1 điểm gốc (`Star-Ground`) ngay khối nguồn Buck trên Bo 2**.

---

## 2. Bảng phân bổ chân `STM32F723ZET6` (LQFP-144) — Bo 3 (`Main`)

> Các chân đã đấu trên [ban_2/main/mach_main.kicad_sch](file:///C:/Users/DELL/Quadruped_Robot/hardware/pcb/ban_2/main/mach_main.kicad_sch) và [quadruped_f723.dts](file:///C:/Users/DELL/Quadruped_Robot/firmware/boards/custom/quadruped_f723/quadruped_f723.dts) được **giữ nguyên 100%** để không phải vẽ lại phần lõi. Toàn bộ chân số khớp theo `STM32F723ZETx` LQFP-144 (DS11853).

### A. Hệ thống, Nguồn, Nạp & USB High-Speed (nối Raspberry Pi)
| Khối | Pin (LQFP-144) | Tên chân STM32 | Chức năng / Net | Ghi chú |
|---|---|---|---|---|
| **Clock HSE** | `23`, `24` | `PH0`, `PH1` | `OSC_IN`, `OSC_OUT` | Thạch anh `25MHz` + `2× 22pF` (`ban_2`) |
| **Reset / Boot** | `25`, `138`, `143` | `NRST`, `BOOT0`, `PDR_ON` | Reset, Boot, Power Supervisor | Nút nhấn Reset + kéo `PDR_ON` (`ban_2`) |
| **Lõi & USB PHY** | `71`, `106`, `76`, `75`, `95` | `VCAP_1`, `VCAP_2`, `V12PHYHS`, `REXTPHYHS`, `VDDUSB` | Tụ lõi `2.2µF`, nguồn PHY, trở `3kΩ` | Đã có trên `ban_2` (`VCAP`, `VUSB_1.2`, `R_USB`) |
| **Analog Ref** | `31`, `32`, `33` | `VSSA`, `VREF+`, `VDDA` | Mass & Nguồn Analog `3.3V` | Lọc riêng qua `BLM18PG121SN1D` + `1µF` + `100nF` |
| **SWD Debug** | `105`, `109` | `PA13`, `PA14` | `SWDIO`, `SWCLK` | Header SWD `5P` (`ban_2`) |
| **UART Console** | `101`, `102` | `PA9`, `PA10` | `USART1_TX`, `USART1_RX` | Console log `115200` (`quadruped_f723.dts`) |
| **USB HS (Pi)** | `77`, `78`, `46` | `PB14`, `PB15`, `PB0` | `USB_HS_DM`, `USB_HS_DP`, `VBUS_DET` | PHY HS nội; `PB0` qua cầu phân áp đo `VBUS` (`ban_2`) |

### B. Ngoại vi cảm biến, Loa, CAN, TFT, Hall, Camera & Bo 2
| Khối | Pin (LQFP-144) | Tên chân STM32 | AF / Mode | Tín hiệu đích | Ghi chú |
|---|---|---|---|---|---|
| **IMU (`I2C1`)** | `139`, `140`, `126` | `PB8`, `PB9`, `PG11` | `AF4` (`I2C1`) / `EXTI` | `SCL_IMU`, `SDA_IMU`, `INT_IMU` | `LSM6DSLTR` (`0x6A`), đã nối trên `ban_2` |
| **Bo 2 (`I2C2` + MUX + ADC)** | `69`, `70` | `PB10`, `PB11` | `AF4` (`I2C2`) | `I2C2_SCL`, `I2C2_SDA` | Nối `PCA9685` (`0x40` qua `PCA9306`) & `INA3221` (`0x41` phía `3.3V`) |
| ↳ *Chọn kênh `74HC4067`* | `58`, `59`, `60`, `63` | `PE7`, `PE8`, `PE9`, `PE10` | `GPIO_Out` | `MUX_S0 .. MUX_S3` | Quét 16 kênh analog trên Bo 2 |
| ↳ *Đọc `ADC_FB`* | `44` | `PC4` | `ADC12_IN14` | `ADC_FB` | Nối sau `AD8628` + `220Ω` + `BAT54S` trên Bo 2 |
| **Giao tiếp `CAN1`** | `114`, `115` | `PD0`, `PD1` | `AF9` (`CAN1`) | `CAN1_RX`, `CAN1_TX` | Nối `SN65HVD230DR` (`3.3V`), tránh `PA11/PA12` |
| **Loa I2S (`NS4168`)** | `110`, `111`, `113`, `116` | `PA15`, `PC10`, `PC12`, `PD2` | `AF6` (`I2S3`) / `GPIO` | `LRCLK`, `BCLK`, `SDATA`, `SPK_CTRL` | Dùng `I2S3` để không đụng `PB14/PB15` của `USB_HS` |
| **Màn hình TFT + Touch** | `41`, `42`, `43` | `PA5`, `PA6`, `PA7` | `AF5` (`SPI1`) | `SPI1_SCK`, `MISO`, `MOSI` | Dùng chung cho cả TFT & Touch `XPT2046` |
| ↳ *Điều khiển TFT/Touch* | `40`, `45`, `47`, `34`, `48`, `89` | `PA4`, `PC5`, `PB1`, `PA0`, `PB2`, `PG2` | `GPIO` / `TIM2_CH1` | `TFT_CS`, `TFT_DC`, `TFT_RST`, `TFT_BL`, `TOUCH_CS`, `TOUCH_IRQ` | Bỏ `PB2`/`PG2` nếu dùng màn không Touch |
| **4 Cảm biến Hall** | `26`, `27`, `28`, `29` | `PC0`, `PC1`, `PC2`, `PC3` | `ADC123_IN10..13` | `HALL_FL`, `HALL_FR`, `HALL_BL`, `HALL_BR` | Đọc ADC hoặc EXTI trực tiếp cho 4 chân |
| **2 Cam `OV2640 SPI`** | `1`, `4`, `5`, `2`, `3` | `PE2`, `PE5`, `PE6`, `PE3`, `PE4` | `AF5` (`SPI4`) / `GPIO` | `SPI4_SCK`, `MISO`, `MOSI`, `CAM1_CS`, `CAM2_CS` | Dùng cho module `ArduCAM Mini 2MP Plus (SPI)` |
| ↳ *I2C cấu hình 2 Cam* | `100`, `99` *(+ `69`, `70`)* | `PA8`, `PC9` *(+ `PB10`, `PB11`)* | `AF4` (`I2C3` & `I2C2`) | `CAM1_SCL/SDA` (`I2C3`), `CAM2_SCL/SDA` (`I2C2`) | Tách 2 bus vì `OV2640` trùng địa chỉ `0x30` |
| **LED RGB trạng thái** | `96` | `PC6` | `TIM3_CH1` (`AF2`) | `LED_RGB_DIN` | Lái `WS2812B` (`XL-0807RGBC-2812B`) |

> **Nhắc lại quan trọng về Camera:** `STM32F723ZET6` **không có khối `DCMI` phần cứng**. Bảng trên dùng `SPI4 + I2C2/I2C3` cho **2 module `OV2640 SPI` (`ArduCAM`)**. Nếu bạn dùng `OV2640` DVP/DCMI 144k chân trần: (1) cắm **2 camera thẳng vào Raspberry Pi**, hoặc (2) đổi chip chính từ `STM32F723ZET6` sang **`STM32F746ZGT6` / `STM32F767ZIT6` (LQFP-144)**.

---

## 3. Sơ đồ chân chi tiết từng IC & Giắc kết nối trên cả 3 Bo

### Bo 1: `servo_feedback` (V1 lỗ `5.08 × 7.62 mm` / V2 pad `9.995 × 7.493 mm`)
| Điểm hàn / Chân IC | Nối với |
|---|---|
| **Lỗ/Pad 1 (`+`)** | Chân bìa dương biến trở MG996R → `V+` (`Pin 5` của `OPA333` / `AD8628`) + đầu 1 tụ `C1 (100nF)` |
| **Lỗ/Pad 2 (`O`)** | Chân giữa biến trở MG996R (Wiper) → `+IN` (`Pin 1` của `OPA333` hoặc `Pin 3` của `AD8628`) |
| **Lỗ/Pad 3 (`-`)** | Chân bìa mass biến trở MG996R → `V-/GND` (`Pin 2` của `OPA333` / `AD8628`) + đầu 2 tụ `C1 (100nF)` |
| **Pad `FB` (dây thứ 4)** | Nối chung chân `OUT` & `-IN` (`Pin 4 & 3` của `OPA333`, hoặc `Pin 1 & 4` của `AD8628`) → dây ra giắc 4P |

---

### Bo 2: `motor_driver + analog_reader + power`

#### 3.1. `PCA9685PW,118` (`TSSOP-28`, địa chỉ `0x40`)
- `Pin 1–5 (A0–A4)`, `Pin 24 (A5)` → **`GND`** *(địa chỉ `0x40`)*
- `Pin 23 (/OE)` → **`GND`** *(luôn cho phép xuất PWM)*, `Pin 25 (EXTCLK)` → **`GND`**
- `Pin 28 (VDD)` → **`+5V`** (+ `100nF` sát chân xuống `GND`), `Pin 14 (VSS)` → **`GND`**
- `Pin 26 (SCL)`, `Pin 27 (SDA)` → phía **`5V`** của `PCA9306` (`Pin 6, Pin 5`)
- `Pin 6–13 (LED0–LED7)` & `Pin 15–22 (LED8–LED15)` → qua **16 trở `220Ω`** → chân `SG` của `J_SRV1..12` & `J_AUX1..4`

#### 3.2. `PCA9306DCUR` (`SSOP-8`, dịch mức `3.3V ↔ 5V`)
- `Pin 1 (GND)` → **`GND`**
- `Pin 2 (VREF1)` → **`+3.3V`**
- `Pin 3 (SCL1)`, `Pin 4 (SDA1)` → **`I2C2_SCL / I2C2_SDA`** từ Bo 3 (kèm 2 trở pull-up `2.2kΩ` lên `+3.3V` đặt ở Bo 3 hoặc Bo 2)
- `Pin 5 (SDA2)`, `Pin 6 (SCL2)` → sang `SDA / SCL` của `PCA9685` (kèm 2 trở pull-up **`2.2kΩ`** lên **`+5V`**)
- `Pin 7 (VREF2)` & `Pin 8 (EN)` → nối tắt vào nhau, kéo qua trở **`200kΩ`** lên **`+5V`**, thêm tụ `100nF` xuống **`GND`**

#### 3.3. `74HC4067PW,118` (`TSSOP-24`) + `AD8628ARTZ` (`SOT-23-5`) + `BAT54S`
- `Pin 24 (VCC)` → **`+3.3V`** (+ `100nF` xuống `GND`), `Pin 12 (GND)` → **`GND`**, `Pin 15 (/E)` → **`GND`**
- `Pin 10 (S0)`, `Pin 11 (S1)`, `Pin 14 (S2)`, `Pin 13 (S3)` → nhận từ **`MUX_S0..S3`** (`PE7..PE10` trên Bo 3)
- `Pin 9..2 (Y0..Y7)` & `Pin 23..16 (Y8..Y15)` → 12 kênh nối sau lọc RC (`1kΩ` + `1µF` xuống `GND`) từ `FB` của `J_SRV1..12` *(4 kênh còn lại nối về chân `GPIO/ADC` dự phòng hoặc để trống)*
- `Pin 1 (Z - Common)` → vào `Pin 3 (+IN)` của **`AD8628ARTZ`** (`Pin 5 = +3.3V`, `Pin 2 = GND`, `Pin 1 OUT` nối `Pin 4 -IN`)
- Ngõ ra `Pin 1` của `AD8628` → qua trở **`220Ω`** → điểm giữa **`BAT54S`** *(Anode pin 1 xuống `GND`, Cathode pin 2 lên `+3.3V`, điểm chung pin 3 là `ADC_FB`)* → về `PC4` trên Bo 3.

#### 3.4. `INA3221` (`VQFN-16`, địa chỉ **`0x41`**)
- `Pin 3 (GND)` & `EP` → **`GND`**, `Pin 4 (VS)` & `Pin 16 (VPU)` → **`+3.3V`** (+ `100nF`)
- `Pin 5 (A0)` → **`+3.3V`** *(đổi địa chỉ sang **`0x41`**, không trùng `PCA9685` `0x40`)*
- `Pin 6 (SCL)`, `Pin 7 (SDA)` → đấu song song **`I2C2_SCL / I2C2_SDA` (phía `3.3V`, trước `PCA9306`)**
- `Pin 12/11 (IN+1 / IN-1)` → 2 đầu Shunt **Kênh 1 (`2mΩ`, đường Pin tổng sau cầu chì `F1`)**
- `Pin 15/14 (IN+2 / IN-2)` → 2 đầu Shunt **Kênh 2 (`2mΩ`, đầu ra `VCC 6.8V` Servo)**
- `Pin 2/1 (IN+3 / IN-3)` → 2 đầu Shunt **Kênh 3 (`10mΩ`, đầu ra `+5V` Logic)**
- `Pin 8, 9, 10, 13 (WARNING, CRITICAL, PV, TC)` → để trống (hoặc kéo trở `10kΩ` lên `+3.3V` nếu cần ngắt cảnh báo)

#### 3.5. Sơ đồ chân Giắc cắm trên Bo 2
- **12× `J_SRV1..12` (`JST-XH 4P`, `2.54mm`):** `1: VCC (6.8V)` | `2: PW-GND` | `3: SG (PWM qua 220Ω)` | `4: FB (về lọc RC)`
- **4× `J_AUX1..4` (`3P`, `2.54mm`):** `1: +5V` | `2: GND` | `3: PWM (LED12..15 qua 220Ω)`
- **1× `J_TO_MAIN` (`PH2.0-2×6P` hoặc `FPC 12P`):**
  `1: +5V` | `2: +5V` | `3: GND` | `4: GND` | `5: +3.3V` | `6: I2C2_SCL` | `7: I2C2_SDA` | `8: MUX_S0` | `9: MUX_S1` | `10: MUX_S2` | `11: MUX_S3` | `12: ADC_FB`

---

### Bo 3: `Main` (`STM32F723ZET6`) & Bo con `Ground Sensor`

#### 3.6. Khối Giao tiếp CAN — `SN65HVD230DR` (`SOIC-8`, `3.3V`)
- `Pin 1 (D)` → `PD1` (`CAN1_TX`), `Pin 4 (R)` → `PD0` (`CAN1_RX`)
- `Pin 2 (GND)` → `GND`, `Pin 3 (VCC)` → **`+3.3V_IO`** (+ `100nF`)
- `Pin 8 (RS)` → **`GND`** *(chế độ tốc độ cao High-Speed)*, `Pin 5 (VREF)` → để trống
- `Pin 7 (CANH)`, `Pin 6 (CANL)` → ra giắc `CAN 2P` (mắc song song trở đầu cuối **`120Ω`** qua Jumper `2P` để bật/tắt tùy đầu cuối bus)

#### 3.7. Khối Loa I2S — `NS4168` (`ESOP-8`)
- `Pin 1 (CTRL)` → `PD2` (`SPK_CTRL`), `Pin 2 (LRCLK)` → `PA15` (`I2S3_WS`), `Pin 3 (BCLK)` → `PC10` (`I2S3_CK`), `Pin 4 (SDATA)` → `PC12` (`I2S3_SD`)
- `Pin 6 (VDD)` → **`+5V`** (+ tụ `470µF` + `1µF`), `Pin 7 (GND)` & `Pin 9 (EP)` → **`GND`**
- `Pin 8 (VOP)`, `Pin 5 (VON)` → mỗi dây nối tiếp hạt ferit `BLM18PG121SN1D` + tụ `1nF` xuống `GND` → ra giắc Loa `2P` (`4Ω 3W`)

#### 3.8. Khối IMU — `LSM6DSLTR` (`LGA-14`, địa chỉ `0x6A`)
- `Pin 1 (SDO/SA0)` → `GND` *(địa chỉ `0x6A`)*, `Pin 2, 3 (SDX, SCX)` → `GND` *(tắt mode auxiliary SPI)*
- `Pin 5 (VDDIO)`, `Pin 8 (VDD)`, `Pin 12 (CS)` → **`+3.3V_IO`** (+ `2× 100nF`)
- `Pin 6, 7 (GND)` → `GND`, `Pin 4 (INT1)` → `PG11` (`INT_IMU`)
- `Pin 13 (SCL)` → `PB8` (`I2C1_SCL`), `Pin 14 (SDA)` → `PB9` (`I2C1_SDA`) *(kèm `2× 4.7kΩ` pull-up lên `+3.3V`)*

#### 3.9. Khối USB HS (nối Pi) — `USB_C_Receptacle_16P` + `USBLC6-2SC6`
- `USB_C`: `CC1 (A5)` & `CC2 (B5)` mỗi chân nối trở **`5.1kΩ`** xuống `GND`; `VBUS` qua Diode `SS34` vào đầu vào của `AMS1117 #1` (tạo `+3.3V_MCU`) và qua cầu phân áp tới `PB0`; `D+ / D-` qua **`USBLC6-2SC6`** (`Pin 1,6` / `Pin 3,4`, `Pin 2 = GND`, `Pin 5 = VBUS`) về `PB15 (DP)` / `PB14 (DM)` của `STM32F723`.

#### 3.10. Các Giắc cắm ngoại vi trên Bo 3 (`Main`)
- **Header Màn hình TFT (`J_TFT`, `1×14P` bước `2.54mm` — tương thích màn ILI9341/ST7789 + Touch XPT2046):**
  `1: +3.3V` *(hoặc 5V qua jumper)* | `2: GND` | `3: PA4 (TFT_CS)` | `4: PB1 (TFT_RST)` | `5: PC5 (TFT_DC)` | `6: PA7 (MOSI)` | `7: PA5 (SCK)` | `8: PA0 (TFT_BL)` | `9: PA6 (MISO)` | `10: PA5 (T_CLK)` | `11: PB2 (T_CS)` | `12: PA7 (T_DIN)` | `13: PA6 (T_DO)` | `14: PG2 (T_IRQ)`
- **4× Giắc Cảm biến Hall (`J_HALL1..4`, `JST-SH/PH 3P`):**
  `1: +3.3V_IO` | `2: GND` | `3: PC0 / PC1 / PC2 / PC3 (OUT)` *(lọc `100nF` sát chân)*
- **Bo con `Ground Sensor` (×4 bo, `HAL49ESO` `SOT-23-3`):**
  `HAL49ESO`: `Pin 1 (VDD) → +3.3V` | `Pin 2 (GND) → GND` | `Pin 3 (OUT)` qua trở `1kΩ` ra chân 3 giắc `3P` (`C1 100nF` giữa `VDD-GND`).
- **2× Header Camera `OV2640 SPI` (`ArduCAM Mini 2MP Plus`, `1×8P 2.54mm`):**
  - `J_CAM1`: `1: PE3 (CS1)` | `2: PE6 (MOSI)` | `3: PE5 (MISO)` | `4: PE2 (SCK)` | `5: GND` | `6: +3.3V/+5V` | `7: PC9 (I2C3_SDA)` | `8: PA8 (I2C3_SCL)`
  - `J_CAM2`: `1: PE4 (CS2)` | `2: PE6 (MOSI)` | `3: PE5 (MISO)` | `4: PE2 (SCK)` | `5: GND` | `6: +3.3V/+5V` | `7: PB11 (I2C2_SDA)` | `8: PB10 (I2C2_SCL)`

---

## 4. Tổng hợp Danh sách Linh kiện cần mua (BOM theo từng bo)

### Bo 1 — `servo_feedback` (mua đủ cho **12 bo**)
- `12×` IC Op-Amp `AD8628ARTZ` (`SOT-23-5`) hoặc `OPA333AIDCKT` (`SC-70-5`)
- `12×` Tụ gốm `100nF` (`0402` hoặc `0603`)

### Bo 2 — `motor_driver + analog_reader + power` (**1 bo**)
- **IC & Bán dẫn:** `1× LM5117PMHX/NOPB` (`HTSSOP-20`), `2× NTMFS5C442NT1G` (`DFN-5`), `1× BAT54WS` (`SOD-323`), `1× LMR33630ADDAR` (`ESOP-8`), `2× LWP3005AD5` (`TDSON-8`), `1× INA3221` (`VQFN-16`), `1× PCA9685PW,118` (`TSSOP-28`), `1× PCA9306DCUR` (`SSOP-8`), `1× 74HC4067PW,118` (`TSSOP-24`), `1× AD8628ARTZ` (`SOT-23-5`), `1× BAT54S` (`SOT-23-3`).
- **Cuộn cảm & Shunt:** `1× 2.2µH` (`17×17mm`, `≥25A`), `1× 8.2µH` (`7×6.6mm`), `2× 2mΩ` (`R2512 2–3W`: cho INA3221 CH1/CH2), `1× 10mΩ` (`R2512 1–2W`: cho INA3221 CH3), `1× 3mΩ` (`R2512 3W`: shunt dòng cho `LM5117`).
- **Tụ & Trở:** `3× 1000µF 10V`, `1× 470µF 10V`, `3× 270µF 16V`, `4× 22µF` (`1210`), `3× 47µF` (`1210`), `16× 1µF` (`0603/0805`), `3× 10µF`, `2× 470nF`, `1× 220nF`, `9× 100nF`, `1× 22nF`, `2× 820pF`, `1× 47pF`; Trở `16× 1kΩ`, `17× 220Ω`, `2× 2.2kΩ`, `1× 200kΩ`, cùng bộ trở buck (`100kΩ` ×3, `75kΩ`, `56kΩ`, `51kΩ`, `24kΩ`, `13kΩ`, `12kΩ`, `10kΩ` ×2, `2kΩ`).
- **Giắc & Cơ khí:** `1× XT60PB-M`, `1× Đế cầu chì XF-508PVS-B + Cầu chì 20A`, `1× Công tắc trượt MST-12D18G4`, `12× JST-XH 4P`, `4× Header/XH 3P`, `1× PH2.0-2×6P` (hoặc `FPC 12P 1.0mm`).

### Bo 3 — `Main` (**1 bo**) + 4 Bo `Ground Sensor`
- **IC & Bán dẫn:** `1× STM32F723ZET6` (`LQFP-144`), `2× AMS1117-3.3` (`SOT-223-3`), `2× SS34`/`SS54`, `1× USBLC6-2SC6` (`SOT-23-6`), `1× LSM6DSLTR` (`LGA-14`), `1× NS4168` (`ESOP-8`), `1× SN65HVD230DR` (`SOIC-8`), `1× WS2812B` (`XL-0807RGBC-2812B`), `4× HAL49ESO` (`SOT-23-3`, trên 4 bo Hall chân).
- **Thạch anh, Cuộn dây, Loa:** `1× Thạch anh 25MHz`, `3× BLM18PG121SN1D` (`0603`), `1× Loa 4Ω 3W`.
- **Tụ & Trở:** `1× 470µF`, `4× 10µF`, `1× 4.7µF`, `2× 2.2µF` (`VCAP`), `2× 1µF`, `24× 100nF` (gồm 4 tụ trên 4 bo Hall), `2× 1nF`, `2× 22pF`; Trở `2× 5.1kΩ`, `4× 4.7kΩ`, `1× 3kΩ` (`R_USB`), `5× 10kΩ`, `4× 1kΩ` (trên 4 bo Hall), `2× 270Ω` (LED), `1× 120Ω` (CAN).
- **Giắc & Nút nhấn:** `1× USB_C_Receptacle_16P`, `1× PH2.0-2×6P` (hoặc `FPC 12P`), `1× Header TFT 14P`, `2× Header Cam 8P`, `4× JST-SH/PH 3P`, `1× Giắc CAN 2P + Jumper 2P`, `1× Giắc Loa 2P`, `1× Header SWD 5P`, `1× Header UART 4P`, `2× Nút nhấn SW_Push`.
