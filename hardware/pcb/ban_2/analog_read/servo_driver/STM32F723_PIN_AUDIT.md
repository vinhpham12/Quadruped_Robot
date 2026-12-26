# Rà soát chân STM32F723ZET6

Đối chiếu U2 trong [schematic MAIN](MAIN.kicad_sch) với STM32F723xx **LQFP144**, DS11853 Rev 10. Kiểm tra số chân bằng Bảng 10, chức năng thay thế bằng Bảng 12 và các nguồn phụ bằng Hình 30. [Pinout LQFP144](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=54) · [Bảng tên chân](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=61) · [Bảng AF](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=85) · [Sơ đồ cấp nguồn](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=102)

**Kết quả.** Cả 144 số chân khớp datasheet. Có 83 chân nối mạch và 61 GPIO có dấu NC. Các gán AF, ADC và chân điều khiển đã dùng đều hợp lệ. ERC sau sửa báo 0 lỗi và 3 cảnh báo thiếu thư viện cũ của U12, Q1 và Q2.

## Điểm cần sửa và thay đổi đã áp dụng

| Trước khi sửa | Đã sửa |
|---|---|
| `VDDUSB` chân 95 chỉ có C28 100 nF được dành riêng | Thêm C117 1 µF song song C28. Khi layout, đặt cả hai sát chân 95 và đường hồi về VSS. |
| `VDDSDMMC` chân 121 nối đúng `+3.3V_IC` nhưng chưa chỉ định tụ riêng | Thêm C118 100 nF và C119 1 µF. Đặt cặp tụ sát chân 121 khi layout. |
| `VBAT` chân 6 dùng chung VDD nhưng thiếu tụ 100 nF dành riêng tại chân | Thêm C120 100 nF. Giữ `VBAT` nối `+3.3V_IC` theo hướng dẫn ST cho thiết kế không có pin backup. |
| Tụ C62 của tín hiệu ADC feedback trả về GND chung | Chuyển chân hồi C62 về `GNDA` của VSSA. Đường hồi gặp GND qua NT2. |
| Net giám sát nguồn reset nội đặt tên `PRD` | Đổi tên thành `PDR_ON`. R75 0 Ω vẫn kéo chân này lên `+3.3V_IC`. |
| Cách dùng PB13 và NSS dễ bị nhầm khi cấu hình firmware | Ghi rõ PB13 dùng GPIO với cầu chia VBUS. SPI1 và SPI4 dùng CS GPIO riêng. |

Nguồn VDDUSB và VDDSDMMC vẫn cùng rail với VDD. Vị trí các tụ mới trên PCB phải sát chân tương ứng. [ST AN4661, cấp nguồn và reset](https://www.st.com/resource/en/application_note/an4661-getting-started-with-stm32f7-series-mcu-hardware-development-stmicroelectronics.pdf#page=11) · [ST AN4879, cấp nguồn USB và đọc VBUS](https://www.st.com/content/st_com/en/technical-documents/an4879-introduction-to-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics_asset/chunk-003-topic-an4879-vbus-sensing-detection.html)

## Chức năng đã xác nhận

| Nhóm | Kết quả |
|---|---|
| Nguồn số, lõi và reset | Toàn bộ VDD/VSS đúng rail. C20 và C21 là 2,2 µF trên hai chân VCAP độc lập. NRST có R74 10 kΩ, C5 100 nF, SW1 và TP1. BOOT0 có R73 10 kΩ kéo xuống và JP1 kéo lên. |
| USB HS J6 | PB14 là D−, PB15 là D+. R77 3 kΩ ±1% nằm trên OTG_HS_REXT. C23 2,2 µF nằm trên đầu ra VDD12OTGHS. PB13 nhận khoảng 2,98 V khi VBUS là 5 V. Chọn GPIO input và tắt phần cứng VBUS sensing khi dùng cầu chia này. |
| UART và SWD | USART1 PA9 TX, PA10 RX. SWD PA13 SWDIO, PA14 SWCLK. J2 có VTref/GND, TP1 cho NRST. |
| I²C | I²C1 PB8/PB9 tới IMU. I²C2 PB10/PB11 tới INA3221 `0x41`, PCA9685 `0x40` qua PCA9306 và CAM2. CAM1 dùng GPIO open-drain PG3/PG4. PA8/PC9 có I²C3 và đang để hở. |
| SPI và PWM | SPI1 PA5/PA6/PA7 dùng chung cho TFT và touch với CS riêng. SPI4 PE2/PE5/PE6 dùng cho hai camera với CS riêng. Backlight PE11 là TIM1_CH2, ngõ ra logic 3,3 V. |
| Âm thanh và CAN | Loa dùng I²S3 PA4/PC10/PC12 và PD2 điều khiển SD. Mic dùng SAI1_B PF6/PF8/PF9. CAN1 dùng PD0 RX và PD1 TX qua U10. |
| ADC và GPIO | PF3 thực hiện ADC3_IN9 đọc cầu chia 5 V. PC0–PC3 dùng được với ADC1/2/3_IN10–13. PC4 dùng ADC1/2_IN14 cho servo feedback. PE7–PE10 chọn MUX bằng GPIO. PG2 và PG11 có thể dùng EXTI2 và EXTI11 riêng. |

ROM bootloader của STM32F723 có USART1 trên J19. Phần USB DFU của ROM dùng PA11/PA12, hai chân hiện để hở. J6 nối USB HS của MCU trên PB14/PB15 để dùng với firmware ứng dụng. [ST AN2606, tài nguyên bootloader](https://www.st.com/resource/en/application_note/cd00167594-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf#page=234)

## Đối chiếu mạch tham chiếu của ST

Bảng này đối chiếu linh kiện quanh các chân đã dùng trên U2. Bo 32F723EDISCOVERY dùng STM32F723IEK6, khác package với U2. Dùng DS11853 cho sơ đồ cấp nguồn và số chân của LQFP144, rồi đối chiếu cách mắc và bố trí USB với bo tham chiếu. [MB1260 trang 4, MCU và clock](https://www.st.com/resource/en/schematic_pack/mb1260-f723e-d03_schematic.pdf#page=4) · [MB1260 trang 8, USB HS](https://www.st.com/resource/en/schematic_pack/mb1260-f723e-d03_schematic.pdf#page=8)

| Mạch tham chiếu | Trên schematic hiện tại | Việc cần xác nhận |
|---|---|---|
| **VDD/VSS và VCAP1/2.** Hình 30 dùng các tụ 100 nF phân bố quanh VDD, một tụ 4,7 µF và hai tụ 2,2 µF cho hai VCAP. | Rail MCU đã có các tụ 100 nF và C30 4,7 µF. C20/C21 là 2,2 µF riêng cho từng VCAP. | Đặt tụ sát chân, đường hồi VSS ngắn. Chọn tụ gốm ESR thấp theo yêu cầu của VCAP; các chân VCAP dành cho tụ ổn định bộ nguồn lõi. [DS11853 Hình 30](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=102) |
| **VDDUSB, VDDSDMMC, VBAT.** Hình 30 chỉ định 100 nF + 1 µF cho hai rail phụ. AN4661 khuyên nối VBAT với VDD và bypass 100 nF khi dùng nguồn chính cho miền backup. | C28/C117 lọc VDDUSB, C118/C119 lọc VDDSDMMC, C120 lọc VBAT. Các rail này nối vào cùng +3.3V_IC. | Khi đặt linh kiện, ưu tiên sát lần lượt chân 95, 121 và 6. [DS11853 Hình 30](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=102) · [AN4661 nguồn phụ](https://www.st.com/resource/en/application_note/an4661-getting-started-with-stm32f7-series-mcu-hardware-development-stmicroelectronics.pdf#page=11) |
| **NRST, BOOT0 và SWD.** Hình 48 dùng nút reset xuống GND và 100 nF sát NRST. ST dùng PA13/PA14 cho SWD và đưa NRST ra đầu debug khi muốn kết nối trong lúc giữ reset. | C5 100 nF, SW1 và R74 10 kΩ dùng cho NRST. R73 10 kΩ giữ BOOT0 thấp và JP1 cho phép kéo cao. J2 mang SWDIO, SWCLK, VTref và GND. | Để dùng connect-under-reset, lấy thêm dây NRST ở TP1. Hai dây SWD trên J2 đủ để nạp/debug thông thường với GND và VTref. [DS11853 Hình 48](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=153) · [AN4661 SWD](https://www.st.com/resource/en/application_note/an4661-getting-started-with-stm32f7-series-mcu-hardware-development-stmicroelectronics.pdf#page=32) |
| **HSE.** ST hướng dẫn tính tải cho crystal thụ động từ hai tụ và điện dung ký sinh. Bo MB1260 dùng oscillator 25 MHz chủ động vào PH0. | Y1 là crystal 25 MHz mắc giữa PH0 và PH1, với C10/C15 22 pF. Tải xấp xỉ 11 pF cộng điện dung ký sinh. | Chốt mã Y1 với điện dung tải, ESR và kiểm tra khởi động. Firmware phải dùng HSE crystal mode với cấu hình hiện tại. Oscillator chủ động cần cấu hình HSE bypass tương ứng. [AN2867](https://www.st.com/resource/en/application_note/cd00221665-oscillator-design-guide-for-stm8afals-stm32-mcus-and-mpus-stmicroelectronics.pdf) · [MB1260 trang 4](https://www.st.com/resource/en/schematic_pack/mb1260-f723e-d03_schematic.pdf#page=4) |
| **USB HS và VBUS.** DS11853 dùng 3 kΩ ±1% ở REXT và 2,2 µF ở VDD12OTGHS. MB1260 đặt cặp PB14/PB15 theo trở kháng có kiểm soát. AN4879 hỗ trợ đọc cầu chia VBUS bằng GPIO. | R77 3 kΩ ±1%, C23 2,2 µF, PB14/PB15 và U6 USBLC6-2SC6 phù hợp. J6 là USB-C device với Rp ở phía nguồn ngoài và Rd 5,1 kΩ trên cả CC1/CC2 của bo. PB13 đọc điểm giữa R81/R80. | Layout D+/D− mục tiêu 90 Ω vi sai, đường ngắn và cân chiều dài, tránh stub, U6 sát J6. Cấu hình PB13 GPIO và tắt cảm nhận VBUS phần cứng của OTG. PCB hiện chưa đi dây. [DS11853 Hình 30](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=102) · [MB1260 trang 8](https://www.st.com/resource/en/schematic_pack/mb1260-f723e-d03_schematic.pdf#page=8) · [AN4879 VBUS](https://www.st.com/content/st_com/en/technical-documents/an4879-introduction-to-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics_asset/chunk-003-topic-an4879-vbus-sensing-detection.html) |
| **VDDA, VREF+ và ADC.** ST yêu cầu tụ sát nguồn tham chiếu và hồi dòng analog gọn. Thời gian lấy mẫu phụ thuộc trở kháng nguồn. | FB1 lọc VDDA/VREF+, C26/C27/C29 bypass về VSSA qua GNDA. C62 trả về GNDA và GNDA nối GND tại NT2. Cầu chia PF3 có trở nguồn khoảng 7,5 kΩ. | Đặt FB1, tụ bypass VREF+ và điểm nối NT2 gần U2. Chọn thời gian lấy mẫu PF3 phù hợp và kiểm tra biên độ tín hiệu servo/Hall tại ADC khi lắp bo. [AN2834, VREF+](https://www.st.com/resource/en/application_note/an2834-how-to-get-the-best-adc-accuracy-in-stm32-microcontrollers-stmicroelectronics.pdf#page=22) · [AN2834, thời gian lấy mẫu](https://www.st.com/resource/en/application_note/an2834-how-to-get-the-best-adc-accuracy-in-stm32-microcontrollers-stmicroelectronics.pdf#page=44) |

**Nguồn chỉ từ J6 là phần cần chốt trước khi làm PCB.** AN4879 minh họa dùng LDO sụt áp thấp khi cấp từ VBUS. Với đường hiện tại, nếu USB tại J6 là 4,75 V và D35 sụt 0,4 V, U7 chỉ nhận khoảng 4,35 V. Chênh lệch tới 3,3 V là 1,05 V, trong khi datasheet dòng AMS1117 công bố dropout tối đa 1,3 V ở 0,8 A. Đây là kiểm tra biên áp theo điều kiện giả định, cần xác nhận ở dòng tải thực và USB thấp nhất. VDDUSB cần giữ từ 3,0 V khi PHY USB hoạt động. Ngoài ra, C58/C61 hiện ghi 22 µF 0805. Nếu dùng đúng AMS1117 của Advanced Monolithic Systems, tài liệu dùng 22 µF tantalum để đảm bảo ổn định. Chốt mã tụ và điều kiện ESR theo datasheet của đúng LDO thực tế. [AN4879 nguồn USB](https://www.st.com/resource/en/application_note/an4879-usb-hardware-and-pcb-guidelines-for-stm32-mcus.pdf#page=15) · [Datasheet AMS1117, dropout và ổn định](https://datasheet.lcsc.com/lcsc/1811142212_Advanced-Monolithic-Systems-AMS1117-3-3_C6186.pdf)

## Điểm cần xác nhận khi lắp và chạy

- **HSE.** Y1 25 MHz khớp cấu hình clock. C10/C15 hiện 22 pF. Chốt giá trị theo điện dung tải và ESR của đúng mã Y1, cùng điện dung ký sinh của PCB. [ST AN2867](https://www.st.com/resource/en/application_note/cd00221665-oscillator-design-guide-for-stm8afals-stm32-mcus-and-mpus-stmicroelectronics.pdf)
- **USB khi chỉ cấp qua J6.** Đo `+3.3V_IC` tại chân VDDUSB dưới tải. Đường SS14 và AMS1117 có sụt áp, nên cần xác nhận VDDUSB đạt mức tối thiểu 3,0 V khi sử dụng PHY USB. [DS11853, điều kiện USB](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=28)
- **Tín hiệu ADC ngoài.** Đo biên độ feedback của servo và ngõ ra Hall theo GND tại tải. ADC đọc trong khoảng từ VSSA đến VREF+. MUX CD74HC4067 cũng cần tín hiệu trong dải nguồn của nó. R78/R79 chia 5 V xuống 1,25 V với trở nguồn 7,5 kΩ, cần chọn thời gian lấy mẫu phù hợp. [DS11853, đặc tính ADC](https://www.st.com/resource/en/datasheet/stm32f723ie.pdf#page=155) · [Datasheet CD74HC4067](https://www.ti.com/lit/ds/symlink/cd74hc4067.pdf)
- **Module cắm ngoài và firmware.** Đối chiếu pinout, mức logic và dạng ngõ ra của đúng module TFT, Hall, IMU, mic và loa. Firmware Zephyr hiện khai báo USART1 console. Các bus, ADC, PWM, CAN và USB cần được cấu hình theo bảng này khi triển khai firmware. [Device tree hiện tại](../../../../../firmware/boards/custom/quadruped_f723/quadruped_f723.dts)

## Bảng đủ 144 chân

Cột cuối là số trang DS11853 Rev 10 cho số chân và tên chân trong Bảng 10. NC là GPIO chưa dùng có dấu no-connect trên schematic.

| Chân U2 | Tên theo ST | Net hiện tại | Chức năng đã đối chiếu | Trang ST |
|---:|---|---|---|---:|
| 1 | `PE2` | `CAM_SCK` | SPI4_SCK · AF5 | 61 |
| 2 | `PE3` | `CAM1_CS` | GPIO ra, CS camera J13 | 61 |
| 3 | `PE4` | `CAM2_CS` | GPIO ra, CS camera J14 | 61 |
| 4 | `PE5` | `CAM_MISO` | SPI4_MISO · AF5 | 61 |
| 5 | `PE6` | `CAM_MOSI` | SPI4_MOSI · AF5 | 61 |
| 6 | `VBAT` | `+3.3V_IC` | Nguồn backup domain, C120 100 nF mới | 61 |
| 7 | `PC13` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 8 | `PC14- OSC32_IN (PC14)` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 9 | `PC15- OSC32_OUT (PC15)` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 10 | `PF0` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 11 | `PF1` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 12 | `PF2` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 13 | `PF3` | `EXT_5V_SENSE` | ADC3_IN9 | 62 |
| 14 | `PF4` | `NC` | GPIO chưa dùng, có dấu NC | 62 |
| 15 | `PF5` | `NC` | GPIO chưa dùng, có dấu NC | 63 |
| 16 | `VSS` | `GND` | Mass số | 63 |
| 17 | `VDD` | `+3.3V_IC` | Nguồn số | 63 |
| 18 | `PF6` | `MIC_SD` | SAI1_SD_B · AF6 | 63 |
| 19 | `PF7` | `NC` | GPIO chưa dùng, có dấu NC | 63 |
| 20 | `PF8` | `MIC_SCK` | SAI1_SCK_B · AF6 | 63 |
| 21 | `PF9` | `MIC_WS` | SAI1_FS_B · AF6 | 63 |
| 22 | `PF10` | `NC` | GPIO chưa dùng, có dấu NC | 63 |
| 23 | `PH0-OSC_IN` | `OSC_IN` | HSE 25 MHz vào, kiểm tra tải của Y1 | 63 |
| 24 | `PH1-OSC_OUT` | `OSC_OUT` | HSE 25 MHz ra, kiểm tra tải của Y1 | 64 |
| 25 | `NRST` | `NRST` | Reset mức thấp, SW1 và TP1 | 64 |
| 26 | `PC0` | `HALL_FL` | ADC1/2/3_IN10 | 64 |
| 27 | `PC1` | `HALL_FR` | ADC1/2/3_IN11 | 64 |
| 28 | `PC2` | `HALL_BL` | ADC1/2/3_IN12 | 64 |
| 29 | `PC3` | `HALL_BR` | ADC1/2/3_IN13 | 64 |
| 30 | `VDD` | `+3.3V_IC` | Nguồn số | 64 |
| 31 | `VSSA` | `GNDA` | VSSA, nối GND tại NT2 | 64 |
| 32 | `VREF+` | `MCU_VDDA` | Tham chiếu ADC, dùng chung nhánh lọc VDDA | 64 |
| 33 | `VDDA` | `MCU_VDDA` | Nguồn analog qua FB1 | 64 |
| 34 | `PA0-WKUP` | `NC` | GPIO chưa dùng, có dấu NC | 65 |
| 35 | `PA1` | `NC` | GPIO chưa dùng, có dấu NC | 65 |
| 36 | `PA2` | `NC` | GPIO chưa dùng, có dấu NC | 65 |
| 37 | `PA3` | `NC` | GPIO chưa dùng, có dấu NC | 66 |
| 38 | `VSS` | `GND` | Mass số | 66 |
| 39 | `VDD` | `+3.3V_IC` | Nguồn số | 66 |
| 40 | `PA4` | `I2S_WS` | I2S3_WS · AF6 | 66 |
| 41 | `PA5` | `TFT_SCK` | SPI1_SCK · AF5 | 66 |
| 42 | `PA6` | `TFT_MISO` | SPI1_MISO · AF5 | 66 |
| 43 | `PA7` | `TFT_MOSI` | SPI1_MOSI · AF5 | 66 |
| 44 | `PC4` | `ADC_FB_FILTERED` | ADC1/2_IN14 | 66 |
| 45 | `PC5` | `TFT_DC` | GPIO ra, chọn dữ liệu/lệnh TFT | 66 |
| 46 | `PB0` | `PB0` | GPIO ra, LED D33 qua R88 | 67 |
| 47 | `PB1` | `TFT_RST` | GPIO ra, reset TFT | 67 |
| 48 | `PB2` | `TOUCH_CS` | GPIO ra, CS touch | 67 |
| 49 | `PF11` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 50 | `PF12` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 51 | `VSS` | `GND` | Mass số | 67 |
| 52 | `VDD` | `+3.3V_IC` | Nguồn số | 67 |
| 53 | `PF13` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 54 | `PF14` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 55 | `PF15` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 56 | `PG0` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 57 | `PG1` | `NC` | GPIO chưa dùng, có dấu NC | 67 |
| 58 | `PE7` | `MUX_S0` | GPIO ra, S0 của CD74HC4067 | 67 |
| 59 | `PE8` | `MUX_S1` | GPIO ra, S1 của CD74HC4067 | 68 |
| 60 | `PE9` | `MUX_S2` | GPIO ra, S2 của CD74HC4067 | 68 |
| 61 | `VSS` | `GND` | Mass số | 68 |
| 62 | `VDD` | `+3.3V_IC` | Nguồn số | 68 |
| 63 | `PE10` | `MUX_S3` | GPIO ra, S3 của CD74HC4067 | 68 |
| 64 | `PE11` | `TFT_BL_PWM` | TIM1_CH2 · AF1 | 68 |
| 65 | `PE12` | `NC` | GPIO chưa dùng, có dấu NC | 68 |
| 66 | `PE13` | `NC` | GPIO chưa dùng, có dấu NC | 68 |
| 67 | `PE14` | `NC` | GPIO chưa dùng, có dấu NC | 68 |
| 68 | `PE15` | `NC` | GPIO chưa dùng, có dấu NC | 68 |
| 69 | `PB10` | `DRV_SCL` | I2C2_SCL · AF4 | 69 |
| 70 | `PB11` | `DRV_SDA` | I2C2_SDA · AF4 | 69 |
| 71 | `VCAP_1` | `VCAP1` | Đầu ra bộ ổn áp lõi, C20 2,2 µF | 69 |
| 72 | `VDD` | `+3.3V_IC` | Nguồn số | 69 |
| 73 | `PB12` | `NC` | GPIO chưa dùng, có dấu NC | 70 |
| 74 | `PB13` | `USB_VBUS_SENSE` | GPIO vào, đọc VBUS đã chia áp | 70 |
| 75 | `OTG_HS_REXT` | `R_USB` | Điện trở hiệu chuẩn USB HS, R77 3 kΩ ±1% | 70 |
| 76 | `VDD12OTGHS` | `VUSB_1.2` | Đầu ra ổn áp PHY HS, C23 2,2 µF | 70 |
| 77 | `PB14` | `USB_HS_N` | OTG_HS_DM · AF12 | 70 |
| 78 | `PB15` | `USB_HS_P` | OTG_HS_DP · AF12 | 71 |
| 79 | `PD8` | `NC` | GPIO chưa dùng, có dấu NC | 71 |
| 80 | `PD9` | `NC` | GPIO chưa dùng, có dấu NC | 71 |
| 81 | `PD10` | `NC` | GPIO chưa dùng, có dấu NC | 71 |
| 82 | `PD11` | `NC` | GPIO chưa dùng, có dấu NC | 71 |
| 83 | `PD12` | `NC` | GPIO chưa dùng, có dấu NC | 71 |
| 84 | `PD13` | `NC` | GPIO chưa dùng, có dấu NC | 71 |
| 85 | `VSS` | `GND` | Mass số | 71 |
| 86 | `VDD` | `+3.3V_IC` | Nguồn số | 72 |
| 87 | `PD14` | `NC` | GPIO chưa dùng, có dấu NC | 72 |
| 88 | `PD15` | `NC` | GPIO chưa dùng, có dấu NC | 72 |
| 89 | `PG2` | `TOUCH_IRQ` | GPIO vào, EXTI2 nếu dùng ngắt | 72 |
| 90 | `PG3` | `CAM1_SCL_GPIO` | GPIO open-drain, I²C mềm SCL | 72 |
| 91 | `PG4` | `CAM1_SDA_GPIO` | GPIO open-drain, I²C mềm SDA | 72 |
| 92 | `PG5` | `NC` | GPIO chưa dùng, có dấu NC | 72 |
| 93 | `PG8` | `NC` | GPIO chưa dùng, có dấu NC | 72 |
| 94 | `VSS` | `GND` | Mass số | 72 |
| 95 | `VDDUSB` | `+3.3V_IC` | VDDUSB, C28 100 nF và C117 1 µF | 72 |
| 96 | `PC6` | `NC` | GPIO chưa dùng, có dấu NC | 72 |
| 97 | `PC7` | `NC` | GPIO chưa dùng, có dấu NC | 72 |
| 98 | `PC8` | `NC` | GPIO chưa dùng, có dấu NC | 73 |
| 99 | `PC9` | `NC` | Để hở, có I2C3_SDA AF4 | 73 |
| 100 | `PA8` | `NC` | Để hở, có I2C3_SCL AF4 | 73 |
| 101 | `PA9` | `CONSOLE_TX` | USART1_TX · AF7 | 73 |
| 102 | `PA10` | `CONSOLE_RX` | USART1_RX · AF7 | 73 |
| 103 | `PA11` | `NC` | Để hở, OTG_FS_DM của DFU ROM | 73 |
| 104 | `PA12` | `NC` | Để hở, OTG_FS_DP của DFU ROM | 73 |
| 105 | `PA13 (JTMS-SWDIO)` | `SWDIO` | SWDIO · AF0 | 73 |
| 106 | `VCAP_2` | `VCAP2` | Đầu ra bộ ổn áp lõi, C21 2,2 µF | 73 |
| 107 | `VSS` | `GND` | Mass số | 73 |
| 108 | `VDD` | `+3.3V_IC` | Nguồn số | 73 |
| 109 | `PA14 (JTCK-SWCLK)` | `SWCLK` | SWCLK · AF0 | 74 |
| 110 | `PA15 (JTDI)` | `NC` | GPIO chưa dùng, có dấu NC | 74 |
| 111 | `PC10` | `I2S_BCLK` | I2S3_CK · AF6 | 75 |
| 112 | `PC11` | `NC` | GPIO chưa dùng, có dấu NC | 75 |
| 113 | `PC12` | `I2S_DIN` | I2S3_SD · AF6 | 75 |
| 114 | `PD0` | `CAN_RX` | CAN1_RX · AF9 | 75 |
| 115 | `PD1` | `CAN_TX` | CAN1_TX · AF9 | 75 |
| 116 | `PD2` | `SPK_EN` | GPIO ra, điều khiển SD của module loa | 75 |
| 117 | `PD3` | `TFT_CS` | GPIO ra, CS TFT | 75 |
| 118 | `PD4` | `NC` | GPIO chưa dùng, có dấu NC | 75 |
| 119 | `PD5` | `NC` | GPIO chưa dùng, có dấu NC | 75 |
| 120 | `VSS` | `GND` | Mass số | 75 |
| 121 | `VDDSDMMC` | `+3.3V_IC` | Nguồn SDMMC I/O, C118 100 nF và C119 1 µF | 75 |
| 122 | `PD6` | `NC` | GPIO chưa dùng, có dấu NC | 76 |
| 123 | `PD7` | `LED_R` | GPIO ra, LED D34 qua R89 | 76 |
| 124 | `PG9` | `NC` | GPIO chưa dùng, có dấu NC | 76 |
| 125 | `PG10` | `NC` | GPIO chưa dùng, có dấu NC | 76 |
| 126 | `PG11` | `INT_IMU` | GPIO vào, EXTI11 nếu dùng ngắt | 76 |
| 127 | `PG12` | `NC` | GPIO chưa dùng, có dấu NC | 76 |
| 128 | `PG13` | `NC` | GPIO chưa dùng, có dấu NC | 77 |
| 129 | `PG14` | `NC` | GPIO chưa dùng, có dấu NC | 77 |
| 130 | `VSS` | `GND` | Mass số | 77 |
| 131 | `VDD` | `+3.3V_IC` | Nguồn số | 77 |
| 132 | `PG15` | `NC` | GPIO chưa dùng, có dấu NC | 77 |
| 133 | `PB3 (JTDO/ TRACESWO)` | `NC` | GPIO chưa dùng, có dấu NC | 77 |
| 134 | `PB4 (NJTRST)` | `NC` | GPIO chưa dùng, có dấu NC | 77 |
| 135 | `PB5` | `NC` | GPIO chưa dùng, có dấu NC | 78 |
| 136 | `PB6` | `NC` | GPIO chưa dùng, có dấu NC | 78 |
| 137 | `PB7` | `NC` | GPIO chưa dùng, có dấu NC | 78 |
| 138 | `BOOT` | `BOOT0` | R73 kéo thấp, JP1 chọn bootloader khi reset | 78 |
| 139 | `PB8` | `SCL_IMU` | I2C1_SCL · AF4 | 78 |
| 140 | `PB9` | `SDA_IMU` | I2C1_SDA · AF4 | 78 |
| 141 | `PE0` | `NC` | GPIO chưa dùng, có dấu NC | 79 |
| 142 | `PE1` | `NC` | GPIO chưa dùng, có dấu NC | 79 |
| 143 | `PDR_ON` | `PDR_ON` | R75 0 Ω lên +3.3V_IC để dùng reset nội | 79 |
| 144 | `VDD` | `+3.3V_IC` | Nguồn số | 79 |
