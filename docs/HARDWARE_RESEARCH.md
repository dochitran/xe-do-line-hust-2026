# Báo cáo kiểm chứng phần cứng, cơ khí, BOM, bản đồ & tương thích firmware — `Xe dò line`

Tất cả dữ liệu dưới đây được trích xuất và đối chiếu trực tiếp từ mã nguồn `.ino`, file CAD trong `line_cad\`, BOM Excel và các tài liệu PDF trong `File báo cáo dò Line\`.

---

## 1. Phần cứng & Sơ đồ đấu nối đã kiểm chứng (Robot thực tế)

Nguồn đối chiếu chính: `Code_Do_19_12/Code_Do_19_12.ino` (`USE_REAL_ROBOT_PINOUT = 1`, lines 38–73, 102–168), `HaiBui_Final.ino` (lines 14–20, 111–186, 698–711), và `SV-37_4changlinhngulam_Ho_so_Show_off_HRC_2026.pdf` (pp. 1–3).

| Thành phần | Thông số / Chân GPIO đã kiểm chứng | Nguồn |
|---|---|---|
| **MCU** | DOIT ESP32 DevKit V1 (ESP-WROOM-32, 30 pin, CP2102, Dual-Core 240 MHz) | `SV-37_...pdf` p. 3 |
| **Motor Driver** | TB6612FNG; **STBY nối cứng 3.3V** (`PIN_STBY = -1`, không dùng GPIO23 vì trùng I2C SDA) | `Code_Do_19_12.ino`:4, 56–57; `HaiBui_Final.ino`:15 |
| **Kênh Motor A (Trái)** | `PIN_AIN1 = 18`, `PIN_AIN2 = 21`, `PIN_PWMA = 14` | `Code_Do_19_12.ino`:50–52; `HaiBui_Final.ino`:177 |
| **Kênh Motor B (Phải)** | `PIN_BIN1 = 22`, `PIN_BIN2 = 19`, `PIN_PWMB = 27` | `Code_Do_19_12.ino`:53–55; `HaiBui_Final.ino`:178 |
| **Động cơ** | 2× JGA25-370 (620 RPM) tích hợp encoder từ Hall 4x | `SV-37_...pdf` pp. 1, 3 |
| **Encoder 4x (QEM ISR)** | Trái: `PIN_ENC_L_A = 4`, `PIN_ENC_L_B = 5` (`ENC_L_SIGN = -1`); Phải: `PIN_ENC_R_A = 16`, `PIN_ENC_R_B = 17` (`ENC_R_SIGN = +1`). Đọc trực tiếp `GPIO_IN_REG` trong `IRAM_ATTR` (pin `< 32`). | `Code_Do_19_12.ino`:58–63, 1052–1076; `HaiBui_Final.ino`:164–165, 182–183 |
| **Cảm biến dò line 8 mắt** | 8 kênh Analog LDR (`ACTIVE_ON_BLACK = 0`: line đen ADC thấp, nền trắng ADC cao): `SENSOR_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26}` | `Code_Do_19_12.ino`:42, 44; `HaiBui_Final.ino`:112, 173 |
| **Nút nhấn & LED** | `PIN_BTN_CALIB = 0` (BOOT), `PIN_BTN_START = 13` (nhấn ngắn Start/Stop, giữ ≥900ms Calib), `PIN_BTN_MODE = 12` (MTDI strapping — cảnh báo không giữ nút/kéo HIGH khi bật nguồn), `PIN_LED = 2` | `Code_Do_19_12.ino`:67–71, 1748–1752; `HaiBui_Final.ino`:18–20, 184 |
| **I2C Bus** | `SDA = GPIO23`, `SCL = GPIO15`, 400 kHz | `Code_Do_19_12.ino`:65–66, 1670–1671; `HaiBui_Final.ino`:16, 179 |
| **OLED SSD1306 (0x3C/0x3D)** | Phần cứng có gắn trên board xanh, nhưng **đã tắt mặc định** trong `Code_Do_19_12` & `Code_Do_Final`: `// #define USE_OLED_SSD1306`; chỉ bật trong `HaiBui_Final.ino` | `Code_Do_19_12.ino`:27–28; `Code_Do_Final.ino`:34–35; `HaiBui_Final.ino`:15, 113 |
| **ToF VL53L0X (0x29)** | **Bật trong `Code_Do_Final.ino` (vỏ v2, `+65 mm`, né trụ `Ø30`, poll non-blocking Core 0)** và `HaiBui_Final.ino`; **không dùng** trong `Code_Do_19_12.ino` | `Code_Do_Final.ino`:29–46, 164–195; `HaiBui_Final.ino`:15, 114, 147–152 |
| **Còi (Buzzer)** | Không có chân buzzer nào được định nghĩa trong cả 4 file `.ino` | Tìm kiếm toàn bộ 4 `.ino` |

### File CAD cơ khí in 3D (`line_cad\` & `Bản vẽ vỏ xe\`)
- Vỏ v1 (`line_cad\`): `A_Main_Chassisok_in.SLDPRT` / `.STL` (khung chính `194×120×29 mm`), `D1_Motor_Clamp_Top1ok_in.SLDPRT` / `.STL`, `E_Front_Skid_Supportok_in.SLDPRT` / `.STL`.
- Vỏ v2 OptB (`Bản vẽ vỏ xe\`, dùng cho Chung kết):
  - `ThanXe_v2_OptB_SW2026.step` (`126.0 × 120.0 × 32.67 mm`, `70.8 g`, trục motor `X=23.0, Z=26.5, Ø25.30 mm`; cặp lỗ gá cảm biến `X=123.56, Y=50/70 mm → +100.56 mm` từ trục bánh → `L=106.6 mm`).
  - `NapXe_v2_OptB_Khit_SW2026.step` (`96.0 × 120.0 × 24.0 mm`, `79.7 g`, mép trước nắp `+78.0 mm` so với trục bánh; 3 lỗ M3 trước tại `X=97.5 mm`, đặt `VL53L0X` ở vùng `+65..+78 mm`).

---

## 2. Cơ khí & Hình học mạch cảm biến 8 mắt cánh cong (6+2)

Nguồn: `Code_Do_19_12.ino` (lines 4–5, 72–73, 102–119, 133–136) và `HaiBui_Final.ino` (lines 5–9, 124–128, 134–136, 166–175).

- **Bánh xe & Encoder**: `WHEEL_DIAMETER_MM = 68.0f`, `WHEEL_TRACK_MM = 155.313f`, `ENCODER_PPR_4X = 408.3f` → `MM_PER_PULSE_4X = (π × 68.0) / 408.3 ≈ 0.5232 mm/xung`.
- **Mạch cảm biến 8 mắt cánh cong (6+2)**:
  - Phủ bì PCB: `100.0 × 70.0 mm`, 2 lỗ ốc cách tâm `20.0 mm`.
  - Khoảng cách trục bánh → hàng 6 mắt trước (`S1..S6`): `SENSOR_BAR_LENGTH_MM = 105.0f`; bước mắt hàng ngang `SENSOR_PITCH_MM = 12.0f`.
  - Hai mắt cánh ngoài (`S0`, `S7`): rộng `ARC_WIDTH_MM = 84.0f` (`±42 mm`), lùi dọc trục `ARC_CURVATURE_MM = 18.0f` (cánh tay đòn thực `87 mm`).
  - Trọng số bù cánh tay đòn (`105 / 87 ≈ 1.207`): `SENSOR_WEIGHTS[8] = {-4220, -2500, -1500, -500, 500, 1500, 2500, 4220}`.
  - Chống nhiễu vạch ngang/đảo màu: `WING_EXIT_MASK_DIST_MM = 36.0f`, `WING_CROSS_MASK_DIST_MM = 46.0f`.

---

## 3. Nguồn & Thông số động lực

Nguồn: `Code_Do_19_12.ino` (lines 45–55, 64, 126–131, 159–167).

- `V_BAT_NOMINAL = 10.0f` (`V_BAT_MIN_SAFE = 6.5f`). Pin thực tế dùng hệ ~10–11.1V (3S).
- `ENABLE_BAT_ADC = 0` do `PIN_BAT_ADC = 27` xung đột trực tiếp với `PIN_PWMB = 27` khi `USE_REAL_ROBOT_PINOUT = 1`.
- `PWM_FREQ_HZ = 5000`, `PWM_RES_BITS = 10` (`PWM_MAX_DUTY = 1023`).
- Feedforward & Inner PI đồng bộ cho motor thực `V_WHEEL_SAT_MPS = 1.65f` m/s: `MOTOR_DEADZONE_PWM = 140.0f`, `MOTOR_KV_FF = 535.0f`, `DEFAULT_KP_MOTOR = 260.0f`, `DEFAULT_KI_MOTOR = 220.0f`, `MOTOR_INTEGRAL_LIMIT = 140.0f`.

---

## 4. Các sai lệch (Discrepancies) quan trọng giữa tài liệu cũ và code thực tế

### (a) BOM Excel ban đầu vs. Xe thực tế đã lắp
| Hạng mục | BOM Excel (`Danh_sach_linh_kien_Xe_do_line.xlsx`) | Xe thực tế (`Code_Do_19_12.ino` / `HaiBui_Final.ino` / `SV-37`) |
|---|---|---|
| **Pin** | Pin LiPo 2S `7.4V` | Hệ pin ~`10.0V – 11.1V` (3S; `V_BAT_NOMINAL = 10.0f`) |
| **Bánh xe** | Bánh cao su `Ø65 mm` | Bánh `Ø68.0 mm`, track `155.313 mm` |
| **Khung chassis** | Phíp đồng đục lỗ + gá nhôm chữ L | Khung & giá motor **in 3D** (`line_cad\*.STL`) |
| **STBY TB6612FNG** | Không ghi rõ | **Nối cứng lên 3.3V** (`PIN_STBY = -1`) |
| **Đo áp pin ADC** | Trở `10k` và `20k` vào ADC | Đã bỏ (`ENABLE_BAT_ADC = 0`) vì `GPIO27` dùng cho `PWMB` |
| **Active Buzzer 5V** | Có trong danh sách mua | Không sử dụng trong bất kỳ bản `.ino` nào |
| **OLED 0.96"** | Có trong danh sách mua | Đã comment tắt mặc định trong `Code_Do_*` (dễ hỏng màn / không cần lúc chạy 1kHz) |

### (b) Tương thích phần cứng giữa các bản Firmware trong repo GitHub
| Tham số / Tính năng | `Code_Do_19_12.ino` (Vỏ v1 — Chuẩn vòng loại) | `Code_Do_Final.ino` (Vỏ v2 — Chung kết SV) |
|---|---|---|
| **Tình trạng đồng bộ xe thật** | **Đã đồng bộ 100%** (vỏ v1) | **Đã đồng bộ 100%** (vỏ v2 OptB `ThanXe_v2_OptB_SW2026.step` + `NapXe_v2_OptB_Khit_SW2026.step`) |
| **`PIN_STBY`** | `-1` (STBY nối cứng 3.3V) | `-1` (STBY nối cứng 3.3V) |
| **`PWM_FREQ_HZ`** | `5000` Hz | `5000` Hz |
| **`WHEEL_TRACK_MM` / `SENSOR_BAR_LENGTH_MM`** | `155.313 mm` / `105.0 mm` | `155.313 mm` / **`106.6 mm`** (lỗ `X=123.56 mm`) |
| **`ARC_WIDTH_MM` / `ARC_CURVATURE_MM`** | `84.0 mm` / `18.0 mm` | `84.0 mm` / `18.0 mm` |
| **`SENSOR_WEIGHTS[8]`** | `{±4220, ±2500, ±1500, ±500}` | **`{±4210, ±2500, ±1500, ±500}`** (`106.6 / 88.6`) |
| **`VL53L0X` / `NVS`** | Tắt / `line_bot_q19` (`0xA55A2035UL`) | Bật (`+65 mm`, `trig=430 mm`) / `line_bot_fin` (`0xA55A2039UL`) |
| **`MOTOR_DEADZONE_PWM` / `MOTOR_KV_FF`** | `140` / `535`, `V_WHEEL_SAT_MPS = 1.65` | `140` / `535`, `V_WHEEL_SAT_MPS = 1.65` |
| **Phù hợp với sa bàn** | Vòng loại Bảng Sinh viên 19/12 | Chung kết Bảng Sinh viên (`Ck-sinh-vien.pdf`, né trụ `Ø30`, vòng ngoài `R218`) |

---

## 5. Đối chiếu hai sa bàn thi đấu (`Thể lệ HRC 2026.pdf` + 2 bản vẽ BTC)

- **Sa bàn Vòng bảng Sinh viên (`sa_ban_vong_bang_sinh_vien.pdf`, `A0 1:10 / 1:5`, `4000 × 3000 mm`)**: `Start (300)` → `R175` → vùng `Đảo màu (350)` → `R175` → `3 ô lục giác (400)` → vòng bánh răng `R231` (10 răng uốn lượn `R32..R89.2`) + đoạn `Mất line` đứt nét → vòng `R218` (2 nhánh tắt `STOP`) → khối chữ `HUST (720 × 288, rãnh 144)` → `5 gờ giảm tốc (300 × 18, bước 100)` → `Finish (300)`.
- **Sa bàn Chung kết Bảng Sinh viên (`Ck-sinh-vien.pdf`, `A1 1:10 / 1:5`, `4000 × 3000 mm` — mới cập nhật 22/12/2026)**: Bố cục chính giống vòng bảng nhưng khác ở 3 điểm: **4 khe `Mất line` ghi rõ `50 mm`** trên vòng `R231`, thêm **`Chướng ngại vật Ø30`** đặt ngay trên đường chéo dẫn vào vòng `R218` (2 nhánh tắt gắn `STOP`), và **5 `Gờ giảm tốc` rộng `250 × 18 mm`, bước `100 mm`**. *(Bản mẫu cũ trong lịch sử git có 7 ô tổ ong `200`, `R125`, `R574/R231`, `R184` khối lập phương + lối tắt tông hộp thưởng `D325`, `HUST 500×400`, đường thẳng cuối `1500 mm`.)*
