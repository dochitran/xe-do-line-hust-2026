# Bàn giao Dự án Xe Dò Line HUST 2026 (Dành cho Claude Pro)

> **Cập nhật lần cuối:** `2026-12-25`  
> **Mục đích:** Tóm tắt đầy đủ hiện trạng code, phần cứng, sơ đồ chân, sa bàn, các lỗi thực tế đã sửa, cạm bẫy cần tránh, và việc cần làm tiếp theo để **Claude Pro** tiếp nhận và xử lý ngay mà không mất thời gian dò lại từ đầu.

---

## 1. Tổng quan Dự án & Trạng thái Git

- **Cuộc thi:** HUST Robotics Competition (**HRC 2026**) — **Chung kết Bảng Sinh viên** (`Ck-sinh-vien.pdf`, khổ sa bàn `4000 × 3000 mm`).
- **Workspace local:** `f:\Tài liệu học HUST\Cảm biến và xử lý tín hiệu\Xe dò line\Code dò Line`
- **GitHub repo:** `https://github.com/dochitran/xe-do-line-hust-2026` (nhánh `main`)
- **Commit trước khi đồng bộ bàn giao:**
  - `bd9f5ec` — `[2026-12-24] Boost Auto-Calib spin PWM (380), slew (8000), and sweep angle (1.00 rad)`
  - `336350b` — `[2026-12-24] Remove Code_Do_Random, add Final & Final_Log (VL53L0X ON), update 19_12, docs & v2 OptB CAD renders`
  - `0fb3b51` — `[2026-12-19] Update README with latest real robot photos, hardware specs, R218 rule, and speed profiles`
  - `defff32` — `[2026-12-18] Fix real-HW wobble, soft launch, calib spin, and R218 circle (no shortcut)`
- **Git tags:** `2026-12-17-baseline`, `2026-12-17-speed-fix`, `2026-12-17-max-17s`, `2026-12-18-fix`
- **Trạng thái đồng bộ (`2026-12-25`):**
  - Đã tracked & đồng bộ lên `origin/main`: `Code_Do_19_12/`, `Code_Do_19_12_Log_VL53L0X/`, `Code_Do_Final/`, `Code_Do_Final_Log/`, `README.md`, `CONTEXT.md`, `docs/`, và `HANDOFF_CLAUDE_PRO.md` *(file này)*.
  - Cố ý giữ local-only (untracked, không đẩy GitHub theo yêu cầu người dùng): `Code_Test_VL53L0X/`.

---

## 2. Thông số Phần cứng & Sơ đồ chân (Bất biến — KHÔNG ĐƯỢC VI PHẠM)

| Hạng mục | Cấu hình chuẩn | Lưu ý sống còn |
| :--- | :--- | :--- |
| **MCU** | `ESP32 DevKit 30P` (cổng USB-C, `CP2102`/`CH340`) | FreeRTOS 2 nhân: Core 1 chạy điều khiển `1000 Hz`, Core 0 chạy UI / `VL53L0X` / NVS. Stack mỗi task đã nâng lên `6144 B` trên các bản mới. |
| **Cảm biến dò line** | **`Cánh cong 6+2`** — 8 mắt LDR Analog: `SENSOR_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26}` (`S0 → S7`, trái → phải) | `ACTIVE_ON_BLACK = 0` (nền trắng ADC cao, vạch đen ADC thấp). Tắt WiFi/BT để đọc sạch `GPIO25/26` (`ADC2`). |
| **Hình học cảm biến** | `Hàng trước` (`S1..S6`, bước `12 mm`), `Mắt cánh` (`S0, S7` rộng `±42 mm`, lùi `18 mm`) | **`Trọng số bù tay đòn`**: `±4220` cho vỏ v1 (`Code_Do_19_12`, `L = 105.0 mm`); `±4210` cho vỏ v2 OptB (`Code_Do_Final` / `Log`, `L = 106.6 mm`). |
| **Driver động cơ** | `TB6612FNG` (`PWM 5 kHz`, `10-bit`, duty `0..1023`) | **`STBY nối cứng 3.3V`** (`PIN_STBY = -1`). **TUYỆT ĐỐI** không gán `GPIO23` làm `STBY`. |
| **Motor Trái (A)** | `AIN1 = 18`, `AIN2 = 21`, `PWMA = 14` | Nếu quay ngược → đảo 2 dây `AO1/AO2`. |
| **Motor Phải (B)** | `BIN1 = 22`, `BIN2 = 19`, **`PWMB = 27`** | **`ENABLE_BAT_ADC = 0`** — **CẤM** đấu mạch chia áp đọc pin vào `GPIO27`. |
| **Động cơ & Encoder** | 2× `JGA25-370 (620 RPM)`, encoder từ 4x **`408.3 PPR`** | `ENC_L = GPIO4/5` (`ENC_L_SIGN = -1`); `ENC_R = GPIO16/17` (`ENC_R_SIGN = +1`). |
| **Bánh xe & Track** | Bánh cao su gai `Ø68.0 mm`, rộng `27 mm`, track `W = 155.313 mm` | Trần tốc độ bánh xe: `V_WHEEL_SAT_MPS = 1.65 m/s`. |
| **Nguồn** | Pin `LiPo 3S` (`11.1–12.6V`, danh định `12.0V` ở `Final`; `10.0V` ở `19_12`) | Buck `LM2596` hạ áp `5.0V` nuôi ESP32 (`VIN`), cảm biến & encoder. |
| **Nút nhấn & LED** | `BTN_START = GPIO13`, **`BTN_MODE = GPIO12`**, `BTN_CALIB = GPIO0 (BOOT)`, `LED = GPIO2` | **`GPIO12` (`MTDI` strapping):** không giữ `BTN_MODE` khi bật nguồn, nếu không ESP32 không boot! |
| **Cảm biến vật cản** | `ToF VL53L0X` (`CJVL53L0X V2`), địa chỉ `0x29` | I2C **`SDA = GPIO23, SCL = GPIO15` @ `100 kHz`**, mép trước cách trục bánh `+65 mm` trên vỏ v2 OptB. |
| **OLED `SSD1306`** | Đã tháo rời khỏi xe thật | Tắt mặc định (`#define USE_OLED_SSD1306` đang comment). |
| **Vỏ in 3D (`v2 OptB`)** | `ThanXe_v2_OptB_SW2026.step` (`126.0 × 120.0 × 32.67 mm`) + `NapXe_v2_OptB_Khit_SW2026.step` (`96.0 × 120.0 × 24.0 mm`) | Đưa pin lên phía trước để giảm bốc đầu. Ảnh render PNG có sẵn trong `docs/assets/`. |

---

## 3. Sa bàn Chung kết (`Ck-sinh-vien.pdf`, `4000 × 3000 mm`) & Chiến thuật

Thứ tự bắt buộc từ `Start` đến `Finish` (vạch đen `18 ± 2 mm`):

1. `Start (300 × 300 mm)` → đoạn thẳng xuất phát → cua `R175`
2. Vùng **`Đảo màu (350 × 300 mm)`** (nền đen, vạch trắng) → `R109` → `R175`
3. **3 ô lục giác** liên tiếp (`400 mm`/ô)
4. Vòng **bánh răng `R231 / R583`** (10 răng, 2 nan gắn `STOP`) + **4 khe `Mất line` (`50 mm`/khe)**
5. Đường chéo chính có **`Chướng ngại vật Ø30`** → **né sang bên PHẢI bằng `VL53L0X` thuần cảm biến** (KHÔNG gán cứng tọa độ trụ)
6. **Bắt buộc đi vòng ngoài `R218`** (cấm rẽ tắt vào nhánh `STOP`)
7. **Khối chữ `HUST` (`720 × 288 mm`, rãnh `144 mm`) — đi TUYẾN DƯỚI theo hình người dùng vẽ:**
   - Đỉnh `T + S` → rẽ trái `90°` xuống `v_1428` (khe dọc giữa `U | S`) → rẽ phải `90°` đi đáy chữ `U` → lượn vòm dưới chữ `H` (dưới thanh ngang `144 mm`) → góc dưới trái chữ `H` → rẽ trái `90°` đi xuống
8. **`5 gờ giảm tốc`** (`250 × 18 mm`, bước `100 mm`) → dừng gọn trong **`Finish (300 × 300 mm)`**.

---

## 4. Hiện trạng 5 Thư mục Firmware & Tài liệu trên Đĩa (Kiểm chứng ngày `2026-12-25`)

| Firmware | Số dòng | Git status | `ENABLE_VL53L0X` | `L` (mm) | `V_BAT` / `DZ` / `KV_FF` | `CALIB_SPIN` / `SPAN` | NVS Namespace / Magic | Log / Tính năng riêng |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`Code_Do_19_12/Code_Do_19_12.ino`** | `2474` | Tracked (`bd9f5ec`) | Không có | `105.0` | `10.0V` / `140` / `535` | `235` / mặc định | `line_bot_q19` / `0xA55A2035UL` | Bản vòng bảng chạy thực tế ổn định nhất. **KHÔNG ĐƯỢC SỬA.** |
| **`Code_Do_Final/Code_Do_Final.ino`** | `3851` | Tracked (`bd9f5ec`) | **`1`** (Bật) | `106.6` | `12.0V` / `120` / `455` | **`380`** / **`500`** (`1.00 rad`) | `line_bot_fnl` / `0xA55A2041UL` | Chung kết **KHÔNG đọc log**, tuyến dưới `HUST`, Serial `diag/raw/tof/calib`. |
| **`Code_Do_Final_Log/Code_Do_Final_Log.ino`** | `4430` | Tracked (`bd9f5ec`) | **`1`** (Bật) | `106.6` | `12.0V` / `120` / `455` | **`380`** / **`500`** (`1.00 rad`) | `line_bot_log` / `0xA55A2042UL` | Chung kết **CÓ học map 2 lượt** (`TrackMapLearner` `10 mm`, `2200` điểm, `2,226 B`), Serial thêm `learn`, `log dump`, `log clear`. |
| **`Code_Do_19_12_Log_VL53L0X/Code_Do_19_12_Log_VL53L0X.ino`** | `3238` | Tracked (`origin/main`) | **`1`** (Bật)* | `105.0` | `10.0V` / `140` / `535` | `235` / mặc định | `line_bot_19vl` / `0xA55A2036UL` | Clone giữ nguyên 100% lõi bám line `19_12` + `VL53L0X` + `ObstacleBypassController` + `RunLogger` NVS (`50 mm/mẫu`, `420` mẫu = `5,056 B`), stack `6144 B`. |
| **`Code_Test_VL53L0X/Code_Test_VL53L0X.ino`** | `294` | Untracked (local) | Độc lập | — | — | — | — | Sketch test & căn offset `VL53L0X` (khóa motor `LOW`, I2C scan, TB 10 mẫu, Serial `+/-/r/s/i/h`). |

> \* **Lưu ý kiểm chứng trực tiếp trên đĩa:** Trong lịch sử chat trước đó từng có yêu cầu tắt cảm biến (`ENABLE_VL53L0X 0`) ở `Code_Do_19_12_Log_VL53L0X.ino`, nhưng kiểm tra trực tiếp file trên đĩa ngày `2026-12-25` (dòng 30) đang là **`#define ENABLE_VL53L0X 1`**. Claude Pro hãy kiểm tra và xác nhận lại với người dùng trước khi nạp hoặc chỉnh tiếp.

### Các bản đã xóa
- `Code_Do_Random/`: đã xóa cả local lẫn GitHub (commit `336350b`).
- `final_nho_map/`: từng tạo thử nghiệm bản thuộc map `981` điểm `PROGMEM` + `VL53L0X` + `RunLogger`, hiện người dùng đã xóa thư mục khỏi máy.

### Tài liệu & Assets đã có trong `docs/` và gốc repo
- `CONTEXT.md` — từ vựng thống nhất dự án
- `README.md` — sổ tay phần cứng, sơ đồ chân, hướng dẫn nạp/calib/4 `Cấp tốc độ`, lịch sử version
- `docs/HARDWARE_RESEARCH.md` — đối chiếu số liệu từ mã nguồn & PDF BTC
- `docs/OPENSOURCE_LINE_FOLLOWER_RESEARCH.md` — tổng hợp 5 repo GitHub open-source (`hoangtrkhanh/ESP32S3_Line_Follower`, `wogen-99/esp32-line-follower-dual-pid`, `NirmalyaLenka/autonomous-line-follower-obstacle-avoidance`, `senbonhb/L1N16R-V3`, `Lin-Decai/TrackBalance`) + `Pololu QTRSensors`, `UKMARS`, ST `VL53L0X UM2039`
- `docs/WHEELS_GRIP_RESEARCH.md` — nghiên cứu độ bám bánh xe
- `docs/So_Tay_Phan_Cung_Va_Sa_Ban_Xe_Do_Line_HUST_2026.pdf`
- `docs/assets/`: ảnh xe thật (`robot_thuc_te_truoc.jpg`, `robot_thuc_te_sau.jpg`), 3 ảnh render CAD vỏ `v2 OptB` (`vo_xe_v2_optb_tong_the.png`, `vo_xe_than_v2_optb.png`, `vo_xe_nap_v2_optb.png`), `schematic_wiring.svg`, `sensor_curved_wing.svg`, `sensor_pcb_3d.jpg`, `map_vong_loai_19_12.png`, `map_chung_ket_hrc_2026.png`.

---

## 5. Các Lỗi Gốc & Cạm bẫy Đã Phát hiện / Đã Sửa (KHÔNG LẶP LẠI)

1. **`Auto-Calib` & nhiễm độc NVS (`Code_Do_Final` / `Code_Do_Final_Log`)**:
   - `CALIB_SPIN_PWM = 200` quá yếu trên bánh gai `27 mm` → đã tăng lên **`380`**, `CALIB_SLEW_RATE = 8000`, `CALIB_TARGET_SWEEP_RAD = 1.00 rad` (`~57°`), timeout dự phòng `650 / 1950 / 2600 ms` (chỉ vượt sớm bằng góc encoder ở Phase 2 khi encoder thực sự quay `|θ| >= 0.10 rad`), và `activeBrake()` `250 ms` ở Phase 3.
   - Ngưỡng tương phản cũ (`span >= 150` / `> 100`) khiến nhiễu nền trắng (`span ≈ 220`) bị nhận là vạch đen giả → đã siết **`CALIB_MIN_SPAN = 500`** đồng nhất ở `finalizeCalibration()`, `process()`, và bước load NVS khi boot.
   - `sampleCalibrationStep()` chỉ đọc `1 analogRead`/kênh/nhịp 1 ms đưa vào `medianOf3` theo 3 nhịp (chống gai EMI, không quá tải vòng `1 kHz`).
   - **Đóng băng `m_adc_min`/`m_adc_max` lúc chạy** (không cho trôi một chiều rồi bị `BTN_MODE` ghi đè vào NVS); hủy calib giữa chừng gọi `abortManualCalibration()` để khôi phục bảng cũ.

2. **Động lực 12V & chống bốc đầu**:
   - **Bẫy simulator:** `Web mô phỏng/simulator/src/physics.js` nhân PWM với `batteryVoltage / 7.4` (ở `12V` tạo motor ảo `~3.1 m/s`). Tuning theo mô hình đó từng kéo `MOTOR_DEADZONE_PWM = 90 / MOTOR_KV_FF = 340` làm xe thật bị đói lực kéo. Đã đưa về **`120 / 455`** cho `JGA25-370 620 RPM @ 12V`.
   - `LAUNCH_PWM_SLEW_MAX = 2200 PWM/s` cũ bóp cả 2 bánh độc lập gây nghẹt lái lúc xuất phát và **tái kích hoạt giữa đường** sau `LINE_LOST` → đã tách slew **common-mode** (chống bốc đầu) khỏi slew **differential-mode** (giữ đáp ứng lái nhanh).

3. **`HustRouteNavigator` cướp lái nhầm ở `IDLE`**:
   - Vạch đen đơn mờ (`spotRadius ≈ 5.5 mm`) phủ `S1..S3` từng kích hoạt `solid_left_t_bar`, cộng thêm `direct_v1428_armed` bật sau `420 mm` thẳng → xe tự rẽ trái mù. Đã siết `solid_left_t_bar` (`front_bar_eyes >= 4 && front_bar_left >= 3 && front_mass_diff >= 900`) và nâng ngưỡng chạy thẳng `IDLE` lên `900 mm` kèm debounce 2 nhịp.

4. **`VL53L0X` & xung đột bus I2C**:
   - **BẮT BUỘC** gọi `Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL)` (`23, 15`) ở `100 kHz` **trước** `g_tof_sensor.init()` (để `Adafruit_VL53L0X::begin()` không đụng `GPIO21/22` motor).
   - **KHÔNG** gọi `startRangeContinuous(0)` trên thư viện `Adafruit_VL53L0X` (chỉ thư viện Pololu dùng `0` cho back-to-back). Đúng chuẩn là `setMeasurementTimingBudgetMicroSeconds(20000)` + `startRangeContinuous(25)`.
   - `isRangeComplete()` vẫn trả `true` khi lỗi I2C, và `readRangeStatus()` trả giá trị cũ khi `raw == 0xFFFF` → bắt buộc kiểm tra **`m_lox.Status == VL53L0X_ERROR_NONE && raw != 0xFFFF && m_lox.readRangeStatus() == 0`**.
   - Luôn đẩy `TOF_INVALID_DIST_MM` vào ring buffer `m_med_buf[3]` khi out-of-range và xóa toàn bộ buffer khi quá `TOF_STALE_TIMEOUT_MS = 500 ms` để 1–2 gai crosstalk không lọt qua median filter.
   - Ngắt `avoid_armed` khi `|κ| > 1.8`, trong lục giác, bánh răng, `Đảo màu`, và `HUST`.

5. **Tràn stack FreeRTOS Core 0**:
   - **KHÔNG BAO GIỜ** khai báo `MapProfilePacket` (`2,226 B`), `RunLogPacket` (`5,056 B`), hay `float v_lim[2200]` làm biến cục bộ trên stack task/hàm. Luôn để `static` / truyền tham chiếu và giữ stack `6144 B`.

6. **`TrackMapLearner` (`Code_Do_Final_Log.ino`)**:
   - Ghi buffer tạm không phá hủy NVS map khi hủy; `stopRun()` khi dừng; cộng đủ quãng đường trong `bcmd.active` & `hcmd.override_wheels`; chỉ dùng `v_ref(s)` làm trần tốc độ nhìn trước (bỏ `map_clear_straight`); `log dump` gọi `vTaskDelay(1)` mỗi 16 dòng; `log clear` hủy cờ `g_req_map_save` và clamp `lm_gear_gap_count <= 4`.

---

## 6. Môi trường Build, Mô phỏng & Quy trình Đọc Log An toàn

- **`arduino-cli` path:** `C:\Users\ADMIN\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`
- **Thư viện Arduino scratch:** `C:\Users\ADMIN\.gemini\antigravity\brain\95fb83c6-c5ae-4f60-95c8-bf5ef11eb610\scratch\arduino_libs`
- **Lệnh biên dịch chuẩn (đã verified EXIT 0 trên cả 4 sketch chính):**
  ```powershell
  & "C:\Users\ADMIN\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" `
    compile --fqbn esp32:esp32:esp32 `
    --libraries "C:\Users\ADMIN\.gemini\antigravity\brain\95fb83c6-c5ae-4f60-95c8-bf5ef11eb610\scratch\arduino_libs" `
    --warnings default "<duong_dan_file_ino>"
  ```
- **Lưu ý compile test C++ plant:** Khi build với stubs trong `scratch`, bắt buộc đặt `-I"$S\parity_stubs"` **trước** `-I"$S\esp32_stubs"`.
- **Web mô phỏng:** `f:\Tài liệu học HUST\Cảm biến và xử lý tín hiệu\Xe dò line\Web mô phỏng\` (`simulator/src/physics.js`, `simulator/src/track_vong_loai_sv.js`).
- **Quy trình đọc log an toàn trên xe thật:**
  1. Chạy xong → **tắt công tắc / rút dây pin LiPo 3S 12V**.
  2. Cắm cáp USB Type-C vào ESP32 → mở Serial Monitor **`115200 baud`**.
  3. Gõ `log dump` (hoặc `diag`, `raw`, `tof`, `calib`). Dữ liệu log được lưu trong NVS nên **không mất khi rút pin**.

---

## 7. Việc Chưa Hoàn tất & Bước Tiếp theo Đề xuất cho Claude Pro

Hiện tại **chưa có dữ liệu log / CSV thực tế từ xe thật 12V** sau các bản sửa `bd9f5ec` và `Code_Do_19_12_Log_VL53L0X`. Đề xuất thứ tự làm việc tiếp:

1. **Xác nhận trạng thái `ENABLE_VL53L0X` ở `Code_Do_19_12_Log_VL53L0X.ino`:** hiện trên đĩa đang là `1` (bật), xác nhận người dùng muốn bật hay tắt (`0`) khi chạy test bám line so sánh với `Code_Do_Final.ino`.
2. **Kiểm tra bàn trên xe thật (5 phút):** nạp `Code_Do_Final.ino` (hoặc `Code_Do_19_12_Log_VL53L0X.ino`), chạy lần lượt `diag`, `raw`, `tof`, `calib` qua Serial `115200`. Xác nhận:
   - Cả 8 mắt LDR có `span >= 500` (`mask=0xFF`), không đứt/lỏng dây Dupont.
   - `VL53L0X` đọc thông thoáng không báo cảnh báo FoV `< 380 mm` (nếu báo, chỉnh gọn bó dây đầu xe và hơi ngẩng cảm biến lên `3–5°`).
   - Lực lắc `CALIB_SPIN_PWM = 380` / `1.00 rad` quét đủ hết vạch đen `18 mm` mà không bị quá mạnh/văng xe.
3. **Thu log thực tế ở cấp `CHAM` → `VUA` → `NHANH` → `MAX`:** yêu cầu người dùng gửi output `log dump` (từ `Code_Do_19_12_Log_VL53L0X` hoặc `Code_Do_Final_Log`) để tinh chỉnh chính xác theo xe thật:
   - `MOTOR_DEADZONE_PWM`, `MOTOR_KV_FF`, `KP_MOTOR`, `KI_MOTOR` (tránh đoán qua simulator `physics.js`).
   - Chống bốc đầu (`LAUNCH_ACCEL_MPS2`, `LAUNCH_POST_ACCEL_MPS2`).
   - `TOF_OFFSET_MM` và ngưỡng `TOF_AVOID_TRIG_MM` (kết hợp `Code_Test_VL53L0X.ino` nếu cần đo trực tiếp).
4. **Cập nhật sau khi có log thật (chỉ khi người dùng đồng ý):** `README.md` đã đồng bộ thông số `CALIB_SPIN_PWM = 380 / ±1.00 rad` và `Code_Do_19_12_Log_VL53L0X` lên GitHub. Sau khi tinh chỉnh xong thông số động cơ / `VL53L0X` từ log thực tế, cập nhật lại `README.md` rồi push.

---

## 8. Quy ước & Ràng buộc Cần Giữ

- **KHÔNG sửa** `Code_Do_19_12/Code_Do_19_12.ino` gốc và `Web mô phỏng/` trừ khi người dùng yêu cầu rõ.
- **KHÔNG tự `git commit` / `git push`** nếu chưa được người dùng đồng ý.
- Dùng đúng thuật ngữ dự án trong `CONTEXT.md`: `Cánh cong 6+2`, `Hàng trước`, `Mắt cánh`, `Trọng số bù tay đòn`, `Mặt nạ cánh`, `STBY nối cứng 3.3V`, `Auto-Calib`, `Đảo màu`, `Bắc cầu đứt nét`, `Cấp tốc độ`, `Hồ sơ tốc độ`.
- Không bịa số đo phần cứng thật khi chưa có log/Serial dump từ xe.
