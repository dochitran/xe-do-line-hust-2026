# Nghiên cứu Mở rộng (Open-Source) & Phân tích Nguyên nhân Xe Không Dò Được Line — HUST 2026

Tài liệu này tổng hợp kết quả rà soát mã nguồn mở (primary sources trên GitHub & thư viện gốc), đối chiếu trực tiếp với phần cứng thực tế (`ESP32 DevKit 30P`, `TB6612FNG` với `STBY nối cứng 3.3V`, 2× `JGA25-370 620 RPM`, `Cánh cong 6+2` LDR `ACTIVE_ON_BLACK = 0`, `VL53L0X` I2C `SDA=23 / SCL=15`), và thiết kế cải tiến tách thành **2 phiên bản firmware** đều bật cảm biến `VL53L0X` (`ENABLE_VL53L0X = 1`):

- **Bản không đọc log**: `Code_Do_Final/Code_Do_Final.ino` (NVS `line_bot_fnl`, magic `0xA55A2041UL`)
- **Bản có đọc log (2 lượt)**: `Code_Do_Final_Log/Code_Do_Final_Log.ino` (NVS `line_bot_log`, magic `0xA55A2042UL`)

---

## 1. Nguồn mở & Tài liệu gốc (Primary Sources) đã kiểm chứng

### 1.1. Các dự án Line Follower mã nguồn mở trên GitHub

| Dự án (Primary Source) | Kiến trúc & Điểm mạnh xác thực | Kỹ thuật áp dụng vào firmware HUST 2026 |
|---|---|---|
| [`hoangtrkhanh/ESP32S3_Line_Follower`](https://github.com/hoangtrkhanh/ESP32S3_Line_Follower) | ESP32 12-bit ADC, hiệu chuẩn min/max từng kênh có kiểm tra độ tương phản (`contrast guard`), vòng lặp xác định `2 ms`, chốt cạnh (`edge-latch`) khi mất line. | Tăng ngưỡng tương phản tối thiểu `CALIB_MIN_SPAN = 500` (tránh nền trắng lọt qua hiệu chuẩn), đóng băng bảng `adc_min/max` sau `Auto-Calib`, bổ sung lệnh bench Serial kiểm tra ADC thô (`raw`, `diag`). |
| [`wogen-99/esp32-line-follower-dual-pid`](https://github.com/wogen-99/esp32-line-follower-dual-pid) | Điều khiển tầng kép (Cascade): vòng ngoài PD bám line + vòng trong PI vận tốc encoder, xóa tích phân khi mục tiêu về 0, lọc chống nhiễu mất line 2 nhịp. | Giữ cấu trúc Cascade `1000 Hz`, đồng bộ feedforward `MOTOR_DEADZONE_PWM = 120` & `MOTOR_KV_FF = 455` theo đặc tính thực của `JGA25-370 620 RPM @ 12V` để vòng trong PI không bị đói lực kéo. |
| [`NirmalyaLenka/autonomous-line-follower-obstacle-avoidance`](https://github.com/NirmalyaLenka/autonomous-line-follower-obstacle-avoidance) | ESP32 dual-core đọc `VL53L0X` tách nhân với vòng điều khiển, lọc mẫu khoảng cách lỗi, xác nhận liên tiếp nhiều mẫu, timeout mẫu cũ (`staleness timeout`), lọc thông thấp khâu D, ramp khởi động. | Đọc `VL53L0X` không chặn trên Core 0, thêm bộ lọc trung vị 3 mẫu (`medianOf3`) + xác nhận liên tiếp `TOF_AVOID_DEBOUNCE = 4` + xóa trạng thái khi mẫu cũ quá hạn (`TOF_STALE_TIMEOUT_MS`), tách slew khởi động chống bốc đầu. |
| [`senbonhb/L1N16R-V3`](https://github.com/senbonhb/L1N16R-V3) | Tự lắc hiệu chuẩn cảm biến, PID thích nghi tốc độ, hoạch định tốc độ nhìn trước (`lookahead speed profiling`), giới hạn tốc độ biến thiên (`slew-rate limiting`). | `Auto-Calib` có dẫn hướng góc quay bằng encoder (`±0.60 rad`) kèm `CALIB_SPIN_PWM = 245` để hai `Mắt cánh` (`S0`, `S7`) quét trọn vạch 18 mm; `TrackMapLearner` chỉ đóng vai trò trần tốc độ nhìn trước an toàn. |
| [`Lin-Decai/TrackBalance`](https://github.com/Lin-Decai/TrackBalance) | Đạo hàm trên tín hiệu đo (`derivative-on-measurement`), chống bão hòa tích phân có điều kiện (`conditional integration`), bù vùng chết (`OutSoftZone`), giới hạn gia tốc bất đối xứng, dung hợp phát lại bản đồ có giới hạn an toàn. | Giữ derivative-on-measurement + conditional integration, tách riêng slew chế độ chung (`common-mode` chống bốc đầu) với slew chế độ vi sai (`differential-mode` lái nhanh), và không cho phép bản đồ đã học ghi đè các bộ bảo vệ vào cua. |

### 1.2. Thư viện gốc & Tài liệu phần cứng (First-Party Sources)

1. **Pololu `QTRSensors` Library** (`QTRSensors.cpp` / `readLineBlack`): Hiệu chuẩn min/max độc lập từng mắt trong lúc quét qua cả nền trắng lẫn vạch đen; các kênh có dải `max - min` nhỏ hơn ngưỡng tương phản phải bị loại/fallback để không biến nhiễu nền trắng thành vạch đen giả.
2. **UKMARS (`ukmarsbot` / `mazerunner-core`)**: Vòng điều khiển xác định `1 kHz`, odometry encoder 4x, giới hạn gia tốc tiến tách biệt với đáp ứng quay góc (`rotational vs translational control`), và bộ lệnh chẩn đoán nhanh qua UART ở trạng thái đứng yên (`IDLE`).
3. **ST `VL53L0X` API (`UM2039`) & `Adafruit_VL53L0X.cpp` (kiểm chứng trực tiếp trong thư viện biên dịch)**:
   - `Adafruit_VL53L0X::isRangeComplete()` trả về `(Status != VL53L0X_ERROR_NONE) || (NewDataReady == 1)` (dòng 750) — tức là **khi lỗi I2C, hàm vẫn trả về `true`**.
   - `Adafruit_VL53L0X::readRangeResult()` trả về `0xFFFF` khi lỗi I2C hoặc `_rangeStatus == 4`, nhưng chấp nhận cả `RangeStatus` `1` (Sigma fail), `2` (Signal fail), `3` (Min range fail), `5` (Hardware fail) thay vì chỉ `RangeStatus == 0` (`Range Valid` theo `UM2039`).
   - `VL53L0X_SENSE_HIGH_SPEED` cài `timing_budget = 30 ms` (dòng 284), nên gọi `startRangeContinuous(20)` tạo chu kỳ `20 ms < 30 ms` trái khuyến cáo ST. Cần đặt `setMeasurementTimingBudgetMicroSeconds(20000)` rồi `startRangeContinuous(25)` (không truyền `0` vì `Adafruit_VL53L0X::startRangeContinuous` dùng `CONTINUOUS_TIMED_RANGING`).
   - `Adafruit_VL53L0X::begin()` gọi `pMyDevice->i2c->begin()` (dòng 62); bắt buộc gọi `Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL)` **trước** `g_tof_sensor.init()` để không chạm chân motor `GPIO21/22` (`PIN_AIN2` / `PIN_BIN1`), đồng thời giữ tốc độ bus `100 kHz` chống nhiễu motor PWM.
4. **Mã nguồn nội bộ đã kiểm chứng**: `Code_Do_19_12/Code_Do_19_12.ino` (bản thực tế đang chạy ổn định), `Code_Do_Final/Code_Do_Final.ino` (bản lỗi), `Web mô phỏng/simulator/src/physics.js` (mô hình vật lý dùng hệ số `vBat / 7.4`), `CONTEXT.md`, và `docs/HARDWARE_RESEARCH.md`.

---

## 2. Phân tích Nguyên nhân Gốc rễ (Root Causes)

### Nhóm A — Các lỗi làm xe KHÔNG chạy được theo line (xảy ra ngay cả khi tắt `VL53L0X`)

1. **Nhiễm độc `Auto-Calib` & ghi đè NVS lâu dài**:
   - `CALIB_SPIN_PWM = 200` quá yếu so với cặp bánh gai rộng `27 mm`, track `W = 155.313 mm` → hai `Mắt cánh` (`S0`, `S7`) không quét qua vạch đen `18 mm`.
   - `finalizeCalibration()` chấp nhận `span >= 150`. Trên nền trắng, nhiễu/phản xạ thực tế dễ tạo `span ≈ 220`, khiến `S7` nhận nền trắng thành `norm ≈ 909` (vạch đen giả) → xe vừa bấm chạy liền đánh lái gắt sang phải rồi văng khỏi line.
   - `sampleCalibrationStep()` không lọc trung vị 3 mẫu nên dễ dính gai ADC.
   - `SensorArray::process()` tự cập nhật một chiều `m_adc_min`/`m_adc_max` khi đang chạy; sau đó mỗi lần bấm `BTN_MODE`, `applySpeedMode(..., save_nvs=true)` gọi `captureNvsSnapshot()` và ghi vĩnh viễn ngưỡng bị trôi này vào NVS.
   - `setup()` khi đọc NVS không kiểm tra `span >= 500` và ghi đè tham số tốc độ/PID biên dịch mới bằng dữ liệu NVS cũ (cùng magic `0xA55A203AUL`).

2. **Đói lực kéo Feedforward & nghẹt lái do `soft_launch_slew`**:
   - `MOTOR_DEADZONE_PWM = 90`, `MOTOR_KV_FF = 340` bị khớp theo hàm `uEff = uCmd * (vBat / 7.4)` trong `physics.js` (tương đương motor ảo `~2.8–3.1 m/s` ở `12V`), trong khi động cơ thực `JGA25-370 620 RPM @ 12V` (không đọc ADC pin, `ENABLE_BAT_ADC = 0`) có tốc độ không tải `~2.2 m/s`, tải thực `~1.9 m/s`, cần `MOTOR_DEADZONE_PWM ≈ 120` và `MOTOR_KV_FF ≈ 455`.
   - `LAUNCH_PWM_SLEW_MAX = 2200 PWM/s` bóp tốc độ biến thiên PWM của **cả hai bánh độc lập** (`2.2 PWM/ms` → mất `~100 ms` mới tạo đủ chênh lệch lái), làm xe trôi khỏi line ngay lúc xuất phát.
   - Nguy hiểm hơn: mỗi lần vào `LINE_LOST`, `m_v_base_slewed` bị đặt về vận tốc trung bình `~0`, khiến `soft_launch_slew` **tái kích hoạt giữa đường** ngay sau khi xoay tìm lại line ở cua gắt!
   - Cấp `CHAM` bị nâng lên `1.00 m/s` và bật `straight_sprint` cho cả 4 `Cấp tốc độ` thay vì chỉ `MAX`, gây giật bước tốc độ khi `|err|` dao động quanh `520`.

3. **`HustRouteNavigator` cướp quyền lái nhầm khi đang ở `IDLE`**:
   - Điều kiện `solid_left_t_bar` chỉ yêu cầu `front_bar_left >= 3` mà không yêu cầu `front_bar_eyes >= 4`. Với LDR thực có vùng chiếu mờ (`spotRadius ≈ 5.2–5.5 mm`), một vạch đen đơn `18 mm` hơi lệch trái đã phủ trọn `S1..S3` và kích hoạt `left_branch_hit = true`.
   - Đồng thời `direct_v1428_armed` tự nạp chỉ sau `420 mm` chạy thẳng trong `IDLE`, khiến xe đang chạy thẳng trên đường thử bị ép rẽ trái mù (`pwm_L = -343, pwm_R = +195`).

### Nhóm B — Các lỗi của cảm biến vật cản `VL53L0X`

1. **Chấp nhận trạng thái đo lỗi & đọc rác khi lỗi I2C**: `readRangeStatus() != 4` lọt các mã lỗi `1, 2, 3, 5`; khi lỗi I2C `isRangeComplete()` vẫn trả về `true` còn `readRangeResult()` trả `0xFFFF` kèm `_rangeStatus` cũ.
2. **Xung đột timing budget và chu kỳ đo liên tục**: `VL53L0X_SENSE_HIGH_SPEED` đặt budget `30 ms` nhưng gọi `startRangeContinuous(20)` (`20 ms < 30 ms`), bus I2C `400 kHz` dễ nhiễu gần dây motor PWM.
3. **Nhiễu góc chiếu 25° (FoV crosstalk) & bật né vô điều kiện**: `avoid_armed` bật liên tục sau `250 mm` kể cả khi đang vào cua, trong vùng lục giác, vùng bánh răng, vùng `Đảo màu`, hay bên trong chữ `HUST`.

### Nhóm C — Các lỗi của `TrackMapLearner` (bản có đọc log)

1. **Xóa mất bản đồ đã học khi chạy `CHAM`**: `beginLearn()` gọi `clear()` xóa sạch `m_profile` hợp lệ ngay lúc bắt đầu; `do_stop` cũng không dừng phiên học/phát lại.
2. **Mất đồng bộ quãng đường khi né vật cản / rẽ HUST**: nhánh `if (bcmd.active)` và `if (hcmd.override_wheels)` `break;` trước khi gọi `recordStep()` / `updatePlayback()`, làm hụt `~600 mm` quãng đường né trụ `Ø30` và lệch mốc toàn bộ phần sau sa bàn.
3. **`map_clear_straight` vượt rào bảo vệ vào cua**: bỏ qua `m_bend_sev`, `pre_lost_straight` và xóa `corner_brake_dist` ngay trước cua nếu bản đồ báo thẳng.
4. **`log dump` sai dữ liệu sau reboot & chặn Core 0**: sau khởi động lại từ NVS chỉ có `v_ref_cmps`, nhưng lệnh in ra `0.00, 0x00` gây hiểu nhầm; đồng thời vòng lặp in 2200 dòng không nhường CPU (`delay(1)` / `vTaskDelay(1)`) làm nghẽn Core 0 tới `~6 giây`.

---

## 3. Cải tiến Kỹ thuật đã Áp dụng cho 2 Phiên bản Firmware

| Hạng mục | Giải pháp áp dụng | Bản không log (`Code_Do_Final`) | Bản có log (`Code_Do_Final_Log`) |
|---|---|---|---|
| **Cảm biến vật cản** | `#define ENABLE_VL53L0X 1`, I2C `100 kHz` (`Wire.begin(23,15)` trước `init()`), budget `20 ms` + `startRangeContinuous(25)`, kiểm tra `Status == VL53L0X_ERROR_NONE && raw != 0xFFFF && readRangeStatus() == 0`, lọc trung vị 3 mẫu + debounce `4` + staleness timeout `500 ms`, ngắt `avoid_armed` khi `\|kappa\| > 1.8` / lục giác / bánh răng / đảo màu / HUST, cảnh báo FoV lúc boot nếu `< 380 mm`. | Có | Có |
| **Auto-Calib & NVS** | `CALIB_SPIN_PWM = 245`, dẫn hướng bằng góc encoder `±0.60 rad` (có timeout an toàn), `medianOf3` khi lấy mẫu, `CALIB_MIN_SPAN = 500` (fallback theo trung bình các kênh đạt hoặc `350..3600`), đóng băng `adc_min/max` lúc chạy, chỉ nạp `adc_min/max` + `speed_mode` từ NVS khi boot rồi áp dụng `SPEED_PROFILES` mới biên dịch. | `line_bot_fnl` / `0xA55A2041UL` | `line_bot_log` / `0xA55A2042UL` |
| **Động lực & chống bốc đầu** | `MOTOR_DEADZONE_PWM = 120`, `MOTOR_KV_FF = 455`, `KP_MOTOR = 260`, `KI_MOTOR = 220`, `CHAM = 0.85 / VUA = 1.15 / NHANH = 1.42 / MAX = 1.65 m/s`, `straight_sprint` chỉ bật ở `MAX`. Tách slew **common-mode** (chống bốc đầu chỉ lúc xuất phát từ 0) và **differential-mode** (luôn giữ tốc độ lái `20000–25000 PWM/s`), không tái kích hoạt sau `LINE_LOST`. | Có | Có |
| **Chống cướp lái HUST** | Siết `solid_left_t_bar` yêu cầu `front_bar_eyes >= 4 && front_bar_left >= 3 && front_mass_diff >= 900`; tăng `HUST_IDLE_DIRECT_STRAIGHT_MM = 900 mm` kèm debounce `2` nhịp liên tiếp để không kích hoạt trên vạch đơn mờ hay đoạn thử ngắn, vẫn hoàn thành đúng tuyến dưới khi đặt trực tiếp ở checkpoint HUST. | Có | Có |
| **Lệnh bench Serial (IDLE)** | Bổ sung `diag`, `raw`, `tof`, `calib` cùng `status`, `mode1..4`, `save`. | Có | Có + `learn`, `log dump`, `log clear` |
| **Học map 2 lượt** | Ghi vào bộ đệm tạm không phá hủy `m_profile` cũ cho tới khi `finalizeProfile()` ở `FINISH_STOP`; `stopRun()` khi dừng; đồng bộ quãng đường trong `bcmd.active` và `hcmd.override_wheels`; bỏ `map_clear_straight` (chỉ giới hạn trần tốc độ an toàn); `log dump` hiển thị rõ `NA` khi đọc từ NVS và nhường CPU mỗi 16 dòng; không cấp phát mảng lớn trên stack FreeRTOS (`6144 B`). | Đã gỡ bỏ hoàn toàn | Có |
