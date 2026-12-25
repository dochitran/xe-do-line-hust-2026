# Xe Dò Line HUST 2026 — Sổ Tay Phần Cứng, Vỏ Xe v2 OptB & Sa Bản

Làm xong một con xe dò line rồi để vài tháng sau mở lại rất dễ quên: dây này cắm chân nào, tại sao mạch đọc ngược đen–trắng, sao nạp nhầm bản cũ xe lại giật hoặc tắt ngấm? Toàn bộ tài liệu trong repo này được viết lại như một cuốn sổ tay kỹ thuật thực chiến để chỉ cần mở ra là **lắp lại đúng 100% phần cứng và nạp đúng firmware chạy ngay**.

> **Tài liệu kỹ thuật đầy đủ trong repo:**
> - [**Sổ Tay Phần Cứng & Sa Bản Xe Dò Line HUST 2026 (PDF)**](./docs/So_Tay_Phan_Cung_Va_Sa_Ban_Xe_Do_Line_HUST_2026.pdf)
> - Từ vựng thống nhất dự án: [`CONTEXT.md`](./CONTEXT.md)
> - Đối chiếu thông số phần cứng & PDF gốc: [`docs/HARDWARE_RESEARCH.md`](./docs/HARDWARE_RESEARCH.md)
> - Nghiên cứu open-source & nguyên nhân sửa lỗi bám line: [`docs/OPENSOURCE_LINE_FOLLOWER_RESEARCH.md`](./docs/OPENSOURCE_LINE_FOLLOWER_RESEARCH.md)
> - Nghiên cứu độ bám bánh xe: [`docs/WHEELS_GRIP_RESEARCH.md`](./docs/WHEELS_GRIP_RESEARCH.md)

---

## 1. Hình ảnh xe thực tế & Bản vẽ vỏ xe v2 OptB (SolidWorks 2026)

### Ảnh xe thực tế
<p align="center">
  <img src="./docs/assets/robot_thuc_te_truoc.jpg" alt="Xe dò line thực tế HUST 2026 — góc nhìn trước" width="420" />
  <img src="./docs/assets/robot_thuc_te_sau.jpg" alt="Xe dò line thực tế HUST 2026 — góc nhìn sau" width="420" />
</p>

### Bản vẽ CAD vỏ xe v2 OptB (render từ 2 file `.step` SolidWorks 2026)
<p align="center">
  <img src="./docs/assets/vo_xe_v2_optb_tong_the.png" alt="Tổng thể vỏ xe v2 OptB — ghép thân và nắp" width="96%" />
</p>
<p align="center">
  <img src="./docs/assets/vo_xe_than_v2_optb.png" alt="Thân xe v2 OptB (126.00 × 120.00 × 32.67 mm)" width="49%" />
  <img src="./docs/assets/vo_xe_nap_v2_optb.png" alt="Nắp xe v2 OptB khít (96.00 × 120.00 × 24.00 mm)" width="49%" />
</p>

| Thông số vật lý | Giá trị đo thực tế | Ghi chú để giữ đồng bộ với code |
| :--- | :---: | :--- |
| **Vỏ xe in 3D (`v2 OptB`)** | Thân `126.0 × 120.0 × 32.67 mm` · Nắp `96.0 × 120.0 × 24.0 mm` | Đưa pin lên trước chống bốc đầu; mép trước `VL53L0X` cách trục `65 mm` |
| **Vi điều khiển** | ESP32 DevKit 30P (cổng **USB-C**, `CP2102`/`CH340`) | FreeRTOS 2 nhân: `1000 Hz` điều khiển (Core 1), `20 Hz` UI/NVS (Core 0) |
| **Driver động cơ** | TB6612FNG (PWM `5 kHz`, `10-bit`) | **Chân `STBY` nối cứng lên `3.3V`** (`PIN_STBY = -1`) |
| **Động cơ + Encoder** | 2× JGA25-370 (`620 RPM`) | Encoder từ 4x: **`408.3 PPR`** (`~0.523 mm/xung`) |
| **Bánh xe & Track** | Đường kính `68.0 mm`, rộng bánh `27 mm` | Tâm 2 bánh `W = 155.313 mm`, tốc độ trần **`1.65 m/s`** |
| **Cảm biến dò line** | 8 mắt LDR cánh cong (`6+2`) | Phủ bì `100 × 70 mm`, hàng trước **`L = 105.0 mm`** (`19/12`) / **`106.6 mm`** (`Final v2 OptB`), `ACTIVE_ON_BLACK = 0` |
| **Cảm biến vật cản (`ToF`)** | **`VL53L0X` (`CJVL53L0X V2`)** | I2C `SDA=23 / SCL=15` (`100 kHz`), **bật sẵn `ENABLE_VL53L0X = 1` ở cả 2 bản `Final`**, `trig = 400 mm`, lọc trung vị 3 mẫu |
| **Nguồn nuôi** | **Pin LiPo 3S (`11.1–12.6V`, danh định `12.0V`)** | Giắc đỏ **T-Plug/Deans** + cân bằng **JST-XH 4 chân**; hạ áp **`Buck LM2596`** chỉnh `5.0V` nuôi ESP32 (`VIN`), sensor & encoder |

---

## 2. Bốn phiên bản firmware trong repo (Đã gỡ `Code_Do_Random`)

> **`Code_Do_Random` đã bị xóa khỏi repo.** Hiện tại giữ 4 firmware khớp phần cứng xe thật — chọn đúng bản theo sa bàn và nhu cầu:

| Thư mục code | Vai trò | Cảm biến `VL53L0X` | Thông số chính & NVS | Sa bàn phù hợp |
| :--- | :--- | :---: | :--- | :--- |
| **[`Code_Do_19_12`](./Code_Do_19_12/Code_Do_19_12.ino)** | Bản cuối vòng bảng đã chạy thực tế | Tắt | `L=105.0 mm`, `±4220`, `STBY=-1`, `5 kHz`, `DEADZONE=140 / KV=535`, `FINISH_BOX_LOST_MM=145`, đi đủ vòng `R218` | Vòng loại Bảng Sinh viên 19/12 |
| **[`Code_Do_19_12_Log_VL53L0X`](./Code_Do_19_12_Log_VL53L0X/Code_Do_19_12_Log_VL53L0X.ino)** | Clone `19_12` + `RunLogger` NVS (`log dump`) + né vật cản | **Bật (`1`)** | Giữ nguyên 100% lõi bám line `19_12` (`L=105.0 mm`, `±4220`, `140/535`, `CALIB_SPIN_PWM=235`), thêm `RunLogger` (`50 mm/mẫu`, `420` mẫu), `ObstacleBypassController`, NVS `line_bot_19vl` (`0xA55A2036UL`) | So sánh độ bám thực tế / thu log từ nền `19_12` |
| **[`Code_Do_Final`](./Code_Do_Final/Code_Do_Final.ino)** | **Chung kết — KHÔNG đọc log** *(nạp test trước)* | **Bật (`1`)** | Vỏ `v2 OptB` (`L=106.6 mm`, `±4210`), `12V` (`DEADZONE=120 / KV=455`), `CALIB_SPIN_PWM=380` + `CALIB_MIN_SPAN=500`, `ToF trig=400 mm`, NVS `line_bot_fnl` (`0xA55A2041UL`) | Sa bàn Chung kết SV (`Ck-sinh-vien.pdf`) |
| **[`Code_Do_Final_Log`](./Code_Do_Final_Log/Code_Do_Final_Log.ino)** | **Chung kết — CÓ đọc log (học map 2 lượt)** | **Bật (`1`)** | Toàn bộ lõi sửa lỗi giống `Code_Do_Final` + `TrackMapLearner` bước `10 mm` (`2200` điểm, `22 m`), đồng bộ quãng đường khi né vật cản/rẽ HUST, NVS `line_bot_log` (`0xA55A2042UL`) | Sa bàn Chung kết SV (lượt 1 học map, lượt 2 tối ưu tốc độ) |

### Những cải tiến chính trong 2 bản `Final` mới (tổng hợp từ nguồn mở GitHub + chẩn đoán xe thật)
- **`Auto-Calib` chuẩn cứng (`Pololu QTRSensors` + dẫn hướng encoder)**: nâng `CALIB_SPIN_PWM = 380` (`CALIB_SLEW_RATE = 8000`), quay quét `±1.00 rad` có timeout dự phòng khi mất encoder + phanh chủ động `250 ms`, lọc trung vị 3 nhịp 1 ms (`8` lần `analogRead`/ms), siết **`CALIB_MIN_SPAN = 500`** để loại nhiễu nền trắng giả vạch đen, đóng băng ngưỡng sau khi calib (không bị `BTN_MODE` ghi đè ngưỡng trôi vào NVS).
- **Động lực 12V & chống bốc đầu không nghẹt lái**: cân chỉnh lại `MOTOR_DEADZONE_PWM = 120`, `MOTOR_KV_FF = 455`, `KP_MOTOR = 260`, `KI_MOTOR = 220` cho `JGA25-370 @ 12V`; tách riêng slew chế độ chung chống bốc đầu lúc xuất phát khỏi slew lái vi sai và không tái kích hoạt sau `LINE_LOST`.
- **`VL53L0X` ổn định trên I2C `100 kHz`**: luôn gọi `Wire.begin(23, 15)` trước `init()` (không chạm chân motor `GPIO21/22`), budget `20 ms` + `startRangeContinuous(25)`, chỉ nhận `Status == VL53L0X_ERROR_NONE && raw != 0xFFFF && readRangeStatus() == 0`, lọc trung vị 3 mẫu luôn hoạt động + `TOF_AVOID_DEBOUNCE = 4` + staleness timeout `500 ms`, ngắt né khi `|kappa| > 1.8` / lục giác / bánh răng / đảo màu / `HUST`, cảnh báo FoV lúc boot nếu thấy vật `< 380 mm`.
- **Chống cướp lái nhầm ở `HustRouteNavigator`**: siết điều kiện `solid_left_t_bar` (`front_bar_eyes >= 4 && front_bar_left >= 3 && front_mass_diff >= 900`) và tăng ngưỡng chạy thẳng ở `IDLE` lên `900 mm` kèm debounce 2 nhịp, đồng thời đi **tuyến dưới `HUST`** (tiết kiệm ~1.1 m & 3 góc cua).
- **Học map 2 lượt an toàn (bản `Code_Do_Final_Log`)**: không phá hủy map cũ trong RAM nếu hủy giữa chừng, cộng đủ quãng đường khi né trụ `Ø30` / rẽ `HUST`, chỉ dùng profile làm trần tốc độ nhìn trước (không ghi đè bảo vệ vào cua), và `log dump` nhường CPU mỗi 16 dòng để không treo Core 0.

---

## 3. Cần mua & in những gì để dựng lại y hệt một con xe?

### A. Điện tử & động lực
| SL | Thiết bị / Linh kiện | Thông số chuẩn | Ghi chú thực tế |
| :---: | :--- | :--- | :--- |
| 1 | Vi điều khiển `ESP32 DevKit 30P` | Cổng **USB-C**, `CP2102`/`CH340`, Dual-Core 240 MHz | Bản 30 chân gọn vừa khung |
| 1 | Cảm biến line **8 mắt cánh cong** | PCB `100 × 70 mm`, 8 mắt LDR Analog (`6+2`) | Nền trắng ADC cao, đen ADC thấp (`ACTIVE_ON_BLACK = 0`) |
| 1 | Driver cầu H **`TB6612FNG`** | 2 kênh motor, `STBY` kéo lên `3.3V` | Kẹp tụ hóa **`470µF / 16V`** ngay chân `VM–GND` |
| 2 | Động cơ **`JGA25-370 620 RPM`** | Encoder Hall A/B phía đuôi | Cặp bánh cao su **`Ø68 mm`** dày `27 mm` + khớp nối trục `4 mm` |
| 1 | Hạ áp `Buck DC-DC LM2596` | Chỉnh `5.00V` trước khi hàn | Cấp `5V` cho `ESP32 VIN`, thanh cảm biến và Hall encoder |
| 1 | Pin `LiPo 3S` (`11.1–12.6V`) + giắc `T-Plug` + `JST-XH` | Sạc cân bằng `B3 Pro` | Code Final hiện căn theo **`12.0V` (`3S`)** |
| 3 | Nút nhấn `Tactile switch` + công tắc gạt | Nối GND (`INPUT_PULLUP`) | 2 nút ngoài (`GPIO13`, `GPIO12`) + nút `BOOT` (`GPIO0`) |
| 1 | Cảm biến **`ToF VL53L0X` (`CJVL53L0X V2`)** | Giao tiếp I2C (`3.3–5V`) | Gắn mép trước bo mạch (`SDA=23`, `SCL=15`), bật sẵn ở 2 bản Final |
| 1 | *OLED `0.96"` I2C (`SSD1306`, `0x3C`)* | *Tùy chọn — đã tháo rời* | Tắt mặc định trong code |

### B. Cơ khí & vỏ in 3D
- **Bộ vỏ hiện tại (`v2 OptB`)**: xuất từ SolidWorks 2026 (`ThanXe_v2_OptB_SW2026.step` `126×120×32.67 mm` + `NapXe_v2_OptB_Khit_SW2026.step` `96×120×24 mm`) — đã render trực tiếp ở Mục 1.
- Khung thế hệ cũ (`line_cad`): `A_Main_Chassisok_in.STL`, `D1_Motor_Clamp_Top1ok_in.STL`, `E_Front_Skid_Supportok_in.STL`.

---

## 4. Sơ đồ mạch điện & bảng chân GPIO

<p align="center">
  <img src="./docs/assets/schematic_wiring.svg" alt="Sơ đồ nối dây ESP32 xe dò line HUST 2026" width="100%" />
</p>

| Nhóm | Chân ESP32 | Nối với chân nào | Chú ý sống còn khi hàn |
| :--- | :--- | :--- | :--- |
| **Cảm biến 8 mắt** | `36, 39, 34, 35, 32, 33, 25, 26` | `S0 → S7` (trái sang phải) | `34–39` chỉ nhận Input (`ADC1`). WiFi đã tắt để `GPIO25, 26` (`ADC2`) đọc sạch. |
| **Motor Trái (A)** | `18`, `21`, `14` | `AIN1`, `AIN2`, `PWMA` | Nếu bánh quay ngược chiều tiến → đảo 2 dây `AO1/AO2`. |
| **Motor Phải (B)** | `22`, `19`, **`27`** | `BIN1`, `BIN2`, **`PWMB`** | **`GPIO27` đang xuất `PWMB`** — không đấu chia áp pin vào đây. |
| **STBY TB6612** | *Không qua GPIO* | **Nối thẳng `3.3V`** | Không nối `STBY` vào `GPIO23` (dành cho `SDA` I2C). |
| **Encoder Trái / Phải** | `4, 5` / `16, 17` | `ENC_L A,B` / `ENC_R A,B` | Code bật `INPUT_PULLUP` và đảo dấu sẵn `ENC_L_SIGN = -1`, `ENC_R_SIGN = +1`. |
| **Nút bấm & LED** | `13`, **`12`**, `0`, `2` | `START`, **`MODE`**, `BOOT`, LED | **`GPIO12` (`MTDI`)**: không giữ `BTN_MODE` khi bật nguồn, nếu không ESP32 sẽ không boot! |
| **I2C (`VL53L0X` / OLED)** | `23` (`SDA`), `15` (`SCL`) | `VL53L0X` (`0x29`) & OLED (`0x3C`, *tùy chọn*) | `Wire.begin(23, 15)` luôn gọi trước `VL53L0X::init()` ở `100 kHz`. |

---

## 5. Hình học cảm biến 8 mắt cánh cong (`6+2`)

<p align="center">
  <img src="./docs/assets/sensor_curved_wing.svg" alt="Hình học cánh cong 6+2" width="65%" />
  <img src="./docs/assets/sensor_pcb_3d.jpg" alt="Mô hình 3D mạch cảm biến 8 mắt cánh cong" width="32%" />
</p>

Sáu mắt giữa (`S1..S6`) nằm hàng ngang cách đều `12 mm`; hai mắt cánh (`S0`, `S7`) mở rộng `±42 mm` và lùi sau `18 mm` so với hàng trước. Code tự bù tỷ lệ tay đòn (`{-4220..+4220}` với `L=105 mm` ở `19/12`, `{-4210..+4210}` với `L=106.6 mm` ở 2 bản `Final v2 OptB`) và tự mặt nạ 2 mắt cánh sau khi thoát vùng đảo màu (`36 mm`) hoặc cắt vạch ngang (`46 mm`).

---

## 6. Hai sa bàn thi đấu (Vòng bảng SV 19/12 & Chung kết HRC 2026)

Nền bạt thi đấu quy chuẩn dùng vạch đen `18 ± 2 mm` (trừ vùng đảo màu nền đen chữ trắng), khung đích `400 × 300 mm`.

### A. Sa bàn Vòng loại Bảng Sinh viên 19/12 (`4000 × 3000 mm`) — `Code_Do_19_12.ino`
<p align="center">
  <img src="./docs/assets/map_vong_loai_19_12.png" alt="Sa bàn Vòng loại Bảng Sinh viên 19/12" width="92%" />
</p>

`Start (300)` → cua `R175` → **Đảo màu** (`350 mm`) → `R175` → **3 ô lục giác** (`400 mm`/ô) → vòng **bánh răng `R231`** (10 răng) + cung **Mất line** → **đi hết vòng tròn `R218`** (không đi tắt `STOP`) → khối chữ **`HUST`** → **Gờ giảm tốc** (`100 × 300 mm`) → `Finish`.

### B. Sa bàn Chung kết Bảng Sinh viên (`Ck-sinh-vien.pdf`, `4000 × 3000 mm`) — `Code_Do_Final` & `Code_Do_Final_Log`
<p align="center">
  <img src="./docs/assets/map_chung_ket_hrc_2026.png" alt="Sa bàn HRC lộ trình Chung kết Bảng Sinh viên 2026" width="92%" />
</p>

`Start (300)` → `R175` → **`Đảo màu (350)`** → `R175` → **3 ô lục giác (`400 mm`/ô)** → **vòng bánh răng `R231`** (2 nan `STOP`) + **4 khe `Mất line` `50 mm`** → đường chéo có **`Chướng ngại vật Ø30`** (né sang **bên phải** bằng **`VL53L0X`**) → vòng tròn **`R218`** (đi đường ngoài, bỏ 2 nhánh `STOP`) → khối chữ **`HUST` (`720 × 288 mm`, đi tuyến dưới)** → **5 `Gờ giảm tốc` rộng `250 mm`** → **`Finish (300 × 300 mm)`**.

---

## 7. Nạp code, chẩn đoán Serial, Auto-Calib & 4 cấp tốc độ (`Final` / `Final_Log`)

1. **Nạp bằng Arduino IDE**: Chọn **`ESP32 Dev Module`** (Core `3.x`), Baud `115200`, đúng cổng `CH340`/`CP2102`. Nạp `Code_Do_Final.ino` test trước; ổn rồi chuyển sang `Code_Do_Final_Log.ino` nếu muốn chạy học map 2 lượt.
2. **Kiểm tra trên bàn qua Serial (`115200 baud`, khi xe ở `IDLE`)**:
   - `diag` / `status`: kiểm tra tổng thể trạng thái NVS, ADC, encoder, `VL53L0X`.
   - `raw`: in liên tục ADC thô 8 mắt (`S0..S7`) để chắc không đứt/lỏng dây Dupont.
   - `tof`: kiểm tra khoảng cách `VL53L0X` (không bị cảnh báo FoV `< 380 mm` do dây chắn phía trước).
   - `calib`: chạy Auto-Calib từ Serial và in `min / max / span` từng mắt (cần `mask=0xFF`, `span >= 500`).
   - *Riêng bản `Code_Do_Final_Log`*: `learn` (bật/tắt chế độ học map), `log dump` (xuất log tốc độ), `log clear` (xóa log NVS). *(Khi đọc log sau khi chạy, nên tắt/rút pin 12V trước rồi mới cắm USB Type-C.)*
3. **Nút bấm trực tiếp trên xe**:
   - **Auto-Calib**: đặt đầu cảm biến vắt ngang vạch đen, giữ **`BTN_START` (`GPIO13`) ~1 giây** (xe tự lắc `±1.00 rad` với `CALIB_SPIN_PWM = 380`, `CALIB_SLEW_RATE = 8000` rồi phanh về giữa line).
   - **Đổi cấp tốc độ**: bấm **`BTN_MODE` (`GPIO12`)** (bản `Final_Log` giữ `900 ms` để bật/tắt `LEARN`), đếm nhịp LED `GPIO2`:

| Nhịp LED | Cấp | Dải tốc thẳng (`v_min–v_max`) | Cua / Tổ ong / Bánh răng | Ghi chú sử dụng |
| :---: | :--- | :---: | :---: | :--- |
| **1 nhịp** | **`CHAM`** *(mặc định)* | `0.34 – 0.85 m/s` | `0.48 / 0.48 / 0.54 m/s` | Test bám sân an toàn / Lượt 1 học map |
| **2 nhịp** | **`VUA`** | `0.36 – 1.15 m/s` | `0.50 / 0.50 / 0.58 m/s` | Ăn điểm chắc chắn |
| **3 nhịp** | **`NHANH`** | `0.42 – 1.42 m/s` | `0.54 / 0.52 / 0.64 m/s` | Tốc độ cao cân bằng |
| **4 nhịp** | **`MAX`** | `0.46 – 1.65 m/s` | `0.58 / 0.54 / 0.68 m/s` | Bật `straight_sprint`, đánh thành tích tối đa |

---

## 8. Các mốc phiên bản lưu trên GitHub

- `2026-12-17-baseline`: Bản gốc chưa chỉnh sửa bộ lọc thẳng.
- `2026-12-17-speed-fix`: Sửa lượng tử hóa encoder `1 ms`, nhiễu LDR `m_bend_sev` và mở `BTN_MODE` sau khi dừng.
- `2026-12-17-max-17s`: Tối ưu riêng cấp **`MAX`**.
- `2026-12-18-fix` (`defff32`): Sửa lắc xe thực tế, thêm soft-launch, bắt buộc đi vòng ngoài `R218`.
- `2026-12-19` (`0fb3b51`): Cập nhật ảnh xe thực tế & thông số `R218`.
- **`2026-12-24`**: Xóa `Code_Do_Random`; cập nhật `Code_Do_19_12` bản mới nhất; nâng cấp và tách thành **2 bản Chung kết đều bật `VL53L0X`** (`Code_Do_Final` không đọc log & `Code_Do_Final_Log` học map 2 lượt) theo kết quả nghiên cứu open-source; thêm ảnh render vỏ xe **`v2 OptB`** từ SolidWorks 2026 (`ThanXe` + `NapXe` + tổng thể).
- **`2026-12-25` (`main` hiện tại)**: Cập nhật thông số `Auto-Calib` (`CALIB_SPIN_PWM = 380`, `CALIB_SLEW_RATE = 8000`, `±1.00 rad`) đồng bộ với `bd9f5ec`; bổ sung **`Code_Do_19_12_Log_VL53L0X`** (clone `19_12` + `RunLogger` NVS + `VL53L0X`); thêm tài liệu bàn giao [`HANDOFF_CLAUDE_PRO.md`](./HANDOFF_CLAUDE_PRO.md).
