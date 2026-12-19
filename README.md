# Xe Dò Line HUST 2026 — Sổ Tay Phần Cứng, Sơ Đồ Mạch & Sa Bản

Làm xong một con xe dò line rồi để vài tháng sau mở lại rất dễ quên: dây này cắm chân nào, tại sao mạch đọc ngược đen–trắng, sao nạp nhầm bản cũ xe lại giật hoặc tắt ngấm? Toàn bộ tài liệu trong repo này được viết lại như một cuốn sổ tay kỹ thuật thực chiến để chỉ cần mở ra là **lắp lại đúng 100% phần cứng và nạp đúng firmware chạy ngay**.

> **Tải bản in PDF đầy đủ (có sơ đồ mạch, BOM linh kiện, hình học cảm biến & cả 2 sa bàn thi đấu):**  
> [**Sổ Tay Phần Cứng & Sa Bản Xe Dò Line HUST 2026 (PDF)**](./docs/So_Tay_Phan_Cung_Va_Sa_Ban_Xe_Do_Line_HUST_2026.pdf)
>
> - Từ vựng thống nhất dự án: [`CONTEXT.md`](./CONTEXT.md)  
> - Bảng đối chiếu chi tiết từng con số từ mã nguồn & PDF gốc: [`docs/HARDWARE_RESEARCH.md`](./docs/HARDWARE_RESEARCH.md)

---

## 1. Nhìn nhanh thông số con xe đang chạy (`Code_Do_19_12.ino`)

<p align="center">
  <img src="./docs/assets/robot_thuc_te_truoc.jpg" alt="Xe dò line thực tế HUST 2026 — góc nhìn trước" width="420" />
  <img src="./docs/assets/robot_thuc_te_sau.jpg" alt="Xe dò line thực tế HUST 2026 — góc nhìn sau" width="420" />
</p>

| Thông số vật lý | Giá trị đo thực tế | Ghi chú để giữ đồng bộ với code |
| :--- | :---: | :--- |
| **Vi điều khiển** | ESP32 DevKit 30P (cổng **USB-C**, `CP2102`/`CH340`) | Chạy FreeRTOS 2 nhân: `1000 Hz` điều khiển (Core 1), `20 Hz` UI/NVS (Core 0) |
| **Driver động cơ** | TB6612FNG (PWM `5 kHz`, `10-bit`) | **Chân `STBY` nối cứng lên `3.3V`** (`PIN_STBY = -1`) |
| **Động cơ + Encoder** | 2× JGA25-370 (`620 RPM`) | Encoder từ 4x: **`408.3 PPR`** (`~0.523 mm/xung`) |
| **Bánh xe & Track** | Đường kính `68.0 mm`, rộng bánh `27 mm` | Tâm 2 bánh `W = 155.313 mm`, tốc độ trần bánh xe **`1.65 m/s`** |
| **Cảm biến dò line** | 8 mắt LDR cánh cong (`6+2`) | Phủ bì `100 × 70 mm`, hàng trước cách trục **`105.0 mm`**, `ACTIVE_ON_BLACK = 0` |
| **Cảm biến khoảng cách (dự phòng)** | `ToF VL53L0X` (`CJVL53L0X V2`) | Gắn sẵn mép trước bo mạch (`I2C SDA=23 / SCL=15`), chưa bật trong `Code_Do_19_12.ino`, sẵn sàng kích hoạt cho bài vật cản vòng Chung kết. *(OLED đã tháo rời để nhẹ xe và giữ vòng `1 kHz` ổn định.)* |
| **Nguồn nuôi** | Pin LiPo 3S (`10.0–11.1V` danh định, giắc đỏ **T-Plug/Deans** + giắc cân bằng **JST-XH 4 chân**) | Hạ áp **`Buck LM2596`** gắn phía đuôi chỉnh `5.0V` nuôi ESP32 (`VIN`), sensor & encoder |

---

## 2. Firmware nào chạy được với phần cứng này? (Đọc kỹ trước khi nạp!)

Ba thư mục `.ino` trong repo **không giống hệt nhau ở tầng phần cứng**. Nếu nạp nhầm bản chưa đồng bộ, xe vẫn chạy được một đoạn rồi rất dễ văng cua hoặc tự tắt cầu H:

| Thư mục code | Mức độ khớp xe thật | Thông số phần cứng khác biệt cần biết | Sa bàn phù hợp |
| :--- | :---: | :--- | :--- |
| **[`Code_Do_19_12`](./Code_Do_19_12/Code_Do_19_12.ino)** | **Khớp 100% (KHUYÊN DÙNG)** | `W=155.313`, `L=105`, cánh `84×18`, trọng số `±4220`, `STBY=-1` (`3.3V`), `PWM=5 kHz`, bù deadzone `140` / `KV=535`, trần `1.65 m/s`, 4 cấp `CHAM/VUA/NHANH/MAX` | Vòng loại Bảng Sinh viên 19/12 |
| [`Code_Do_Final`](./Code_Do_Final/Code_Do_Final.ino) | Cần chỉnh lại phần cứng | Còn giữ tham số cũ: `W=150`, `L=168.5`, cánh `74×17`, `STBY=23` (khi tắt OLED), `PWM=20 kHz`, trọng số `±3100`, `KV=289` | Sa bàn Chung kết HRC 2026 |
| [`Code_Do_Random`](./Code_Do_Random/Code_Do_Random.ino) | Cần chỉnh lại phần cứng | Tham số phần cứng giống `Code_Do_Final`; thuật toán tổng quát (`GENERIC_TRACK_MODE 1`, `FINISH_MIN_TRACK_DIST_MM = 5500`) | Sa bàn bất kỳ (không học map) |

> **Muốn nạp lại `Code_Do_Final` hoặc `Code_Do_Random` lên xe này?** Sửa lại đúng 6 chỗ cho giống `Code_Do_19_12.ino`: `PIN_STBY = -1`, `PWM_FREQ_HZ = 5000`, `WHEEL_TRACK_MM = 155.313f`, `SENSOR_BAR_LENGTH_MM = 105.0f`, `SENSOR_WEIGHTS` về `±4220`, và `MOTOR_DEADZONE_PWM = 140` / `MOTOR_KV_FF = 535`.

---

## 3. Cần mua & in những gì để dựng lại y hệt một con xe?

### A. Điện tử & động lực (cấu hình thực tế trên xe)
| SL | Thiết bị / Linh kiện | Thông số chuẩn | Ghi chú thực tế (khác bản BOM Excel cũ) |
| :---: | :--- | :--- | :--- |
| 1 | Vi điều khiển `ESP32 DevKit 30P` | Cổng **USB-C**, chip `CP2102` (hoặc `CH340`), Dual-Core 240 MHz | Bản 30 chân để gọn vừa chiều ngang khung |
| 1 | Cảm biến line **8 mắt cánh cong** | PCB `100 × 70 mm`, 8 mắt LDR Analog (`6+2`) | Xuất tín hiệu Analog (nền trắng ADC cao, đen ADC thấp) |
| 1 | Driver cầu H **`TB6612FNG`** | 2 kênh motor, chân `STBY` kéo lên `3.3V` | Cần thêm 1 tụ hóa **`470µF / 16V`** kẹp ngay chân `VM–GND` chống sụt áp |
| 2 | Động cơ **`JGA25-370 620 RPM`** | Có sẵn encoder Hall A/B phía đuôi | Cặp bánh cao su **`Ø68 mm`** dày `27 mm` + khớp nối trục `4 mm` |
| 1 | Hạ áp `Buck DC-DC LM2596` | Gắn phía đuôi, chỉnh `5.00V` trước khi hàn và bọc băng dính cách điện | Cấp `5V` cho `ESP32 VIN`, thanh cảm biến và Hall encoder *(bản thử cũ từng dùng `Mini360`)* |
| 1 | Pin `LiPo 3S` (`10.0–11.1V`) + giắc `T-Plug (Deans)` + giắc cân bằng `JST-XH` | Dùng kèm sạc cân bằng `B3 Pro` | BOM Excel cũ ghi `2S 7.4V`, xe thật chạy hệ **`10V` (`3S`)**; *không xả xuống quá sâu (< 9V)* |
| 3 | Nút nhấn 4 chân `Tactile switch` + công tắc gạt | Nối GND khi nhấn (`INPUT_PULLUP`) | Chỉ cần 2 nút ngoài (`GPIO13`, `GPIO12`) + nút `BOOT` (`GPIO0`) có sẵn |
| 1 | Cảm biến khoảng cách **`ToF VL53L0X` (`CJVL53L0X V2`)** | Giao tiếp I2C (`3.3–5V`) | Đã gắn sẵn mép trước bo mạch (dùng chung I2C `SDA=23`, `SCL=15`), dự phòng cho vòng Chung kết |
| 1 | *OLED `0.96"` I2C (`SSD1306`, `0x3C`)* | *Tùy chọn — đã tháo rời* | Đã tháo khỏi bản xe thi đấu thực tế (chỉ giữ header chờ, mặc định tắt trong code) |

*Lưu ý về món trong BOM Excel cũ nhưng **không dùng**: `Còi chip 5V Buzzer` (không có chân điều khiển trong code) và `cặp trở phân áp 10k/20k đọc pin` (`GPIO27` đã dùng cho `PWMB` nên không cắm thêm được).*

### B. Cơ khí & file in 3D (có sẵn trong thư mục `line_cad` gốc)
- Khung chính: `A_Main_Chassisok_in.STL` (bản gốc phác thảo bằng phíp đồng, xe thực tế đã nâng lên khung in 3D).
- Cặp gá kẹp động cơ `JGA25`: `D1_Motor_Clamp_Top1ok_in.STL`.
- Chân tỳ trượt đầu xe: `E_Front_Skid_Supportok_in.STL` (hoặc bi mắt trâu / bánh đa hướng miniQ).
- Tấm mạch đục lỗ (perfboard) hàn module, cọc đồng M3 (`10–20 mm`), ốc M3 và dây cắm Dupont.

---

## 4. Sơ đồ mạch điện & bảng chân GPIO

<p align="center">
  <img src="./docs/assets/schematic_wiring.svg" alt="Sơ đồ nối dây ESP32 xe dò line HUST 2026" width="100%" />
</p>

| Nhóm | Chân ESP32 | Nối với chân nào | Chú ý sống còn khi hàn |
| :--- | :--- | :--- | :--- |
| **Cảm biến 8 mắt** | `36, 39, 34, 35, 32, 33, 25, 26` | `S0 → S7` (trái sang phải) | `34–39` chỉ nhận Input (`ADC1`). WiFi đã tắt hẳn trong code để `GPIO25, 26` (`ADC2`) đọc sạch. |
| **Motor Trái (A)** | `18`, `21`, `14` | `AIN1`, `AIN2`, `PWMA` | Nếu bánh quay ngược chiều tiến → đảo 2 dây `AO1/AO2` ra motor. |
| **Motor Phải (B)** | `22`, `19`, **`27`** | `BIN1`, `BIN2`, **`PWMB`** | **`GPIO27` đang xuất `PWMB`** — tuyệt đối không đấu mạch chia áp pin vào chân này. |
| **STBY TB6612** | *Không qua GPIO* | **Nối thẳng `3.3V`** | Không nối `STBY` vào `GPIO23` (vì `GPIO23` dành cho `SDA` I2C). |
| **Encoder Trái / Phải** | `4, 5` / `16, 17` | `ENC_L A,B` / `ENC_R A,B` | Code bật `INPUT_PULLUP` và đảo dấu sẵn `ENC_L_SIGN = -1`, `ENC_R_SIGN = +1`. |
| **Nút bấm & LED** | `13`, **`12`**, `0`, `2` | `START`, **`MODE`**, `BOOT`, LED | **`GPIO12` (`MTDI` strapping)**: không giữ nút `BTN_MODE` khi bật công tắc nguồn, nếu không ESP32 sẽ treo không boot! |
| **I2C (`VL53L0X` / OLED)** | `23` (`SDA`), `15` (`SCL`) | `VL53L0X` (`CJVL53L0X V2`, đã gắn sẵn) & OLED `SSD1306` (`0x3C`, *tùy chọn, đã tháo rời*) | Dùng chung bus I2C; bỏ comment `#define USE_OLED_SSD1306` nếu gắn lại màn hình. |

---

## 5. Hình học cảm biến 8 mắt cánh cong (`6+2`)

<p align="center">
  <img src="./docs/assets/sensor_curved_wing.svg" alt="Hình học cánh cong 6+2" width="65%" />
  <img src="./docs/assets/sensor_pcb_3d.jpg" alt="Mô hình 3D mạch cảm biến 8 mắt cánh cong" width="32%" />
</p>

Sáu mắt giữa (`S1..S6`) nằm trên một hàng ngang cách đều `12 mm`, còn hai mắt cánh (`S0`, `S7`) mở rộng sang `±42 mm` nhưng lại bị kéo lùi về sau **`18 mm`** so với hàng trước. Vì cánh tay đòn từ trục bánh tới hai mắt cánh chỉ còn `87 mm` thay vì `105 mm`, phần mềm tự nhân bù tỷ lệ `105 / 87 ≈ 1.207` để ra bộ trọng số `{-4220, -2500, -1500, -500, +500, +1500, +2500, +4220}` — thiếu bước bù này là xe cua gắt toàn bị "lì" tay lái rồi văng ngoài mép. Ngoài ra code còn tự che hai mắt cánh trong `36 mm` sau khi vừa thoát vùng đảo màu (`WING_EXIT_MASK_DIST_MM`) và `46 mm` sau khi vừa cắt vạch ngang (`WING_CROSS_MASK_DIST_MM`) để hai mắt lùi sau không kéo lệch đầu xe.

---

## 6. Hai sa bàn thi đấu thực tế (Vòng bảng SV 19/12 & Chung kết HRC 2026)

Nền bạt thi đấu quy chuẩn dùng vạch đen `18 ± 2 mm` (trừ vùng đảo màu nền đen chữ trắng), khung đích `400 × 300 mm`.

### A. Sa bàn Vòng loại Bảng Sinh viên 19/12 (`4000 × 3000 mm`) — `Code_Do_19_12.ino` chạy sa bàn này
<p align="center">
  <img src="./docs/assets/map_vong_loai_19_12.png" alt="Sa bàn Vòng loại Bảng Sinh viên 19/12" width="92%" />
</p>

Trình tự chướng ngại vật xe phải giải: `Start (300)` → cua `R175` → vùng **Đảo màu** (`350 mm`) → `R175` → **3 ô lục giác** liên tiếp (`400 mm`/ô) → vòng **bánh răng `R231`** gồm 10 răng uốn lượn (`R32..R89.2`) + cung **Mất line** đứt nét → **bắt buộc đi hết vòng tròn `R218`** (theo luật thi xe **KHÔNG được đi tắt** — từ bản `2026-12-18-fix` trở đi đã bỏ đường tắt `STOP`) → khối chữ **`HUST`** (`720 × 288 mm`, góc vuông 90° liên hoàn) → **Gờ giảm tốc** (`100 × 300 mm`) → dừng gọn trong `Finish (300×300 mm)`.

### B. Sa bàn Chung kết HRC 2026 (in đủ số liệu) — `Code_Do_Final.ino` chạy sa bàn này
<p align="center">
  <img src="./docs/assets/map_chung_ket_hrc_2026.png" alt="Sa bàn Chung kết HRC 2026" width="92%" />
</p>

Các hạng mục chính theo bản vẽ & tài liệu BTC: cụm **7 ô tổ ong** (`200 mm`/ô), bánh răng **`R574/R231`** kèm **4 khe mất line cong (`25/45/60/75 mm`)**, nhánh tách sau bánh răng gồm **lối tắt tông hộp thưởng** hoặc vòng **Compa `R184` né vật cản** (dùng `CJVL53L0X V2` gắn sẵn trên xe), **2 cụm gờ giảm tốc** băng dính đen (`100 × 18 × 6 mm`, bước `100 mm`) đặt trên chữ `HUST`, và đường thẳng cuối **`1500 mm`** vào ô `Finish` (`300×300 mm` trên bản vẽ / `400×300 mm` theo thể lệ).  
*Cách tính điểm vòng Chung kết:* ưu tiên **số lượt hoàn thành hợp lệ (`3 lượt / 3 phút`)** trước, rồi mới xét tổng thời gian — nên độ ổn định quan trọng hơn chạy liều một lượt.

---

## 7. Nạp code, auto-calib & chọn 4 cấp tốc độ trước khi thả xe

1. **Nạp bằng Arduino IDE**: Chọn board **`ESP32 Dev Module`** (Core `3.x`), Baud `115200`, đúng cổng USB **`USB-SERIAL CH340`** (hoặc `CP2102` — *tránh chọn nhầm các cổng COM ảo Bluetooth gây lỗi semaphore timeout*).
2. **Đo pin trước khi đặt xuống sân**: Code mặc định căn cho `10.0V` (`V_BAT_NOMINAL = 10.0f`). Pin yếu tụt sâu dưới `8.5–9V` sẽ làm motor hết lực sớm khiến 4 cấp chạy chậm ngang nhau.
3. **Auto-Calib êm (`2.4 giây`)**: Nhấc/đặt đầu cảm biến vắt ngang vạch đen tại `Start`, **giữ `BTN_START` (`GPIO13`) trong ~1 giây** rồi thả tay — xe tự lắc trái/phải êm hơn (`CALIB_SPIN_PWM = 235`, `CALIB_SLEW_RATE = 3000`) để quét đen–trắng cho cả 8 mắt và lưu vào NVS (`NVS_MAGIC = 0xA55A2035`). *Sau mỗi lần nạp firmware mới có đổi `NVS_MAGIC`, bắt buộc calib lại 1 lần.*
4. **Khởi động mềm (Soft-Launch)**: Áp dụng cho mọi chế độ (`LAUNCH_ACCEL_MPS2 = 3.4 m/s²`, `LAUNCH_PWM_SLEW_MAX = 4000`) để xe xuất phát mượt, không bị bốc đầu tại vạch `Start`.
5. **Đổi 4 cấp tốc độ bằng `BTN_MODE` (`GPIO12`)** (bấm được cả lúc mới bật `IDLE` lẫn sau khi xe tự dừng về đích / mất line; **đếm số nhịp nháy LED `GPIO2`**):

| Nhịp LED | Cấp | Dải tốc thẳng (`v_min–v_max`) | Tốc cua / Tổ ong | Ghi chú sử dụng |
| :---: | :--- | :---: | :---: | :--- |
| **1 nhịp** | **`CHAM`** *(mặc định)* | `0.34 – 0.85 m/s` | `0.50 / 0.50 m/s` | Test bám sân an toàn |
| **2 nhịp** | **`VUA`** | `0.36 – 1.08 m/s` | `0.52 / 0.50 m/s` | Ăn điểm chắc chắn |
| **3 nhịp** | **`NHANH`** | `0.42 – 1.32 m/s` | `0.58 / 0.52 m/s` | Tốc độ cao cân bằng |
| **4 nhịp** | **`MAX`** | `0.46 – 1.65 m/s` | `0.64 / 0.52 m/s` | Đánh thành tích tối đa |

---

## 8. Các mốc phiên bản lưu trên GitHub (Tags)

- `2026-12-17-baseline`: Bản gốc chạy thực tế ổn định chưa chỉnh lại bộ lọc thẳng.
- `2026-12-17-speed-fix`: Sửa lỗi lượng tử hóa encoder `1 ms`, nhiễu LDR `m_bend_sev` và mở nút `BTN_MODE` sau khi xe dừng.
- `2026-12-17-max-17s`: Tối ưu riêng cấp **`MAX`** (thời điểm còn đi đường tắt), giữ nguyên `CHAM` & `VUA`.
- **`2026-12-18-fix`** (`defff32` — firmware `main` hiện tại): Sửa lắc xe thực tế, thêm soft-launch chống bốc đầu, giảm lực quay calib, và bắt buộc đi đủ vòng tròn `R218` không đi tắt.
