# Báo cáo nghiên cứu chuyên sâu: Bánh xe, lốp bám đường, phân bổ trọng tâm, downforce (EDF) & vượt gờ/vật cản — HRC 2026 (`Xe dò line`)

> **Phạm vi & nguyên tắc kiểm chứng:** Tất cả thông số kỹ thuật, kích thước, độ cứng Shore A, cơ tính vật liệu và thông số robot thi đấu trong báo cáo này được đối chiếu từ **nguồn gốc cấp 1** (trang sản phẩm/datasheet chính hãng, repo GitHub mã nguồn mở của đội thi, tài liệu kỹ thuật cộng đồng chuyên ngành) và mã nguồn thực tế trong repo (`Code_Do_19_12.ino`, `Code_Do_Final.ino`, `docs/HARDWARE_RESEARCH.md`). Các thông số **chưa kiểm chứng được từ nguồn gốc cấp 1** được ghi rõ trạng thái *(chưa xác minh)* — không suy đoán hay tự bịa số liệu.

---

## 1. Bối cảnh robot hiện tại & yêu cầu sa bàn HRC 2026

Đối chiếu trực tiếp từ `Code_Do_19_12/Code_Do_19_12.ino` (lines 72–73, 103–120, 174–209), `Code_Do_Final/Code_Do_Final.ino` (lines 73–74, 103–113, 178–213) và `docs/HARDWARE_RESEARCH.md`:

| Hạng mục | Thông số đã kiểm chứng | Hệ quả cơ khí / bám đường |
|---|---|---|
| **Động cơ** | 2× `JGA25-370` (`620 RPM` không tải, tỉ số truyền ~`9.6:1`), **trục D `Ø4 mm`** (cạnh vát ~3.5 mm), encoder `408.3 PPR` (4x) | Không lắp trực tiếp được bánh hub `Ø3 mm` (Pololu/JSumo mini) nếu không có hub chuyển hoặc vành tự thiết kế |
| **Bánh xe hiện tại** | `WHEEL_DIAMETER_MM = 68.0f`, rộng `27 mm`, **lốp cao su RC gai khối (knobby/blocky)** trên vành nhựa | Diện tích tiếp xúc thực (real contact patch) rất nhỏ trên nền bạt PVC/vinyl phẳng → trượt ngang sớm khi cua và trượt dọc khi tăng tốc |
| **Hình học thân xe** | Vệt bánh `WHEEL_TRACK_MM = 155.313 mm`; thanh cảm biến 8 mắt LDR cánh cong (6+2) `SENSOR_BAR_LENGTH_MM = 105.0 mm` | Khoảng cách 2 bánh rộng → chênh tốc độ bánh ngoài/trong lớn ở cua gắt (`R125`: bánh ngoài nhanh gấp `4.28×` bánh trong!) |
| **Nguồn & tốc độ** | `LiPo 3S` (`10.0–11.1 V`, `V_BAT_NOMINAL = 10.0f`), `V_WHEEL_SAT_MPS = 1.65 m/s` (`MOTOR_KV_FF = 535.0f`, `MOTOR_DEADZONE_PWM = 140.0f`) | Đang dự kiến **dời pin LiPo 3S ra trước** để giảm bốc đầu (wheelie) và cân bằng trọng tâm |
| **Cảm biến vật cản** | `CJVL53L0X V2` ToF gắn phía trước (mới kích hoạt trong `HaiBui_Final.ino`) | Dùng cho chiến thuật né khối lập phương ở Chung kết |
| **Sa bàn HRC 2026 (Chung kết)** | Bạt vinyl/PVC trong nhà + băng đen `18 ± 2 mm`; cua gắt **`R125`**, `R175`, **`R184`** (khối lập phương tĩnh `100 × 100 mm`), `R231`, `R300`, `R574`; đảo màu; 7 ô tổ ong; răng cưa + mất line; **gờ giảm tốc `100 × 18 × 6 mm`**; **hộp thưởng lối tắt** để húc đổ | Vừa cần độ bám cao trên bạt phẳng trơn, vừa cần **vượt gờ `6 mm` không nảy mất line**, ổn định khi húc hộp thưởng và đánh lái né khối lập phương |

### Ghi chú nhanh về datasheet `JGA25-370 (620 RPM)`
Theo tổng hợp thông số nhà sản xuất ([aslongdcmotor.com](https://www.aslongdcmotor.com), [eckstein-shop.de](https://www.eckstein-shop.de), [theengineeringprojects.com](https://www.theengineeringprojects.com), truy xuất qua tìm kiếm kỹ thuật):
- **Tỉ số truyền:** `9.6:1` (tốc độ không tải `620 RPM ± 10%`, có tải danh định `~450 RPM`).
- **Mô-men xoắn tham chiếu:** danh định `~0.22 kg·cm` (`0.0216 N·m`), kẹt tải (stall) `~0.75–0.80 kg·cm` (`0.0736–0.0785 N·m`) *(sai lệch nhẹ tùy bản 6V/12V/24V và lô hàng nhà sản xuất)*.
- **Kích thước trục:** đường kính **`4.0 mm`**, trục chữ D (flat `~3.5 mm`), chiều dài nhô trục `~9.5–12.0 mm`; mặt bích 2 lỗ ốc M3 (chiều sâu ren tối đa `~3.0 mm`).

---

## 2. Các robot thi đấu thực tế & nguồn kỹ thuật đã kiểm chứng

| Robot / Dự án / Nguồn | Giải đấu / Loại | Bánh / Lốp & Vật liệu | Động cơ / Tốc độ / Khối lượng | Downforce (EDF/Quạt hút)? | Ghi chú bám đường / cua / vật cản | Nguồn cấp 1 |
|---|---|---|---|---|---|---|
| **HyperLine Robotics (HLR) V3** (Team JSUMO — Andrei Popescu Filimon) | **InfoMatrix World Final** (vô địch cách biệt `> 2 s`) | **Custom silicone wheels** hiệu suất cao; vành in 3D **CF-PLA** | `JSumo ProFast` (`12V 3600 RPM`), `JSumo XMotion`, **~100 g** toàn xe, 16 mắt + mux | **Không** (chủ đích loại bỏ EDF để giảm khối lượng từ mức ~300 g của bản V2) | Chứng minh cấu hình **siêu nhẹ + lốp silicone bám cao + phân bổ trọng tâm tốt** đạt tốc độ tương đương xe `300 g` dùng quạt hút EDF | [GitHub HLR V3 README](https://github.com/andreipopescufilimon/HyperLine-Robotics-Line-Follower-V3) |
| **JSUMO_LF** (Team JSUMO — Andrei Popescu Filimon) | **RoboChallenge 2024** (6/41 Enhanced, 20/56 Turbo, 12/52 Classic Kids) | Custom JSumo Wheels | Custom JSumo Motors, `JSumo XMotion`, `Pololu QTR16A` + mux + cảm biến khoảng cách Pololu, pin **`3S 450 mAh`** | **Có**: **`QX-Motor 30 mm EDF`** + **`BLHeli 30A ESC`** | Tác giả ghi chú hướng nâng cấp tiếp theo: giảm khối lượng khung và chuyển từ EDF hướng trục sang **quạt hút ly tâm (centrifugal suction)** để ổn định hơn | [GitHub JSUMO_LF 2024 README](https://github.com/andreipopescufilimon/line-follower-robochallenge-2024) |
| **GRA Fast Line Follower Workshop** (Georgian Robotics Association) | Chuẩn RoboChallenge *Turbo / Advanced* | Lốp **silicone** bám cao | Động cơ micro gear có encoder + PCB tích hợp | **Có**: EDF `30 mm` / impeller + ESC `BLHeli`, **váy kín gầm (skirt)** khe hở `~1.0–1.5 mm` | Công thức giới hạn cua: $v \le \sqrt{\mu(g + F/m)R}$. Với $R=75\text{ mm}, \mu=1$: `0.86 m/s` (không hút) → **`1.49 m/s`** khi lực hút $F = 2mg$. Yêu cầu **bi cầu thép/gốm công nghiệp** chịu tải dọc và **tách nguồn + soft-start** tránh sụt áp | `gra.ge` *(xem chú thích URL bên dưới)* |
| **Micromouse Classic / Half-size** (lưu trữ kỹ thuật Peter Harrison / cộng đồng) | All-Japan / quốc tế Micromouse | **Silicone** hoặc **urethane (PU)** đúc riêng (tùy bề mặt mê cung) | Khối lượng xe `~100–130 g` | **Có**: quạt hút tạo **`100–270+ g` lực ép** (gấp 2–3× trọng lượng) | Gia tốc dọc tăng từ `~14 m/s²` lên **`25+ m/s²`**. Khi **CG đặt trước** + phanh gấp, xe không quạt hút bị nhấc đuôi mất bám; quạt hút ghim đều toàn thân. Cảnh báo: cánh quạt (impeller) in 3D kém chất lượng có thể **bung ở RPM cao** | `micromouseonline.com` *(lưu trữ tìm kiếm đã xác minh)* |
| **Pololu `3pi` / `3pi+`** (tham chiếu phổ thông) | Robot dò line chuẩn giáo dục/thi đấu nhỏ | Bánh nhựa **`Ø32 × 7 mm`** + lốp **silicone dày `2.4 mm`** có rãnh ngang (`~3.2 g/bánh`, trục D `3 mm`) | Micro Metal Gearmotor | **Không** | Pololu **không công bố** chỉ số Shore A chính thức cho lốp này. Được cộng đồng dùng làm mốc so sánh (thường cứng hơn silicone đúc `15–22 Shore A`) | [Pololu #1087](https://www.pololu.com/product/1087) |
| **Cộng đồng Forbot.pl** (Ba Lan) | Line Follower & Mini-Sumo châu Âu | Tự đúc **silicone 2 thành phần** (`16–22 Shore A` phổ biến; dòng thi đấu `10–15 Shore A`) | Vành nhôm CNC hoặc in 3D carbon nhẹ | Tùy hạng | Ghi nhận thực tế: silicone quá mềm/dính (`10–15A`) **hút bụi rất nhanh** trên sa bàn thi đấu, giảm độ bám sau vài lượt chạy nếu không lau/dán bụi | `forbot.pl` *(chủ đề đúc lốp silicone)* |

> **Chú thích minh bạch URL:** Các đường dẫn GitHub (`HyperLine-Robotics-Line-Follower-V3`, `line-follower-robochallenge-2024`) và Pololu/JSUMO/Smooth-On được xác nhận trực tiếp nội dung và/hoặc HTTP `200 OK`. Các bài viết từ `gra.ge` (*"Fast Line Follower Build: Custom PCB, Suction Fan, Encoders"*), `micromouseonline.com` và `forbot.pl` được trích dẫn đúng nội dung trả về từ chỉ mục tìm kiếm (đường dẫn slug đầy đủ của `gra.ge` chưa phản hồi trực tiếp khi HEAD/GET nên không gán cứng URL giả định).

---

## 3. Datasheet vật liệu & bánh xe thương mại (Nguồn cấp 1)

### 3.1. Bánh xe thương mại (JSUMO, FingerTech, Pololu, BaneBots)

| Hãng / Mã sản phẩm | Đường kính × Rộng | Lốp & Độ cứng Shore A | Lỗ trục / Hub | Khối lượng | Phù hợp trực tiếp `JGA25-370` (`Ø4 mm`)? | Nguồn |
|---|---|---|---|---|---|---|
| **JSUMO `JS4320`** | **`43 × 20 mm`** | Silicone, **`20 Shore A`**, vành nhôm | Có tùy chọn **`4 mm`** và **`6 mm`** *(xác nhận kỹ SKU khi đặt!)*, vít trí `M4` | `26 g/bánh` | **Có** (nếu chọn đúng bản lỗ `4 mm`; bản `6 mm` giá niêm yết `$27.50/cặp` trên JSUMO) | [JSUMO (danh mục / mã JS4320)](https://www.jsumo.com/js4320-aluminum-silicone-wheel-pair-43mm-x-20mm-pair-4) *(xem chú thích 1)* |
| **JSUMO `SLT20`** | `33 × 20 mm` | Silicone (vành nhôm), Shore A *(trang gốc chưa xác minh trực tiếp; đại lý ghi ~`20 Shore A`)* | **`3 mm`**, vít trí `M4` | *(chưa xác minh)* | **Không** (lỗ `3 mm`, đồng thời đường kính hơi nhỏ cho gờ `6 mm`) | [JSUMO `SLT20`](https://www.jsumo.com/slt20-aluminum-silicone-wheel-set-33mmx20mm-pair) |
| **JSUMO `JS2622`** | `26.5 × 22 mm` (silicone rộng `19 mm`) | Silicone, **`20 Shore A`**, vành nhôm | **`3 mm`**, vít trí `M4` | `12 g/bánh` | **Không** (lỗ `3 mm`, quá nhỏ cho `6 mm` bump) | [JSUMO `JS2622`](https://www.jsumo.com/js2622-aluminum-silicone-wheel-pair) |
| **JSUMO `JS2042`** | `20 × 42 mm` (silicone dài `40 mm`) | Silicone, **`15 Shore A`**, vành nhôm | **`3 mm`**, vít trí `M4` | `14.4 g/bánh` | **Không** (lỗ `3 mm`, chỉ hợp xe micro sàn phẳng) | [JSUMO `JS2042`](https://www.jsumo.com/js2042-silicone-wheel-set-20-x-42mm-pair) |
| **FingerTech Sumo `1.75"`** | **`44.45 × 25.4 mm`** | Polyurethane hút chân không, chọn **`Shore A20`** hoặc **`A45`**; hãng công bố **`μ = 1.75`** (trên MDF nhẵn chưa sơn), vành nhôm `6061` | Dùng **hub rời**: **`FingerTech 4mm Sumo Wheel Hub`** (`6061` aluminum, 3× lỗ `#4-40` trên vòng `0.75"`) | `36.7 g/bánh` | **Có** (rất chuẩn khi mua kèm `4mm Sumo Wheel Hub`) | [FingerTech Sumo Hub](https://www.fingertechrobotics.com/product_info.php?cPath=2_194&products_id=983) *(xem chú thích 2)* |
| **FingerTech Sumo `2.00"`** | **`50.80 × 25.4 mm`** | Polyurethane (`A20` hoặc `A45`, `μ = 1.75` trên MDF) | Dùng chung **`FingerTech 4mm Sumo Wheel Hub`** | `48.5 g/bánh` | **Có** — **kích thước vàng cho HRC 2026** (giữ tốc độ `~1.23 m/s` + vượt gờ êm) | [FingerTech Sumo Hub](https://www.fingertechrobotics.com/product_info.php?cPath=2_194&products_id=983) |
| **FingerTech Sumo `2.50"`** | `63.50 × 38.1 mm` | Polyurethane (`A20` hoặc `A45`) | Dùng chung `4mm Sumo Wheel Hub` | `123.0 g/bánh` | Có nhưng **nặng** (gần gấp 3.4× bản `1.75"`, tăng mô-men quán tính lớn) | [FingerTech Sumo Hub](https://www.fingertechrobotics.com/product_info.php?cPath=2_194&products_id=983) |
| **Pololu `#1087`** (`32×7 mm`) | `32 × 7 mm` | Silicone có rãnh ngang *(Shore A không công bố)* | **`3 mm` D-shaft** (press-fit) | `~3.2 g/bánh` | **Không** (lỗ `3 mm`, hẹp) | [Pololu #1087](https://www.pololu.com/product/1087) |
| **Pololu `#1090`** (`42×19 mm`) | `42 × 19 mm` | Cao su/silicone *(Shore A không công bố)* | **`3 mm` D-shaft** (press-fit) | `19 g/bánh` | **Không** (lỗ `3 mm`) | [Pololu #1090](https://www.pololu.com/product/1090) |
| **Pololu `#1420`** (`60×8 mm`) | `60 × 8 mm` | Silicone có rãnh *(Shore A không công bố)* | **`3 mm` D-shaft** (hỗ trợ adapter lỗ ốc) | `~11.3 g/bánh` | Cần hub chuyển; bản rộng `8 mm` khá hẹp cho xe nặng `JGA25-370` | [Pololu #1420](https://www.pololu.com/product/1420) |
| **Pololu `#1081`** (Hub nhôm `4 mm`) | Hub chuyển trục **`4 mm`** (2 chiếc/bộ), chuẩn ốc `#4-40` | Nhôm | **`4 mm`** (có vít trí) | — | **Có** — phụ kiện chuẩn để gắn **vành in 3D tự chế / lốp đúc Smooth-On** lên trục `JGA25-370` | [Pololu #1081](https://www.pololu.com/product/1081) |
| **BaneBots `T40` / `T81`** | `T40`: rộng `0.4"` (`10.2 mm`); `T81`: rộng `0.8"` (`20.3 mm`), cỡ `2"`, `2-7/8"`, `3"`, `3-7/8"`... | Elastomer/urethane mã màu: **`30A` (Xanh lá)**, **`40A` (Cam)**, **`50A` (Xanh dương)**, **`60A` (Đen, dòng T81)** | Hub rời `T81` (then tròn + vuông, có tùy chọn **`4 mm`**, `3 mm`, `6 mm`, hex) | Tùy cỡ | **Có** (chọn đúng `T81 4mm hub` + lốp `2"` hoặc `2-7/8"` màu xanh lá `30A` / cam `40A`) | `banebots.com` *(lưu ý: URL cũ `/t40-wheels-hubs/` & `/t81-wheels-hubs/` trả 404, kiểm tra lại trang danh mục khi đặt)* |

> **Chú thích 1 (`JS4320`):** Trang gốc `jsumo.com` trả HTTP `200` cho mã `JS4320` (bản `6mm Hole` hiển thị trực tiếp trong danh mục với giá `27,50 USD`; thông số chi tiết `43×20 mm`, `26 g`, `20 Shore A`, tùy chọn lỗ `4 mm` / `6 mm` khớp kết quả tìm kiếm `site:jsumo.com`). Trước khi đặt hàng cần kiểm tra kỹ biến thể **lỗ `4 mm`** (tránh đặt nhầm bản `6 mm`!).
> **Chú thích 2 (`FingerTech`):** Trang gốc `fingertechrobotics.com` bật màn hình chờ JavaScript chống bot khi truy xuất script tự động; số liệu bảng lấy nguyên văn từ dữ liệu `site:fingertechrobotics.com` (`1.75"`, `2.00"`, `2.50"`, `3.00"`, `A20/A45`, `μ=1.75`, trọng lượng `36.7 / 48.5 / 123.0 / 171.0 g`).

---

### 3.2. Datasheet vật liệu Smooth-On cho tự đúc lốp DIY (Nguồn cấp 1 — HTTP `200 OK`)

Tất cả các mã dưới đây có **tỉ lệ pha `1A:1B`** (theo thể tích hoặc khối lượng — riêng dòng Mold Star theo thể tích 1A:1B), đo tại `23°C (73°F)`:

| Vật liệu | Loại | Độ cứng **Shore A** | Pot Life | Thời gian đóng rắn (Cure Time) | Độ bền kéo (Tensile) | Độ bền xé (Tear Strength) | Giãn dài đứt (Elongation) | Độ co ngót | Hút chân không (Degassing) | Nhận xét đúc lốp HRC 2026 | URL chính hãng |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **`Mold Star 15 SLOW`** | Platinum Silicone | **`15A`** | `50 phút` | `4 giờ` | `400 psi` | `88 pli` (Die B) | *(chưa xác minh)* | `< 0.001 in./in.` | Không bắt buộc (độ nhớt thấp) | Bám cực tốt trên bạt sạch, **dễ đổ không cần buồng hút**, nhưng dễ hút bụi & hơi mềm nếu húc hộp mạnh | [Smooth-On](https://www.smooth-on.com/products/mold-star-15-slow/) |
| **`Mold Star 30`** | Platinum Silicone | **`30A`** | `45 phút` | `6 giờ` | `425 psi` (`2.9 MPa`) | `88 pli` (Die B) | `339%` | `< 0.001 in./in.` *(xem TB)* | **Không cần** (độ nhớt thấp) | **Rất cân bằng để tự đúc tại lab**: cứng vừa, ít biến dạng thành lốp, dễ làm | [Smooth-On](https://www.smooth-on.com/products/mold-star-30/) |
| **`Dragon Skin 10 Medium`** | Platinum Silicone | **`10A`** | `20 phút` | `5 giờ` | `475 psi` (`3.28 MPa`) | *(xem TB)* | *(xem TB)* | `< 0.001 in./in.` | Khuyến nghị | Quá mềm / cực dễ dính bụi sa bàn — chỉ hợp mặt sàn phòng thí nghiệm sạch bóng | [Smooth-On](https://www.smooth-on.com/products/dragon-skin-10-medium/) |
| **`Dragon Skin 20`** | Platinum Silicone | **`20A`** | `25 phút` | `4 giờ` | **`550 psi` (`3.79 MPa`)** | **`120 pli` (Die B)** | `620%` | `< 0.001 in./in.` *(xem TB)* | Khuyến nghị | **Đứng đầu về độ bám + độ dai chống xé** trong nhóm `20A` (tốt nhất nếu có buồng hút chân không) | [Smooth-On](https://www.smooth-on.com/products/dragon-skin-20/) |
| **`Dragon Skin 30`** | Platinum Silicone | **`30A`** | `45 phút` | `16 giờ` | `500 psi` (`3.45 MPa`) | `108 pli` (Die B) | `364%` | `< 0.001 in./in.` *(xem TB)* | Khuyến nghị | Cứng hơn `DS 20`, bền xé tốt hơn `Mold Star 30` (`108` vs `88 pli`), lâu khô hơn (`16 h`) | [Smooth-On](https://www.smooth-on.com/products/dragon-skin-30/) |
| **`VytaFlex 20`** | **Urethane (PU)** | **`20A`** | `30 phút` | `16 giờ` | `200 psi` (`1.38 MPa`) | *(xem TB)* | *(xem TB)* | `< 0.001 in./in.` | Không bắt buộc | Mềm, ít dính bụi hơn silicone, nhưng độ bền kéo thấp nhất nhóm | [Smooth-On](https://www.smooth-on.com/products/vytaflex-20/) |
| **`VytaFlex 30`** | **Urethane (PU)** | **`30A`** | `30 phút` | `16 giờ` | `500 psi` (`3.45 MPa`) | `78 pli` (Die C) | **`1,000%`** | `< 0.001 in./in.` *(xem TB)* | **Không cần** | **Lựa chọn urethane tối ưu nhất cho sa bàn có bụi**: ít bám bụi, chịu mài mòn tốt, không cần buồng hút | [Smooth-On](https://www.smooth-on.com/products/vytaflex-30/) |
| **`VytaFlex 40`** | **Urethane (PU)** | **`40A`** | `30 phút` | `16 giờ` | `522 psi` (`3.60 MPa`) | *(xem TB)* | *(xem TB)* | `< 0.001 in./in.` | Không bắt buộc | Bền và ổn định hình dạng tốt nhất, ít trượt do biến dạng thành lốp, bám hơi kém hơn `20A–30A` | [Smooth-On](https://www.smooth-on.com/products/vytaflex-40/) |

> **Lưu ý lưu hóa (Platinum Silicone):** Các dòng `Mold Star` và `Dragon Skin` là silicone hệ **platinum (addition-cure)** — dễ bị **ức chế đông đặc (cure inhibition)** khi tiếp xúc trực tiếp với **nhựa in SLA/resin UV, lưu huỳnh, cao su thiên nhiên, một số loại băng keo/đất sét** (`FDM` như `PLA/PETG/ABS` thường an toàn hơn nhưng vẫn nên thử mẫu nhỏ trước khi đổ thật!).

---

## 4. Vật lý bám đường, bụi, trọng tâm & vượt gờ `6 mm` / vật cản

### 4.1. Tại sao lốp RC gai khối (knobby) trượt mạnh trên bạt PVC/vinyl phẳng?
Theo cơ chế ma sát chất đàn hồi (elastomer tribology — tham chiếu `MDPI` / `arXiv`):
$$F_{\text{friction}} = F_{\text{adhesion}} + F_{\text{hysteresis}}$$
- **Trên mặt đường nhám (nhựa đường, đất):** gai lốp lún vào độ nhám vi mô để tạo ma sát trễ (**hysteresis**) và thoát cát/bùn.
- **Trên bạt PVC/vinyl phẳng trong nhà:** mặt nền gần như không có độ nhám vĩ mô → **ma sát hysteresis gần như bằng 0**, độ bám phụ thuộc gần như hoàn toàn vào **ma sát bám dính phân tử (adhesion)** tỉ lệ thuận với **diện tích tiếp xúc thực (real contact patch)**.
- **Hệ quả của lốp RC gai khối hiện tại:**
  1. Chỉ có đỉnh các khối gai chạm bạt → diện tích tiếp xúc thực nhỏ đi nhiều lần so với lốp trơn (`slick`).
  2. Khi cua gắt hoặc tăng tốc, các khối gai cao **bị gập/xoắn (block buckling)**, tạo rung động tần số cao và mất bám đột ngột.
  3. Khe rãnh gai **tích bụi** và không thể dán sạch bằng băng dính giấy như mặt lốp phẳng.
  → **Đổi sang lốp trơn (`slick`) phẳng bằng silicone (`15A–30A`) hoặc polyurethane (`20A–40A`)** là bước nhảy vọt lớn nhất về hệ số ma sát $\mu$.

### 4.2. So sánh nhanh: Silicone vs. Polyurethane vs. Xốp (Foam/Sponge) & vấn đề bụi
Từ thực tiễn robot thi đấu và giải đua xe slot-car trên đường nhựa PVC/ABS (*Super Tires, Paul Gage, Ortmann, Slot.it*):

| Vật liệu | Độ bám trên PVC **sạch** | Độ nhạy **bụi** | Độ bền xé / mài mòn | Ghi chú quan trọng |
|---|---|---|---|---|
| **Silicone trơn (`15A–25A`)** | **Cao nhất** (dính phân tử mạnh ngay cả không chạy rà) | **Rất cao** ("hiệu ứng cây lăn bụi" — giảm bám nhanh sau vài lượt nếu sàn bụi) | Trung bình–thấp (tùy dòng; `Dragon Skin 20` rất dai `120 pli`) | **Quy tắc nhiễm chéo:** silicone để lại màng dầu vi mô trên mặt bạt PVC → **làm mất hoàn toàn độ bám của lốp cao su/urethane khác chạy chung đường**! |
| **Polyurethane / PU trơn (`20A–40A`)** | Cao (ổn định, trượt dễ kiểm soát hơn) | **Thấp hơn silicone** (chịu bụi sàn tốt hơn khi không lau liên tục) | **Rất cao** | Là lý do FingerTech chọn PU (`A20/A45`) cho xe húc nặng và nhiều đội đua lâu dài chọn PU (*Paul Gage*) |
| **Foam / Sponge (xốp)** | Cao *chỉ khi* dùng keo/dung dịch tăng bám (traction compound) | Rất cao (bụi chui vào lỗ xốp) | Kém | **Không phù hợp** HRC 2026 (thường cấm/không thực tế bôi keo lên sa bàn chung của BTC) |

**Quy trình vệ sinh tại sa bàn:** trước mỗi lượt chạy, lăn lốp **silicone/PU** qua một dải **băng dính giấy (masking tape)** hoặc con lăn bụi + lau bạt bằng khăn ẩm sạch (chờ khô hoàn toàn). Tránh dùng dung môi mạnh làm chai/trương cao su.

### 4.3. Tính toán lực bám ngang khi vào cua trên sa bàn HRC 2026 (`W = 155.313 mm`)

Dùng công thức vật lý $\mu_{\min} = \dfrac{v^2}{g \cdot R}$ (không có quạt hút EDF, $g = 9.81\text{ m/s}^2$):

| Tốc độ tâm xe $v$ | Cua **`R125`** ($\mu_{\min}$ / $a_{\text{lat}}$) | Cua **`R175`** ($\mu_{\min}$ / $a_{\text{lat}}$) | Cua **`R184`** (khối hộp) | Cua **`R231`** ($\mu_{\min}$ / $a_{\text{lat}}$) |
|---|---|---|---|---|
| `0.44 m/s` (`V_CORNER_MAX`) | `0.16` (`1.55 m/s²`) | `0.11` (`1.11 m/s²`) | `0.11` (`1.05 m/s²`) | `0.09` (`0.84 m/s²`) |
| `0.50 m/s` (`CHAM` corner cap) | `0.20` (`2.00 m/s²`) | `0.15` (`1.43 m/s²`) | `0.14` (`1.36 m/s²`) | `0.11` (`1.08 m/s²`) |
| `0.64 m/s` (`MAX` corner cap) | `0.33` (`3.28 m/s²`) | `0.24` (`2.34 m/s²`) | `0.23` (`2.23 m/s²`) | `0.18` (`1.77 m/s²`) |
| `0.85 m/s` (`CHAM v_max`) | **`0.59`** (`5.78 m/s²`) | `0.42` (`4.13 m/s²`) | `0.40` (`3.93 m/s²`) | `0.32` (`3.13 m/s²`) |
| `1.00 m/s` | **`0.82`** (`8.00 m/s²`) | `0.58` (`5.71 m/s²`) | `0.55` (`5.43 m/s²`) | `0.44` (`4.33 m/s²`) |
| `1.20 m/s` | **`1.17`** (`11.52 m/s²`) | `0.84` (`8.23 m/s²`) | `0.80` (`7.83 m/s²`) | `0.64` (`6.23 m/s²`) |
| `1.65 m/s` (`MAX v_max`) | **`2.22`** (`21.78 m/s²`) | `1.59` (`15.56 m/s²`) | `1.51` (`14.80 m/s²`) | `1.20` (`11.79 m/s²`) |

**Điểm đáng chú ý cho `W = 155.313 mm`:**
- Ở cua **`R125`**: tỉ số bán kính bánh ngoài / tâm là `(125 + 77.66)/125 = 1.621`, bánh trong là `(125 - 77.66)/125 = 0.379` → **bánh ngoài phải quay nhanh gấp `4.28×` bánh trong!** Ở `v_center = 0.64 m/s`, bánh ngoài đã cần **`1.038 m/s`**!
- Ở cua **`R184`**: bánh ngoài / bánh trong = **`2.46×`**.
- **Nhận định:** Firmware hiện đặt `a_lat_max = 4.6 m/s²` (`μ ≈ 0.47`) ở chế độ `MAX`. Khi nâng cấp lên lốp trơn `20A–30A` sạch (chưa có EDF), `μ` thực tế trên bạt PVC thường dễ dàng đạt/vượt `0.7–1.2+`, cho phép cua **`R125`** nhanh hơn đáng kể mà không trượt đuôi — vấn đề còn lại sẽ là **giới hạn tốc độ bánh ngoài** và **cân bằng trọng tâm**.

### 4.4. Hình học vượt gờ giảm tốc `100 × 18 × 6 mm`, né khối lập phương `100 × 100 mm` & húc hộp thưởng

1. **Điều kiện hình học leo gờ `h = 6 mm`:**
   - Gờ `18 × 6 mm` nếu coi là cung tròn có bán kính cong `R_bump = (6² + 9²)/(2×6) = 9.75 mm`; nếu coi là nêm tam giác thì dốc `atan(6/9) = 33.7°`.
   - Trong trường hợp xấu nhất (mép đứng vuông góc `h = 6 mm`), bánh cứng chỉ leo qua khi $h < r$ (lý thuyết `D > 12 mm`). Trên thực tế, góc tiếp xúc $\theta = \arccos(1 - h/r)$ quyết định độ xóc và xung mô-men:
     - **`D = 68 mm` (`r = 34 mm`):** $h/r = 0.176$, $\theta = 34.6^\circ$, $\tan\theta = 0.69$ (rất êm).
     - **`D = 50.8 mm` (`2.00"`):** $h/r = 0.236$, $\theta = 40.2^\circ$, $\tan\theta = 0.85$ (êm tốt).
     - **`D = 43–44.45 mm` (`JS4320` / `1.75"`):** $h/r = 0.270\text{–}0.279$, $\theta = 43.1^\circ\text{–}43.9^\circ$, $\tan\theta = 0.94\text{–}0.96$ (ngưỡng vàng).
     - **`D = 33 mm` (`SLT20`):** $h/r = 0.364$, $\theta = 50.5^\circ$, $\tan\theta = 1.21$ (xóc mạnh hơn rõ rệt, đồng thời giảm tốc tối đa xuống chỉ còn `~0.80 m/s`!).
2. **Độ ổn định thanh cảm biến LDR (`L = 105 mm`) khi leo gờ `6 mm`:**
   - Nếu đệm trượt trước (`E_Front_Skid_Support`) đặt sát vùng `L ≈ 105 mm`: khi bánh chủ động leo gờ `6 mm` (skid vẫn trên bạt phẳng), độ nâng tại mắt cảm biến là `6 × (1 - 105/105) ≈ 0 mm`; khi skid leo gờ `6 mm`, góc chúi thân chỉ `~3.3°` → **dễ mất ngưỡng line nhất là ở khoảnh khắc skid trước nhấc lên!** Cần vát tròn/bo cung lớn mép trước skid (`E_Front_Skid_Support`) để trượt qua gờ `6 mm` thay vì húc cạnh đứng.
   - Đảm bảo **khoảng sáng gầm bụng xe (belly clearance)** tối thiểu **`> 8–10 mm`** sau khi giảm đường kính bánh! *(Ví dụ: đổi `Ø68 → Ø43 mm` sẽ **hạ gầm đúng `12.5 mm`** — BẮT BUỘC đo lại đáy khung, pin, dây và vít motor trước khi chốt cỡ bánh!)*
3. **Dời pin LiPo 3S ra trước & va chạm vật cản:**
   - Dời pin ra trước giúp giảm **bốc đầu (wheelie)** khi tăng tốc mạnh (`LAUNCH_ACCEL_MPS2 = 3.4 m/s²`), đồng thời tăng ổn định chúi mũi khi **húc hộp thưởng** ở lối tắt.
   - **Đánh đổi cần tránh:** nếu dời pin **quá xa ra trước trục bánh**, tải trọng pháp tuyến $N$ trên **2 bánh chủ động bị giảm** → giảm trực tiếp lực bám $F_{\max} = \mu N$, dễ trượt khi tăng tốc và khó giữ hướng khi đánh lái gấp né khối lập phương `100 × 100 mm` trên cua `R184`! Mục tiêu tốt thường giữ khoảng **65–80% trọng lượng trên 2 bánh chủ động**, phần còn lại trên skid/caster trước *(điều chỉnh thực nghiệm theo điểm bốc đầu và độ trượt khi phanh)*.
   - **Cân nhắc độ cứng lốp khi húc hộp:** lốp quá mềm/cao thành (`10A–15A` dày) có thể bị vặn/biến dạng ngang hoặc **tuột mép khỏi vành** khi va đập hộp thưởng và đánh lái né khối lập phương — **20A–30A (silicone) hoặc 20A–45A (PU)** có rãnh khóa cơ khí trên vành an toàn hơn nhiều.

---

## 5. Đánh giá phương án EDF / Quạt hút chân không (Downforce) cho HRC 2026

Các cấu hình thực tế tham khảo: `JSUMO_LF 2024` dùng **`QX-Motor 30 mm EDF` + `BLHeli 30A ESC` + `3S 450 mAh LiPo`**; hướng dẫn `GRA` nhấn mạnh khe hở váy kín gầm (skirt) **`~1.0–1.5 mm`**.

| Tiêu chí | Đánh giá trên sa bàn **HRC 2026** |
|---|---|
| **Gờ giảm tốc `100 × 18 × 6 mm`** | **Rủi ro loại trực tiếp!** Khe skirt `1.0–1.5 mm` sẽ **cạ/mắc cứng vào gờ `6 mm`**, hoặc nếu nâng skirt lên `> 7 mm` thì áp suất hút sụp đổ hoàn toàn. Nếu dùng skirt mềm linh hoạt, mỗi lần qua gờ sẽ mất lực hút đột ngột → thay đổi độ bám giật cục ngay giữa đường chạy |
| **Nguồn & nhiễu điện** | EDF `30 mm` dòng đỉnh rất lớn → bắt buộc tách ray nguồn riêng hoặc tụ bù lớn + soft-start ESC, nếu không dễ **sụt áp reset ESP32** / nhiễu I2C `VL53L0X` |
| **Khối lượng & cơ khí** | Cộng thêm motor/EDF + ESC + ống dẫn khí + váy + bi cầu thép chịu tải dọc (caster nhựa in 3D mòn/kẹt nhanh dưới lực hút!). Khung hiện tại đang in 3D dày, gắn `JGA25-370` nặng ~`95 g × 2` |
| **Hiệu quả thực tế** | Như dự án **`HLR V3`** chứng minh, bỏ EDF + làm nhẹ + dùng **lốp silicone trơn tốt** vẫn ngang ngửa xe `300 g` có EDF ở tốc độ đường đua hỗn hợp |

**Kết luận về EDF:** **KHÔNG khuyến nghị** EDF/quạt hút cho sa bàn HRC 2026 có gờ `6 mm`. Chỉ nên nghiên cứu cho các giải dò line mặt phẳng tuyệt đối (chuẩn *RoboChallenge Turbo / Enhanced*).

---

## 6. Lộ trình nâng cấp 4 cấp độ (Tailored cho `JGA25-370 620 RPM` / `Ø4 mm` / `3S 10V`)

### Tier 1 — Không tốn phí / Làm ngay tại sa bàn (`0–100k VNĐ`)
1. **Dời pin `LiPo 3S` ra phía trước** vừa đủ để hết bốc đầu khi launch (`3.4 m/s²`) nhưng **vẫn giữ phần lớn trọng lượng đè lên 2 bánh chủ động** (kiểm tra bằng cách cân lực đè tại skid trước vs 2 bánh).
2. **Vệ sinh triệt để:** lăn băng dính giấy / lau sạch bụi trên lốp và đoạn cua `R125`, `R184`, `R231` trước lượt chạy chính.
3. **Bo tròn mép trượt trước** (`E_Front_Skid_Support`) để qua gờ `6 mm` không vấp cạnh, và kiểm tra độ rơ ốc kẹp motor (`D1_Motor_Clamp`).
4. **Cải thiện tạm lốp RC hiện có:** nếu chỉ dùng tạm để test trước khi có lốp mới, có thể **bọc chặt 1 lớp băng cao su phẳng / săm xe mỏng hoặc ống silicon mềm** lên mặt gai sau khi mài phẳng đỉnh gai *(lưu ý: đây chỉ là giải pháp tình thế, không đồng đều độ tròn như vành đúc/nhôm và dễ tuột nếu không dán keo chắc)*.

### Tier 2 — Khuyến nghị tối ưu nhất: Mua bánh trơn thương mại chuẩn trục `4 mm` (`Ø43–50.8 mm`)
- **Phương án 2A (Trực tiếp, gọn nhẹ nhất):** **`JSUMO JS4320`** (`Ø43 × 20 mm`, `20 Shore A` silicone, `26 g/bánh`, vít trí `M4`) — **KIỂM TRA KỸ biến thể lỗ `4 mm`** (tránh đặt nhầm bản lỗ `6 mm`!).
- **Phương án 2B (Tốt nhất cho cả gờ `6 mm`, va chạm hộp thưởng & ít bám bụi):** **`FingerTech 2.00"` (`50.8 × 25.4 mm`, `48.5 g`)** hoặc **`1.75"` (`44.45 × 25.4 mm`, `36.7 g`)** chất liệu **Polyurethane `Shore A20`** (bám tối đa) hoặc **`A45`** (bền xé hơn) + **`FingerTech 4mm Sumo Wheel Hub`**.
- **Phương án 2C (Dễ tìm tại shop combat/robotics):** **`BaneBots T81`** (`2"` / `50.8 mm` rộng `20.3 mm`) màu **Xanh lá (`30A`)** hoặc **Cam (`40A`)** + **`T81 4mm Hub`**.
- **CẢNH BÁO:** Tuyệt đối **KHÔNG** mua nhầm `JS2042`, `JS2622`, `SLT20`, hay `Pololu #1087/#1090/#1420` vì tất cả đều là **lỗ trục `3 mm`**, không vừa trục **`4 mm`** của `JGA25-370`!

### Tier 3 — DIY tối ưu chi phí & tùy biến tại VN/HUST: Vành in 3D + Đúc lốp Smooth-On
1. **Hub trục `4 mm` kim loại:** dùng **`Pololu #1081`** (hub nhôm `4 mm`, lỗ `#4-40`) hoặc hub mặt bích nhôm `4 mm` phổ thông tại VN (không nên ép trực tiếp lỗ D in 3D lên trục motor vì nhanh toét ở dòng cao).
2. **Vành in 3D (`PETG` / `ABS` / `CF-PLA`):** đường kính ngoài gợi ý `Ø38–42 mm`, **đổ lớp lốp dày `4–5 mm` → tổng đường kính `Ø46–52 mm`**, bề rộng `20–24 mm`. Thiết kế **rãnh đuôi én / lỗ xuyên neo cơ khí** (giống kết cấu vành nhôm FingerTech) để lốp đúc khóa chặt vào vành, không trượt hay tuột khi cua gấp / húc hộp!
3. **Chọn vật liệu đổ khuôn (in 3D khuôn 2 nửa + xịt chất tách khuôn):**
   - **Nếu không có buồng hút chân không:** ưu tiên **`Smooth-On Mold Star 30`** (`30A`, silicone, dễ rót) hoặc **`VytaFlex 30`** (`30A`, urethane, ít bám bụi, bền mài mòn nhất).
   - **Nếu có buồng hút chân không:** **`Dragon Skin 20`** (`20A`, độ bám cao + bền xé `120 pli` đứng đầu).
   - Lưu ý **tránh nhựa SLA/resin** làm khuôn cho silicone hệ platinum (`Mold Star`, `Dragon Skin`) do nguy cơ ức chế đông đặc.

### Tier 4 — EDF / Quạt hút chân không (Chỉ để nghiên cứu sau giải)
- Đã phân tích tại Mục 5: **không triển khai** cho HRC 2026 vì gờ giảm tốc `6 mm`.

---

## 7. Hằng số Firmware BẮT BUỘC cập nhật khi đổi đường kính bánh (`Code_Do_19_12.ino` & `Code_Do_Final.ino`)

Các dòng code liên quan trực tiếp trong `Code_Do_19_12.ino` (tương ứng `Code_Do_Final.ino`):
- `WHEEL_DIAMETER_MM` (`Code_Do_19_12.ino:72`, `Code_Do_Final.ino:73`) → tự động cập nhật `MM_PER_PULSE_4X = π × D / 408.3` (`lines 118–119`, dùng tại `lines 1208–1209`).
- `V_WHEEL_SAT_MPS` (`Code_Do_19_12.ino:177`, `Code_Do_Final.ino:181`, dùng tại `lines 1590–1600` & kiểm tra NVS `line 2448`) → **phải tỉ lệ tuyến tính theo `D_new / 68.0f`!**
- `MOTOR_KV_FF` (`Code_Do_19_12.ino:174`, `Code_Do_Final.ino:178`, dùng tại `line 1608`: `MOTOR_KV_FF * v_ref`) → **phải tỉ lệ nghịch theo `68.0f / D_new`!** (Do cùng RPM motor nhưng bánh nhỏ hơn đi ít mm/vòng hơn, cần PWM feedforward lớn hơn để đạt cùng `m/s`.)
- `SPEED_PROFILES[4]` (`Code_Do_19_12.ino:200–209`, `Code_Do_Final.ino:204–213`) → đảm bảo `v_max ≤ V_WHEEL_SAT_MPS`, kiểm tra lại `gap_speed`, `inv_cap`, `corner_cap`, `a_lat_max` và tăng `NVS_MAGIC_SIGNATURE` để tránh nạp cấu hình cũ từ NVS!

### Bảng quy đổi chính xác theo đường kính bánh (`PPR_4X = 408.3`, `620 RPM`, 2 motor `JGA25-370`)

| Đường kính `D` (`mm`) | Chu vi (`mm`) | `MM_PER_PULSE_4X` (`mm/xung`) | Tốc độ không tải lý thuyết `620 RPM` (`m/s`) | **`V_WHEEL_SAT_MPS`** quy đổi (`m/s`) | **`MOTOR_KV_FF`** quy đổi | Lực kéo 2 motor `F_rated` / `F_stall` (`N`) | Hệ số tăng lực kéo vs `Ø68` | Góc chạm gờ `6 mm` ($\theta$ / $h/r$) | Hạ gầm so với `Ø68` (`mm`) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`68.00`** *(hiện tại)* | `213.63` | `0.5232` | `2.207` | `1.650` | `535.0` | `1.27` / `4.61` | `1.00×` | `34.6°` (`0.176`) | `0.0` |
| **`55.00`** | `172.79` | `0.4232` | `1.785` | `1.335` | `661.5` | `1.57` / `5.71` | `1.24×` | `38.6°` (`0.218`) | `-6.5` |
| **`50.80`** *(FingerTech `2.00"`)* | `159.59` | `0.3909` | `1.649` | **`1.233`** | **`716.1`** | `1.70` / `6.18` | **`1.34×`** | `40.2°` (`0.236`) | `-8.6` |
| **`44.45`** *(FingerTech `1.75"`)* | `139.64` | `0.3420` | `1.443` | **`1.079`** | **`818.4`** | `1.94` / `7.06` | **`1.53×`** | `43.1°` (`0.270`) | `-11.8` |
| **`43.00`** *(JSUMO `JS4320`)* | `135.09` | `0.3309` | `1.396` | **`1.043`** | **`846.0`** | `2.01` / `7.30` | **`1.58×`** | `43.9°` (`0.279`) | `-12.5` |
| **`40.00`** | `125.66` | `0.3078` | `1.299` | `0.971` | `909.5` | `2.16` / `7.85` | `1.70×` | `45.6°` (`0.300`) | `-14.0` |
| **`33.00`** *(SLT20 — quá nhỏ)* | `103.67` | `0.2539` | `1.071` | `0.801` | `1102.4` | `2.62` / `9.51` | `2.06×` | `50.5°` (`0.364`) | `-17.5` |

> **Khuyến nghị chốt nhanh cho HRC 2026:**
> - **Gói tối ưu thực dụng nhất:** **`Ø44.45–50.8 mm`** (ví dụ `FingerTech 2.00"` PU `A20`/`A45` + `4mm Sumo Hub`, hoặc **`JS4320` bản lỗ `4 mm`**, hoặc **DIY `Pololu #1081` + vành in 3D + `Mold Star 30`/`VytaFlex 30`/`Dragon Skin 20`** hoàn thiện `Ø48–52 mm`).
> - Lợi ích kép: **tăng lực kéo `+34% → +58%`**, tăng độ phân giải encoder từ `0.523 → 0.331–0.391 mm/xung`, **giảm mô-men quán tính + hạ trọng tâm**, vẫn giữ tốc độ tối đa **`1.04–1.23 m/s`** (vượt xa ngưỡng cua `0.44–0.64 m/s`) và giữ góc chạm gờ `6 mm` trong khoảng an toàn `40°–44°`!
