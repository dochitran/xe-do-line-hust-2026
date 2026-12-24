# Thuật ngữ Dự án Xe Dò Line HUST 2026

Hệ thống từ vựng thống nhất cho phần cứng, cảm biến, điều khiển và hai sa bàn thi đấu HUST Robotics Competition 2026 trong repo `xe-do-line-hust-2026`.

## Language

### Phần cứng & Cảm biến

**Cánh cong 6+2**:
Mạch cảm biến dò line 8 mắt LDR dạng cánh dơi gồm 6 mắt trước xếp thẳng hàng ngang và 2 mắt cánh ngoài xếp lùi về phía trục bánh xe.
_Avoid_: Thanh thẳng, cảm biến 5 mắt, cảm biến số (digital)

**Hàng trước**:
Nhóm 6 mắt cảm biến giữa (`S1..S6`) đặt thẳng hàng, bước 12 mm, dùng làm trục chuẩn đo khoảng cách từ trục bánh xe.
_Avoid_: Hàng chính, cụm giữa

**Mắt cánh**:
Hai mắt cảm biến ngoài cùng (`S0` trái, `S7` phải) đặt rộng ±42 mm và lùi 18 mm so với hàng trước để mở rộng tầm quét ở góc cua gắt.
_Avoid_: Mắt phụ, mắt rìa

**Trọng số bù tay đòn**:
Hệ số quy đổi vị trí lệch line của từng mắt về cùng góc lệch tại hàng trước: vỏ v1 (`Code_Do_19_12.ino`, `L = 105 mm`) nhân tỷ lệ `105 / 87` lên `±4220`; vỏ v2 OptB (`Code_Do_Final.ino`, `L = 106.6 mm`) nhân tỷ lệ `106.6 / 88.6` lên `±4210`.
_Avoid_: Trọng số thô, trọng số đều

**Mặt nạ cánh**:
Khoảng khóa ngắn (36–46 mm) tạm bỏ qua tín hiệu hai mắt cánh ngay sau khi thoát vùng đảo màu hoặc vừa băng qua vạch ngang.
_Avoid_: Mù cảm biến, tắt mắt ngoài

**STBY nối cứng 3.3V**:
Cách đấu chân standby của mạch cầu H TB6612FNG trực tiếp vào nguồn logic 3.3V để nhường chân `GPIO23` cho I2C SDA.
_Avoid_: Chân STBY điều khiển mềm

---

### Trạng thái & Điều khiển

**Cấp tốc độ**:
Một trong bốn chế độ chạy chọn bằng nút `BTN_MODE` trên thân xe (`CHAM`, `VUA`, `NHANH`, `MAX`), tương ứng 1 đến 4 nhịp nháy LED.
_Avoid_: Số chạy, mức PWM cố định

**Hồ sơ tốc độ**:
Bộ tham số điều khiển đi kèm mỗi cấp tốc độ gồm dải vận tốc mục tiêu, hệ số PD, giới hạn gia tốc hướng tâm, trần cua và giới hạn tốc trong tổ ong.
_Avoid_: Bảng map cứng, config rải rác

**Đảo màu**:
Trạng thái đảo ngược cực tính đọc line khi xe đi qua tấm nền đen chứa vạch dẫn màu trắng.
_Avoid_: Mất line trên nền đen, lỗi sensor

**Bắc cầu đứt nét**:
Giai đoạn xe giữ hướng dẫn dựa trên độ cong trước đó để đi thẳng hoặc lượn qua khoảng hở trắng không có vạch line.
_Avoid_: Chạy mù tự do, trượt quán tính

**Cua gắt**:
Khúc cua vuông 90° hoặc góc nhọn khiến line quét ngang sang một bên hàng cảm biến trước khi có thể rơi vào trạng thái mất line.
_Avoid_: Cua gờ, cua chữ S

**Xoay tại chỗ**:
Hành vi quay lệch hai bánh ngược chiều nhằm tìm lại vạch line khi xe thoát khỏi đường dẫn ở góc vuông hoặc ngã rẽ chữ T.
_Avoid_: Lùi xe, chạy vòng

**Auto-Calib**:
Chu trình quét lắc ngang tại vạch xuất phát trong 2,4 giây để tự lấy ngưỡng ADC đen–trắng cho cả 8 mắt rồi lưu vào NVS.
_Avoid_: Calib tay, chỉnh biến trở bằng tay

---

### Sa bàn & Chiến thuật

**Sa bàn Vòng loại SV 19/12**:
Sa bàn khổ 4000×3000 mm của vòng bảng sinh viên, gồm đảo màu, chuỗi 3 ô lục giác, vòng bánh răng 10 răng có đoạn đứt nét, vòng compa R218, khối chữ HUST và gờ giảm tốc.
_Avoid_: Sa bàn chung kết, sa bàn HRC chính

**Sa bàn Chung kết HRC 2026**:
Sa bàn lộ trình Chung kết Bảng Sinh viên (`Ck-sinh-vien.pdf`, khổ `4000×3000 mm`, `A1 1:10 / 1:5`), giữ bố cục vòng bảng `Start (300)` → `Đảo màu (350)` → `3 ô lục giác (400)` → `bánh răng R231` + `4 khe mất line 50 mm` → `Chướng ngại vật Ø30` trên đường dẫn vào vòng `R218` (2 nhánh tắt gắn `STOP`) → `HUST (720×288, rãnh 144)` → `5 gờ giảm tốc (250×18, bước 100)` → `Finish (300)`. *(Thay thế bản mẫu cũ 7 ô tổ ong / `R184` / hộp thưởng `D325`.)*
_Avoid_: Sa bàn vòng bảng, sa bàn tập

**Lối tắt**:
Nhánh rẽ trái sau vùng bánh răng giúp xe đi thẳng sang chữ HUST thay vì phải đi vòng qua vòng compa lớn.
_Avoid_: Đường vòng, nhánh phụ
