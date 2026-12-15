**VERDICT: FIX_REQUIRED.** Có 2 lỗi nhỏ, sửa nhanh được, cần xử lý trước Red 91 / Blue 34 và ma trận 3+3. Phần còn lại của patch hợp lý.

## (1) Audit patch

### Lỗi chặn

**B1. Patch TR `place_ext` thực tế không có tác dụng** (`tr_node.cpp:609`)
- TR chỉ dừng khi `deck_ready` (yêu cầu `p.y <= -0.985`) hoặc khi `p.y <= -1.04` (`tr_node.cpp:581,586-587`). Nghĩa là `place_stop_y_ <= -0.985` trong mọi trường hợp, trừ khi timeout.
- Khi đó `place_stop_y_ + 1.125 <= 0.14`, luôn thấp hơn mức sàn 0.15. Vậy `place_ext` luôn bằng **0.15** (hằng số).
- Công thức cũ (+1.165) cho kết quả trong khoảng [0.15, 0.18]. So với cũ, patch chỉ dịch block lên phía bắc 0–3 cm khi `stop_y` nằm trong (-1.015, -0.985]. Khi `stop_y <= -1.015` thì không đổi gì.
- Ở Blue 33, block nằm tại GT y = -1.540, suy ra stop ≈ -1.09 (= -1.540 + 0.30 + 0.15). Với stop đó, patch hiện tại cũng ra đúng -1.540, tức là không dịch được 4 cm như brief mô tả.
- Cách sửa: không thể đổi qua `ext`, vì mức sàn 0.15 là để giữ khoảng hở bumper. Cần đổi điểm dừng:
  - Giảm tốc sớm hơn để dừng sát -0.985.
  - Siết điều kiện dự phòng từ `-1.04` xuống khoảng `-1.00`.
  - Thêm log `[TR place] stop_y=… ext=…` để xác nhận phân bố điểm dừng.

**B2. Yaw aim bị gate theo cờ `y_clamped` (từ vision), không theo sai lệch thật** (`br_node.cpp:481,541`)
- `y_clamped` được tính từ `detected_pick_xy_`. Ví dụ detected = -1.51 (chưa bị clamp) nhưng live = -1.56: `dock.y` bị clamp về -1.515, sai lệch còn 0.045 m.
- Trường hợp này không có aim. Nó chỉ được sweep nhờ `<= 0.048`, tức còn 3 mm margin, và đây chính là kiểu lỗi đã làm rơi block ở Blue 33.
- Cách sửa: dùng `|pick_live.y - dock.y| > 0.035` làm điều kiện (bỏ `y_clamped &&`), áp cho cả cảnh báo oob ở L567 và điều kiện redock ở L558.

### Nên sửa (không chặn)

**S1. Ext của layer 2 luôn bị bão hòa** (`br_node.cpp:804-817`)
- Dock standoff là 0.72, nên `d_center - 0.23 ≈ 0.49 > ext_max 0.46`. Red 90 cho đúng 0.496 → 0.460.
- Hệ quả: Sky luôn đặt ngắn khoảng 3–4 cm về phía robot. Lề đỡ trên earth2 chỉ còn khoảng 3.9 cm (0.175 - 0.10 - 0.036).
- Lỗi này không tự gây xoay 45°, nhưng cộng với block bị nghiêng trong jaw thì rủi ro mất +40 tăng lên.
- Cách sửa: tăng `ext_max` cho layer 2 lên khoảng 0.50 nếu giới hạn joint extend cho phép, hoặc đặt dock layer 2 ở 0.69.

**S2. Wrist pitch dừng đột ngột** (`br_node.cpp:845`)
- Lệnh chạy dốc đều 0.70 rad/s rồi `std::max` cắt ngay tại -1.5708, nên vận tốc nhảy bậc về 0. Đó là lúc quán tính làm Sky trượt quanh trục kẹp.
- Hạ tốc từ 1.0 xuống 0.7 chỉ giảm xung khoảng 30%. Sửa đúng gốc là giảm tốc ở đoạn cuối, ví dụ 0.30 rad/s cho 0.25 rad cuối (hoặc profile hình cos).
- Tổng thời gian chỉ tăng khoảng 0.4 s.

### Cần kiểm tra (không đọc được SDF)
- **C1 – Giới hạn jaw:** upper limit và effort của jaw joint phải ≥ 0.134. Nếu không, lực 59 N/bên chỉ là trên giấy.
  - Mức hiện tại vẫn đúng với `VerifyGraspFromEncoders`: rỗng ≈ 0.134 rơi vào (0.112, 0.150] nên trả false; đang giữ Sky ≈ 0.085 thì ok.
- **C2 – Lọc width ≤ 0.40 có thể làm mất phép đo live:** nếu barrier -1.80 có điểm LiDAR ở z ≈ 0.85, thì ở đúng trường hợp clamp, width = (-1.365) - (-1.80) = 0.435 > 0.40. `MeasureFrontFace` trả nullopt, `fresh = 0`, và pick chạy mù với ext 0.33, `ey = 0`.
  - Kiểm tra `[BR live_dock] fresh=1` trong các run gần clamp. Nếu không, lọc điểm theo world |y| > 1.75 thay vì theo width.
- **C3 – Góc trước của chassis khi yaw 0.08:** góc trước xoay ra khoảng 0.30·sin(0.08) ≈ 2.4 cm về phía -1.80. Với dock -1.515 và half-width khoảng 0.25 thì chỉ còn ~1 cm.
  - Thêm vào đó, sai số SLAM y (~3.7 cm ở Blue 33) là sai số tuyệt đối so với barrier. Phần aim tương đối thì không bị ảnh hưởng vì bias triệt tiêu.
  - Cần tính lại theo half-width thật.
- **Đã kiểm tra, ổn:** F2 (lift chờ `jaw_done + 0.10`), F4 (giới hạn `|delta| <= 0.20`), `half_off` 0.175, ext 0.18 m/s (0.32/0.18 ≈ 1.8 s, dưới timeout 2.8 s).
  - Với F3: khi nghiêng 0.08, mặt trước block trải khoảng 0.028 m theo x, vẫn nằm trong dải 0.04. Width nhìn thấy ≈ 0.378, dưới ngưỡng 0.40.

## (2) Lộ trình 180 s

| Lộ trình | Điểm | Thời gian cần | Đánh giá |
|---|---|---|---|
| M2: Tháp 1 hoàn chỉnh | 85 | 140–175 s (đã đo) | **Khóa trước tiên**: 3+3 không có fail |
| M3 Path C: + L1_N | 110–125 | cần thêm ≥1 chu kỳ BR, ước ~45–55 s | **Chỉ GO khi tháp 1 có p95 ≤ ~120 s**, hoặc khi phần L1_N do TR chạy song song lúc BR đang build |
| Shared / L2 / Mustika | 355+ | nhiều chu kỳ cộng di chuyển L2 | **NO-GO**: không vừa 180 s với chu kỳ hiện tại và `max_step=0.01` |

Thứ tự đề xuất:
1. Sửa B1, B2 (và tốt nhất là S1, S2), chạy Red 91 / Blue 34, rồi chạy 3+3 M2.
2. Rút ngắn chu kỳ tháp 1 xuống ≤ 120 s. Chỗ nên cắt là thời gian chờ observe/redock và các thời gian dừng khi pick/place, không phải tốc độ wrist hay extend của Sky.
3. Thêm cổng thời gian: chỉ bắt đầu chu kỳ mới khi thời gian còn lại ≥ p95 của chu kỳ cộng 10 s.
4. Sau đó mới làm Path C. Shared/L2/Mustika để sau M3.
