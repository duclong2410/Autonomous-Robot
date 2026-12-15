# Check-in #10: chỉ đạo của Opus (chỉ đọc, chưa sửa file nào)

## (1) Red 95: nguyên nhân gốc khác với giả thuyết trong brief

**Giả thuyết "RETRACT móc khối" bị trace bác bỏ.** Trong `/tmp/m2_red_official_95.json/trace.jsonl` (trace khớp sim time: dừng ở 42.09 và log `[TR place]` ở 42.10):

- Từ t=43.29 đến 44.99, TR **tự trôi lùi xuống ramp** từ y=-0.986 tới y=-0.118, tức 0.87 m trong 1.7 s. Yaw lệch từ -1.567 sang -1.465.
- Lúc đó TR vẫn đang ở `LOWER`: `lower_stop` xảy ra ở t≈44.54, còn `DESCEND` mới bắt đầu ở 45.68.
- Log t=45.08 cho thấy `odom=(-2.78,-0.99)` **không đổi** và `lvl=1`. Bánh không quay, robot trượt trên caster (mu=0.02). Khối vẫn nằm trong jaw và bị kéo theo, cách robot khoảng 0.47 m suốt quá trình.
- `lag_contact` ở lj=0.075 là **hệ quả** của cú trượt, không phải nguyên nhân. RAISE/RETRACT chưa hề chạy lúc khối bị kéo.

**Nguyên nhân gốc: TR đỗ ngay trên mép crest.**
- Điểm dừng là y≈-0.986 đến -0.991. Caster sau nằm ở `stop_y + 0.22` ≈ -0.77, **phía ramp** của crest (-0.795).
- Pitch lúc dừng là -0.028. Cổng `|pitch| < 0.030` tại `tr_node.cpp:581` gần như không chặn gì.
- Mọi run đều đỗ ở tư thế này, nên Red 95 chỉ là lần xui. Run 92–94 cũng dừng ở -0.989.

**Bản sửa (chỉ trong `tr_node.cpp`):**

1. **Đỗ sâu hơn và phẳng thật** (`:581`, `:586-587`):
   - `deck_ready = crest_anchored_ && |pitch| < 0.012 && p.y <= -1.040`
   - Fallback: `p.y <= -1.060 && |pitch| < 0.020`
   - Tốc độ tiếp cận giữ nguyên 0.12.
   - Kết quả: caster sau ở khoảng -0.82, khối Earth ở khoảng -1.50, vẫn trong clamp pick của BR [-1.53, -1.07] với dư khoảng 3 cm.
   - `place_ext` (`:611`) vẫn bị clamp về 0.15, không cần đổi.
2. **Nhánh timeout 15 s** (`:594`): không cho thả nếu `|pitch| ≥ 0.020`. Phải bò tiếp chứ không thả trên mép crest.
3. **Cảnh báo trượt trong `PLACE_RELEASE`** (odom mù với kiểu trượt này, nên phải dùng IMU):
   - Lưu `place_pitch0_` và yaw IMU khi vào phase.
   - Nếu `|pitch - pitch0| > 0.015` hoặc `|Δyaw| > 0.03` khi đang ở EXTEND/LOWER: **không mở jaw**, nâng về `carry_lift`, quay lại phase tiếp cận Transfer. Cho retry tối đa 1 lần.
   - Nếu đã ở OPEN trở đi: log ERROR rồi vẫn DESCEND.
   - Ghi log pitch ở 20 Hz trong phase 6 để xác nhận ngưỡng.
4. **Giữ nguyên LOWER/OPEN/RAISE/RETRACT** (ngưỡng 0.075, 0.022, 0.34, 0.28). Chúng đã cho 4 run sạch, và không được đổi nhiều biến cùng lúc trước khi đóng băng M2.
   - Nâng RAISE lên 0.44/0.38 là tùy chọn, không bắt buộc. Jaw mở thêm 4.2 cm mỗi bên nên không móc được khối.

**Tiêu chí kiểm chứng M2:**
- **6 run liên tiếp mới** (3 Đỏ + 3 Xanh), tất cả đạt `85 / fail=0 / fr=0 / vr=0 / rev=False`.
- Trong mỗi run, ở phase 6 của TR (theo trace): `max|Δx|, |Δy| < 0.01 m` và `|Δyaw| < 0.02`.
- `[TR place] stop_y ∈ [-1.060, -1.040]`.
- Khối Earth có y nằm trong [-1.53, -1.46] và z = 0.775±0.005 trước khi RETRACT.
- Cảnh báo trượt không bật lần nào. Nếu nó bật mà vẫn đạt 85 điểm thì ghi nhận là PASS kèm cờ và chạy thêm run.

## (2) Thời gian chu kỳ và M3 Path C

**Số đo từ Red 92:**

| Mốc | Thời điểm |
|---|---|
| TR yield ban đầu | 7.5 s |
| E0 lên Transfer | 42.0 |
| E1 lên Transfer | 77.8 |
| Chặng Sky của TR | 86.7 → 142.3 (**55.6 s**) |
| BR đặt Sky xong (tháp hoàn thành) | 174.7 |

Chu kỳ BR mỗi layer khoảng 33–37 s: pick 10.7 s, vận chuyển 12 s, đặt 4.3 s, quay về và observe khoảng 9 s. BR ngồi chờ Sky từ 110.7 đến 147.

**Kết luận thẳng: ≤120 s không đạt được với BR hiện tại.**
- Giới hạn dưới là `E0_arrival + 3 × BR_cycle` ≈ 42 + 3×34 ≈ 144 s.
- Muốn ≤120 thì chu kỳ BR phải ≤ khoảng 26 s, và Sky phải lên Transfer trước khoảng 94 s.

**Cắt thời gian theo thứ tự ưu tiên:**

1. **Sky-first, TR tự đặt tạm Sky trên sàn Ground gần chân ramp phía bắc.** Đây là mục tiết kiệm lớn nhất, khoảng 18–25 s, và không phải sửa BR.
   - Thứ tự: start → Sky (chỉ cách khoảng 4 m) → đặt tạm → E0 → E1 → nhặt Sky đã đặt (khoảng 10 s thay vì 55 s).
   - Ước tính: E0 lên Transfer khoảng 55 s (chậm hơn 13 s), Sky lên Transfer khoảng 111 s, tháp xong khoảng 150–157 s.
   - Thứ tự trên Transfer vẫn là E0, E1, Sky, nên không dính lỗi C2 (TR thả Earth đè lên Sky).
   - Vì vậy tôi đề xuất phương án này **thay cho** staging BR tại `(TeamX(-2.50), -0.40)`. Phương án BR cũng chỉ về khoảng 152–157 s nhưng cần thêm phase `PICK_STAGED`, cờ thứ tự, và rủi ro C4 về hướng màu của Sky.
   - Điều kiện bắt buộc:
     - (a) **Kiểm tra luật** xem có được đặt Sky xuống Ground Area hay không.
     - (b) Chọn điểm đặt từ SDF: cách tâm ramp `TeamX(-3.5)` ≥ 0.45 m, cách làn đi về phía nam của TR (x≈-4.55) ≥ 0.35 m, nằm ngoài đường đi lúc start của BR, và mặt sàn phẳng.
     - (c) Đặt và nhặt **cùng một yaw** (C4).
     - (d) Lần pick Sky đầu tiên phải có `fresh=1`.
2. **BR (sau khi đóng băng M2):** chạy song song lift/extend/wrist trong lúc vận chuyển và lúc quay về Transfer, đồng thời cắt các khoảng chờ settle. Mục tiêu tiết kiệm 4–6 s mỗi layer, tức khoảng 12–18 s cho cả tháp.
   - Tôi chưa đọc `br_node.cpp`. Brief #11 cần gửi kèm khoảng dòng của phase 4/5/6 để tôi chỉ cụ thể.
3. **Yield 7.5 s ở `tr_node.cpp:163`:** chỉ giảm còn 5.0 s nếu trace của 6 run cho thấy khoảng cách TR–BR luôn ≥ 0.9 m. Lợi khoảng 2.5 s, ưu tiên thấp.
   - Lưu ý: nếu làm Sky-first thì TR đi về hướng nam, xa BR, nên có thể bỏ yield hẳn.

**Path C (thêm Earth lên L1_N): NO-GO cho tới khi số đo cho phép.**
- **Công thức cutoff:** chỉ cho BR rời Transfer với khối dành cho N khi `t_now + p95(N-cycle) + 3 ≤ 176`. N-cycle tính từ lúc bắt đầu pick đến lúc nhả và nâng clear, ước khoảng 40–50 s.
- Kiểm tra guard ở hai điểm: lúc chuyển OBSERVE → PICK và lúc rời Transfer. Nếu quá giờ mà đang cầm khối thì phải có nhánh xử lý, vì khối còn `held_by` lúc 180 s sẽ không được tính.
- Với tháp kết thúc khoảng 140–155 s thì không còn cửa sổ nào. Chỉ GO khi p95 của tháp ≤ khoảng 125 s.
- **Docking N** (theo C3 của Check-in #8):
  - Target `(TeamX(-2.660), +2.660)`.
  - `sy = -1`, tức offset pre_dock đổi dấu theo `sp.y()` để không vượt tường y = 2.985.
  - Red dùng `yaw_dock = TeamYaw(+0.75π)`.
  - Tháp N dừng ở layer 1 (chỉ Earth), không chạy luồng `cur_layer_ == 2 → Sky`.
  - Các offset 0.26/0.32 phải kiểm lại với STL phía bắc trước khi dùng.

**Trình tự:** sửa (1) → chạy 3+3 → đóng băng M2 → kiểm tra luật cho việc đặt Sky xuống sàn → làm Sky-first staging → cắt chu kỳ BR → đo p95 → quyết định Path C theo công thức trên.
