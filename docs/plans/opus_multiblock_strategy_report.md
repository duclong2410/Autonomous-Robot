# Phân tích multi-block cho Robocon 2027 V1.1 (chỉ đọc, chưa sửa file nào)

## Kết luận ngắn

Tôi đề xuất **phương án B-S2**:
- **TR** mang một chồng 2 Earth, nhưng **không** mang 3 khối.
- **BR** mang chồng đó và đặt nguyên chồng xuống spot, tức là đặt 2 tầng trong một lần.
- **Thứ tự giao:** Chồng 1 đến `L1_RED_S`, chồng 2 đến `L1_RED_N`, sau đó Sky đến `L1_RED_S`.
- **Điểm dự kiến:** p50 khoảng **125 điểm**, so với 85 hiện nay. Mức sàn khi hỏng một bước là 85–90.

Hai phương án còn lại bị loại vì lịch thời gian không khả thi:
- **Mang 3 khối:** làm BR ngồi chờ, nên điểm thực tế **giảm** còn khoảng 95.
- **Mustika (420 điểm):** không thể trong 180 s, vì Mandate (2 tháp hoàn chỉnh) phải đạt trước khoảng 120 s.

**Một giới hạn quan trọng:** trong repo không có văn bản rulebook (không có PDF hay trích dẫn), nên các điều 3.4.3, 3.4.4 và 4.4.2 tôi chỉ đối chiếu được với cách judge cài đặt (`rules_v1_1.yaml:13-16`, `judge_engine.cpp:168-184`). Judge ghi giới hạn mang khối là "Rule 6.4", khác số điều trong brief. Có 5 câu hỏi luật ở mục 6 cần chủ dự án xác minh với văn bản gốc trước khi làm.

---

## 1. TR gắp và mang chồng 2 Earth

**Kiểm tra hình học (khả thi, không cần sửa SDF ở bước thử):**
- **Cách gắp:** kẹp **khối dưới**. Tâm jaw ở z=0.175, tương ứng `lj = 0.175 − 0.13 = 0.045`. Khối trên nằm tự do trên khối dưới.
- **Khe giữa các cột Storage:** khe X rộng 0.06 m, lưỡi jaw dày 0.014 m.
  - Mặt khối bên cạnh ở ±0.235. Mặt ngoài lưỡi phải ≤ 0.225, nên jaw chỉ mở tối đa `q = −0.026` (khe hở trong 0.422 m, dư 3.6 cm mỗi bên).
  - Ở `q = −0.045` thì lưỡi **chạm cột bên cạnh** (0.244 > 0.235).
  - Lưỡi chỉ nằm ở tầng khối dưới (z 0.105–0.245), nên không chạm khối trên của cột bên cạnh.
- **Chiều cao khi mang** (khuyến nghị `lj_carry = 0.20`):
  - Đáy chồng cách sàn 0.155 m, đỉnh chồng ở 0.855 m, thấp hơn giới hạn 1.20 m kể cả khi khối bị tính vào kích thước robot.
  - Chiều dài robot tính cả khối là 0.92 m, dưới giới hạn 1.40 m.
- **Chân ramp (chỗ lõm):** mép trước khối nằm trước điểm tiếp xúc bánh 0.525 m. Ở đó mặt ramp đã cao `0.525 × tan9.73° = 0.090 m`, nên đáy khối phải cách sàn **≥ 0.11 m**. Mức 0.155 đạt, với dư 4.5 cm.
- **Crest (chỗ lồi):** khe hở tăng lên, không có rủi ro va chạm.
- **Đặt trên Transfer:** đỗ sâu ở `y ≤ −1.04` theo Check-in #10, nên chồng nằm ở y ≈ −1.52. Prism của judge yêu cầu tâm ≥ −1.635, dư 11.5 cm.
- **Không cần tách 2 khối trên Transfer.** BR hoặc lấy cả chồng, hoặc lấy khối trên rồi khối dưới. Gắp khối trên cần `lj = 0.395`, giống cách TR đang gắp ở Storage.

**CG và độ ổn định** (tính từ khối lượng các link trong SDF; trục lật phía trước là trục bánh x=0.12; caster trước cao hơn sàn 35 mm nên chỉ chạm khi robot chúi khoảng 19°):

| Cấu hình | m (kg) | x_cg | z_cg | Gia tốc phanh bắt đầu chúi mũi |
|---|---|---|---|---|
| Baseline: 1 Earth, lj=0.52 | 24.95 | 0.067 | 0.232 | 2.24 m/s² |
| **Chồng, lj=0.20 (khuyến nghị)** | 25.55 | 0.077 | **0.177** | **2.38 m/s²** |
| Chồng, lj=0.52 (mang cao) | 25.55 | 0.077 | 0.250 | **1.69 m/s²**, dưới mức `max_linear_acceleration = 2.0` |

Từ bảng này:
- **Chồng phải được mang thấp.** Mang cao là không an toàn.
- **Phần mềm giới hạn giảm tốc ≤ 1.0 m/s²** khi đang mang chồng, để có hệ số an toàn khoảng 2.4.

**Bám đường trên ramp:**
- Lực cần: `25.55 × 9.81 × sin9.73° = 42 N`, cộng 13 N khi tăng tốc 0.5 m/s².
- Lực bám có được: tải lên bánh 194 N × μ 1.6 = 310 N, tức **dư 5.6 lần**.
- Robot không thể lật về phía sau: CG khi lên dốc ở x_eff = +0.047, trong khi caster sau ở −0.22.

**Khối trên có trượt hoặc đổ không:**
- Hệ số ma sát Earth với Earth là 10.1, nên khối chỉ trượt khi gia tốc khoảng 99 m/s².
- Khối lập phương chồng lên nhau chỉ đổ ở góc nghiêng 45°, tương đương gia tốc ngang 9.81 m/s².
- Trường hợp xấu nhất là dốc 9.73° cộng gia tốc 2 m/s², tương đương nghiêng 21°, **dư khoảng 4 lần**.
- Lực kẹp: cần μN ≥ 1.2 × 9.81 × 1.2 / 16 ≈ 0.9 N trong khi jaw cho tới 300 N. Mô-men xoắn quanh pháp tuyến jaw là 0.42 N·m so với khả năng khoảng 8 N·m. Vì vậy **không cần đổi `kp/kd/mu` của jaw**.
- Với ODE ở dt=0.01: contact của jaw có ζ ≈ 1.6 (cản quá mức). Chồng sinh sẵn trong Storage vẫn đứng vững, chứng tỏ tiếp xúc box-box ổn định.

**Các kiểu hỏng cần chú ý:**
1. **Camera TR bị che hoàn toàn.** Camera gắn trên `lift_link` ở z = lj+0.44, luôn nằm giữa chiều cao của khối trên (lj+0.305 đến lj+0.655) và cách mặt sau khối 0.155 m. **Cần kiểm tra các phase mang/crest của `tr_node` không dùng camera.**
2. **LiDAR phía trước bị che ±31°.** Hiện đã có mask nên rủi ro thấp, nhưng phải xác minh.
3. **Lưỡi jaw quẹt khối trên khi RAISE trước RETRACT.** Ở chế độ chồng nên làm RETRACT ngang trước rồi mới RAISE. Cờ này chỉ áp cho chế độ chồng; **không chạm** chuỗi M2 đã đóng băng.
4. **Va dọc ở chân ramp.** Vào ramp với tốc độ ≤ 0.35 m/s thì gia tốc dọc tại khối khoảng 2.4 m/s², nhỏ hơn g nên khối không nảy.

## 2. BR nhận và mang 2 Earth

- **Khay đặt 2 khối cạnh nhau: loại.** Khay rộng hơn 0.70 m nên vượt hộp khởi động, và cũng không tạo được tháp.
- **Chồng dọc, đặt cả chồng trong một lần hạ: chọn.** Kẹp khối dưới ở `lj = 0.045` (sàn L1) và mang ở khoảng `lj ≈ 0.095`.
  - `carry_ext ≥ 0.165`, để mặt sau khối (jaw_x − 0.175) ở phía trước mũi chassis tại 0.30. Khối có va chạm với chassis.
  - CG: m = 32.0 kg, x_cg = 0.075, z_cg = 0.155. Robot bắt đầu chúi khi phanh ở 2.88 m/s². Khuyến nghị gia tốc dài ≤ 1.0 m/s² và gia tốc quay ≤ 1.5 rad/s².
  - Bán kính quét khi quay tại chỗ là 0.70 m, tức đường kính 1.40 m so với lối đi 1.47 m. Giống baseline, nên quay ở các góc rộng.
- **Phía judge:**
  - Khối dưới có `z_rel = 0.175` nên thành `earth1`, khối trên có 0.525 nên thành `earth2`.
  - Nếu cả hai được xét trong cùng một frame và thứ tự sai, `earth2` sẽ được ghi nhận ở frame kế tiếp (`judge_engine.cpp:315-325`).
  - **Lợi ích lớn:** loại bỏ hoàn toàn thao tác đặt `earth2` lên `earth1`, vốn là nguồn của các lỗi 6.6.1 trước đây (Red 68, Blue 25/26).
- **Thời gian:** chu kỳ mang chồng khoảng **40 s** (pick 12, vận chuyển 13, đặt 6, quay về 9), so với 2 × 34 = 68 s. **Tiết kiệm khoảng 28 s mỗi tháp.**

## 3. TR mang 3 khối

| Cách chia | Trả lời |
|---|---|
| Chồng 2 Earth + 1 Sky | Cần thêm một cradle Sky (khoảng +1 kg). Sky phải chuyển từ jaw sang cradle rồi lấy lại, tốn khoảng 15–20 s. Transfer không đủ chỗ đặt Sky cạnh chồng nếu không đỗ lại (TR không có bậc tự do ngang). Phải đặt Sky **lên đỉnh chồng** (đỉnh ở z 1.50; BR gắp ở `lj = 0.67`). |
| 3 Sky | Vô dụng, vì không thể xây quá 2 tháp. |
| 3 Earth (chồng 3 tầng) | Đỉnh ở khoảng 1.17 m, chỉ cách giới hạn 1.20 m 3 cm, và BR chỉ mang được 2. Loại. |

**Lịch thời gian (lý do quyết định):**
- Chuyến đầu Sky + chồng đi theo đường start → Sky → Storage → Transfer, khoảng 22 m. Khối tới Transfer ở khoảng **70 s**, thay vì 45 s.
- BR ngồi chờ thêm 25 s.
- Kết quả: tháp A hoàn chỉnh khoảng 137 s, chồng thứ hai tới N phải xong khoảng 192 s, tức trễ.
- **Khoảng 95 điểm, kém hơn B-S2 (125).** BR mới là nút cổ chai, nên tiết kiệm thời gian của TR không quy ra điểm được. → **NO-GO.**

## 4. Đặc tả cơ cấu (đề xuất, chưa thực hiện)

| | TR | BR |
|---|---|---|
| **Giai đoạn 0 (thử)** | **Không đổi SDF.** Jaw 0.14 m kẹp khối dưới. | Không đổi SDF. |
| **Chỉ khi cổng G2 trượt** | Lưỡi jaw cao **0.60 m, chỉ kéo dài lên trên** (từ jaw_c − 0.07 đến jaw_c + 0.53), 0.16 × 0.014 m, khoảng 1.0 kg mỗi lưỡi. | — |
| Kích thước khi xếp gọn | Chiều cao 0.66 (lưỡi), dài 0.65, rộng 0.50, đều ≤ 0.70 ✓ | Giữ nguyên 0.60 × 0.52 × 0.65 ✓ |
| Kích thước khi hoạt động | Cao ≤ 0.86 m ✓ | Đỉnh chồng 0.75 m so với L1 ✓ |
| Khối lượng | 24.0 → 24.8 kg | 30.0 kg |
| Tổng | **54.8 kg ≤ 60** ✓ | |
| Gain jaw ở dt=0.01 | ω·dt = 0.35 với lưỡi 1.0 kg (an toàn) | Giữ nguyên |
| Phần mềm | `lj_carry = 0.20`, giảm tốc ≤ 1.0, vào ramp ≤ 0.35 m/s, RETRACT trước RAISE | `carry_ext = 0.18`, gia tốc ≤ 1.0 / 1.5, RETRACT ngang khi đặt |

## 5. So sánh định lượng trong 180 s

Lịch tính từ Red 92 (TR mỗi chuyến Earth 35.8 s, chặng Sky 55.6 s, yield 7.5 s), cộng các ước lượng chênh lệch ở trên.

**B-S2:**
- **TR:** Chồng 1 tới Transfer khoảng 45 s, Chồng 2 khoảng 83 s, Sky khoảng 141 s.
- **BR:**
  - Chồng 1 đến S: 45 → 85 s.
  - Chồng 2 đến N: 85 → 133 s (đi xa hơn khoảng 4 m, nên khoảng 48 s).
  - Sky đến S: 141 → 175 s, tháp hoàn chỉnh khoảng 168 s.

| | A: baseline + cắt chu kỳ | B-lite: TR chồng, BR từng khối | **B-S2: TR chồng + BR chồng** | C: 3 khối + Shared + Mustika |
|---|---|---|---|---|
| p50 | 85 | 95 | **125** | khoảng 95 (BR chờ) |
| Trần lý thuyết | 95 | 105 | 135 (nếu BR −5 s/chu kỳ, thêm chồng 3 lên Transfer) | 170 khi cả TR và BR nhanh hơn khoảng 30%; **420 không thể** |
| Mức sàn khi hỏng | 45 | 85 | 85–90 | ≤ 85 |
| Độ tin cậy | Cao (đang 4/4) | Cao | Trung bình | Thấp |
| Đổi SDF | Không | Không | Không, lưỡi cao là tùy chọn | Cradle Sky, leo L2, giao Mustika |
| Đổi code | Nhỏ | Chế độ pick/carry/place cho TR | + chế độ chồng của BR, docking N | Rất lớn |

**Tại sao Mustika không thể:**
- Cần Mandate trước khoảng 120 s, vì chuỗi Mustika mất khoảng 55 s: TR gắp → Transfer → giao cho BR mà không chạm sàn (6.2) → BR leo L2 (`central_pillar_top_z = 1.70` chỉ với tới được từ L2) → enshrine.
- Mandate cần 6 lần đặt khối (ít nhất 3–4 chuyến BR), tức khoảng 25 s mỗi chuyến kể từ lúc khối đầu tới ở 45 s, so với 34–40 s đo được.
- TR phải giao 2 Sky, mỗi chặng Sky mất 55.6 s, nên không thể xong trước khoảng 141 s.

**Tháp B đặt ở `L1_RED_N`, không đặt ở Shared:**
- `CompletingTeam()` lấy theo màu Sky (`judge_engine.hpp:77-80`), và judge không kiểm tra đội khi đặt Sky.
- Nếu đặt 2 Earth ở Shared, đối thủ chỉ cần đặt Sky của họ lên là có +40 điểm và một tháp Shared hoàn chỉnh cho Mandate của họ.

## 6. Tính hợp lệ theo luật và judge

**Đã xác nhận với judge:**
- Giới hạn mang TR ≤ 3, BR ≤ 2, khi mang Mustika thì 0.
- Transfer +5 điểm mỗi khối (theo set, nên không mất khi khối bị đụng lúc 180 s).
- Prism z ≥ 0.58 vẫn chấp nhận khối trên của chồng (z 1.125).
- Rule 3.4.5 đạt vì TR ở z ≈ 0.72 trên Transfer.

**Các bẫy của judge do phát hiện "held" theo khoảng cách** (`robocon_judge_node.cpp:149`: `d_xy < 0.52` và z > sàn + nửa cạnh + 0.03):

| # | Bẫy | Hệ quả | Cách tránh trong thiết kế |
|---|---|---|---|
| J1 | Khối trên của chồng (trên Transfer, trên spot, trong Storage) bị tính là "held" bởi robot trong vòng 0.52 m | Tính vào giới hạn mang 6.4 | **Không bao giờ để 2 chồng trên Transfer** khi BR đang mang chồng gần đó (2+1 > 2 → forced retry, và khối bị hủy tùy thứ tự object) |
| J2 | Tại 180 s, BR còn trong vòng 0.52 m của tháp | `earth2`/Sky bị coi là bị đụng → **0 điểm** (`judge_engine.cpp:592-594`) | Guard ở t ≥ 177: BR cách mọi tâm tháp ≥ 0.60 m |
| J3 | TR mang Sky + chồng tới gần Storage | Cột bên cạnh cách 0.624 m (dư 0.10); lệch ngang > 0.19 m sẽ thành 4 khối > 3 | Đây là thêm một lý do để loại phương án mang 3 khối |
| J4 | TR tới trong vòng 0.52 m của Mustika trên trụ trước khi có Mandate | 4.5.1: forced retry và Mustika bị hủy | Áp dụng nếu sau này làm Mustika |
| J5 | Đặt Sky tạm xuống Ground ngoài Ground Shared | 6.3 (`judge_engine.cpp:293-304`) | **Hủy đề xuất Sky-first đặt tạm trong Check-in #10** |

**Câu hỏi luật chủ dự án phải xác minh (cổng G0, chặn mọi việc khác):**
1. Khối nằm trên khối đang kẹp nhưng không bị kẹp có được tính là "đang mang" hợp lệ không?
2. TR có được đặt 2 Earth chồng lên nhau trên Transfer không?
3. BR có được đặt một chồng 2 Earth dựng sẵn trong một lần không (thứ tự tầng)?
4. Khối đang mang có tính vào giới hạn 1.40 × 1.00 × 1.20 không? (Theo số ở trên thì đạt cả hai cách hiểu.)
5. Đội nào sở hữu tháp ở spot Shared, và đối thủ có được đặt Sky lên Earth của mình không?

## Đề xuất phê duyệt: B-S2, triển khai theo các cổng

| Cổng | Nội dung | GO khi |
|---|---|---|
| **G0** | Đọc luật cho 5 câu hỏi ở trên | Câu 1–3 đều hợp lệ (nếu câu 3 không hợp lệ thì chuyển sang B-lite) |
| **G1** | Đóng băng M2 theo Check-in #10 | 6/6 run đạt 85, `fail = fr = vr = 0` |
| **G2** | Thử TR mang chồng với jaw hiện tại, 10 lần Storage → Transfer | Khối trên lệch so với khối dưới ≤ 10 mm, yaw ≤ 0.05; 0 sự kiện 5.1.4/6.4; p95 chuyến ≤ 40 s; tâm chồng trong y ∈ [−1.60, −1.45], \|x + 3.50\| ≤ 0.05. **Nếu lệch > 10 mm** thì dùng lưỡi 0.60 m rồi chạy lại |
| **G3** | Thử BR mang chồng, 10 lần Transfer → S | `earth1` và `earth2` ghi nhận trong cùng chu kỳ; 0 lỗi 6.6.1; p95 ≤ 42 s; sau RETRACT BR cách tâm spot ≥ 0.60 m |
| **G4** | Tích hợp B-S2, 6 run (3 Đỏ + 3 Xanh) | ≥ 4/6 đạt 125, **6/6 ≥ 85**, 0 forced retry, Sky của A đặt trước 176 s; có guard cutoff cho tháp N (`t + p95 + 3 ≤ 176`) và guard J2 |
| **NO-GO cố định** | Mang 3 khối, Mustika, tháp ở Shared | Chỉ xem lại nếu chu kỳ BR ≤ 25 s và chặng Sky ≤ 35 s |

Việc cắt chu kỳ BR (chạy song song lift/extend/wrist, giảm thời gian chờ settle) độc lập với B-S2. Nếu tiết kiệm được khoảng 5 s mỗi chu kỳ, B-S2 có thêm khoảng 15 s dư, đủ để đưa thêm một chồng thứ ba lên Transfer (+10 điểm).
