**Kết luận**
- **M2-FIX VERDICT: FIX_REQUIRED.** Cần sửa nhỏ, khoảng 10 dòng, không phải làm lại kiến trúc. Bốn mục F1–F4 bên dưới.
- **M3-PLAN VERDICT: CHANGES_REQUIRED.** Vị trí staging `(TeamX(-2.72), -1.95)` và logic chọn spot N có lỗi về hình học và luồng FSM.

Đây là review chỉ đọc code. Tôi chưa thấy kết quả Red 90 / Blue 33. Nửa bề rộng thân BR ≈ 0.27 m là tôi suy ra từ clamp: `-1.53` so với mép cửa Transfer `-1.80`. Tôi chưa đọc SDF để kiểm.

## (1) Audit bản sửa M2

**F1. `need_sweep <= 0.095` vượt quá khe hở thật của jaw** (`br_node.cpp:594-596`)
- Theo `VerifyBrEarthCentered`, khe giữa hai jaw là `gap = 0.370 - l - r`. Khi mở (-0.042), gap = 0.454. Block Earth 0.35 nên mỗi bên chỉ hở **0.052 m**.
- Nếu lệch |ey| > ~0.05, ngón jaw phía gần đã chạm mặt bên block ngay lúc extend, trước khi sweep kịp chạy. Ca Red 89 (0.067) hỏng ở bước extend, nên sweep không cứu được ca đó.
- **Sửa:** hạ cận trên xuống `<= 0.048`. Với ca `y_clamped && |ey| > 0.048`, ghi log `[BR pick oob]` riêng.
- Gốc của ca này nằm ở TR: block rơi ở y = -1.611, lệch 31 cm so với điểm đích -1.30. Cần điều tra phía TR. BR không thể bù được.

**F2. Bắt đầu nâng trước khi kẹp xong**
- Đường sweep: jaw phải đứng yên tới `act_t = 0.95`, sau đó đi từ -0.042 lên 0.092 với tốc độ 0.15/s, tới khoảng **1.84 s**. Nhưng lệnh nâng bắt đầu ở 1.50 s (`:624`), lúc jaw phải mới chỉ khoảng 0.04.
- Sky: nếu extend chậm hơn 0.55 s thì quá trình siết (0.92 s) cũng kéo dài quá mốc 1.50.
- **Sửa:** chỉ bắt đầu nâng khi `act_t > max(1.50, t_jaw_cmd_reached_stroke + 0.10)`.

**F3. Nới `width <= 0.52` không giúp gì cho khối xoay**
- Bộ lọc chỉ lấy điểm trong dải sâu 4 cm phía trước (`x0 + 0.04`). Khi khối xoay θ, độ rộng đo được ≈ `0.04/tanθ + 0.04·tanθ`. Một khối Earth đơn không bao giờ cho ra quá khoảng 0.37 m. Con số "đường chéo 0.495" không áp dụng ở đây.
- Mức 0.52 kết hợp cửa sổ Y ±0.40 chỉ làm tăng khả năng gộp nhầm block bên cạnh hoặc thân TR.
- **Sửa:** quay lại `<= 0.40`, giữ nguyên cửa sổ Y 0.40. Đồng thời chặn `|delta|` ≤ 0.20 trước dòng `dock.x += delta.x()` (`:533`), vì cổng 0.40 cộng EMA có thể kéo dock đi xa ~0.4 m.

**F4. Ngữ nghĩa clamp bị đổi ngược so với khuyến nghị check-in 7** (`:534`)
- `clamp(live.y)` clamp trong khung SLAM đã trôi. Với drift Y 10–13 cm như Blue 30, dock = -1.53 theo SLAM có thể thực tế là -1.66. Khi đó mép nam BR ở khoảng -1.93, đè lên `l1_barrier_side_s` (mép cửa -1.80).
- **Sửa:** `dock.y = clamp(det.y, -1.53, -1.07) + delta.y()`, và `y_clamped = guard_sweep || det.y ∉ [-1.53, -1.07]`. Ca Red 89 vẫn bỏ qua redock Y đúng như ý định.

**Đối xứng Red/Blue: đạt.**
- Live/sweep/redock đều tính trong base frame.
- `dock.x` dùng dấu theo team, yaw dùng `TeamYaw`.
- Clamp Y giống nhau cho hai đội (Transfer ở y = -1.3 với cả hai).
- Có một lệch nhỏ đối xứng cả hai đội: `half_off` vision dùng 0.165 còn live dùng 0.175, gây bias X khoảng 1 cm. Nên thống nhất một giá trị.

**Sky stroke 0.125 và wrist:**
- Sky 0.20 chạm jaw ở pos 0.085. Ngưỡng mất vật là `avg > 0.112`, chỉ cách stroke 0.125 khoảng 0.013. Nếu jaw rỗng mà PID không đạt tới 0.125 thì có thể báo nhầm là vẫn đang giữ. Nên log `lj/rj` khi rỗng trong ma trận để xác nhận.
- Roll -90° (khoảng 1.57 s, cộng 6 tick, rồi verify lại) hợp lý.

**Gate cho ma trận M2:** phải có ít nhất 1 run với drift ≥ 8 cm vẫn đạt `ok=1` ngay lần đầu, và ít nhất 1 lần pick Sky có `fresh=1`.

## (2) Pre-check M3 Path C

**C1. Staging Sky ở `(-2.72, -1.95)` va chạm hành lang của Transfer**
- Khi BR dock ở clamp -1.53, mép nam thân xe ở -1.80. Sky chiếm y ∈ [-2.05, -1.85], tức chỉ hở **5 cm**.
- Lúc lùi ra (`:679`, tới |x| = 2.24), BR quét qua đúng dải x ∈ [-2.82, -2.62] của khối Sky.
- Khi BR xoay realign, góc thân có bán kính ~0.40, chạm tới y ≈ -1.93.
- Sky đỉnh cao 0.80 m, thấp hơn mặt quét LiDAR 0.85 m, nên LiDAR và costmap không thấy nó. Với drift đã ghi nhận 8–16 cm, gần như chắc chắn sẽ va.
- **Đề xuất:** đặt ở khoảng `(TeamX(-2.50), -0.40)`, phía bắc cửa Transfer. Chỗ này cách hành lang lùi ≥ 25 cm, cách barrier tây ~33 cm, và nằm ngoài vùng `|x+3.5| < 0.65` của bộ phát hiện "TR ở miệng Transfer". Đặt và nhặt cùng yaw `TeamYaw(π)` (xem C4). Vị trí này cần kiểm lại với SDF trước khi dùng.

**C2. FSM hiện tại không pick được Sky staging và không xử lý đúng thứ tự Sky-first**
- `OBSERVE_TRANSFER` chỉ nhận vật có `|x - TeamX(-3.5)| < 0.45` và y ∈ (-1.78, -0.90). `PICK_TRANSFER_BLOCK` clamp Y vào [-1.53, -1.07]. Nếu dùng lại nguyên si, guard sẽ trip rồi chuyển sang DONE. Cần thêm một phase `PICK_STAGED` riêng.
- `want`/`cur_carry_` chọn theo `cur_layer_ < 2` nên ra Earth (`:437`). Ở layer 0, BR sẽ bỏ qua Sky. Trong khi đó mọi job của TR đều thả ở cùng điểm `(TeamX(-3.50), -1.30)` (`tr_node.cpp:17-22`). Kết quả là TR thả Earth đè lên chính khối Sky.
- **Sửa:** thêm cờ trạng thái pick-order rõ ràng (`stage_sky_pending_`), và TR phải chờ Transfer trống trước khi thả.

**C3. Spot N sinh pre_dock nằm ngoài L1**
- Ở `:727-732`, `is_excl` chỉ kiểm tra x, nên L1_N cũng được coi là exclusive. Khi đó `pre_dock.y = 2.66 + 0.764 = 3.42`, vượt tường y = 2.985.
- **Sửa:** đổi dấu offset theo `sp.y()` (sy = -1), và dùng `yaw_dock = TeamYaw(+0.75π)` cho Red.
- Target nên là `(TeamX(-2.660), +2.660)`. Phần bù kerb +6 cm cần kiểm lại với STL ở phía bắc.
- Dock tại khoảng `(-2.15, 2.15)` thì thân xe lấn vào `L1RetryZone`. Không va chạm vật lý, nhưng nên ghi chú lại.
- Ngoài ra, `spot_targets_[towers_done_]` và luồng `cur_layer_ == 2 → Sky` cần dừng ở layer 1 cho tháp N nếu tháp này chỉ xây Earth.

**C4. Hướng màu của Sky**
- Khi đặt Sky xuống sàn rồi nhặt lại từ một yaw khác (ví dụ quay mặt về nam), trục chia đỏ/xanh của khối xoay 90° so với jaw. Sau khi roll -90°, mặt trên có thể bị đánh giá là SPLIT.
- Nhặt lại phải dùng đúng yaw lúc đặt, hoặc lệch 180° kèm đổi dấu roll.

**C5. Timing**
- Một chu kỳ N gồm: Transfer → N khoảng 3.3 m mỗi chiều, chừng 8–10 s mỗi chiều. Pick 8 s (cộng 2 lần redock, mỗi lần ~4 s), place 8–10 s, cộng backup. p95 ước tính khoảng 40–50 s.
- Vì vậy thời điểm commit cuối rơi vào khoảng 123–133 s, không phải "gần 176".
- Công thức guard nên là `t_commit ≤ 176 − p95(N-cycle đo thực, từ pick-start tới khi nhả và nâng clear) − T_reserve(Mustika nếu còn trong plan) − 3`.
- Cần kiểm guard ở hai điểm: lúc chuyển OBSERVE → PICK, và lúc rời Transfer. Nếu quá giờ mà đang cầm block thì phải có nhánh xử lý, vì block còn `held_by` lúc 180 s sẽ không được tính.

**C6. TR đi Sky trước**
- Đường đi: start → Sky khoảng 4 m, rồi Sky → chân ramp phía bắc khoảng 8.2 m. Nên block đầu tiên tới muộn hơn vài giây so với hiện tại, nhưng Earth1 tới trễ khoảng 1 chu kỳ TR (~25–35 s).
- Phương án chỉ có lợi nếu việc staging Sky của BR (~15–20 s) lấp được khoảng chờ đó. Cần đo bằng log, không nên giả định.
- Cả hai TR cùng vào vùng Sky chung trong khoảng 10–20 s đầu. Divider có khe hở đúng ở y ∈ [-4.85, -3.65], nên cần cơ chế nhường hoặc dừng khi thấy robot đối phương. Đặc biệt quan trọng nếu Red và Blue chạy chung một sim.
- Đường pick Sky đầu tiên chỉ dùng vision (LiDAR bị che ở jaw 0.015). Vì vậy kết quả M2 phải có ít nhất một lần pick Sky với `fresh=1` trước khi phụ thuộc vào nó.

**Thứ tự đề xuất:** sửa F1–F4, build, chạy ma trận M2 3+3 rồi freeze. Sau đó làm M3 theo C1–C6. Ưu tiên C2 và C3 vì đó là lỗi logic chắc chắn.
