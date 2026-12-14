# KẾ HOẠCH MIGRATION SÂN CHÍNH THỨC & LỘ TRÌNH VÔ ĐỊCH ABU ROBOCON 2027 (ME4512)

> **Tác giả lập kế hoạch**: Antigravity Orchestrator **Neon High** — thực hiện theo **Case C (Codex Quota Fallback)** khi **GPT-6.3 Astra High** gặp `usageLimitReached` (`reset` dự kiến lúc `2026-12-14 19:40:57 GMT+7`, Task `task_b9422b7ce4c3` / Dispatch `ctx_e5bea674fa07`).
> **Trạng thái thẩm định**: **`ASTRA REVIEW PENDING`** — Kế hoạch phản ánh trung thực kết quả audit trực tiếp của Neon High; **không** giả danh kết quả của Astra High. Khi Codex hồi quota, toàn bộ tài liệu này sẽ được chuyển cho Astra High phản biện độc lập theo đúng workflow.
> **Trạng thái thực thi**: **`PLAN ONLY`** — Chưa chỉnh sửa product code, chưa migrate sân, chưa xóa file, chưa thay đổi 7 file Stage A đang giữ nguyên trong working tree.

---

## 1. Phân tích yêu cầu mới & mục tiêu vô địch

### 1.1. Bối cảnh và yêu cầu đã được giảng viên xác nhận
- **Môn học**: ME4512 Autonomous Mobile Robot — thi đấu hoàn toàn trên mô phỏng Gazebo, thời lượng **180 giây/trận**, áp dụng **luật ABU Robocon 2027 chính thức**.
- **Sân thi đấu bắt buộc**: Sử dụng trực tiếp sân Robocon 2027 trên GitHub của giảng viên ([`robocon2027_competition_ws`](https://github.com/shinichiba/robocon2027_competition_ws)), đối chiếu tài nguyên liên quan ở [`robocon2027_simulator_ws`](https://github.com/shinichiba/robocon2027_simulator_ws). **Không** tự dựng sân khác tương tự và **không** sửa hình học, collision hay vật lý sân chuẩn của giảng viên.
- **Đội hình & Tự chủ thiết kế**: Mỗi đội 2 robot **TR** và **BR** do nhóm **tự thiết kế** và tự xây dựng thuật toán/chiến thuật (không bắt buộc dùng robot mẫu hoặc thuật toán mẫu của giảng viên).
- **Kiến trúc thi đấu qua mạng vừa được giảng viên xác nhận**:
  > *"Đang làm tutorials nhé. Code máy cá nhân rồi kết nối mô phỏng."*
  - Sân mô phỏng chung (**Simulation Server**) chạy trên **máy tính của giảng viên**, chứa tối đa 4 robot của 2 đội (RED & BLUE).
  - Toàn bộ chương trình Vision, SLAM, Navigation, Path Planning, điều khiển TR/BR và chiến thuật (**Robot Controller Client**) chạy trên **máy tính cá nhân của từng nhóm** và kết nối tới môi trường mô phỏng chung theo giao thức giảng viên sẽ công bố trong tutorial.
- **Mục tiêu tối thượng**: Giành **chức vô địch** toàn lớp (cần độ ổn định, xác suất thắng thực tế trong đối kháng 4 robot và hiệu suất điểm/180s vượt trội, chứ không chạy đua điểm ảo một lần).

### 1.2. Hiện trạng workspace trước khi chuyển giao (đã xác minh bằng `git status -sb`)
- **Repository / Branch**: `duclong2410/Autonomous-Robot` / nhánh `robot-development` tại commit `daec75e` (`Migrate to ROS 2 Lyrical + Gazebo Jetty and pass 3/3 clean M4 baseline (Sol R2 PASS)`).
- **Kiểm thử hiện có**: `35/35` test C++ (`colcon test`) và `4/4` test Python (`pytest tests/`) **PASS** trên bản code cục bộ hiện tại.
- **7 file Stage A (M4.5) chưa commit được bảo toàn nguyên vẹn**:
  `README.md`, `src/robocon_vision/src/vision_pipeline.cpp`, `src/robocon_slam/include/robocon_slam/slam_engine.hpp`, `src/robocon_slam/src/slam_engine.cpp`, `src/robocon_slam/test/test_robocon_slam.cpp`, `src/robocon_mission/src/tr_node.cpp`, `src/robocon_mission/src/br_node.cpp`.
- **Giới hạn ý nghĩa điểm cũ**: Các kết quả `45–85 điểm` và `M4 Sol R2 PASS` trước đây chỉ phản ánh hiệu năng trên **sân tự dựng + `robocon_sim_sensors` + `max_step_size=0.002s`**, **không** phải bằng chứng nghiệm thu trên sân giảng viên và môi trường cảm biến thật qua mạng.

---

## 2. Kết quả audit thực tế hai repository giảng viên (`competition_ws` vs `simulator_ws`)

Đã clone chỉ đọc tại `/tmp/instructor_audit/` và kiểm tra trực tiếp commit, SDF, Launch, Python nodes và đo mesh STL/GLB:

### 2.1. Phiên bản và kiểm chứng nạp sân trong Gazebo Jetty
- `robocon2027_competition_ws`: HEAD **`39a576d`** (`2026-12-08 11:31:59 +0700` — *"Sua them khoi earth dat dung vi tri"*).
- `robocon2027_simulator_ws` (HW4): HEAD **`ecc5e35`** (`2026-10-28 22:35:01 +0700` — *"The cam bien chay lidar"*).
- **Smoke test Gazebo Jetty thực tế**: Chạy `GZ_SIM_RESOURCE_PATH=... gz sim -s -r --iterations 2 -v 3 .../worlds/robocon2027_arena.sdf` thoát mã `0` sạch sẽ, nạp thành công `robocon2027_field`, `ogre2`, `gz-sim-sensors-system` và vật lý `ode` không báo lỗi mesh.

### 2.2. Giải mã chuỗi biến đổi `-90°` trên `field_collision` và hình học STL/GLB
Kiểm tra bằng script Python trực tiếp trên file nhị phân `Robocon2027.glb`, `Robocon2027.stl`, `model.sdf` và `robocon2027_arena.sdf` cho thấy:
1. `Robocon2027.glb` được xuất theo quy ước **Y-up** (`[-5.525..5.525, 0..0.9, -5.525..5.525]` trong không gian GLTF thô).
2. Trong `worlds/robocon2027_arena.sdf`, model `robocon2027_field` được `<include>` với pose **`0 0 0 1.57079632679 0 0`** (`+90°` quanh trục X), đưa `<visual>` từ Y-up sang **Z-up**.
3. Trong `models/robocon2027_field/model.sdf`, `<collision name="field_collision">` dùng `Robocon2027.stl` (`1434` tam giác) với pose nội bộ **`0 0 0 -1.570796325 0 0`** (`-90°` quanh trục X).
4. **Kết quả tổng hợp biến đổi (`world ← link ← collision`)**: $+90^\circ + (-90^\circ) = 0^\circ$ (Ma trận đơn vị!). Đo trực tiếp các đỉnh trong `Robocon2027.stl` chứng minh file STL **vốn đã nằm ở hệ Z-up** (`x=[-5.525..5.525]`, `y=[-5.525..5.525]`, `z=[0.0..1.7]`). Vì vậy phép xoay `-90°` trong `model.sdf` dùng để **khử** phép xoay `+90°` từ `<include>` trên cấp world — kết quả cuối cùng trong Gazebo là **visual GLB và collision STL trùng khớp theo hệ Z-up** (sai số góc còn lại `< 1.8e-9 rad`).
5. **Kết luận so sánh `simulator_ws`**: Trong `robocon2027_simulator_ws/src/builder_robot_sim/models/robocon2027_field/model.sdf`, `<collision>` chỉ là một `<box> 11.05 11.05 0.10 </box>` phẳng ở mặt đất (không có hình học bậc/dốc L1/L2). **Loại bỏ hoàn toàn** `simulator_ws` khỏi cấu hình sân; **chỉ dùng `robocon2027_competition_ws`**.

### 2.3. Bảng đối chiếu hình học sân `competition_ws` vs Luật ABU Robocon 2027 V1.1 vs Sân cũ

| Thành phần sân | Đo thực tế từ `Robocon2027.stl` (`competition_ws`) | Sân cũ (`field_v1_1.yaml`) & Luật V1.1 | Đánh giá ảnh hưởng |
|---|---|---|---|
| **Khung bao & Ground** | `x ∈ [-5.525, 5.525]`, `y ∈ [-5.525, 5.525]`, bờ tường trên `z = 0.100`, mặt sàn `z = 0.000` (cộng `ground_collision` dày `0.10m`) | Lòng sân `11.0 × 11.0 m` (`[-5.5, 5.5]`), `ground_z = 0.0` | **Khớp hệ trục**: `-X` là Red, `+X` là Blue, `+Y` là Bắc (Mustika), `-Y` là Nam (Sky). |
| **Hai đường dốc lên L1** | `slope` chính xác ở `x ∈ [-4.0, -3.0]` và `[3.0, 4.0]`, `y ∈ [-0.8, 2.7]`, `z: 0.0 → 0.600 m` | Đúng hệt tọa độ `RampArea` (`y: 2.70 → -0.80`, rộng `1.0m`) | **Khớp 100%** với `FieldSpec::V1_1()`! |
| **Tầng L1 & Transfer** | Mặt L1 `z = 0.600 m` (`x ∈ [-3.995, 3.995]`, `y ∈ [-2.959, 2.957]`), gờ chắn `z = 0.650 m` (`x,y ∈ [-2.996, 2.996]`) | `L1 = [-3.0, 3.0]`, gờ `0.05m` (`z=0.65`), Transfer `±[3..4]×[-1.8..-0.8]` | **Khớp 100%**. Lưu ý cần kiểm tra thực tế độ trượt của bánh trên collision STL (1434 tam giác, không có tường tách riêng ngoài `z=0.65`). |
| **Cầu thang nam L1 (Stairs)** | 3 bậc rõ ràng: `z=0.150` (`y=-2.696..-2.395`), `z=0.300` (`-2.395..-2.095`), `z=0.450` (`-2.095..-1.795`), rộng `x ∈ [-3.995, 3.995]` | Luật V1.1 mô tả `Stairs` ở rìa nam L1 dẫn lên Transfer/L1 (`0.15 / 0.30 / 0.45 m`) | **Khớp cao độ**. TR không leo cầu thang; BR lên bằng dốc `±3.5`. |
| **Bậc & Tầng L2** | Bậc trung gian `z = 0.750 m` (`x ∈ [-1.795, 1.795]`, `y ∈ [-0.500, 0.499]`); mặt L2 `z = 0.900 m` (`x ∈ [-1.495, 1.495]`, `y ∈ [-1.498, 1.497]`) | `L2 = [-1.5, 1.5]`, `z = 0.90 m`, bậc bước `0.75 m` | **Khớp 100%** — đúng cho cơ cấu chân chống nâng (`front_leg`/`rear_leg`) leo bậc `0.15m + 0.15m` của BR. |
| **Trụ giữa L2 & Bệ Mustika** | Trụ giữa `z = 1.300` (`[-0.09, 0.09]`) và `1.700` (`[-0.135, 0.135]`) tại `(0,0)`. Bệ Mustika bắc `y ∈ [4.115, 4.385]`, `z = 0.400 / 0.500` tại `(0, 4.25)` | Trung tâm `(0,0)`, Mustika tại `(0, 4.25, 0.50)` | **Khớp hoàn toàn**! |
| **Vật phẩm Earth Block** (`competition.launch.py`) | Lưới `5×2×2`: `cube_size=0.35`, `gap_x=0.06`, `gap_y=0.15` (bước tâm `0.41 × 0.50 m`). Red origin `(-5.325, 4.675)`, Blue origin `(3.675, 4.675)`. **`mass=0.6 kg`, `mu=10.1`**. | Sân cũ: `pitch = 0.39 × 0.45 m`, Red `(-5.28, 4.775)`, Blue `(3.72, 4.775)`, `mass=0.45 kg`, `mu=0.85` (hoặc `0.9`) | **SAI KHÁC LỚN**: Tâm cột Earth dịch ~`4.5–10 cm`, khoảng hở Y rộng hơn (`15 cm` vs `10 cm`), **ma sát `mu=10.1` rất bám** (dễ kẹt nếu chạm gờ hoặc lật khi kéo nghiêng). |
| **Vật phẩm Sky Block** (`competition.launch.py`) | Lưới `3×3×1`: `size=0.20`, `gap=0.20`, tại `x ∈ {-0.4, 0.0, 0.4}`, `y ∈ {-4.65, -4.25, -3.85}`. **Tất cả 9 khối màu VÀNG (`yellow`)**, **`mass=0.22 kg`, `mu=10.1`**. | Luật V1.1 & sân cũ: 12 khối (6 Red + 6 Blue xếp xen kẽ/lệch hàng), `y ∈ [-4.65..-3.85]`. | **SAI KHÁC NGHIÊM TRỌNG CHO VISION**: Bộ lọc màu Đỏ/Xanh để tìm Sky Block trên sân giảng viên sẽ **không nhận diện được khối Sky màu vàng**! Phải chuyển sang phân loại **màu vàng + hình học 0.20m** và cấu hình được bảng màu. |
| **Mustika (bóng/khối đỉnh trụ)** | **Chưa spawn** trong `competition.launch.py` hiện tại. | Đặt tại `(0, 4.25, 0.50)`. | Cần thiết kế Vision/Mission hỗ trợ Mustika khi xuất hiện, đồng thời không bị treo nếu sân luyện tập chưa bật Mustika. |
| **Hệ thống chấm điểm giảng viên** | `competition_manager.py`: chỉ nhận `/competition/robot{1,2}/placed_block` dạng String tự báo cáo (`20 điểm/khối`), có ghi chú *"not independently checked in Gazebo"*. | Luật V1.1 & `robocon_judge`: chấm Transfer (`+5`), L1 (`10/20/40`), L2 (`20/30/60`), Sanctuary (`+20`), Mustika (`+30`/`+50`). | `competition_manager.py` hiện mới là khung tạm (giảng viên đang hoàn thiện tutorial). |
| **Physics Timestep** | `<physics type="ode"><max_step_size>0.01</max_step_size>` (**`100 Hz`**), RTF = `1.0`. | Sân cũ dùng DART, **`max_step_size = 0.002` (`500 Hz`)**, RTF `2.0`. | **RỦI RO MẤT ỔN ĐỊNH VẬT LÝ CAO** nếu giữ nguyên PID cũ của robot! |

---

## 3. Phân tích các khác biệt ảnh hưởng trực tiếp tới Robot, Điều khiển & Tính hợp lệ

### 3.1. Audit tính hợp lệ thi đấu (`robocon_sim_sensors` & `robocon_judge`)
Kết quả kiểm tra trực tiếp mã nguồn:
- **`src/robocon_judge/src/robocon_sim_sensors.cpp` (dòng 314)**: `robocon_sim_sensors` đăng ký `/world/<world>/pose/info` (tức **Ground Truth toàn bộ pose robot và vật phẩm từ Gazebo**) để raycast CPU tự tổng hợp `/scan`, `/rgbd/image`, `/rgbd/depth_image`, `/rgbd/camera_info`.
- **`scripts/generate_robots.py`**: Hai robot TR và BR hiện tại **chỉ** có thẻ `<sensor type="imu">` và `<sensor type="contact">`, **chưa có** thẻ Gazebo `<sensor type="gpu_lidar">` và `<sensor type="rgbd_camera">` thật!
- **Kết luận hợp lệ**:
  1. **Không được phép sử dụng `robocon_sim_sensors` trong thi đấu chính thức** — vừa không hợp lệ (dùng `pose/info` tổng hợp cảm biến), vừa **không thể chạy** khi nối vào Simulation Server của giảng viên (máy nhóm không được/không nên đọc `/pose/info` toàn sân và server dùng `gz-sim-sensors-system` chuẩn với `ogre2`).
  2. **Bắt buộc thay thế 100% cảm biến trên robot bằng sensor Gazebo thật** (`gpu_lidar` + `rgbd_camera` + `imu` + `odometry_publisher`/`joint_state_publisher` + `ros_gz_bridge`), giống cách `robocon2027_competition_ws` đang cấu hình `<plugin filename="gz-sim-sensors-system">` + `ogre2`.
  3. **`robocon_judge`** sử dụng `/world/<world>/pose/info` **chỉ hợp lệ khi làm trọng tài nội bộ trong máy luyện tập cục bộ của nhóm**. Phải tách biệt hoàn toàn package/binary luyện tập khỏi bộ node điều khiển robot thi đấu, đảm bảo trong mọi package chạy lúc thi đấu (`robocon_core`, `robocon_vision`, `robocon_slam`, `robocon_nav`, `robocon_control`, `robocon_mission`) **không có bất kỳ dòng nào subscribe `/pose/info`, `/competition/*` nội bộ của trọng tài hay dữ liệu đối thủ**.

### 3.2. Tác động của `max_step_size = 0.01 s` (`100 Hz` ODE) lên thiết kế TR/BR hiện tại
Khi chu kỳ tích phân vật lý giảm từ `500 Hz` (`dt = 0.002 s`) xuống **`100 Hz` (`dt = 0.01 s`, tăng 5 lần)**:
1. **Nguy cơ dao động/văng khớp (PID instability)**:
   - Trong `scripts/generate_robots.py`, khớp ngàm kẹp `left_jaw_joint`/`right_jaw_joint` có `mass = 0.5 kg` và `p_gain = 2500`, `d_gain = 80`. Tần số riêng không giảm chấn $\omega_n = \sqrt{K/m} = \sqrt{2500/0.5} \approx 70.7\text{ rad/s}$, tức tích $\omega_n \Delta t \approx 0.707$ và hệ số tắt dần trên 1 bước ODE Euler nửa ẩn dễ vượt ngưỡng ổn định; tệ hơn nữa là `front_leg_joint`/`rear_leg_joint` với `p_gain = 12000, d_gain = 600` (trên chân nhẹ) và `lift_joint` (`p_gain = 1400`) có thể rung bần bật hoặc xuyên qua bề mặt ở `dt = 0.01 s`.
   - **Xử lý**: Tuyệt đối không sửa `<max_step_size>` trên sân giảng viên; thay vào đó **tính lại toàn bộ PID + giới hạn `effort`/`velocity` + tỷ lệ giảm chấn ($\zeta \ge 0.85$) và tăng hợp lý inertia tối thiểu của các link nhẹ trên URDF/SDF robot TR và BR** để đạt ổn định tuyệt đối tại `dt = 0.01 s` (`100 Hz`).
2. **Ma sát `mu = 10.1` trên vật phẩm + collision STL**:
   - Với `mu = 10.1`, một khối nhẹ (`0.22 kg` Sky hoặc `0.6 kg` Earth) sẽ khó trượt khi đặt xuống (tốt cho giữ tháp ổn định), nhưng nếu bánh xe hoặc ngàm kẹp cọ cạnh khối khi chưa nhả hoàn toàn, lực ma sát cực lớn có thể làm lật khối hoặc hất robot. Cần mở hàm kẹp dứt khoát và nhấc thẳng lên trước khi lùi, đồng thời kiểm thử va chạm trên bề mặt STL thật.
3. **Truyền thông khớp & điều khiển qua ROS 2**:
   - Ở `100 Hz` Gazebo, điều khiển tốc độ bánh `DiffDrive` và position controller qua `ros_gz_bridge` vẫn ổn định nếu tần số vòng điều khiển SLAM/FSM nằm trong `20–50 Hz` và vận tốc đặt được giới hạn gia tốc (`acceleration slew limit`).

### 3.3. Tương thích Vision & SLAM trên sân mới
- **Vision (Sky vàng `3×3` + nền STL/GLB thực)**:
  - `src/robocon_vision/src/vision_pipeline.cpp` hiện phân tách khối Sky theo màu Đỏ/Xanh (`EARTH_RED`/`EARTH_BLUE` hoặc màu Sky cũ) và vùng `prefer_south` cho hàng `y=-4.25`. Trên `competition_ws`, Sky gồm 9 khối **màu vàng** ở `y ∈ {-4.65, -4.25, -3.85}` và màu GLB thực có ánh sáng point light `cast_shadows=0`, nền arena tối/xám và vạch sân khác màu RGB tổng hợp trước đây.
  - Phải **hiệu chỉnh bộ phân loại màu HSV + kích thước hình học `rgbd_camera` thật** ngay khi gắn `rgbd_camera` lên robot và xem ảnh thực tế trên sân `robocon2027_arena.sdf` (hỗ trợ cả Sky vàng ở sân hiện tại lẫn Sky đỏ/xanh nếu giảng viên cập nhật theo luật V1.1).
- **SLAM**:
  - Trước đây, `robocon_sim_sensors` phát 360 tia LiDAR lý tưởng có lọc tay đỡ phía sau và đặt `lidar_offset_x=0.22`. Khi gắn `gpu_lidar` thật lên robot, góc quét, vị trí gắn, khung tự che khuất (`mast`/thân xe) và chiều cao quét (tránh quét nhầm gờ hoặc dốc) phải khớp chính xác giữa URDF/SDF và `slam_engine.cpp`.
  - Việc sửa `ramp_net_z_` trong 7 file Stage A vừa qua là sửa lỗi tổng quát cực kỳ giá trị và cần giữ lại, chỉ kiểm chứng lại độ dốc của sân STL (`z = 0.60 / 3.50m → atan(0.6/3.5) ≈ 0.170 rad`).

---

## 4. Kiến trúc hệ thống: Simulation Server — Robot Controller Client

Dựa trên chỉ thị mới (*"Code máy cá nhân rồi kết nối mô phỏng"*) và yêu cầu thiết kế linh hoạt trước khi có tutorial:

### 4.1. Sơ đồ phân tách tổng thể

```text
+-------------------------------------------------------------------+
| SIMULATION SERVER (Máy giảng viên khi thi | Máy nhóm khi tự tập)  |
| - Gazebo: robocon2027_arena.sdf + robocon2027_field (bất biến)    |
| - Vật phẩm: Earth / Sky / Mustika do Server quản lý               |
| - 4 Robot Entities: 2 đội (RED & BLUE), mỗi đội TR + BR           |
|   chỉ dùng cảm biến Gazebo chuẩn (gpu_lidar, rgbd_camera, imu,    |
|   odom, joint_states)                                             |
| - [Nội bộ khi tự tập] robocon_judge độc lập kiểm tra điểm & luật  |
+------------------------------+------------------------------------+
                               | Mạng LAN / DDS / ros_gz_bridge
                               | (Đóng gói linh hoạt, chờ Tutorial chốt exact topic/QoS/Domain)
+------------------------------v------------------------------------+
| ROBOT CONTROLLER CLIENT (Máy cá nhân của nhóm — 100% tự hành)      |
|                                                                   |
|  [Module TR] (Namespace/Domain cấu hình được, vd: /red_tr)         |
|   ├─ Driver Adapter (ánh xạ topic/frame từ Server về chuẩn nội bộ)|
|   ├─ Vision (RGB-D thật) + SLAM + Nav + A* + Control + TR FSM      |
|                                                                   |
|  [Module BR] (ĐỘC LẬP HOÀN TOÀN VỚI TR — Luật 11.11)              |
|   ├─ Driver Adapter (tách process / ROS_DOMAIN_ID riêng nếu dùng)  |
|   ├─ Vision (RGB-D thật) + SLAM + Nav + A* + Control + BR FSM      |
|   └─ Watchdog mạng: mất /clock hoặc /odom > 0.5s -> phanh 0, giữ kẹp|
+-------------------------------------------------------------------+
```

### 4.2. Thiết kế linh hoạt cho 2 chế độ vận hành
- **Chế độ 1 — Local Practice (`practice_local.launch.py`)**: Chạy cả Server (nạp trực tiếp `robocon2027_arena.sdf` của giảng viên + spawn Earth/Sky/Mustika + tùy chọn 0/2 robot đối thủ giả lập) lẫn Client TR/BR trên cùng máy nhóm, có thể kèm `robocon_judge` đọc `/pose/info` để chấm điểm chuẩn luật V1.1 và xuất `score.json`/`events.jsonl` cho regression test.
- **Chế độ 2 — Remote Competition (`client_competition.launch.py`)**: Tuyệt đối **không** khởi chạy Gazebo, **không** spawn sân, **không** bật `robocon_judge` hay bất kỳ node nào đọc `pose/info`. Chỉ chạy stack điều khiển TR và BR trên máy nhóm với file YAML tham số cấu hình nhận từ BTC:
  - `team`: `red` hoặc `blue` (tự đối xứng tọa độ xuất phát, Transfer, hướng trục X/Yaw).
  - `tr_namespace` / `br_namespace` (mặc định cấu hình được, vd `/red_tr`, `/robot1`, hoặc `/red/tr` — **không hardcode `/red/tr`** như `mission_base.cpp:25` hiện tại!).
  - `tf_prefix` / frame names (`<ns>/odom`, `<ns>/base_link`, `<ns>/camera_link`, `<ns>/lidar_link` — hỗ trợ `/tf` global hoặc namespaced `/<ns>/tf` qua remapping!).
  - `tr_domain_id` / `br_domain_id` & DDS Discovery profile (không hardcode `localhost` / `ROS_LOCALHOST_ONLY=1`; sẵn sàng multicast LAN hoặc FastDDS Discovery Server / Cyclonedds peer XML tùy tutorial).
  - `clock_topic` (mặc định `/clock`) và `init_pose` (nhận tham số xuất phát từ cấu hình trận đấu, không hardcode cố định).

### 4.3. Kiểm soát độ trễ mạng, mất gói & cách ly 4 robot
1. **Tối ưu băng thông RGB-D qua mạng**: Camera depth/RGB độ phân giải cao sẽ làm nghẽn mạng LAN khi 4 robot cùng truyền. Cấu hình camera hợp lý (`320×240` hoặc `424×240` @ `10–15 Hz`) và sử dụng **`rclcpp::SensorDataQoS()`** (`BEST_EFFORT`, `KEEP_LAST(1)`) cho `/scan`, `/image`, `/depth_image` để không bao giờ bị tích tụ queue gây trễ hình ảnh cũ hàng giây! *(Khác với `KEEP_LAST(10)` hay Reliable mặc định dễ nghẽn qua Wi-Fi/LAN).*
2. **Đồng bộ thời gian mô phỏng (`/clock`) & Safety Watchdog**:
   - Mọi bộ đếm `dt`, timer hành động, đóng mở kẹp và timeout chuyển phase đều phải dùng **`sim_time` từ `/clock`** (tuyệt đối không dùng `wall_time`), và có bảo vệ chống nhảy bước hoặc lặp timestamp (`dt <= 0` hoặc `dt > 0.5`).
   - Nếu mất kết nối `/clock` hoặc `/odom` > **`0.5 s` sim-time** (hoặc wall-time watchdog 1.0s), robot tự đưa lệnh vận tốc bánh về `(0, 0)`, giữ nguyên lệnh khớp kẹp đang giữ vật để không làm đổ tháp hay vi phạm biên giới khi rớt mạng.
3. **Cách ly tuyệt đối**:
   - Tuyệt đối không dùng topic chung không prefix ngoài `/clock`. Toàn bộ `/scan`, `/cmd_vel`, `/odom`, `/imu`, `/rgbd/*`, khớp tay máy và `/tf` (nếu cấu hình) đều gắn namespace riêng của từng robot (`ns_`).
   - TR và BR chạy 2 process tách biệt, **không** giao tiếp topic trực tiếp TR↔BR (giữ nguyên tinh thần Luật 11.11: BR tự quan sát Transfer bằng Vision).

---

## 5. Phân tách công việc: Phần làm được ngay vs Phần phải chờ Tutorial

| Hạng mục | Có thể triển khai ngay sau khi duyệt kế hoạch | Phải chờ Tutorial của giảng viên chốt | Cách thiết kế chờ linh hoạt |
|---|---|---|---|
| **Sân & Môi trường luyện tập** | Tích hợp đọc `robocon2027_arena.sdf` + `Robocon2027.stl/glb` làm sân gốc trong chế độ Practice; viết spawner Earth/Sky/Mustika chuẩn V1.1 trên sân này. | Cách thức giảng viên phát/cập nhật bản cuối `competition_arena.sdf`, màu Sky cuối cùng (vàng vs đỏ/xanh) và vị trí Mustika chính thức. | Tách toàn bộ cấu hình vật phẩm/tọa độ vào YAML (`field_official.yaml`, `vision_colors.yaml`). |
| **Mô hình robot TR & BR** | Thiết kế/nâng cấp URDF/Xacro + SDF cho TR & BR (gắn `gpu_lidar`, `rgbd_camera`, `imu` Gazebo thật; tune PID ổn định ở `dt = 0.01 s`; cấu trúc xacro nhận tham số `ns`, `team_color`). | Định dạng nộp/đăng ký robot lên máy giảng viên (URDF/Xacro hay SDF thư mục model? Có giới hạn kích thước, khối lượng hay plugin control nào không: `DiffDrive` plugin hay `ros2_control`?). | Giữ URDF/Xacro sạch sẽ làm nguồn duy nhất, viết script sinh SDF + giữ bridge topic khớp với cấu hình Launch tham số hóa. |
| **Giao thức kết nối mạng** | Tách `DriverAdapter` (topic names, QoS `SensorDataQoS`, frame prefix, DDS domain/Discovery config từ YAML/args), loại bỏ hoàn toàn `robocon_sim_sensors` & `localhost` assumptions. | Cơ chế mạng chính thức: cùng `ROS_DOMAIN_ID` khác namespace hay khác `ROS_DOMAIN_ID`? FastDDS Discovery Server hay VPN/LAN multicast? Tên topic chính xác trên `ros_gz_bridge` của giảng viên & cách báo hiệu trọng tài (`/competition/start` hay không). | Cô lập toàn bộ ánh xạ ROS topic/frame trong 1 lớp config + Launch remap; core algorithms (`Vision`, `SLAM`, `Nav`, `Control`, `FSM`) không chạm tên topic cứng. |
| **Thuật toán & Chiến thuật** | Port `VisionPipeline`, `SlamEngine`, `PlannerNav`, `RobotController`, `TR/BR FSM` sang đọc cảm biến Gazebo thật trên sân `robocon2027_arena.sdf`, tối ưu chu trình < 60s/tháp, tránh 4 robot, LEO L2 + Mustika. | Luật chi tiết xử lý Retry/trọng tài trên simulator của giảng viên (tự động hay thủ công). | Thiết kế chiến thuật phòng thủ an toàn trước biên giới & tránh va chạm để **không** phụ thuộc cơ chế retry. |

---

## 6. Đánh giá 7 file Stage A & Phân loại thành phần (Giữ lại / Sửa đổi / Thay thế / Loại bỏ)

### 6.1. Đánh giá chi tiết 7 file Stage A đang sửa dở trong working tree
1. [slam_engine.hpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_slam/include/robocon_slam/slam_engine.hpp), [slam_engine.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_slam/src/slam_engine.cpp), [test_robocon_slam.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_slam/test/test_robocon_slam.cpp):
   - Sửa lỗi theo dõi độ cao có dấu `ramp_net_z_` khi robot lùi xuống dốc không bị kẹt sai sang `LEVEL1` + unit test `RampClimbAndReverseReturnsToGround`.
   - **Phán quyết**: **GIỮ LẠI** — đây là sửa lỗi thuật toán tổng quát, đúng với cả sân giảng viên.
2. [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp):
   - Giữ `extend_x >= 0.14` cho khối Sky (tránh chạm khung xe `0.27m`): **GIỮ LẠI** (phụ thuộc kích thước robot TR của nhóm, không phụ thuộc sân cũ).
   - Ngưỡng dừng Transfer `-1.08` và hãm tốc `y < -0.80`: **GIỮ TẠM ĐỂ ĐỐI CHIẾU** rồi hiệu chỉnh lại theo STL thật & cảm biến thật.
3. [br_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/br_node.cpp):
   - Khóa `wrist_roll` hoàn tất (`roll_ready`) trước khi duỗi tay + thu tay Sky êm (`0.16 m/s`, `carry_ext=0.14`) + giảm tốc đỉnh dốc L1 (`p.y < -0.55`): **GIỮ LẠI** (cải thiện động học robot BR).
   - Dịch `spot_targets_[0]` (`-2.62, -2.62`): **SỬA / THAM SỐ HÓA LẠI** theo tọa độ mặt L1 và gờ chắn `0.65m` của `Robocon2027.stl`.
4. [vision_pipeline.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/src/vision_pipeline.cpp):
   - Sửa `prefer_south` giả định lưới Sky 12 khối cũ (`-4.25` vs `-3.85`). Trên sân giảng viên là lưới **3×3 màu vàng** (`y = -4.65, -4.25, -3.85`).
   - **Phán quyết**: **THAY THẾ/CẢI TIẾN** trong giai đoạn Migration bằng thuật toán chọn khối Sky tổng quát (nhận cả màu vàng & đỏ/xanh theo cấu hình) không phụ thuộc cứng `y = -4.25`.
5. [README.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/README.md):
   - **Phán quyết**: **SỬA ĐỔI / CẬP NHẬT** sau khi migration hoàn tất (đưa vào tài liệu mới cho sân giảng viên & 2 chế độ Local/Remote).

### 6.2. Bảng thành phần Giữ lại / Sửa đổi / Thay thế / Loại bỏ

| Phân nhóm | Thành phần cụ thể | Hành động | Lý do kỹ thuật |
|---|---|---|---|
| **Giữ lại (Core Algorithm)** | `robocon_slam` (`SlamEngine`, EKF+IMU+ICP), `robocon_nav` (`PlannerNav`, costmap + A*), `robocon_control` (`GripperClassifier`, `ClimbSequencer`) | **Giữ lại & tái sử dụng** | Thuật toán chuẩn, không phụ thuộc Ground Truth; chỉ cập nhật tham số offset cảm biến & lọc tự che khuất mới. |
| **Giữ lại & Sửa đổi** | `robocon_core` (`FieldSpec`), `robocon_vision` (`VisionPipeline`), `robocon_mission` (`mission_base`, `tr_node`, `br_node`), `scripts/generate_robots.py` (chuyển thành URDF/Xacro+SDF) | **Sửa đổi** | Tham số hóa toàn bộ namespace/TF/topic/domain; thêm sensor Gazebo thật; cập nhật pitch Earth/Sky/màu vàng; hỗ trợ tránh 4 robot & L2+Mustika. |
| **Thay thế** | `robocon_sim_sensors.cpp` | **Thay thế hoàn toàn** | Không hợp lệ cho thi đấu (đọc `/pose/info` GT). Thay bằng `<sensor type="gpu_lidar">` và `<sensor type="rgbd_camera">` trong model robot + `ros_gz_bridge`. |
| **Thay thế / Cô lập** | `scripts/run_match.py`, `scripts/generate_world.py`, `robocon_judge` | **Cô lập vào chế độ Local Practice** | Sân tự dựng trong `generate_world.py` không còn là sân chính — thay bằng launcher nạp trực tiếp `robocon2027_arena.sdf` của giảng viên (chỉ spawn thêm object khi luyện tập). `robocon_judge` chỉ chạy ở chế độ luyện tập nội bộ, tách khỏi package thi đấu. |
| **Loại bỏ khỏi luồng chính** | Hình học sân tự dựng trong `generate_world.py`, `config/field_v1_1.yaml` hardcode cho sân cũ, giả định chỉ chạy local `ROS_DOMAIN_ID=11/22` cố định, tài liệu `docs/checkpoint.md` & roadmap M4.5 cũ (lỗi thời) | **Loại bỏ (sau khi backup)** | Tránh nhầm lẫn sân giả với sân thật; tránh hardcode xung đột với sân giảng viên. |

### 6.3. Phương án bảo toàn dữ liệu trước khi sửa/xóa
1. Trước khi chạm bất kỳ file nào trong giai đoạn thực thi: tạo một nhánh/tag hoặc bản sao lưu checkpoint được bạn phê duyệt (hiện tại commit `daec75e` đã là điểm neo an toàn + 7 file Stage A đang có sẵn).
2. Chỉ tách/cô lập file cũ từng bước sau khi bản migration trên sân giảng viên chạy pass và được kiểm chứng; **tuyệt đối không xóa `git reset` hay xóa vĩnh viễn dữ liệu** khi chưa có phương án khôi phục.

---

## 7. Phương án thiết kế Robot TR & BR hướng tới chức vô địch

Không nhất thiết dùng robot mẫu `competition_robot.urdf.xacro` nặng nề hay `TR_Gazebo_SDF` của giảng viên; nhóm giữ lợi thế thiết kế TR/BR chuyên biệt nhưng phải khắc phục 4 điểm yếu hiện có:

1. **Cảm biến Gazebo thật hợp chuẩn**:
   - **LiDAR (`gpu_lidar`)**: Gắn ở mũi/trên khung sạch che khuất (`270°` hoặc `360°`, `360–720` tia, `20 Hz`, `range 0.12..12.0 m`) cao hơn mặt sàn để không vướng gờ `0.05m` nhưng bắt trọn tường bao và tường L1/L2 + robot đối thủ.
   - **RGB-D (`rgbd_camera`)**: Đặt trên khớp `cam_tilt_joint`, độ phân giải tối ưu mạng `320×240` @ `10–15 Hz` (nhìn rõ khối Earth `0.35m` chồng 2 tầng, Sky `0.20m` và Mustika).
   - **IMU & Wheel Odometry + Joint States**: Publish trực tiếp từ plugin Gazebo `imu` + `DiffDrive` + `JointStatePublisher` qua `ros_gz_bridge`.
2. **Ổn định tuyệt đối ở Physics `max_step_size = 0.01 s` (`100 Hz`)**:
   - Re-tune toàn bộ `<p_gain>`, `<i_gain>`, `<d_gain>`, giới hạn vận tốc tối đa và `<effort>` của `lift_joint`, `extend_joint`, `left_jaw`/`right_jaw`, `wrist_roll_joint` và `front_leg`/`rear_leg` trực tiếp trên `robocon2027_arena.sdf` (`ODE 0.01 s`), bảo đảm kẹp khối `mu = 10.1` (`0.22 kg` & `0.60 kg`) không rung giật và không trượt.
3. **Cơ cấu tốc độ cao cho TR & BR**:
   - **TR**: Giữ cơ cấu `lift + extend + parallel jaw` để nhặt cả Earth tầng 1/2 (`z=0.175 / 0.525`) lẫn Sky (`z=0.10`), xem xét mở rộng biên độ tốc độ tuyến tính an toàn lên `1.0–1.2 m/s` (hiện `0.80–0.95 m/s`) và quay mượt để giảm thời gian vòng lặp lấy-giao Earth/Sky từ ~`35s/khối` xuống **`~20–24s/khối`**.
   - **BR**: Tối ưu tay kẹp + chân chống (`front_leg`/`rear_leg`) leo bậc L1→L2 (`0.60 -> 0.75 -> 0.90 m`) thử nghiệm trực tiếp trên bậc STL thật (`Robocon2027.stl`), bổ sung gờ/ma sát ngàm hợp lý (trong giới hạn luật kích thước robot) để Sky `0.22 kg` không bao giờ tuột khi quay `wrist_roll ±90°`.

---

## 8. Chiến thuật thi đấu vô địch (Tối đa xác suất thắng trong 180 giây)

Không mặc định chiến thuật 1 tháp cũ là tối ưu. Trên trận đối kháng 180 giây (nơi 2 đội cùng tranh tài nguyên chung và đối kháng trực tiếp):

### 8.1. Phân tích kinh tế điểm & thời gian (Luật ABU Robocon 2027)
- **Tháp L1** (Earth + Earth + Sky): ~`85` điểm/tháp (5×3 Transfer + 10 + 20 + 40). Một đội có thể chiếm **1 tháp độc quyền** (`L1_RED_S` hoặc `L1_BLU_S`) + tranh chấp **tháp chung L1** (`L1_SHR_S` / `L1_SHR_N`).
- **Tháp L2** (`L2_SW`, `L2_NE`...): `20 + 30 + 60 = 110` điểm/tháp + điều kiện mở **Sanctuary Mandate (`+20`)** & **Mustika (`+30`/`+50`)** — tổng một lượt hoàn chỉnh L1(1–2 tháp) + L2 + Mustika đạt **`>= 300–420+ điểm`**.
- **Bài học từ sân cũ**: Chu trình cũ mất ~165s mới xong 1 tháp `85 điểm` là **quá chậm** — nếu gặp đội bạn làm 2 tháp hoặc leo L2 sớm sẽ thua chắc.

### 8.2. Chiến thuật 3 tầng linh hoạt (Thích ứng đối kháng)
1. **Giai đoạn Khai cuộc (`0–75 s`) — Chiếm chắc Tháp Độc Quyền + Khóa Lợi Thế Sớm**:
   - TR dùng lộ trình không đi qua vùng tranh chấp nguy hiểm để giao nhanh 3 khối (Earth1 → Earth2 → Sky) cho BR hoàn thành **Tháp 1 L1 (`L1_RED_S` hoặc `L1_BLU_S`, ~85 điểm)** trong mục tiêu **`<= 75 s`**.
   - Nếu phát hiện đối thủ tranh Sky sớm, TR ưu tiên lấy hàng Sky gần/ít xung đột hoặc phối hợp timing linh hoạt.
2. **Giai đoạn Tăng tốc & Tranh chấp (`75–135 s`) — Tháp 2 L1 Shared hoặc Leo L2 sớm**:
   - Đánh giá bằng Vision/LiDAR trạng thái sân chung:
     - **Nhánh A (An toàn, đối thủ chưa chiếm `L1_SHR_S`)**: Hoàn thiện Tháp 2 tại `L1_SHR_S` (`+85 điểm` → `170 điểm` chắc tay) trước `125 s`, rồi chuyển sang **Nhiệm vụ L2 / Mustika**.
     - **Nhánh B (Đối thủ đang chặn hoặc đã chiếm `L1_SHR_S`)**: Không sa lầy ủi vào đối thủ (dễ bị kẹt/lỗi) — chuyển sang vị trí L1 trống khác hoặc **leo thẳng L2 (`+110` điểm/tháp)** để vượt điểm tuyệt đối!
3. **Giai đoạn Kết thúc (`135–180 s`) — Mustika / Điểm L2 Cuối & Bảo vệ Điểm**:
   - Nhận Mustika từ TR tại Transfer (nếu cơ chế trận đấu giảng viên hỗ trợ Mustika), leo bậc lên L2 đặt lên trụ trung tâm để kích hoạt điểm thưởng lớn nhất, hoặc hoàn tất thêm 1–2 khối L1/L2 trước giây 175 và lùi về vị trí an toàn tránh lỗi giữ vật sau hồi còi.
4. **Quy tắc đối kháng & Tự phục hồi**:
   - Dùng LiDAR + Costmap cập nhật chướng ngại vật động thời gian thực (tránh robot đối thủ bằng A* replanning, lùi mở góc nếu bị chặn đường > `2.0 s`).
   - Nếu gắp hụt trên Transfer hoặc rơi khối: mở kẹp an toàn, lùi định vị lại bằng Vision thay vì đâm tới làm đổ tháp đã xây (bảo vệ 100% số điểm đã có).

---

## 9. Roadmap phát triển & Acceptance Criteria đo lường được

### Giai đoạn M1 — Tích hợp Sân Giảng Viên & Cảm biến Gazebo Thật
- **Phạm vi**: Đưa `robocon2027_arena.sdf` + `Robocon2027.stl/glb` làm sân luyện tập chính; tách gói điều khiển khỏi `robocon_sim_sensors` & `robocon_judge`; gắn `gpu_lidar`, `rgbd_camera`, `imu` Gazebo thật lên URDF/SDF TR & BR; tham số hóa toàn bộ `ns`, `tf`, `domain`, `clock`, `team`; re-tune PID cho `max_step_size = 0.01 s`.
- **Acceptance Criteria (AC-M1)**:
  1. `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` 0 lỗi; toàn bộ C++/Python unit test (`>= 35` C++, `>= 4` pytest) PASS.
  2. Audit tĩnh (`grep`/`ldd`/`launch inspect`): **0 dependency/subscription** tới `/pose/info`, `robocon_sim_sensors`, hay `robocon_judge` trong các package điều khiển robot.
  3. Chạy trên `robocon2027_arena.sdf` (`dt = 0.01 s`) có GUI thực tế: TR & BR spawn sạch, không rung/nảy khớp trong 60s, `/scan`, `/rgbd/image`, `/rgbd/depth_image`, `/imu`, `/odom` publish ổn định với độ trễ đúng QoS `SensorDataQoS`.

### Giai đoạn M2 — Nghiệm thu Vision, SLAM & Leo dốc trên Sân Chính Thức (Baseline 1 Tháp)
- **Phạm vi**: Calib RGB-D `VisionPipeline` cho Earth (`0.41×0.50m`) và Sky vàng `3×3` (hỗ trợ đa bảng màu), kiểm chứng SLAM `ramp_net_z_` & định vị trên collision STL thật, đạt chu trình 1 tháp ổn định cho cả **RED và BLUE**.
- **Acceptance Criteria (AC-M2)**:
  1. Sai số SLAM (so sánh chỉ để đánh giá qua `robocon_judge` nội bộ) giữ `< 0.12 m` trong suốt chu trình 1 tháp kể cả khi qua dốc STL.
  2. **RED & BLUE Parity**: `3/3` lượt liên tiếp cho RED và `3/3` lượt liên tiếp cho BLUE hoàn thành tháp 1 L1 sạch trên `robocon2027_arena.sdf`, `0` lỗi đổ tháp/rơi biên giới, tổng thời gian xong tháp 1 mục tiêu **`<= 75 s`** (đủ dư địa cho tháp 2 & L2).

### Giai đoạn M3 — Hoàn thiện Chiến thuật Điểm Cao (2 Tháp + Leo L2 + Mustika)
- **Phạm vi**: Tối ưu tốc độ chu trình, xây 2 tháp L1, hoàn thiện trình tự chân chống leo L1→L2 (`z=0.60 -> 0.75 -> 0.90`) trên bậc STL thật và đặt Mustika (nếu sân/luật phiên bản cuối có Mustika) + cơ chế rẽ nhánh linh hoạt khi bị tranh chấp.
- **Acceptance Criteria (AC-M3)**:
  1. BR leo thành công L1→L2 và quay về ổn định **`5/5`** lượt thử trên collision STL thật (`dt = 0.01 s`).
  2. Điểm trung bình 180s trên chế độ solo RED & BLUE qua 5 seed khác nhau đạt **`>= 170 điểm`** (chỉ L1 2 tháp) và **`>= 300 điểm`** (nếu có L2/Mustika), tỷ lệ hoàn thành sạch `>= 80%`.

### Giai đoạn M4 — Tích hợp Simulation Server — Client Qua Mạng (Ngay khi có Tutorial Giảng Viên)
- **Phạm vi**: Khớp `DriverAdapter`, tên robot/namespace/topic/QoS/Discovery/referee hook chính xác theo tutorial chính thức; tách launcher Client chạy độc lập; thử nghiệm kết nối 2 máy thực tế (máy mô phỏng ↔ máy điều khiển).
- **Acceptance Criteria (AC-M4)**:
  1. Máy Client chạy **không** cần cài world/sân cục bộ, kết nối tới Server trên máy/container khác qua mạng LAN, hoàn thành 1 trận 180s với **0 mất kiểm soát**, watchdog phanh hoạt động đúng khi ngắt/nối lại gói mạng `0.5 s`.
  2. Chạy đồng thời **2 đội (4 robot) + đầy đủ cube** giữ được RTF khả thi và không xung đột TF/topic/namespace.

### Giai đoạn M5 — Kiểm thử Đối kháng 4 Robot, Tối ưu Vô địch & Đóng gói Cuối kỳ
- **Phạm vi**: Chạy trận đối kháng 2v2 với bot đối thủ (nhiều kịch bản: đối thủ nhanh, đối thủ chắn đường, tranh Sky/L1 Shared), tối ưu né tránh động & phục hồi lỗi, đánh giá độc lập toàn diện bởi **GPT-6.2 Sol High**.
- **Acceptance Criteria (AC-M5)**:
  1. **`>= 90%` tỷ lệ thắng hoặc không phạm luật** qua tối thiểu 10 trận đối kháng mô phỏng 4 robot trên cả 2 phía RED và BLUE.
  2. **Sol High Review Verdict = `PASS`** trên trạng thái mã nguồn cuối cùng.

---

## 10. Kế hoạch kiểm thử và nghiệm thu

Mỗi giai đoạn phải đi qua chuỗi kiểm thử bắt buộc trước khi Sol High review:
1. **Unit & Regression Tests**: `colcon test` + `pytest tests/` + test mới cho `VisionPipeline` (Sky vàng / Earth đa màu), `DriverAdapter` remapping và `Watchdog`.
2. **Gazebo GUI & Headless Verification**: Mỗi thay đổi robot/vật lý đều kiểm chứng **có GUI Gazebo thực tế** (`ogre2`) ít nhất 1 lần để quan sát bằng mắt tiếp xúc ngàm kẹp, leo dốc STL, đổ bóng/ánh sáng camera, rồi mới chạy lô `headless` nhiều seed.
3. **RED / BLUE Symmetry & Domain Isolation Matrix**: Kiểm thử đối xứng cả RED (`-X`) lẫn BLUE (`+X`), xác minh `ros2 node list` / `ros2 topic list` giữa TR và BR hoàn toàn tách biệt.
4. **Network Stress / Latency Test**: Mô phỏng chạy Server và Client ở 2 tiến trình/máy/domain tách biệt (và thử nghiệm jitter/packet-loss bằng `tc netem` nếu test trên Linux) để xác minh QoS `SensorDataQoS` không bị kẹt hàng đợi RGB-D.
5. **Ground Truth Zero-Leakage Audit**: Kiểm tra toàn bộ launch/node thi đấu bằng script tự động, khẳng định không dùng `/pose/info` hay dữ liệu trọng tài trong vòng điều khiển.
6. **4-Robot Match Matrix**: Kiểm thử kịch bản 4 robot cùng chạy trên `robocon2027_arena.sdf` với nhiều seed & chiến thuật đối thủ khác nhau.

---

## 11. Rủi ro, Phương án xử lý & Câu hỏi cần xác nhận / chờ Tutorial

### 11.1. Bảng rủi ro kỹ thuật trọng yếu

| Rủi ro | Mức độ | Phương án xử lý |
|---|---|---|
| **Mất ổn định PID robot khi `max_step_size = 0.01 s`** | Rất cao | Giảm stiffness khớp, cân bằng damping + `effort` cap, chạy test rơi/kẹp 100 Hz trong GUI ngay tại M1. |
| **Nghẽn mạng LAN do 4 camera RGB-D** | Cao | Hạ độ phân giải `320×240 @ 10 Hz`, dùng `BEST_EFFORT` (`SensorDataQoS`), lọc pointcloud cục bộ trên Client, hỗ trợ `compressed` nếu server bật. |
| **Collision STL làm vấp chân/bánh hoặc lật khối (`mu=10.1`)** | Cao | Kiểm chứng trực tiếp trong Gazebo GUI tại rìa dốc, bậc cầu thang, gờ L1 `0.05m`; thêm bánh dẫn hướng / giảm tốc trước gờ. |
| **Sai lệch nhận diện Sky vàng vs đỏ/xanh** | Trung bình | Tham số hóa HSV/ROI trong YAML, phân loại kết hợp hình học kích thước `0.20m` + chiều cao `z`. |
| **Định dạng nộp robot / giao thức kết nối khác dự đoán** | Trung bình | Giữ `DriverAdapter` và Launch tách khỏi core C++; chỉ viết phần kết nối cuối sau khi nhận Tutorial giảng viên. |

### 11.2. Danh sách vấn đề cần chờ Tutorial hoặc hỏi Giảng viên
1. **Giao thức kết nối mạng**: Hai máy kết nối qua chung một `ROS_DOMAIN_ID` (dùng multicast LAN hay FastDDS Discovery Server) hay qua `zenoh`/`rosbridge`? IP và cấu hình DDS mẫu là gì?
2. **Cách tích hợp robot lên Server giảng viên**: Nhóm chỉ gửi file model robot (`URDF/Xacro` hoặc `SDF`) để máy Server spawn lúc thi đấu, hay máy Client tự gọi `/world/.../create`? Tên namespace và prefix TF chuẩn cho đội RED (`TR`, `BR`) và BLUE (`TR`, `BR`) được quy định thế nào?
3. **Cảm biến & Bridge**: Máy Server sẽ chạy `ros_gz_bridge` cho cảm biến của 4 robot rồi đẩy ROS topics về máy nhóm, hay máy nhóm tự chạy `ros_gz_bridge` nối `GZ_IP` về Ignition/Gazebo Transport của giảng viên? Giới hạn độ phân giải/FPS của camera & LiDAR có quy định cứng không?
4. **Phiên bản sân & Vật phẩm cuối kỳ**: Đề thi chính thức trên máy giảng viên sẽ dùng lưới **Sky vàng `3×3`** như `competition.launch.py` hiện tại hay cập nhật lại **12 khối Đỏ/Xanh + bóng Mustika** theo đúng luật ABU V1.1?
5. **Hệ thống trọng tài chính thức**: Có node chấm điểm tự động thay thế `competition_manager.py` không, và cơ chế xử lý Retry / va chạm vi phạm trong trận đấu trực tiếp do trọng tài người hay phần mềm thực hiện?

---

## 12. Kế hoạch khôi phục vai trò GPT-6.3 Astra High khi Codex hồi quota

Ngay khi Codex khôi phục quota (sau **`19:40:57 GMT+7 ngày 2026-12-14`** hoặc khi có credit trở lại):
1. Neon High dùng `orca orchestration worker-start` (hoặc `--retry-of ctx_e5bea674fa07` nếu phù hợp, model `gpt-6.3-astra`, effort `high`, chế độ chỉ đọc) giao cho **GPT-6.3 Astra High** bản kế hoạch này tại `docs/plans/official_field_migration_plan.md` cùng kết quả audit tại `/tmp/instructor_audit/`.
2. Yêu cầu Astra High **phản biện độc lập toàn bộ 14 hạng mục** (tìm điểm mù, phản đối nếu chiến thuật hoặc thiết kế robot TR/BR chưa tối ưu cho mục tiêu vô địch, kiểm tra rủi ro lệch máy cá nhân ↔ máy giảng viên, rà soát câu hỏi cần hỏi giảng viên).
3. Tổng hợp phản biện thực tế của Astra High trình lại cho chủ dự án (nếu Astra đề xuất thay đổi lớn đối với phạm vi đã duyệt thì trình duyệt lại trước khi triển khai phần thay đổi).

---

*Tài liệu được lập bởi Antigravity Orchestrator Neon High — Chế độ Codex Quota Fallback (`ASTRA REVIEW PENDING`). Dừng tại cổng phê duyệt của chủ dự án (`PLAN ONLY`).*
