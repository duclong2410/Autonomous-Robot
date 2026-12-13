# Kế hoạch đồ án robot tự hành ABU Robocon 2027

**Astra · Phase 1 · Bản để nhóm duyệt trước khi triển khai · 13/12/2026**

Đề xuất mô phỏng một đội gồm hai robot tự hành trong Gazebo Harmonic. TR thu gom và vận chuyển. BR xây tháp, lật Sky và đặt Mustika. Mỗi robot dùng cảm biến và máy trạng thái riêng. Đích đầu tiên là **85 điểm** từ ba lần giao khối và một tháp L1. Đích đầy đủ là **420 điểm trong 180 giây** từ sáu khối giao hợp lệ, hai tháp L1 và Mustika. Đây là mục tiêu thử nghiệm trong trận một đội, chưa có kết quả chạy.

Ưu tiên chứng minh ba việc khó ngay từ đầu — TR thấy được cả hai tháp từ vị trí hợp lệ, BR leo bậc 300 mm khi giữ bóng, và hai cơ cấu trao bóng mà bóng luôn có điểm đỡ. Nếu một việc chưa đạt, giữ được bản demo tính điểm theo từng khối và báo rõ phần còn thiếu. Chỉ bắt đầu M1 sau khi người dùng duyệt. Toàn bộ lệnh, thư mục và số liệu nghiệm thu bên dưới là đề xuất cho giai đoạn sau. Phạm vi hiện tại không bao gồm cài gói, tác động robot thật, nạp firmware hay nộp bài ra ngoài.

## 1. Đề bài, sân và luật cần mã hóa

### 1.1. Bài cuối kỳ và căn cứ

Nhóm môn học có 3–5 người. Đề yêu cầu nhìn và phân loại vật, vừa dựng bản đồ vừa định vị (SLAM), tìm đường (Path Planning), bám đường và tránh va chạm (Navigation), cuối cùng gắp, nhả, xếp và lật bằng cơ cấu có phản hồi. Video phải cho thấy từng thuật toán tác động đến quyết định của robot. Một trận có bảng điểm, nhật ký, bản đồ và ảnh chồng kết quả sẽ làm bằng chứng chung cho báo cáo, code và demo.

Theo đề môn học, nộp báo cáo nhóm được +0,5. Điểm thi đấu lần lượt là vô địch +2, nhì +1,75, hai giải ba +1,5, bốn giải khuyến khích +1, ngoài top 8 có điểm +0,75, không ghi điểm +0,5. Vì vậy, cần hoàn thiện nhánh giao được một khối (+5 điểm trận đấu) sớm, lưu bản demo trước khi tối ưu Mustika. Các mốc 5/85/170/420 là điểm trận, không tự quy đổi thành điểm môn. Điều 10 về thành phần đoàn ABU không thay thế quy định nhóm của lớp.

**Nguồn đối chiếu** gồm [chủ đề The Pursuit of Mustika Nusantara](https://aburobocon2027.id/theme/), [Rulebook và Appendix V1.1, tháng 10/2026](https://aburobocon2027.id/rulebook/) đã đọc từ hai bản trích xuất kèm đề và kiểm tra trực tiếp bản vẽ PDF. Tham chiếu chính là Rulebook Điều 2–9, 11–14, Hình 4 và Appendix §1–3, Hình 2.1, 3.1–3.10, ảnh sản phẩm trang 10. Khi có khác biệt, Rulebook ưu tiên theo Appendix §1.3. [FAQ chính thức](https://aburobocon2027.id/technical/) đang để “To Be Confirmed” khi đối chiếu. [Video đề bài](https://www.youtube.com/watch?v=mByWoyuU7bo) chưa xem được trực tiếp, nên không suy diễn thêm luật từ video. Khi chốt phiên bản thi, ghi ngày, phiên bản, mã băm PDF và các điều chỉnh riêng của lớp vào tài liệu truy vết.

### 1.2. Kích thước và tọa độ dựng sân

Quy ước nhìn từ trên như Appendix Hình 3.1. Gốc đặt tại tâm sân trên mặt Ground. Trục +x sang Blue, +y hướng Storage, +z lên trên. Bảng dùng **mm**, tọa độ suy từ đường kích thước. SDF, TF2 và thuật toán dùng m, rad, giây. Dựng phía Red rồi phản xạ x cho Blue, đổi hướng quay và màu tương ứng. Kiểm đối xứng bằng tọa độ góc, không lấy pixel làm thước đo.

| Hạng mục | Kích thước và vị trí danh định | Bản vẽ |
|---|---|---|
| Sân, Ground | 11.000 × 11.000, x và y từ −5.500 đến +5.500 tính từ mặt trong biên. Mỗi nửa rộng 5.500. Ground z = 0. | 3.1, 3.2 |
| Start/Retry | Hai ô mỗi đội 700 × 700 cách nhau 100, sát biên dưới. Tâm Red (−5.150, −5.150) và (−4.350, −5.150). Được chọn robot cho mỗi ô. | 3.2a |
| Storage | 2.000 theo x × 1.000 theo y, tâm Red (−4.500, 5.000). Xếp 20 Earth thành 5 × 2 cột, mỗi cột hai khối, chừa khe lấy hàng. | 3.2b |
| Ground Shared chứa Sky | 1.200 × 1.200, tâm (0, −4.250), cách biên dưới 650. Lưới 5 × 5, ô 200, lề 100. Có 12 khối ở ô xen kẽ, bỏ tâm. | 3.2c, Rulebook H.4 |
| Ground Shared chứa Mustika | 1.000 × 1.000, tâm (0, 4.250), cách biên trên 750. Mustika Pillar ở tâm, Ø270 cao 500, miệng Ø180 sâu 100. | 3.2d, 3.5 |
| L1 | Khung ngoài 6.000 × 6.000, mặt sàn z = 600. Lan can nằm trong đường bao, sàn hữu ích 5.940 × 5.940. Lối giữa L2 và mặt trong lan can rộng 1.470 trước khi trừ vật cản. | 3.3, 3.9 |
| Transfer | Mỗi bên một sàn 1.000 × 1.000 tại cao độ 600, ngoài cạnh L1, tâm Red (−3.500, −1.300). Cửa vào L1 tại x = −3.000, y từ −1.800 đến −800. | 3.3, 3.7 |
| Ramp và Stairs | Cùng dải x từ −4.000 đến −3.000 phía Red, rộng 1.000. Dốc từ y = 2.700 xuống −800 theo hướng leo, hình chiếu ngang 3.500, cao 600, góc atan(600/3.500) ≈ 9,73°, chiều dài mặt ≈ 3.551. Cầu thang từ y = −2.700 đến −1.800, ba mặt bậc dài 300, bốn lần nâng 150 tính cả mép Transfer. Hai đầu cách góc L1 300. | 3.3, 3.7–3.8 |
| L1 Retry | 700 × 700 mỗi đội sát mặt trong lan can phía Storage, tâm Red (−1.850, 2.620). | 3.3 |
| L1 Shared và Building Spots | Hai vùng 1.000 theo x × 750 theo y, tâm (0, ±2.595). Sáu ô xanh lá 500 × 500 gồm bốn ô riêng ở (±2.720, ±2.720) và hai ô chung ở (0, ±2.720). Khoảng giữa mép vùng chung và L2 bằng 720. | 3.3, Detail A |
| L2 Shared | Toàn sàn 3.000 × 3.000, z = 900, cao hơn L1 đúng 300, không có bậc phụ. Bốn ô 500 × 500 ở (±1.250, ±1.250). Central Pillar tâm (0, 0), Ø270 cao 800 trên L2, đỉnh z = 1.700, miệng Ø180 sâu 100. | 3.4–3.6 |
| Biên và vách | Biên ngoài dày 50, cao 100. Vách giữa Ground, vách giữa L1 và lan can L1 đều dày 30, cao 50. Vách giữa ngắt tại hai vùng chung Ground, hai vùng chung L1 và L2. Trên L1 mỗi đoạn giữa dài 720. Lan can chỉ mở tại hai Transfer, cách hai đầu lần lượt 1.200 và 3.800. | 3.9–3.10 |

Mỗi vật thể có ID duy nhất chỉ dành cho trọng tài. Earth là hộp carton ba lớp đỏ hoặc xanh của đội, cạnh 350 ±5%, khoảng 600 g ±20%. Sky là hộp carton ba lớp cạnh 200 ±5%, khoảng 220 g ±20%, hai nửa đỏ và xanh, hai mặt đối diện thuần màu. Mặt bên có cả hai màu. **Hình 4 cho thấy mặt trên lúc xuất phát có hai màu**. Lưu hướng vệt chia theo từng ô, cần xoay 90° để chọn màu lần đầu và 180° để đổi mặt thuần khi lật. Mustika là bóng Mikasa V300W số 5, Ø xấp xỉ 210, chu vi 650–670, nặng 260–280 g, màu gốc vàng và xanh. Áp dụng dung sai sản xuất chung ±5% khi không có chỉ dẫn khác (Điều 13.2), không nới giới hạn kích thước robot. Bộ thử biến thiên phải giữ cấu hình ban đầu hợp lệ, tránh tạo các hộp chồng lấn.

Để tái tạo Hình 4, đọc hàng từ +y xuống −y và cột từ Red sang Blue. Mỗi chữ chỉ phía có nửa **đỏ** theo trục sân, nửa xanh ở phía đối diện. Dấu chấm là ô trống. Tâm hàng và cột cách nhau 200 mm.

~~~text
 +y   .   −x   .   −y
  .  +x    .  +x    .
 −y   .    .   .   +y
  .  −x    .  −x    .
 +y   .   +x   .   −y
~~~

### 1.3. Điều kiện hợp lệ và cách tính điểm

- **Trước trận và di chuyển** (Điều 3.2, 4.1–4.3, 6.1, 11). Có 60 giây chuẩn bị. Mỗi robot thu gọn trong một ô, kể cả cảm biến. TR có thể điều khiển tay theo luật nhưng đề xuất tự hành. TR ở Ground phần mình, vùng chung hợp lệ, tuyến tiếp cận và Transfer của đội. Bất kỳ phần nào của TR vượt sang L1 ngoài Transfer hay L2 đều phạm luật. BR hoàn toàn tự động, chỉ tiếp xúc Ground khi đi lên L1 qua dốc/thang hoặc khi Retry. Sau đó BR hoạt động tại Transfer, L1 và L2. Kiểm tra hình chiếu đứng mọi bộ phận, cấm qua phần riêng đối thủ.
- **Mang và giao** (3.4, 4.4). TR tối đa 3 khối, BR tối đa 2. Robot mang Mustika không mang khối nào. Nâng khỏi sàn trước khi di chuyển, cấm kéo, đẩy hay trượt khối đến Transfer hoặc ô xây. TR không được đặt vật lên Transfer khi còn chạm Ground. Khối có thể đặt xuống trong Transfer hoặc trao tay. BR chỉ chạm vật nhận trong phạm vi này kể cả khoảng không phía trên. Nếu hai robot tiếp xúc khi trao, phần tiếp xúc phải nằm trong Transfer.
- **Xây và lật** (3.5). BR đặt Earth đáy → Earth giữa → Sky phẳng với mặt trên thuần màu. BR phải hiện diện vật lý trên L2 khi đặt Sky lên tháp L2. Earth đúng chỗ của đối thủ được bảo vệ. Chỉ chỉnh Earth của mình khi phía trên không có khối đối thủ. Tháp chung có thể do hai đội cùng xây. Chỉ nhấc Sky khỏi tháp để lật rồi trả đúng tháp. Đổi điểm khi hoàn tất lật. Nếu mặt hợp lệ sau đó bị xoay thành mặt không thuần, giữ điểm cho màu hợp lệ cuối (3.5.6), lưu riêng trạng thái mặt đang thấy.
- **Sanctuary Mandate** (3.6, 4.5). Cần đồng thời có ít nhất hai tháp hoàn chỉnh mang màu đội trên cùng, trong đó ít nhất một ở L1 Shared hoặc L2 Shared. Màu Sky quyết định đội hoàn tất tháp dù Earth thuộc đội khác. Quyền được giữ vĩnh viễn sau khi đạt. TR chỉ được **lấy** Mustika sau mốc đó. Mỗi đội chỉ giữ một bóng. TR chỉ nhả trực tiếp tại Transfer khi BR đã đỡ, cấm chạm sàn. BR mang lên L2 và thả ổn định vào hõm Central Pillar. Trọng tài cấp lại bóng ở trụ dưới khi an toàn cho tới lần đặt thành công đầu tiên. Chỉ bóng đầu tiên đó hợp lệ, các bóng khác bị loại và dọn khi an toàn. Trận vẫn kéo dài 180 giây.
- **Khóa điểm** (4.6, 8–9). +5 cho mỗi Earth/Sky được TR thả và nằm trọn trong lăng trụ Transfer, chỉ một lần cho một ID. Điểm đã ghi được giữ sau khi BR lấy hoặc khối bị loại theo luật. Không cộng +5 cho bóng. Điểm Earth thuộc đội đặt từng khối, không đổi chủ khi lật Sky. Tại còi, dừng ngay và chụp trạng thái đúng giây 180. Vật còn được robot chạm, giữ hoặc đỡ không tính điểm nhiệm vụ tương ứng. Không tính khối sai ô, sai trình tự, bị hất ra chưa được phục hồi hoặc đưa tới bằng cách đẩy.

| Điểm khi từng lớp hợp lệ | Earth đáy | Earth giữa | Sky | Cả tháp cùng đội |
|---|---:|---:|---:|---:|
| L1 riêng hoặc chung | 10 | 20 | 40 | 70 |
| L2 chung | 20 | 40 | 80 | 140 |

Tổng = 5 × số ID giao thành công + điểm từng lớp hợp lệ + 250 nếu đội đã đạt Mandate và đặt Mustika hợp lệ đầu tiên, bóng còn ổn định lúc còi. Khi bằng điểm, xét lần lượt đội đặt Mustika, số Sky đang ngửa đúng màu trên tháp, tổng số khối đặt đúng trên L2, rồi L1, cuối cùng trọng tài quyết định theo kỹ thuật và tinh thần thi đấu. Lưu cả đội đặt từng vật và màu hiện tại để đối soát hai tiêu chí đếm khác nhau.

### 1.4. Xử lý lỗi, Retry và dừng

| Tình huống | Cách xử lý theo V1.1 |
|---|---|
| Failure, Điều 5.1.4 | Earth chạm sàn ngoài Storage, Transfer, Building Spot kể cả khi còn kẹp, hoặc đặt sai trình tự. Loại khối, dọn khi an toàn, giữ điểm giao đã có. Riêng Failure này không buộc Retry. |
| Forced Retry, Điều 6.1–6.4 | Dừng robot vi phạm vùng, vượt tải, mang khối cùng bóng hoặc phạm luật Sky. Loại phần vượt tải lấy sau cùng, giữ số khối được phép. Bóng rơi theo 6.2 bị loại và cấp lại theo 3.6.6, áp dụng quy tắc chung mở đầu Điều 6 cho vi phạm. Bóng đang cầm khi Retry bị thu hồi, không phát thêm một Retry lặp. |
| Sky, Điều 6.3 và 3.5.8 | Rơi, bị đẩy ra ngoài Ground Shared, chạm sàn ngoài vùng cho phép kể cả khi kẹp hoặc đặt sai lớp dẫn đến Forced Retry và loại Sky. Nhiều Sky ra ngoài cùng sự cố chỉ loại một, trả những khối khác về ô trống an toàn. Sky đang lật bị rơi hoặc chuyển tháp dẫn đến Forced Retry và phục hồi tháp gốc, không loại Sky đó. |
| Cản trở, đổ tháp, Điều 6.5–6.6 | Gây cản trở rõ ràng khi đối phương thao tác ở vùng chung bị Forced Retry theo phán quyết. Làm sập tháp hoặc bật khối khỏi ô thì Retry kể cả vô ý, cả hai robot cùng chạm tháp lúc đó đều phải Retry nếu thuộc hai đội. Phục hồi đúng ID, thứ tự, màu trước sự cố, loại khối đang đặt. Làm lệch Mustika đã đặt cũng phải Retry và phục hồi bóng. |
| Disqualification, Điều 7 | Đội thua, điểm về 0 nếu cố ý phá hoại, gây nguy hiểm, phi thể thao gồm cố tình làm hỏng hiệu lực Sky, hoặc người chạm trái phép. Các trường hợp cần xác định ý đồ, cảnh cáo hay quyền can thiệp phải có quyết định của trọng tài. |

Retry tự nguyện do đội trưởng yêu cầu, chỉ bắt đầu khi trọng tài xác nhận. TR về Start/Retry. BR được chọn về Start/Retry hoặc L1 Retry nếu từng vào hoàn toàn L1. Có thể giữ Earth/Sky hợp lệ đang mang. Vật đã đặt đúng không còn bị chạm giữ nguyên. Tránh cản đối thủ, tiếp tục tính giờ trận. Sau khi được phép, mô phỏng thao tác bật lại start switch, BR tự định vị lại theo cảm biến và hai giả thuyết điểm xuất phát. Không nạp pose hay nhiệm vụ mới vào BR.

## 2. Kiến trúc đề xuất cho máy hiện có

### 2.1. Một thế giới vật lý, hai hệ điều khiển độc lập

~~~text
Gazebo Harmonic 8.16.0, SDF, vật lý, cảm biến
  ├─ bridge TR ↔ /red/tr  → Vision + SLAM → planner → FSM → bộ điều khiển TR
  ├─ bridge BR ↔ /red/br  → Vision + SLAM → planner → FSM → bộ điều khiển BR
  └─ pose + tiếp xúc + thời gian → Match Judge → điểm, sự kiện, replay, video
                                      └─ thao tác trọng tài được phép trên sân
~~~

- **Tách kênh theo Điều 11.11.** Hai tiến trình C++ có namespace, ROS_DOMAIN_ID, TF2, bộ nhớ, log và bridge riêng. Đổi màu bằng cấu hình trước trận. Các bridge ánh xạ tường minh, một chiều cho từng luồng. Mỗi robot chỉ đọc cảm biến của nó, encoder, tiếp xúc cơ cấu của nó đã lọc bỏ tên thực thể, nhịp thời gian mô phỏng thuần túy tương đương đồng hồ nội bộ và sự kiện hợp lệ. Chỉ gửi lệnh cho cơ cấu của nó. Cấm topic liên robot, TF dùng chung, file chia sẻ trạng thái, service hỏi điểm, đọc pose thế giới, dùng đèn, cử chỉ, thời gian chờ hoặc cách xếp vật nhằm mã hóa tín hiệu. Không cho node tự hành truy cập trực tiếp Gazebo Transport. Tách công cụ xem ảnh, log và điểm sang luồng chỉ đọc.
- **BR chỉ nhận start switch và Freeze/Resume** do người được phép thực hiện theo 11.4, 11.19, kể cả start lại khi Retry được chấp thuận. Dùng cổng điều khiển ưu tiên cao đóng băng mọi cơ cấu chuyển động, giữ phanh và lực giữ tải, dừng bộ phát quỹ đạo, không đóng băng thế giới. Resume phải được phép, kiểm tra lại tải, pose và đường trước khi tiếp tục. Lúc Forced Retry, mô phỏng hành động dừng của người theo hiệu lệnh, thu hồi và đặt robot đúng ô bằng bộ quản lý sân. Không truyền nguyên nhân lỗi hay vị trí đối thủ cho BR. Dừng khẩn cấp trong simulator tách biệt Freeze. Nếu sau này có robot thật, Điều 12.2 yêu cầu nút STOP đỏ nối cứng tại từng robot, cần phạm vi và phê duyệt riêng.
- **Nền tảng.** C++17, g++ 15, CMake/CTest, colcon với ament_cmake, rclcpp, TF2, OpenCV 4.10 C++, Eigen 3.4, yaml-cpp. Dùng message đã biên dịch sẵn. Một executable điều khiển cho mỗi vai trò, ghép các thư viện thuật toán bằng cấu trúc C++ nội bộ. Tránh sinh binding Python. Python 3.14 chỉ dùng thư viện chuẩn để quản lý tiến trình, tạo fixture, cùng NumPy/OpenCV/pytest để chấm offline. Không dựa vào rclpy, ros2 CLI hay ros2 launch do khác ABI 3.12/3.14.
- **Khởi chạy.** Supervisor gọi thẳng `/usr/bin/gz sim`, `/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge` và binary đã cài trong workspace với `--ros-args --params-file ...`. Sau khi source ROS, ghép `/usr/share/gz` vào đầu GZ_CONFIG_PATH và giữ đường dẫn có sẵn. Tách môi trường thư viện của Gazebo hệ thống khỏi ROS vendor nếu xung đột. Kiểm tra bridge từng kiểu dữ liệu, chờ đủ ảnh, scan, IMU, encoder, TF và clock rồi mới cho phép start. Giám sát mất dữ liệu, thoát lỗi, timeout và thu dọn tiến trình con. Không lấy giờ thực làm đồng hồ trận.
- **Gazebo không đòi thêm SDK.** Đã thấy plugin DiffDrive, JointPositionController, JointStatePublisher, PosePublisher, Contact, IMU và Sensors. Chưa thấy header phát triển gz-sim8 trong các đường dẫn đã kiểm tra. Dùng SDF cùng plugin có sẵn. Chạy Judge như tiến trình C++ riêng với gz-transport13 và gz-msgs10 hệ thống, quan sát pose từng link, contact, joint và world stats. Nếu phụ thuộc thư viện vendor khác ABI, cô lập binary và môi trường. Kiểm tra khả năng quan sát từng bước tại M1. Dùng cơ chế bước đồng bộ và đánh dấu thiếu dữ liệu, không kết luận sạch lỗi từ log bị khuyết.
- **Dữ liệu nội bộ.** Tên tương đối `scan` (LaserScan), `rgb/image`, `depth/image`, `camera_info`, `imu`, `joint_states`, `odom` (Odometry), `detections` (Detection3DArray), `map/{ground,l1,l2}` (OccupancyGrid), `plan` (Path), `cmd_vel` (Twist). TF2 theo chuỗi `map → odom → base_link → sensor/arm` riêng. SLAM tự phát bản đồ có transient local, xuất PGM/YAML. Không cần nav2_map_server, slam_toolbox hay cv_bridge. Có thể so sánh Nav2 C++ sau khi bản cơ sở đạt, tránh phụ thuộc thêm vào bringup và lifecycle lúc đầu.
- **Ngân sách máy 14 GiB RAM, không NVIDIA.** Bắt đầu với 320 × 240 RGB-D 10 Hz mỗi robot, LiDAR 360 tia 10 Hz, IMU/encoder 50–100 Hz, vòng điều khiển 50 Hz tính theo giờ mô phỏng. Hàng đợi ảnh ngắn, bỏ frame cũ, dùng ROI khi căn chỉnh. Bước vật lý đề xuất 2 ms, giảm còn 1 ms khi thử độ ổn định. Chạy server không GUI cho bộ test, kiểm tra đồ họa tích hợp/EGL trước, nếu cần dùng DISPLAY hiện có với server không mở GUI. Giảm tốc độ thời gian thực và tải hiển thị trước khi giảm tần số điều khiển. Mục tiêu RAM toàn phiên dưới 11 GiB, build hai job, tắt RViz khi đo.

### 2.2. Mô hình SDF và cơ cấu có thể kiểm chứng

**Sân.** Sinh hình học từ bảng kích thước, tách collision khỏi lớp màu phẳng để tránh gờ vô tình. Dùng bản vẽ riêng làm fixture đối chiếu. Tạo mặt dốc liền mép, bậc thật, lan can có cửa, trụ có đáy và vành ghép thành hõm rỗng. Một hộp Sky có một collision và hai phần visual. Bóng có bề mặt vàng xanh. Khai báo quán tính, khối lượng, ma sát, độ nảy và giới hạn lực. Thử thả hộp, cân bằng tháp, giữ bóng trên dốc và trong hõm trước khi tối ưu chiến thuật.

| Nhóm vật liệu theo Điều 14 | RGB Red / Blue hoặc RGB chung |
|---|---|
| Ground và Storage | (240,210,210) / (170,210,230) |
| Start/Retry và L1 Retry | (223,34,34) / (50,0,255) |
| Ramp | (200,150,140) / (130,180,200) |
| Stairs và L1 riêng | (235,180,160) / (150,215,220) |
| Transfer | (245,170,60) / (60,170,245) |
| Ground Shared và L1 Shared | (245,240,200) |
| Building Spot cả hai tầng | (40,100,50) |
| Sàn L2, vách bên L1/L2, lan can L1 | (190,190,185) |
| Hai trụ, biên ngoài, vách giữa | (100,62,0) |

Sàn và vách gỗ sơn nước, trụ PVC nắp gỗ sơn dầu. Dùng RGB/255 cho màu vật liệu quy ước, hiệu chuẩn lại từ ảnh đã chiếu sáng. Theo Điều 14, Storage cùng màu Ground dù sơ đồ vẽ khác. Màu hộp lấy gần đúng từ ảnh Appendix, không gán RGB quy phạm cho hộp. Chạy thêm kịch bản thay ánh sáng và sắc độ.

**Khung gầm và thao tác.** Chọn diff-drive với bánh phụ có tiếp xúc vật lý, trục bánh có encoder, hãm khi dừng. Đề xuất kích thước thu gọn mỗi robot khoảng 620 × 560 × 650 mm, TR khoảng 24 kg, BR khoảng 30 kg để dự phòng 6 kg. Kiểm tra từng link, cả cơ cấu gấp và cảm biến ở mọi trạng thái. Giới hạn lúc đầu 700 × 700 × 700, khi mở 1.400 × 1.000 × 1.200 theo dài × rộng × cao, tổng hai robot và phụ kiện tính theo 11.8 ≤60 kg. Mỗi robot có LiDAR 2D đặt thấp, RGB-D trên cột nâng có pan/tilt, IMU, encoder, cảm biến kẹp và tiếp xúc.

- TR dùng cột trượt và tay vươn ngang có hai tầng má kẹp độc lập ôm hai Earth cùng cột, mỗi tầng thực sự đỡ một khối. Có thể thay bằng một khối mỗi lượt nếu thử tải đôi thất bại, sau đó phải đo lại thời gian. Hai vị trí giữ Sky nhỏ trong giá có chặn và má kẹp. Chỉ mang từng loại theo chuyến. Kẹp mềm ôm bóng khi giá đã rỗng. Kiểm chiều rộng kẹp tại Storage với khe thực tế, ưu tiên cột ngoài. Không đưa càng xuyên đáy hộp.
- BR dùng trục nâng, tay trượt, kẹp song song có má đàn hồi mô phỏng bằng ma sát và giới hạn lực, cổ tay xoay theo trục ngang, có thể đổi hướng tiếp cận bằng yaw. Tâm gắp danh định theo sàn ở 175, 525, 800 mm cho ba lớp. Nâng vượt mặt đỡ rồi hạ chậm. Mục tiêu tâm bóng khi vượt vành trụ L2 cao trên 905 mm so với sàn L2, kiểm tra cả chiều cao má kẹp và cột. BR nhận bóng bằng nôi mở hai phía, có chặn và kẹp dưới, chừa lối rút cho TR.
- **Ground → L1.** Cho BR đi trước qua dốc rồi rẽ vào L1, TR dùng dốc hai chiều. Bám tim dốc, hạ tải, kiểm soát pitch, trượt bánh và khoảng dừng. Ở đỉnh, xác nhận các bánh nằm trên sàn Transfer, dừng, mở cơ cấu về phía L1 và giữ toàn bộ TR trong biên hợp lệ. Ưu tiên tay trượt ngang để khỏi quay cả thân khi đang chở cột. BR đứng trong L1, chỉ đưa đầu gắp vào cửa. Cầu thang là vật cản với cấu hình mặc định.
- **L1 → L2.** Thử BR có hai cặp chân nâng trượt đứng kèm bánh dẫn động và xe con đỡ bụng. Chọn đoạn giữa cạnh bên L2 trống, căn vuông góc. Khóa bóng thấp. Chân sau và xe con trên L1 tạo vùng đỡ khi nâng cặp trước. Vươn bánh trước qua gờ, hạ tới khi có tải trên L2. Dùng bánh trước và chân sau nâng thân gần ngang với hành trình hữu ích khoảng 330–360 mm. Thu xe con, lăn tới khi vùng đỡ trên L2 bao trọng tâm, lần lượt thu và đưa cụm sau lên. Kiểm tra tiếp xúc, pitch/roll, hình chiếu trọng tâm **kể cả tải** nằm trong đa giác đỡ với biên mục tiêu 30 mm, giới hạn kích thước và hành trình từng bước. Thiếu điểm đỡ thì dừng và lùi về trạng thái còn tựa chắc. Thử chiều xuống riêng trước khi cho phép quay lại L1.
- **Điều kiện công nhận.** Chuyển động do bánh, khớp, trọng lực và tiếp xúc, có giới hạn lực, vận tốc và mô-men. Không đổi pose robot/vật để gắp hay leo, không hàn vật từ xa, không tạo dốc ẩn, không tắt va chạm. Nếu chân nâng chưa ổn, thử cụm tay đòn có bánh chủ động và làm lại cùng bài thử. Nếu vẫn thất bại thì giữ bản L1, ghi FAIL mục tiêu Mustika. Chỉ thủ tục trọng tài và khởi tạo fixture được phép đặt lại thực thể, mọi lần đều có log.

## 3. Bốn phân hệ và chiến thuật 180 giây

### 3.1. Xử lý ảnh — từ pixel đến tọa độ gắp

1. Đồng bộ RGB, depth, CameraInfo và TF tại thời điểm ảnh, sai lệch mục tiêu ≤30 ms. Bọc Image thành cv::Mat với đúng encoding, step, endian và vòng đời buffer. Chuyển RGB/BGR có kiểm tra. Chuẩn hóa depth 16UC1 mm hoặc 32FC1 m, bỏ NaN và khoảng ngoài dải. Xác nhận hai ảnh đã đăng ký, nếu khác hệ camera thì tái chiếu bằng ngoại chuẩn.
2. Hiệu chuẩn HSV/Lab từ bộ ảnh huấn luyện riêng theo ánh sáng. Tách hai khoảng hue đỏ, xanh lam, xanh lá và vàng. Lọc mở/đóng, contour, đa giác, hình chữ nhật xoay, tỉ lệ cạnh. Dùng RANSAC tách mặt sàn, mặt hộp, lọc điểm biên. Với độ sâu Z, tính X = (u−cx)Z/fx, Y = (v−cy)Z/fy, đổi sang base_link và map. Dùng kích thước 3D, cao độ và vùng để loại màu sàn, Start, Transfer trùng màu vật.
3. Earth và Sky phân biệt theo cạnh đo được và mặt màu. Tính pháp tuyến mặt trên so với trọng lực, phân loại đỏ, xanh, hai màu hoặc chưa rõ. Ước lượng trục chia màu từ ảnh nhiều góc để chọn chiều xoay 90°/180°. Mustika dùng blob vàng–xanh, Hough circle làm gợi ý, khớp mặt cầu từ depth và kiểm tra đường kính, vị trí tương đối của vành đỡ. Không phụ thuộc ảnh màu của duy nhất một góc bóng.
4. Tìm ô xanh 500 mm, ước lượng tâm và góc trong mặt sàn. Khi bị che, dùng cạnh ô còn thấy và bản đồ riêng được cập nhật từ quan sát. Theo dõi từng ô qua các trạng thái trống, E, EE, EES đỏ/xanh, đang lật, không chắc. Đối chiếu cao độ 350/700/900 mm, các mặt bên, độ phẳng, màu đỉnh và khe hở với tay kẹp. Điểm tin cậy thấp thì đổi góc nhìn hoặc chờ, không suy ra tháp hoàn chỉnh chỉ từ một mảng đỏ.
5. Đầu ra gồm loại, pose 3D, kích thước, hướng mặt trên, độ tin cậy, thời gian và ID theo dõi cục bộ. Khi cách đích khoảng 0,4 m, chuyển sang visual servo với ảnh ROI, đo sai lệch ngang, yaw và cao độ trước từng thao tác. Dữ liệu đã cũ hoặc mất depth thì dừng tiếp cận.

### 3.2. SLAM và định vị đa tầng

- Khởi tạo từ ô xuất phát đã chọn với sai số ban đầu, không nhận quỹ đạo thật. EKF dùng vận tốc từ encoder hai bánh, gyro z và bias, ước lượng x, y, yaw, vận tốc và bất định. Lọc roll/pitch theo IMU. Loại vùng LiDAR bị cơ cấu và tải che, loại cụm động qua sai khác nhiều frame.
- Dự đoán pose từ EKF, tìm cực đại tương quan scan-to-submap quanh dự đoán theo hai mức phân giải, tinh chỉnh ICP point-to-line khi đủ cạnh. Gạt nghiệm ít điểm trùng hoặc sai số đổi đột ngột. Dùng residual và covariance để cập nhật phép biến đổi map → odom, giữ odom liên tục cho bộ bám. Chỉ ghi scan sau khi kiểm tra chất lượng.
- Với từng tầng dựng Occupancy Grid từ ô chưa biết, độ phân giải đề xuất 25 mm. Bresenham cập nhật log-odds âm cho tia tự do, dương cho điểm phản xạ, giới hạn bão hòa và bỏ hit giả ngoài tầm. Tách vật tạm khỏi nền tĩnh. Mốc hiệu chỉnh gồm mặt bên L1/L2, trụ, đường biên và góc sàn quan sát được bằng RGB-D. Tường 50–100 mm có thể nằm dưới tia quét, nên dùng thêm mép sàn từ depth, không giả định LiDAR thấy mọi lan can.
- Máy trạng thái cao độ `Ground → RampUp → Transfer/L1 → StepUp → L2` có nhánh xuống hợp lệ theo vai trò. Chuyển theo pitch có hysteresis, chiều dài di chuyển, mặt phẳng đo được, encoder chân và tiếp xúc bánh. Tạm ngừng ghi scan ngang khi đang nghiêng hoặc đang nâng. Khi ổn định, kiểm tra cao độ 0/0,6/0,9 m và khớp lại với submap tương ứng. Tăng bất định khi trượt. Nếu mất định vị, dừng ở nơi an toàn và quét lại.
- Lớp sân đã biết chỉ cung cấp ràng buộc luật và mốc danh định. Để chứng minh SLAM thực, có bài chạy từ grid rỗng với vật tĩnh thay đổi, so sánh bản đồ trước khi trộn lớp luật, so EKF thuần với EKF + scan matching. Pose thật chỉ dùng để chấm ngoại tuyến.

### 3.3. Path Planning và Navigation

- Global planner A* 8 hướng không cắt góc trên từng lớp, kết nối bằng cạnh có điều kiện tại dốc, Transfer và vị trí leo bậc đã kiểm thử. Trạng thái gồm tầng, ô, hướng khi cần quay trong khe hẹp và cấu hình tải. Chi phí gồm thời gian dự kiến, độ cong, khoảng cách mép, bất định, rủi ro chờ và chi phí leo. Làm thẳng đoạn chỉ khi toàn bộ thể tích quét an toàn. Trả Path cùng danh sách hành động chuyển tầng nội bộ.
- Costmap gồm mặt sàn khả dụng, vật cản từ SLAM, ranh luật cứng theo vai trò và giai đoạn, footprint hiện tại, đối thủ chuyển động, tháp và trụ. Cấm mọi phần robot vượt vùng Điều 6.1. Khi đối phương đang thao tác vùng chung, nhường, lùi về điểm chờ hợp lệ hoặc đổi mục tiêu theo 6.5. Bảo vệ tháp bằng bao thực hoặc nửa đường chéo ô 0,354 m cộng khoảng dự phòng thử nghiệm 0,10 m, sai số pose và phần nhô robot. Điều 6.6 không ấn định bán kính. Chỉ mở hành lang hẹp cho đầu gắp tại ô đích đã được phép thao tác, vẫn kiểm tra va chạm thân.
- Pure Pursuit điều chỉnh lookahead theo tốc độ khoảng 0,20–0,60 m. Dùng mô phỏng ngắn hạn các cặp vận tốc v, ω kiểu DWA để tránh vật chuyển động, kiểm tra quãng hãm v²/(2a) + v × trễ + dự phòng. Nếu không có vận tốc an toàn, dừng và lập lại đường. Bắt đầu thử 1,2 m/s trên sàn thoáng khi rỗng, 0,8 m/s có tải, 0,6 m/s trên dốc, ≤0,10 m/s khi căn gắp. Giới hạn gia tốc ban đầu 0,6 m/s² khi chở, giảm theo pitch và độ lệch tải. Chỉ tăng sau thử chống trượt, đổ.
- Bộ điều khiển riêng cho dock, lên dốc, qua bậc, xoay tại chỗ và lùi có kiểm tra khoảng trống. Watchdog chặn lệnh khi dữ liệu quan trọng quá hạn, robot kẹt hoặc sắp rời mặt sàn. Khôi phục bằng quan sát lại, đổi góc, lập lại đường, cuối cùng chờ thủ tục Retry nếu cần.

### 3.4. FSM nhiệm vụ và phối hợp không liên lạc

**TR** chạy vòng tự chủ `Start → Chọn nguồn → Định vị vật → Kẹp và kiểm tải → Lên dốc → Kiểm tra Transfer → Đặt → Rút tay → Quan sát lại`. **BR** chạy `Start → Lên L1 → Quan sát Transfer và các ô → Chọn lớp còn thiếu → Nhận → Di chuyển → Căn chỉnh → Đặt → Kiểm tra`. BR chỉ nhận dạng vật đã ở Transfer, nhận dạng tháp và tránh robot bằng cảm biến riêng. Nếu Transfer chưa trống, TR giữ tải ở tư thế ổn định hoặc đợi ở vị trí an toàn. Không dùng chờ theo mã, tín hiệu đèn hoặc đồng bộ trạng thái hai FSM.

**Phương án đường ngắn cho Red.** Ưu tiên ô riêng (−2,720 m, −2,720 m) và ô chung (0, −2,720 m) cùng phía cầu thang. BR chọn ô chung phía trên hoặc L2 nếu bị chiếm và đường đi hợp lệ. TR đứng ở Transfer nâng camera khoảng 1,10–1,15 m trên sàn Transfer, tức z khoảng 1,70–1,75 m, cao hơn đỉnh tháp L1 danh định 1,50 m. Thử một góc nhìn bao trùm cả hai đỉnh, kiểm tra cả thân tháp và che khuất. Chỉ chốt Mandate cục bộ khi **hai tháp cùng hợp lệ trong một khoảng quan sát đồng thời**, ví dụ ba frame liên tiếp nhìn thấy cả hai. Không cộng dồn hai lần nhìn cách xa nhau, không suy ra từ số khối giao hoặc đồng hồ. Nếu không nhìn rõ thì đổi vị trí hợp lệ trong Transfer. Nếu chưa xác nhận được, tiếp tục giao khối. Không để Judge báo quyền lấy bóng.

| Giờ mô phỏng dự kiến | TR | BR | Điểm kiểm tra |
|---|---|---|---|
| 0–105 s · Mandate | Lấy hai Sky ở mép gần Start, lên dốc sau BR, đặt vào hai vị trí còn trống. Quay về Storage lấy hai chuyến, mỗi chuyến một cột hai Earth. Quan sát hai tháp sau khi giao đủ. | Vào L1 trước, tự chọn khối khi sẵn sàng. Với từng tháp, nhấc Earth trên của cột giao làm đáy, lấy Earth còn lại làm lớp giữa, xoay Sky đúng màu rồi đặt. Ưu tiên tháp có xác suất hoàn tất cao. | Giao đủ 6 ID được 30, hai tháp L1 được 140, tổng 170. Có ít nhất một tháp chung. |
| 105–155 s · Mustika | Khi đã tự xác nhận quyền và không còn tải, xuống dốc tới trụ Ground, kẹp bóng, lên lại Transfer, đợi nôi BR đỡ chắc rồi nhả. | Khi quan sát bóng trong Transfer và tay trống, đưa nôi vào đỡ, giữ bóng, leo L2 và đặt vào hõm. | +250 nếu là bóng đầu tiên hợp lệ và giữ ổn định tới còi. Tổng mục tiêu 420. |
| 155–172 s · Điểm bổ sung | Giao thêm Earth nếu đường và thời gian cho phép, không chắn cửa. | Khi đã ở L2, ưu tiên lật Sky hợp lệ trên cùng tháp hoặc hoàn tất tháp dở nếu sẵn vật và đủ thời gian. | Tháp L2 mới đủ ba lớp đem 140 trước điểm giao. Lật thành công trên L2 chuyển 80 giữa hai đội. |
| 172–180 s · Kết trận | Ngừng nhận việc mới, đặt tải tại điểm hợp lệ nếu kịp, rút tay và hãm. | Hoàn tất thao tác an toàn, tách khỏi vật ghi điểm, đứng yên trước còi. | Mục tiêu tách tải trước 178 s. Nếu không thể thả hợp lệ, giữ an toàn và chấp nhận mất điểm vật đó. |

Đây là ngân sách cần đo. Ba chuyến khối và một chuyến bóng cần **bảy lượt dốc** của TR tính từ lần lên đầu tiên, riêng chạy đều khoảng 7 × 3,551 / 0,6 ≈ 41,4 s, chưa kể tăng giảm tốc, đường bằng và thao tác. Kiểm tra bố trí hai Sky và một cột Earth trong Transfer trên mô hình thật, ví dụ so với mép cửa vào L1, đặt tâm ở sâu 220 mm, tại các vị trí dọc cửa 150, 500 và 850 mm. Kiểm tra cả khoảng thò má kẹp và lối rút theo dung sai. Vị trí chỉ để tránh va chạm, BR phân loại lại từng vật. Nếu không đủ khoảng trống, thử thứ tự Earth → Sky → Earth hoặc đổi số chuyến. Từ M4, đo p90 từng chặng và đường găng của hai robot chạy đồng thời. Chỉ nhận việc khi p90 cộng biên hãm còn vừa thời gian. Trường hợp đối phương đặt bóng trước hoặc mất đường lên L2, chuyển sang tăng điểm giao và tháp. Chọn hành động theo điểm kỳ vọng trên mỗi giây còn lại sau khi loại mọi phương án trái luật.

**Điều khiển gắp.** Mọi thao tác có điều kiện vào, timeout và điều kiện xác nhận. Căn pose → đóng kẹp giới hạn lực → nhấc thử 30–50 mm → xác nhận tải ổn định → di chuyển → hạ đến có tiếp xúc đỡ → nhả và rút → xác nhận lại bằng ảnh. Khi lật, lưu tháp gốc, nâng đủ khoảng quay, xoay và đặt lại chính tháp đó. Khi trao bóng, TR nhận biết nôi và sự giảm tải bằng cảm biến của nó, BR xác nhận lực đỡ của chính mình. Hai bên cùng đỡ trong một khoảng trước khi TR rút. Mất bằng chứng đỡ thì giữ và căn lại, không thả theo timer.

### 3.5. Match Judge độc lập

1. Kiểm setup, kích thước, tải và vùng phân vai. Thu theo bước vật lý các pose link, tiếp xúc, lệnh cơ cấu, ID vật, đồng hồ và sự kiện trọng tài. Dựng quan hệ vật nào do robot, sàn, hộp hay hõm nào đỡ. So quỹ đạo và tiếp xúc đáy để phát hiện kéo/đẩy, phân biệt rung khi nhả với trượt có chuyển dịch. Không dùng cờ “đã gắp” do FSM tự báo thay bằng chứng vật lý.
2. Lưu sổ giao khối một lần, lớp tháp và đội đặt, màu cuối hợp lệ, trạng thái lật, ảnh chụp trước sự cố, mốc Mandate vĩnh viễn theo đội, bóng đầu tiên và lịch sử Retry. Xét ngoại lệ phục hồi tháp trước luật rơi lẻ để không phạt hai lần. Kiểm vùng bằng đa giác chiếu từng link và biên vật. Kiểm tiếp xúc mặt L2 khi đặt Sky. Mô phỏng bảo thủ yêu cầu toàn bộ bánh đỡ của BR trên L2 lúc đặt.
3. Chạy đồng hồ đến đúng bước có t = 180 s tính từ start. Ghi ảnh chụp trước mọi hành động dọn dẹp, tính từng loại điểm và hòa theo Điều 8–9. Ổn định xét trên cửa sổ trước còi, không cho phép bóng rơi vào chỗ sau còi. Ngưỡng thử ban đầu 0,3 s với vận tốc dưới 0,02 m/s, không còn robot đỡ. Ghi rõ đây là quy ước kiểm thử. Trường hợp sát ngưỡng, bóng đặt gần đồng thời, can thiệp có chủ ý hoặc cản trở chưa rõ thì gắn `NEEDS_REVIEW` kèm đoạn replay. Không tự trao chiến thắng khi hết tie-breaker định lượng.
4. Xuất `events.jsonl`, `score.json`, `metrics.json`, quỹ đạo, ảnh kiểm chứng và lý do cho từng điểm hoặc lỗi. Sự kiện gồm thời gian, đội, robot, ID, điều luật, trạng thái trước/sau. Lưu cấu hình physics, seed, phiên bản code, tần số cảm biến và tốc độ mô phỏng. Liên kết sự kiện với video. Log điểm không đi vào robot.

## 4. Repository và lộ trình Phase 2 cho Neon

### 4.1. Cây thư mục dự kiến sau khi được duyệt

~~~text
/home/long/orca/workspaces/Autonomous-Robot/robot-development/
├── README.md
├── config/                     # sân, luật V1.1, RGB, camera, TR/BR, bridge, seed
├── sim/
│   ├── worlds/                 # sân đầy đủ, bài thử dốc, bậc, giao bóng
│   ├── models/                 # SDF robot, cơ cấu, Earth, Sky, bóng và trụ
│   └── scenarios/              # trận một đội, đối thủ theo kịch bản, lỗi luật
├── src/
│   ├── robocon_core/           # thư viện C++ hình học, thời gian, dữ liệu chung
│   ├── robocon_vision/         # OpenCV RGB-D, nhận dạng, tracking
│   ├── robocon_slam/           # EKF, scan matching, grid, tầng
│   ├── robocon_nav/            # costmap, A*, Pure Pursuit, tránh vật
│   ├── robocon_control/        # đế, tay, kẹp, chân leo, freeze, watchdog
│   ├── robocon_mission/        # hai binary TR/BR và FSM riêng
│   └── robocon_judge/          # observer Gazebo, luật, điểm, replay
├── scripts/                    # preflight, supervisor, chạy bộ thử, xuất video
├── tests/                      # fixture độc lập, replay, pytest, ngưỡng nghiệm thu
├── docs/                       # chiến thuật, giải thích code, nguồn, bảng truy vết
└── artifacts/                  # kết quả theo run, bỏ qua file sinh lớn trong Git
~~~

Mỗi package C++ có package.xml, CMakeLists.txt, include, src và test. Một nguồn tham số có đơn vị rõ ràng sinh SDF và cấu hình robot. Oracle kiểm thử tọa độ, luật và điểm có bảng kỳ vọng nhập độc lập để phát hiện lỗi dùng chung. Không đưa build, install, log, video thô hoặc đường dẫn tuyệt đối máy cá nhân vào bộ code nộp.

### 4.2. Thứ tự thực hiện và điều kiện qua mốc

| Mốc | Việc Neon thực hiện theo thứ tự | Đầu ra và điều kiện chuyển tiếp |
|---|---|---|
| M1 · Nền chạy và đo | Kiểm tra ABI C++, ament, plugin, GZ_CONFIG_PATH, bridge và rendering → dựng sân đúng kích thước → cho một đế chạy bằng bánh → tách hai domain và observer → khóa clock, thu pose/contact, kiểm log từng bước. | Build sạch, một lệnh mở phiên, cảm biến hai phía có dữ liệu, đối chiếu tọa độ và chụp đúng còi. Xác nhận không cần cài gói. |
| M2 · Rủi ro cơ khí và điểm đầu | Tạo fixture tiếp xúc → thử kẹp Earth, Sky, xoay, nhả, dốc → thử sức chứa Transfer và góc nhìn TR → thử bóng trao trực tiếp, leo L2 có tải → đưa một Earth tới Transfer bằng FSM đơn giản. | Video ngắn từng bài, log lực và độ nghiêng, bảng đo thời gian, Judge ghi đúng +5. Nếu leo thất bại, giữ nhánh L1 và tiếp tục sửa trước nghiệm thu đầy đủ. |
| M3 · Cảm nhận và định vị | Thu tập ảnh nhiều điều kiện, chia seed → triển khai Vision, EKF, grid, nhận tầng → xác thực map, pose, RGB-D và quan sát Mandate. | Ảnh overlay, bản đồ dựng từ scan, bảng sai số và thử mù che một tháp. Không cho dùng pose chuẩn để điều khiển. |
| M4 · Đường đi và một tháp | Tích hợp ràng buộc luật, A*, tracking, dock và kẹp → TR giao, BR nhận và xây một tháp L1 → thử lật Sky cùng tháp → đo p90 đường găng. | Chạy tự hành được 85 điểm, demo lưu riêng. Lập bảng thời gian thực đo để sửa thứ tự chuyến hoặc tốc độ an toàn. |
| M5 · Trận hoàn chỉnh | Chạy hai FSM độc lập → hai tháp đồng thời → trao và đặt bóng → đóng băng, Retry, phục hồi → hoàn thiện Judge, thử đối thủ mô phỏng, tối ưu điểm phụ. | Mốc 170 và mục tiêu 420 có log, replay đúng 180 s, thử âm từng lỗi, xác nhận không có kênh liên lạc. |
| M6 · Bàn giao | Khóa cấu hình và seed đánh giá → chạy lại từ build sạch → tạo báo cáo, giải thích code, tài liệu tham khảo, video → đóng gói bản nộp và hướng dẫn Sol tái lập. | Manifest gồm phiên bản, lệnh, seed, kết quả cả lần hỏng, đường dẫn bằng chứng, các giới hạn. Chỉ công bố đạt khi vượt tiêu chí mục 6. |

**Phân công gợi ý cho nhóm.** Ba người lần lượt phụ trách sân và cơ cấu, Vision và SLAM, Navigation và FSM. Cùng kiểm luật, chạy test và viết phần mình. Thành viên thứ tư phụ trách Judge và kiểm thử độc lập, người thứ năm phụ trách đánh giá đối kháng, báo cáo và dựng video nếu có. Ưu tiên giữ được kết quả M4 nếu lịch lớp ngắn, không bỏ qua việc công bố phần chưa đạt M5.

### 4.3. Gói nộp Google Drive

Thư mục **TênNhóm_TênĐội**, ví dụ `Nhom20_Phantom`, dự kiến có bốn phần.

1. `01_Chien_thuat/` gồm báo cáo nhóm, phân công, sơ đồ sân, luồng TR/BR, mục tiêu điểm theo pha, nhánh khi tranh chấp hoặc mất bóng, kết quả từng seed và giới hạn.
2. `02_Giai_thich_code_va_nguon/` gồm sơ đồ node/TF, đường đi dữ liệu một lần gắp, giải thích công thức, FSM, các quyết định hiệu chỉnh, bảng điều luật → hàm → test → thời điểm video. Ghi phiên bản và liên kết nguồn ABU cùng tài liệu ROS 2, Gazebo, Eigen, OpenCV thực sự dùng, nguồn thuật toán và giấy phép tài sản.
3. `03_Code/` gồm source, SDF, config, test, README, lệnh chạy và manifest. Kiểm tra giải nén vào đường dẫn mới và tái lập một trận.
4. `04_Video_demo/` gồm trận mô phỏng đủ 180 giây liên tục, hiện giờ mô phỏng và điểm, kèm bản thuyết minh. Mở bằng góc toàn sân, chuyển sang RGB-D và mask, SLAM, đường dự kiến và đường thật, cận cảnh xoay Sky, hai tháp, trao bóng, leo bậc, còi và bảng điểm. Thêm clip riêng cho Freeze/Retry và thử lỗi. Ghi rõ mô phỏng và hệ số phát lại. Thử OpenCV VideoWriter MJPG/AVI, đọc lại kiểm frame. Nếu backend không hỗ trợ, thử recorder Gazebo hiện có hoặc ghép JPEG thành AVI MJPEG bằng thư viện chuẩn và kiểm phát. Chỉ đề xuất cài ffmpeg khi được phép nếu cần MP4.

## 5. Rủi ro và phương án giảm thiểu

| Mức | Rủi ro | Biện pháp và phương án dự phòng |
|---|---|---|
| Rất cao | BR mất ổn định khi vượt 300 mm hoặc bóng tuột | Thử sớm M2 với tải, chuyển chậm từng điểm tựa, đo tâm khối lượng, dùng nôi có chặn. Thử tay đòn bánh chủ động. Nếu chưa đạt, báo riêng kết quả L1. |
| Rất cao | TR không thấy đồng thời hai đỉnh hoặc bị BR che | Kiểm trường nhìn 3D từ Transfer, ưu tiên hai ô cùng phía, đổi góc cột camera hoặc thêm camera riêng trên TR trong giới hạn. Chặn lấy bóng khi thiếu bằng chứng. |
| Cao | Kẹp hai Earth, xếp hàng trên Transfer hoặc đổi hướng Sky bị kẹt | Kiểm dung sai cột, khoảng quét và hình học má kẹp. Đo tiếp xúc và ổn định với tải cực trị. Tách chuyến hoặc đổi thứ tự rồi đo lại toàn trận. |
| Cao | Trễ mốc 180 s | Ghi histogram từng thao tác và p90, cho hai robot làm độc lập đồng thời, rút quãng đường, tránh xoay dư. Khi hết ngân sách, giữ điểm đã có. |
| Cao | Sai ABI, thiếu header Gazebo, lỗi bridge hoặc thiếu ảnh trên iGPU | M1 kiểm binary, link, ảnh, clock. Dùng plugin có sẵn, tách môi trường Gazebo hệ thống và ROS. Giảm ảnh, chạy không GUI. Nếu thiếu dữ liệu thiết yếu thì báo rõ điểm chặn, không giả lập bằng pose thật. |
| Cao | Bản đồ trôi trên dốc, ít điểm tĩnh trên L2 | Dừng cập nhật khi nghiêng, kiểm mặt sàn và trụ, tăng bất định rồi định vị lại, dùng visual servo đoạn cuối. |
| Cao | Lỗi Judge bỏ sót va chạm, cộng điểm hai lần hoặc biến thành kênh liên lạc | Đồng bộ bước, lưu contact và ID, replay sự cố, kiểm topic/TF và cấu hình bridge, thử tiêm dữ liệu sai miền. Đánh dấu thiếu chứng cứ để xem lại. |
| Vừa | Luật lớp khác bản ABU, mã màu thay đổi hoặc video không phát được | Khóa phiên bản luật theo cấu hình, đối chiếu FAQ, hiệu chuẩn nhiều cảnh và thử mở video trên máy sạch trước khi bàn giao. |

## 6. Tiêu chí nghiệm thu Phase 3 cho Sol

Các ngưỡng dưới đây do nhóm đề xuất cho đánh giá kỹ thuật. Luật ABU quyết định điểm trận. Khóa ngưỡng, tập đánh giá và seed trước khi chạy. Báo cả số mẫu, mẫu thất bại, file chứng minh. Không chọn lại seed sau khi xem điểm.

### 6.1. Lệnh dự kiến sau khi triển khai

Chạy trong Bash ở gốc bản source sạch. Neon sẽ tạo các script và đối số này ở Phase 2. Tên `verify-*` dùng cho thư mục build mới, các lần sau chọn bộ thư mục mới hoặc bản giải nén mới.

~~~bash
set -e
source /opt/ros/jazzy/setup.bash
export GZ_CONFIG_PATH="/usr/share/gz${GZ_CONFIG_PATH:+:${GZ_CONFIG_PATH}}"
export CMAKE_BUILD_PARALLEL_LEVEL=2
python3 scripts/preflight.py --offline
colcon --log-base verify-log build --base-paths src --build-base verify-build --install-base verify-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source verify-install/local_setup.bash
colcon --log-base verify-test-log test --base-paths src --build-base verify-build --install-base verify-install --return-code-on-test-failure
colcon test-result --test-result-base verify-build --verbose
ctest --test-dir verify-build/robocon_judge --output-on-failure --no-tests=error
python3 -m pytest -q tests
python3 scripts/verify.py --suite geometry,sensors,isolation,vision,slam,planning,nav,manipulation,rules --headless
python3 scripts/run_match.py --team red --scenario solo --seconds 180 --seed 41 --headless --output artifacts/demo41
python3 scripts/verify.py --suite full_match --seeds 41,42,43,44,45 --headless
python3 scripts/verify.py --suite shared,retry,freeze,submission --headless
~~~

Các script phải trả mã khác 0 khi sai ngưỡng, thiếu file, test rỗng, còn ca chưa phán quyết hoặc dừng sớm. Chạy lại scorer offline trên cùng event log phải ra cùng điểm và thứ tự sự kiện. Không đòi hai lần mô phỏng vật lý giống từng bit.

### 6.2. Ma trận PASS/FAIL

| Hạng mục | Điều kiện đạt đề xuất |
|---|---|
| Build và unit test | Build đủ 7 package từ sạch không cài thêm, 0 lỗi link/runtime. CTest/colcon và pytest có test thực chạy, 100% PASS, không bỏ qua test bắt buộc. Đo bộ nhớ đỉnh và tốc độ mô phỏng. |
| Sân và cảm biến | Đối chiếu toàn bộ tọa độ, kích thước, 10 ô, 40 Earth, 12 Sky, 1 bóng đầu trận, màu và hướng Sky với fixture độc lập. Sai khác hình học danh định ≤1 mm, RGB cấu hình đúng bảng. Hai robot nhận đủ các luồng trong 30 s mô phỏng, không đảo timestamp. Không mất bước chấm điểm. |
| Cách ly 11.11 | 0 luồng TR↔BR, 0 subscription pose/điểm/đối thủ của bộ tự hành. Kiểm danh sách endpoint qua rclcpp, cấu hình bridge và mã nguồn. Phát dữ liệu giả ở miền khác với cùng replay cảm biến, lệnh và quyết định không đổi. Thử hai tháp xuất hiện lệch thời gian, TR không lấy bóng. |
| Vision | ≥300 frame RGB-D giữ riêng theo cảnh, ≥50 mẫu mỗi nhóm Earth, Sky, Mustika, Spot. Ghép đúng lớp và IoU 2D ≥0,5. F1 từng lớp ≥0,90. Phân biệt mặt Sky đỏ/xanh/hai màu ≥95% trên ≥120 mẫu cân bằng. Sai số tâm 3D p95 ≤25 mm trong tầm gắp 0,3–1,2 m. Không xác nhận nhầm Mandate ở ≥30 ca âm. |
| SLAM | ≥5 tuyến có quay lại mốc và chuyển tầng. ATE RMSE xy ≤0,08 m, RMSE yaw ≤4° so với ground truth đồng bộ, chỉ căn theo pose xuất phát, không fit lại toàn tuyến. IoU occupancy ≥0,75 trên phần tĩnh quan sát được với mask kiểm thử cố định, báo tỷ lệ phủ ≥80% vùng tham chiếu. Nhận đúng tầng ≥98% frame ổn định, không nhầm tầng khi cho phép thao tác. |
| Planning | ≥100 cặp đầu–đích gồm đường bị cấm và không có lối. 100% đường trả về không cắt vùng cấm theo swept footprint, ≥95% ca khả thi tìm được đường, 100% ca bất khả thi từ chối an toàn. Chi phí ≤1,10 lần Dijkstra trên cùng đồ thị, p95 thời gian lập đường ≤200 ms trên máy đích. |
| Navigation | ≥19/20 tuyến đến đích, 0 va chạm ngoài tiếp xúc cần thiết, 0 vượt biên. Sai số cuối sau dock ≤30 mm và ≤3° cho các lần thành công. Kiểm riêng tránh đối thủ, mất scan và dừng trước mép. |
| Cơ cấu | Mỗi bài gắp/nhả Earth, định hướng Sky, lật trên cùng tháp, chở qua dốc, trao bóng và leo bậc có bóng đạt ≥9/10. Lần đạt phải có bằng chứng tiếp xúc, không rơi, không vượt kích thước, không dịch chuyển phi vật lý. Tháp và bóng đứng ổn định độc lập ≥3 s trong bài thử riêng. |
| Judge và sự cố | ≥30 fixture dương/âm với điểm và quyết định kỳ vọng, 100% khớp. Bao gồm +5 duy nhất, Failure, giới hạn tải, sai vùng, đẩy, hai đội cùng xây, mặt không thuần sau lật, tháp đổ, bóng thứ hai, chạm lúc còi, từng cấp hòa và DQ. Freeze khóa lệnh chuyển động tất cả cơ cấu trong ≤1 chu kỳ 20 ms, không tự Resume. Retry giữ đúng vật và vùng, đồng hồ không quay lại. |
| Trận đầy đủ | 5 lượt một đội Red, seed 41–45, đủ 180 s mỗi lượt, seed 41 danh định. **Cả 5 lượt** không vi phạm, không Failure, không Retry, không cảnh báo chưa xử lý, không tác động ngoài nhiệm vụ, không chạm vật tính điểm lúc còi. **Ít nhất 4/5 gồm seed 41** đạt Mandate, đặt bóng đầu tiên hợp lệ và ≥420 điểm. Lượt còn lại ≥85. Công bố điểm, mốc thời gian và log từng lượt. Thiếu điều kiện nào thì FAIL mục tiêu đầy đủ. |
| Đối kháng và hồ sơ | Chạy riêng ≥3 cảnh đối thủ theo kịch bản gồm tranh vùng chung, lật Sky, đối phương đặt bóng trước. Đội thử tránh cản trở và không lấy bóng trái phép. Không áp ngưỡng 420 cho cảnh đối kháng. Đủ bốn phần nộp, video mở được và có đủ trận, người khác tái lập từ README. |

Sol ghi PASS/FAIL từng hàng và kết luận riêng cho bản một tháp và bản đầy đủ. Ví dụ, 170 điểm khi không leo được L2 vẫn chứng minh hai tháp, song mục tiêu Mustika và nghiệm thu đầy đủ đều FAIL. Các fixture cố ý phạm luật được chấm theo khả năng phát hiện và xử lý, không trộn vào chuỗi trận sạch.

## 7. Bốn câu cần chốt trước khi triển khai

1. Lớp chấp nhận demo hoàn toàn bằng Gazebo Harmonic và ROS 2 C++ trên máy hiện có, hay còn yêu cầu phần cứng hoặc trình mô phỏng khác?
2. Có thể lấy Red làm đội nghiệm thu chính và dùng cấu hình đối xứng cho Blue, hay cần nghiệm thu đầy đủ cả hai màu?
3. Phạm vi đối kháng là một đội tự hành kèm đối thủ theo kịch bản, hay cần hai đội tự hành thi trực tiếp theo giao diện chung của lớp?
4. Tên nhóm, tên đội, số thành viên và hạn nộp cụ thể là gì?

**Đề xuất duyệt** phương án mô phỏng không cài thêm gói, một đội Red đầy đủ, thử Blue đối xứng và đối thủ theo kịch bản. Trước khi có phê duyệt, công việc dừng ở bản kế hoạch này.
