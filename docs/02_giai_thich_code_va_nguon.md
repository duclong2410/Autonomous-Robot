# Giải thích code và tài liệu tham khảo

## Luồng dữ liệu hiện tại

1. `scripts/generate_world.py` và `scripts/generate_robots.py` xây sân và robot từ cấu hình. Bộ điều khiển bánh và khớp chạy bằng plugin Gazebo Harmonic, với DART giải tiếp xúc vật lý.
2. `robocon_sim_sensors` tái tạo ảnh RGB, depth và scan LiDAR bằng tia trên hình học của mô phỏng. Hai bridge chuyển luồng tương ứng vào ROS domain riêng của TR và BR. Robot nhận lát cắt cảm biến của mình.
3. `robocon_vision` tách vùng màu, khử nhiễu, chiếu depth sang 3D rồi phân loại theo kích thước và màu. Khi TR cần gắp Sky trên sàn, hàm `LocateGroundSky` giới hạn vùng quanh ô dự kiến, lấy dải điểm trên mặt trước để ước lượng vị trí ngang. `robocon_slam` dự đoán pose từ bánh xe và IMU, khớp scan vào lưới theo tầng. Khi robot nghiêng lên dốc, bộ lọc theo dõi chuyển tầng.
4. `robocon_nav` dựng costmap, tìm đường A*, bám waypoint và căn góc ở điểm thao tác. FSM trong `tr_node.cpp` và `br_node.cpp` chọn hành động và phát lệnh qua `robocon_control`. Encoder kẹp cung cấp dấu hiệu vật đang nằm giữa hai má. Sai số pose có thể làm vật lệch tâm dù kẹp khép đúng độ rộng.
5. `robocon_judge_node` quan sát pose mô phỏng qua Gazebo Transport và ghi đầu vào chấm điểm độc lập. `judge_engine.cpp` theo dõi ID được giao, các lớp tháp, màu Sky, Mandate, Mustika và vi phạm. `verify_match.py` đọc JSON kết quả để kiểm mốc 85/420 điểm và trả mã lỗi khi không đạt.

## Đọc dữ liệu khi kiểm thử

| Dấu hiệu | Nguồn | Cách đối chiếu |
|---|---|---|
| Số điểm và trạng thái Mandate | `score.json` | So số khối giao, số Sky trên cùng, điểm tháp và Mustika |
| Cảnh báo, giao và đặt khối | `events.jsonl` | Tìm điều luật, thời điểm, ID và trạng thái trước/sau |
| Sai lệch SLAM | `trace.jsonl` và log TR/BR | Ghép theo giờ mô phỏng, so xy và yaw. `lvl=2` là L1, `lvl=4` là L2 |
| Kẹp rỗng | Log TR/BR, dòng `grasp` | So độ mở hai má đã đọc với giá trị ép tới khi kẹp rỗng |
| Khối đổ sau nhả | `trace.jsonl`, trường `object_poses` | Xem chuyển động của Earth đáy và Earth giữa ngay trước sự kiện Rule 6.6.1 |

Judge hiện suy ra trạng thái giữ vật từ khoảng cách và cao độ. Kiểm đổ tháp chỉ ghi một sự cố cho tới khi thấy vật trở lại đúng vị trí. Việc phục hồi vật thể trong world và xác minh trực tiếp tiếp xúc vẫn cần thử thêm trước khi nghiệm thu đầy đủ.

## Tài liệu tham khảo

- Luật, cách đặt vật và chính sách chấm điểm theo [Rulebook và Appendix ABU Robocon 2027 V1.1](https://aburobocon2027.id/rulebook/).
- Mô hình node, message, topic và TF dùng các gói ROS 2 Jazzy. [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/).
- Mô hình SDF, cảm biến và cấu hình mô phỏng. [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/).
- Tách màu, hình thái học và xử lý ảnh bằng OpenCV. [Tài liệu OpenCV 4.10](https://docs.opencv.org/4.10.0/).
