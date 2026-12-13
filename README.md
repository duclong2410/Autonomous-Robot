# Robot tự hành ABU Robocon 2027

Mô phỏng một đội TR và BR trên sân *The Pursuit of Mustika Nusantara*. TR lấy khối ở Ground và giao tại Transfer. BR tự quan sát Transfer, nhận khối, rồi xây tháp trên L1. Mục tiêu kiểm thử đầu tiên là một tháp L1 hoàn chỉnh và ba lần giao, tổng cộng 85 điểm. Luật và hình học theo [Rulebook và Appendix V1.1](https://aburobocon2027.id/rulebook/).

## Chạy trên máy phát triển

Dùng ROS 2 Jazzy C++, Gazebo Harmonic với DART, CMake, colcon, OpenCV C++, Eigen và yaml-cpp. Script dùng Python 3 cùng PyYAML và gọi trực tiếp các binary C++ đã build. Các lệnh sau chạy bằng Bash từ gốc repository.

```bash
source /opt/ros/jazzy/setup.bash
export GZ_CONFIG_PATH="/usr/share/gz${GZ_CONFIG_PATH:+:${GZ_CONFIG_PATH}}"
export CMAKE_BUILD_PARALLEL_LEVEL=2
python3 scripts/preflight.py --offline
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --return-code-on-test-failure
colcon test-result --verbose
python3 -m pytest -q tests
```

Chạy bài thử một tháp. Dùng thư mục kết quả mới cho mỗi lượt để đối chiếu log và cấu hình.

```bash
python3 scripts/run_match.py --team red --scenario solo --seconds 155 \
  --seed 41 --target-towers 1 --disable-mustika --headless --rtf 2.0 \
  --wall-timeout 230 --output artifacts/m4_seed41
python3 scripts/verify_match.py artifacts/m4_seed41/score.json --seconds 155
```

Thêm `--video` để yêu cầu xuất AVI từ tiến trình mô phỏng cảm biến. `score.json` ghi điểm và số vi phạm do Judge đo. `events.jsonl` ghi từng lần giao, đặt khối và sự cố. `trace.jsonl` ghi pose thật để đối chiếu với ước lượng SLAM trong `tr_node.log` và `br_node.log`. Script nghiệm thu trả mã lỗi khi điểm hoặc số tháp chưa đủ, có vi phạm hoặc thiếu ảnh chụp điểm đúng thời gian.

## Mã nguồn

| Package | Chức năng |
|---|---|
| `robocon_core` | Mô hình sân, tọa độ đối xứng và vùng theo vai trò |
| `robocon_vision` | Phân loại RGB-D, tính pose vật và quan sát tháp |
| `robocon_slam` | Hợp nhất odometry và IMU, scan matching, lưới chiếm chỗ |
| `robocon_nav` | Costmap, A*, bám đường và căn tư thế thao tác |
| `robocon_control` | Lệnh bánh và khớp, kẹp, Freeze/Resume, trình tự leo bậc |
| `robocon_mission` | Máy trạng thái TR và BR, chạy trong hai ROS domain |
| `robocon_judge` | Thu pose từ Gazebo, chấm điểm và mô phỏng luồng cảm biến |

Trong bài chạy hiện tại, Judge suy ra việc robot giữ vật từ pose và độ cao. Vì vậy kết quả `0` vi phạm trên Judge chỉ là kết quả của bộ đo hiện tại. Để nghiệm thu toàn bộ luật cần thêm bằng chứng tiếp xúc và kiểm tra hình chiếu tay gắp. Bài một tháp tắt Mustika để kiểm riêng chu trình giao và xây. Bài đầy đủ phải xác minh hai tháp, trao bóng và đặt Mustika trong đúng 180 giây.
