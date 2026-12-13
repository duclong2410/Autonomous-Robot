# Bản lưu tiến độ Robocon 2027

Bản sao lưu gồm mã nguồn, cấu hình, mô hình SDF, kế hoạch đã duyệt, thuyết minh và bằng chứng từ lượt chạy gần nhất.

## Kết quả đã kiểm

- Build sạch cả 7 package. 34 test C++ và 4 test Python đạt.
- Lượt Red, seed 41, chạy hết 180 giây với mục tiêu một tháp. TR giao hai Earth và một Sky. Judge chấm 45 điểm và ghi một Forced Retry theo Điều 6.6.1 khi tháp bị đổ ở giây 149,872. Chưa đạt mốc 85 điểm.
- Bằng chứng nằm trong `artifacts/sol_m4_rgbd/`, gồm điểm, sự kiện, pose, log hai robot và video. Video AVI đã mở được bằng OpenCV.

## Việc đang dở

Kiểm tra pose của hai Earth và Sky trong đoạn 140–152 giây, đối chiếu với thao tác xoay cổ tay, đặt và rút tay của BR. Sau khi một tháp đạt ổn định, chạy lại mốc hai tháp, xác nhận trao bóng bằng cảm biến, lên L2 có tải và đặt Mustika. Gói báo cáo cuối kỳ sẽ dùng kết quả của bài chạy đã nghiệm thu.
