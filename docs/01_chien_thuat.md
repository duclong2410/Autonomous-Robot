# Thuyết minh chiến thuật thi đấu

Mỗi đội có Transporter Robot (TR) ở Ground và Builder Robot (BR) phụ trách xây. Trong lượt mô phỏng một tháp, TR giao hai Earth từ Storage và một Sky từ Ground Shared qua Transfer. BR xây theo thứ tự Earth đáy, Earth giữa, Sky ngửa màu đội. BR lên L1 trước để rời đường dốc trước chuyến giao đầu tiên.

## Một tháp trên L1

| Bước | TR | BR |
|---|---|---|
| Khởi đầu | Rời ô xuất phát, lấy Earth | Lên dốc, qua cửa Transfer vào L1 |
| Giao Earth | Mang từng khối, dừng tại Transfer, đặt xuống rồi lùi khỏi dốc | Tìm Earth qua camera, gắp, đưa tới ô riêng, đặt lần lượt hai lớp |
| Giao Sky | Căn theo camera và depth, kiểm tra lực giữ gián tiếp qua độ mở kẹp, giao rồi rời Transfer | Xác định mặt màu, xoay bằng cổ tay, đặt Sky trên hai Earth |
| Hết thời gian | Dừng đế, giữ vị trí cơ cấu. Nếu đang mang khối, giữ kẹp để tránh thả ngoài vùng hợp lệ | Dừng đế và giữ cơ cấu. Vật còn bị giữ lúc còi bị loại khỏi điểm thao tác tương ứng |

Mỗi khối giao hợp lệ được 5 điểm một lần. Tháp đủ ba lớp trên L1 được 10 + 20 + 40 điểm. Tổng mục tiêu là **85 điểm**. Hai phần mềm điều khiển chạy độc lập. BR quyết định lấy khối dựa vào ảnh tại Transfer và lớp đang xây.

## Hai tháp và Mustika

Phương án đầy đủ ưu tiên một ô riêng và một ô chung trên L1. Hai tháp phải hoàn chỉnh đồng thời, ít nhất một tháp tại vùng L1 Shared hoặc L2 Shared, để đạt Sanctuary Mandate. Quyền lấy Mustika duy trì sau khi đạt. Chọn hai ô cùng phía để TR có thể quan sát cả hai tháp từ vị trí hợp lệ.

TR chỉ lấy bóng sau khi đã xác nhận điều kiện bằng cảm biến. Tại Transfer, TR phải giữ cho tới khi BR thực sự đỡ bóng. BR đưa bóng lên bậc L2 cao 300 mm và đặt ổn định vào hõm. Bóng hợp lệ đầu tiên còn ổn định lúc còi được 250 điểm. Sáu lần giao và hai tháp L1 cộng với Mustika cho mục tiêu **420 điểm trong 180 giây**. Đây là mục tiêu của phương án đầy đủ. Cần thử riêng việc TR quan sát hai tháp, trao bóng và leo bậc có tải trước khi xác nhận.

Trong vùng chung, tránh chạm đối phương đang thao tác. Nếu lật Sky, nâng, xoay và đặt lại đúng tháp gốc. Đặt lệch tháp hoặc làm đổ tháp có thể dẫn đến Forced Retry. Khi còn quá ít thời gian để hoàn tất một chuyến, ưu tiên bảo toàn tháp đã ghi điểm.

## Bằng chứng demo

Chiếu bản đồ và đường đi cùng thời gian mô phỏng, quay cận cảnh kẹp Earth, xoay Sky và trạng thái tháp sau khi BR rút tay. Dùng `events.jsonl` để đối chiếu mốc giao và đặt. Chấm kết quả thật từ `score.json` và công bố các sự cố Judge ghi được.
