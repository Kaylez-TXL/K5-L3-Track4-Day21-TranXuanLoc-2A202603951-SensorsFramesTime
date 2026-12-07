# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| OpenAI Codex | Đọc đặc tả, soạn dự đoán trước khi chạy thí nghiệm, triển khai CP1–CP5 và stretch, chạy kiểm thử và soạn báo cáo từ log `2A202603951`. | Khi chạy kiểm thử toàn bộ, lần đầu pytest không đọc được thư mục tạm mặc định của Windows. Lần thử tiếp theo chỉ định thư mục tạm trong repo nhưng thiếu thư mục cha. Sau khi tạo `.work` và chạy lại với `--basetemp=.work/pytest-local`, cả 51 ca phần chính đều qua. |

Codex kiểm chứng τ theo hai phép đo trên log riêng. Với `τ = 0`, chia độ dịch dọc x của các cọc cho tốc độ odom cho 113,03 ms ở S1 và 114,28 ms ở S2. Quét sai số tái chiếu trên S1–S3 cho 113,00 ms. Sau khi bù mốc thời gian, độ dịch còn 0,24 mm ở S1 và 1,66 mm ở S2. Có thể lặp phép đối chiếu bằng `python run.py all` rồi xem `world_shift_tau0`, `world_shift_tau_est` và `tau_ms`. [Kết quả CP5](../results/cp5_time.json)

## Việc tốn nhiều thời gian nhất

Trong phần triển khai chính, CP5 có nhiều bước phụ thuộc nhau nhất. Mốc đúng là `scan_stamp − τ + t_rel`, còn ảnh dùng `t_meas`. Để kiểm dấu của τ, có thể lần theo một cọc cố định trong S1. Nếu dùng pose muộn khi xe đang đi tới, cọc bị dời thêm theo +x trong hệ thế giới. Trừ τ khỏi timestamp LiDAR làm độ dời đo được giảm về gần 0.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp do driver ghi bằng một log có pha đứng yên rồi quay tại chỗ. So `t_meas` với `t_recv` của camera, vẽ cost theo τ và kiểm tra đáy có lặp lại ở nhiều lượt quay hay không. So độ thẳng tường trước và sau deskew để kiểm tra kết quả ở cấp từng vòng quét.
