# Bài làm thêm Day 21

## ST1 · Chiếu LiDAR lên ảnh nuScenes-mini

Chọn mẫu ở giữa mỗi cảnh trong 10 cảnh `v1.0-mini`. Với cùng điểm `LIDAR_TOP`, lần chiếu cơ sở dùng extrinsics và coi pose của xe lúc chụp `CAM_FRONT` bằng pose lúc LiDAR đo. Lần chiếu có bù đưa điểm qua hệ thế giới bằng pose lúc LiDAR đo, sau đó chuyển về hệ camera bằng pose lúc chụp ảnh. Đo khoảng cách Euclid giữa hai pixel cho các điểm nằm trong ảnh ở cả hai lần. Tốc độ ngang lấy từ độ dời ego-pose giữa hai ảnh liền trước và sau, chia cho thời gian giữa chúng. [Nguồn dữ liệu nuScenes-mini](https://www.nuscenes.org/tutorials/nuscenes_tutorial.html)

Camera chụp trước mốc LiDAR từ 33,87 đến 37,27 ms. Trung vị của 10 độ dời theo mẫu là **9,12 px**, với 2.306–3.323 điểm chung có thể so sánh trong mỗi ảnh. Ở `scene-0553`, tốc độ gần 0 và độ dời là 0,04 px. Ở `scene-1077`, tốc độ 13,04 m/s cho 20,37 px. Xu hướng tăng theo tốc độ có dao động. Chẳng hạn `scene-0061` ở 4,24 m/s cho 11,73 px, trong khi `scene-0655` ở 7,89 m/s cho 9,44 px. Độ sâu, vị trí vật thể trong ảnh và chuyển động quay của xe cũng ảnh hưởng đến phép chiếu. Số đo là mức thay đổi do bù ego-motion giữa hai mốc, chưa có nhãn pixel chuẩn để đo sai số tái chiếu tuyệt đối. [Dữ liệu 10 mẫu](../results/stretch_ST1.json) · [Đồ thị độ dời theo tốc độ](../results/fig_stretch_ST1.png)

Chạy từ gốc repo với môi trường của lab và đường dẫn tới bộ dữ liệu đã giải nén.

```powershell
.\.venv\Scripts\python.exe -m stretch.nuscenes_project DUONG_DAN_NUSCENES
```

## ST2 · Ước lượng τ từ LiDAR và odometry

Khớp đường thẳng PCA cho các điểm tường của từng vòng quét, gắn góc đường thẳng với thời điểm điểm tường có trọng số và bỏ bước nhảy modulo π. Góc tường nhìn từ LiDAR đổi ngược chiều yaw robot. Lấy chênh lệch góc giữa các vòng liên tiếp chia cho khoảng thời gian để tính tốc độ quay. Tại mỗi τ, lấy tốc độ yaw trung bình của odom trên đúng các khoảng đã tịnh tiến về sớm hơn τ và đo tương quan Pearson trên 45 khoảng. Cửa sổ gồm đoạn S3 và lân cận để giữ cả lúc tăng và giảm tốc độ quay.

Đỉnh tương quan là **0,99991 tại 111 ms**. CP5 cho **113 ms**, chênh lệch ST2 trừ CP5 là **−2 ms**. Khi xe đứng yên hoặc chỉ tịnh tiến, hướng của tường gần như không đổi nên hai chuỗi yaw-rate không có tín hiệu biến thiên để tìm τ. Ngay cả trong phần quay với tốc độ hằng, dịch hai chuỗi gần hằng theo thời gian cũng khó phân biệt. Các đoạn bắt đầu và kết thúc quay cung cấp đặc trưng làm rõ đỉnh tương quan. Sai số còn lại có thể do tường bị cong nhẹ trong một vòng quét và mỗi tốc độ LiDAR là trung bình giữa hai vòng. [Đường tương quan và kết quả ST2](../results/stretch_ST2.json)

```powershell
.\.venv\Scripts\python.exe -m stretch.xcorr_offset
```

## ST3 · Độ phủ bàn cờ và sai số tiêu cự

Mô phỏng ảnh 1280×720 với tiêu cự thật 800 px và méo xuyên tâm. Hai phương án dùng cùng 20 góc nhìn, độ sâu, góc nghiêng và 12 lần thêm nhiễu Gaussian 0,35 px. Chỉ dịch tâm bàn cờ từ vùng giữa ra nhiều vùng của ảnh. Độ phủ là diện tích bao lồi của các góc quan sát so với diện tích ảnh. OpenCV khớp tiêu cự, tâm ảnh, hai hệ số méo xuyên tâm và pose từng ảnh, với `fx/fy = 1` đã biết.

| Bố trí | Độ phủ ảnh | Trung vị RMS tái chiếu | Trung vị sai số tuyệt đối của f |
|---|---:|---:|---:|
| Chỉ vùng giữa | 5,08% | 0,480 px | 9,89 px |
| Phủ rộng | 84,50% | 0,480 px | 23,28 px |

RMS gần như bằng nhau dù sai số tiêu cự khác khoảng 2,35 lần. Ở cấu hình mô phỏng này, bộ ảnh phủ rộng có sai số tiêu cự trung vị lớn hơn. Bàn cờ vẫn nhỏ trong mỗi ảnh và thuật toán đồng thời ước lượng pose và méo ống kính, nên các tham số có thể bù trừ cho nhau khi khớp góc. Số đo chỉ mô tả cấu hình đã thử. RMS trên ảnh hiệu chuẩn đo mức khớp các góc quan sát, còn độ chính xác của tiêu cự cần được đánh giá riêng. [Kết quả từng lần hiệu chuẩn](../results/stretch_ST3.json)

```powershell
uv pip install --python .\.venv\Scripts\python.exe opencv-python-headless
.\.venv\Scripts\python.exe -m stretch.calib_coverage
```
