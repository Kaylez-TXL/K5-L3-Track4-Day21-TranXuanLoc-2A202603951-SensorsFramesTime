# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Các dự đoán dưới đây được Codex soạn trước khi triển khai mã và chạy thí nghiệm. Mục 6 đối chiếu với kết quả trên log của bài.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số góc xoay hoặc vị trí lắp làm phép biến đổi LiDAR → camera lệch ngay cả khi pose đứng yên. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR trễ làm hệ thống dùng pose ở một thời điểm robot đã di chuyển tiếp. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Thành phần do tịnh tiến ngang giảm xấp xỉ theo 1/Z. Thành phần do góc xoay nhỏ gần như hằng theo độ sâu. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Với cùng độ trễ, độ dịch dọc x trong hệ thế giới xấp xỉ v·τ, nên giảm khoảng một nửa khi tốc độ giảm một nửa. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3, vì sai thời điểm khi quay nhanh làm thay đổi hướng nhìn rõ trên ảnh. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder trong bài mô phỏng chạy thẳng. Bias gia tốc gây trôi khi tích phân hai lần và mẫu GNSS cuối giữ robot ở vị trí cũ. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,00 | 9,674 s → 66,69 ms và 10,974 s → 66,58 ms | — |
| LiDAR | 10,00 | Không phát hiện | 81,29 |
| odom | 100,00 | Không phát hiện | 9,83 |
| GNSS | 10,00 | 11,95 s → 3,10 s | 2.051,75 |

Sau 30 s mất GNSS, robot đi được 45 m. Sai số cuối của IMU là 31,156 m, của encoder là 0,326 m và của phương án giữ mẫu GNSS cuối là 45,000 m. [Đồ thị trôi vị trí](../results/fig_cp1_drift.png)

Bias gia tốc gần như hằng số `b` tạo ra sai số vận tốc `b·t`. Tích phân sai số vận tốc thêm lần nữa cho sai số vị trí `½·b·t²` nếu vận tốc ban đầu đúng. Gấp đôi thời gian làm thành phần sai số này tăng bốn lần. Với gyro, bias trung bình trong S0 là −0,00697 rad/s và yaw tích phân trôi −0,03203 rad trong cửa sổ đo 4,595 s.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên, RMS lệch 17,013 px | Sai số tương đối về góc yaw và vị trí ngang giữa hai cảm biến | Ở S0, so Δu của cọc 1 (Z = 5,72 m, Δu = −15,99 px) với cọc 6 (Z = 34,68 m, Δu = −17,24 px). Khớp `Δu = a + b/Z` cho `a = −17,66 px`, `b = +9,12 px·m`. | θ = −1,267°, d = +2,180 cm. RMS tái chiếu giảm từ 17,013 xuống 0,098 px. | Hiệu chỉnh góc yaw và độ dịch ngang của LiDAR theo quy ước của lab. | `T_B_L` trong `calib_corrected.json` |
| Khi chạy 1,5 m/s, tâm cọc dịch thêm +0,1695 m theo x thế giới | Driver gắn mốc LiDAR muộn, dẫn tới dùng pose sai thời điểm | So S1/S2 ở hai tốc độ 1,500/0,751 m/s. Quét τ và so cost gần như phẳng ở S0 với đáy rõ ở S3. | τ = 113,0 ms. Độ dịch S1/S2 lần lượt là +0,1695/+0,0858 m khi τ = 0, tỉ lệ 1,976. Sau khi bù τ, còn +0,00024/+0,00166 m. | Gắn timestamp lúc đo. Với log đã ghi, trừ τ và nội suy pose riêng tại lúc đo LiDAR và lúc phơi sáng camera. | Driver LiDAR, bước ghép ảnh theo `t_meas` và bước nội suy pose trong pipeline |

[Sai lệch pixel theo độ sâu](../results/fig_cp4_du_vs_Z.png) · [RMS tái chiếu theo τ](../results/fig_cp5_cost.png)

## 4. Đo được và không đo được

1. Mỗi tâm cọc LiDAR được chiếu bằng phép biến đổi tương đối ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nhân cả ᴮT_C và ᴮT_L bên trái cùng một phép biến đổi thì hai thừa số đó triệt tiêu trong tích, nên ảnh chiếu giữ nguyên. Cần một mốc độc lập gắn với đế để tách lỗi tuyệt đối của từng cảm biến. Lab dùng ᴮT_C làm mốc và ước lượng hai thành phần hiệu chỉnh của ᴮT_L.
2. Tại τ = 92, 112 và 132 ms, `curves.S0` lần lượt là 0,932 / 0,913 / 0,921 px trên 822 cặp. Pose gần như cố định nên việc đổi τ chỉ đổi rất ít pixel. `curves.S1` là 2,469 / 1,024 / 2,271 px. Ở S2, tốc độ tịnh tiến nhỏ hơn và phần dịch theo độ sâu có ảnh hưởng yếu lên pixel, cho `curves.S2` là 0,925 / 0,949 / 0,966 px. Cực tiểu riêng của S2 ở 92 ms và rất nông. Trong S3, quay nhanh làm hướng nhìn thay đổi đáng kể mỗi mili giây. `curves.S3` là 33,983 / 1,865 / 31,273 px, tạo đáy hẹp quanh τ chung 113 ms. [Số liệu đường cost](../results/cp5_time.json) · [Hình đường cost](../results/fig_cp5_cost.png)
3. Với log đứng yên có cọc ở nhiều độ sâu, có thể ước lượng yaw và độ lệch ngang của phép biến đổi tương đối theo mô hình lab. Vì dịch timestamp gần như không làm thay đổi pose ở S0, τ không xác định được từ đoạn đó. Sau va chạm, ghi một đoạn đứng yên nhìn cọc gần và xa để kiểm tra calib, hai đoạn chạy thẳng có tốc độ khác nhau để kiểm tra `Δx ≈ v·τ`, và một đoạn quay tại chỗ để xác định τ qua đáy của đường cost. Chạy lại tái chiếu và kiểm độ thẳng tường sau deskew.
4. `tau_initial_calib_ms` là 125,0 ms, còn `tau_delta_initial_minus_corrected_ms` là +12,0 ms. Khi calib ban đầu có sai số yaw, tối ưu trên các đoạn có chuyển động có thể chọn một pose ở thời điểm khác để bù một phần sai số pixel. Sự bù trừ này đặc biệt rõ khi robot quay, vì đổi τ đồng nghĩa đổi hướng dùng để chiếu. Ở S0, đổi τ gần như không đổi pixel, nên cần xử lý sai lệch hình học riêng trước. [Kết quả CP5](../results/cp5_time.json)

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo sai với ảnh 1280×720. Pixel (720, 400) cho (0,45, −0,30) thay vì (0,10, 0,05). | Hoán đổi `cx` và `cy`. Ảnh vuông có tâm quang học tại giữa ảnh cho `cx = cy`, làm lỗi bị che. | Lấy `cx = K[0, 2]` cho u và `cy = K[1, 2]` cho v. |
| B2 `frames.chain` | `test_chain_order_b2` cho phần tịnh tiến (1, 2, 0) khi `A @ B` cần (−1, 0, 0). | Nhân ma trận mới vào bên trái của tích đang tích lũy, làm đảo thứ tự. | Tích lũy bằng `out = out @ T`. Ma trận ở bên phải tác động lên điểm trước. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` nhận (10, +1, −0,5) khi kết quả cần (10, −1, −0,5). | Trục `x_C` hướng phải và trục `y_B` hướng trái. Dấu cũ cũng biến ma trận thành phép phản xạ. | Đặt `y_B = −x_C`, với `x_B = z_C` và `z_B = −y_C`. |
| B4 `timing.camera_time` | `test_camera_time_b4` nhận [1,03, 2,03] s khi thời điểm đo là [1,00, 2,00] s. | Dùng thời điểm nhận ảnh sau truyền dữ liệu. | Trả `cam["t_meas"]`, thời điểm giữa phơi sáng. |

## 6. Đối chiếu dự đoán

1. **Đúng.** Ở S0, chỉ hiệu chỉnh θ và d đã hạ RMS từ 17,013 xuống 0,098 px.
2. **Đúng.** Bù trễ 113,0 ms làm độ dịch S1 giảm từ +0,1695 m xuống +0,00024 m với cùng calib đã sửa.
3. **Đúng trong giới hạn xấp xỉ.** Số hạng `b/Z` giảm từ khoảng 1,59 px ở cọc gần còn 0,26 px ở cọc xa. Vì `a` mang dấu âm và `b` mang dấu dương, thành phần dịch triệt bớt sai lệch xoay ở cọc gần. Do đó |Δu| tổng lớn hơn ở cọc xa trong log này.
4. **Đúng.** Tốc độ gần gấp đôi cho độ dịch gần gấp đôi. Tỉ lệ đo được là 1,976 và τ suy riêng từ S1/S2 bằng 113,03/114,28 ms.
5. **Đúng.** Ở 92 và 132 ms, RMS của S3 đều hơn 31 px, trong khi tại 113 ms còn 1,04 px. S2 giữ RMS gần 1 px quanh vùng này nên khó định vị τ từ riêng đoạn đó.
6. **Đúng trong log mất GNSS 30 s.** Encoder sai 0,326 m, thấp hơn IMU (31,156 m) và giữ GNSS cuối (45,000 m).

## 7. Deskew

Trung vị RMS khoảng cách tới đường thẳng trên 32 vòng quét S3 giảm từ 0,14008 xuống 0,01655 m, dưới ngưỡng 0,03 m. [Số liệu deskew](../results/cp5_deskew.json) · [Hình tường trước và sau deskew](../results/fig_cp5_deskew.png)

Deskew dùng pose theo từng `t_rel` để đưa các điểm đo ở các thời điểm khác nhau về cùng hệ đế tại đầu vòng quét. Điều này sửa méo do chuyển động của đế trong vòng quét với cảnh tĩnh. Sai calib giữa cảm biến, sai mốc đồng hồ hoặc chuyển động riêng của vật thể vẫn có thể gây lệch. Để ghép LiDAR với ảnh, pipeline còn phải đưa điểm về mốc phơi sáng camera.

## 8. Giới hạn

Dữ liệu mô phỏng có cọc đứng yên, nhãn LiDAR và tâm cọc ảnh cho sẵn, extrinsics chỉ có hai bậc tự do cần tìm, camera không méo, odom gần chuẩn và τ gần như hằng số. Trên robot thật, đối tượng chuyển động hoặc nhầm cặp làm phép đo dịch bị lẫn, pitch/roll và méo ống kính có thể làm dư pixel phụ thuộc vị trí ảnh, còn odom trôi và độ trễ biến thiên làm đáy cost rộng hơn. Encoder cũng có thể sai nhiều khi trượt bánh. Các quan hệ `1/Z`, `v·τ` và xu hướng của đường cost là phép chẩn đoán có điều kiện, nên cần kiểm tra chúng trên log thực trước khi áp dụng các số hiệu chỉnh.
