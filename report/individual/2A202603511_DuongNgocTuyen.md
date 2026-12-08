# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Dương Ngọc Tuyên  ·  MSSV: 2A202603511  ·  Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, `src/robot/results/*.csv` và `src/robot/results/ground_choice.json` (sinh bằng `python run_all.py all` và `python run_all.py ground --seeds 5 6 7 8 9 --threshold 0.1 --eps 0.4 --out results/ground_choice.json`). Phần depth chấm trên seed 0 (69 870 pixel hợp lệ, sai số round-trip backproject → project = 0 m).

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503, `xyz_p95_m` = 0.6909 (predictor `noisy`).

- **Robot sai tối đa bao nhiêu mét với 95 % điểm?** Khoảng **0.69 m**. Một nửa số điểm sai dưới 0.15 m, nhưng 5 % điểm tệ nhất sai hơn 0.69 m. Đuôi này tập trung ở vật xa (5–9 m), vì nhiễu 5 % tỉ lệ với khoảng cách và còn được nhân với độ dài tia ở mép ảnh. Với robot trong nhà, sai 0.7 m đủ để đâm vào vật hoặc dừng sớm vô cớ, nên khi lập kế hoạch phải tính biên an toàn theo p95 chứ không theo median.
- **Vì sao phải nhân median khi chấm?** Predictor `noisy` bị lệch thang đo ×0.8, nên hàng `none` có AbsRel 0.20 và δ1 chỉ 0.50. Gần như toàn bộ sai số này đến từ một hằng số tỉ lệ. Hệ số median `scale = median(gt)/median(pred)` = 1.2671 ≈ 1/0.8 khử phần lệch tỉ lệ đó, nên AbsRel giảm còn 0.0419 và δ1 lên 1.0. Phần còn lại chính là nhiễu 5 %. Giao thức KITTI/monodepth2 làm vậy để so **hình dạng** depth giữa các mô hình mà không bị ảnh hưởng bởi việc một ảnh đơn không xác định được thang đo tuyệt đối.
- **Vì sao số sau median scaling không phải độ chính xác khi chạy thật?** Hệ số 1.2671 được tính từ **GT dày của chính ảnh đang chấm**. Khi chạy thật robot không có GT, nên số dùng được ngay là hàng `none` (AbsRel 0.20, RMSE 1.16 m). Muốn đạt gần mức `median` thì phải có nguồn thang đo khác: LiDAR thưa (câu 2b), stereo (câu 5), độ cao camera đã biết, hoặc một mô hình metric đã hiệu chỉnh. Ngoài ra, thang đo có thể đổi giữa các khung, nên một hệ số cố định cũng không đủ.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

**Vì sao `lsq_disparity` tốt hơn?** Predictor `relative` sinh inverse depth `a/depth + b`, tức đúng tới một phép affine **trên disparity**. Nghịch đảo của nó, `1/(a/z + b) = z/(a + b·z)`, là hàm phi tuyến của `z` khi `b ≠ 0`. Vì vậy:

- `median` chỉ có một tham số tỉ lệ nên không khử được độ dời `b`: AbsRel 0.1222.
- `lsq_depth` khớp đường thẳng `s·pred + t` lên một đường cong, nên còn sai số hệ thống. AbsRel 0.0786, δ1 0.9241, còn thấp hơn cả `median` vì đường thẳng bị kéo lệch ở hai đầu dải depth.
- `lsq_disparity` khớp `s·pred + t ≈ 1/gt`, đúng với mô hình sinh dữ liệu, nên chỉ còn lại nhiễu. AbsRel 0.0397 (gần bằng `noisy` sau căn chỉnh), δ1 = 1.0. `xyz_p95_m` sau căn chỉnh là 0.6856 m.

**Mô hình metric cần căn chỉnh thế nào?** Mô hình metric (ví dụ Depth Anything V2 Metric) đã cho depth theo mét. Nếu nó chỉ lệch thang đo thì căn trong không gian depth là đủ (median, hoặc `s, t` trên depth). Không nên khớp trên disparity, vì như vậy là áp sai mô hình lỗi. Khi báo cáo, phải ghi cả hàng `none`, vì đó là độ chính xác khi chạy thật không có GT.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 | 0.0399 | 0.6944 |

**Mật độ thấp nhất chấp nhận được?** Trên dữ liệu tổng hợp, kể cả mức thưa nhất **1.88 % pixel (mỗi 24 hàng)** vẫn cho AbsRel 0.0399, chỉ hơn GT dày 0.0002, và xyz_p95 chỉ hơn 0.0015 m. Vậy 1.88 % là đủ: chỉ cần ước 2 tham số `s, t` từ hơn 1 000 điểm. Để dự phòng cho dữ liệu thật, mình chọn mức tối thiểu **3.76 % (mỗi 12 hàng)**, vì sai số ở mức này vẫn chưa đổi đáng kể (AbsRel 0.0398) mà số điểm neo gấp đôi.

**Vì sao kết luận có thể không giữ trên dữ liệu thật?**
1. Nhiễu của predictor giả lập độc lập từng pixel, nên lấy mẫu thưa vẫn là ước lượng không chệch. Lỗi của mô hình thật có tương quan theo vùng (cả một bức tường hay một vật bị lệch cùng chiều), nên vài hàng LiDAR rơi trúng vùng sai sẽ kéo lệch `s, t`.
2. LiDAR thật dồn điểm ở vài hàng ngang và vùng gần. Phần ảnh phía trên (vật xa, trần) có thể không có điểm neo nào, nên phép khớp phải ngoại suy.
3. LiDAR và camera thật lệch nhau về hiệu chỉnh ngoại (extrinsic), đồng bộ thời gian và thị sai. Điểm LiDAR chiếu sai sang pixel lân cận ở mép vật tạo ra outlier, mà bình phương tối thiểu không bền với outlier.

## 3. Ngưỡng mặt đường

Trung bình 60 dòng sweep trên seed tuning 0–4 (ba chỉ số này chỉ phụ thuộc `threshold`, không phụ thuộc `eps`):

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

**Nhận xét đánh đổi.** Tăng `threshold` làm dải "mặt đường" dày lên. Mặt đường thật hơi dốc và cong, nên ngưỡng lớn bắt được nhiều điểm đường hơn: ground_recall tăng từ 0.9665 lên 0.9999, ít điểm đường sót lại thành cụm rác. Đổi lại, phần dưới của vật cũng bị xóa theo. Ô tô và người cao 1.5–1.8 m, nên chỉ mất từ 2.7 % lên 12.9 % điểm. Chướng ngại thấp chỉ cao 0.2–0.35 m, nên tỉ lệ mất tăng rất nhanh: 22.9 % ở 0.1, 43.9 % ở 0.15, 58.7 % ở 0.2 và **98.0 % ở 0.3**. Ở ngưỡng 0.3, chướng ngại thấp gần như biến mất hoàn toàn trước bước gom cụm. Đó cũng là lý do ngưỡng 0.3 có precision cao: nó "giải quyết" false positive bằng cách xóa luôn vật thấp.

**Ngưỡng chấp nhận được cho robot phải tránh vật thấp: 0.1.** Ngưỡng phải nhỏ hơn hẳn chiều cao vật thấp nhất (0.2 m), để phần lớn thân vật vẫn nằm trên dải mặt đường. Ở 0.1, robot vẫn giữ được khoảng 77 % điểm của chướng ngại thấp. Cái giá là ground_recall giảm 3.3 điểm phần trăm so với 0.3: thêm điểm đường lọt vào bước gom cụm, sinh thêm box rác. Robot có thể xử lý phần này ở tầng sau (ví dụ lọc cụm theo chiều cao), còn vật thấp đã bị xóa thì không có cách nào lấy lại.

## 4. DBSCAN và box

**Số box mỗi khung so với nhãn.** Trên seed tuning có trung bình 7.6 box nhãn mỗi khung, trên seed 5–9 là 9.2. Pipeline sinh nhiều box hơn hẳn: ở cấu hình mặc định (0.15 / 0.6) là 41.8 box/khung trên seed 0–4 và 38.2 box/khung trên seed 5–9 (precision 0.1937). Ở 0.1 / 0.6 lên tới 82.2 box/khung. Lý do:
1. Cột, tường và chướng ngại thấp không có nhãn, nhưng vẫn thành cụm và thành box (false positive), dù với robot đó là vật thật cần tránh.
2. Điểm mặt đường sót lại sau RANSAC, nhất là khi `threshold` nhỏ và mặt đường cong, tạo ra nhiều cụm nhỏ. Vì vậy số box giảm từ 82.2 (thr 0.1) xuống 16.4 (thr 0.3) với cùng `eps` 0.6.
3. Bức tường dài hoặc vật lớn ở xa bị tách thành nhiều mảnh.

Box thẳng trục bao quanh ô tô xoay chỉ có mean IoU khoảng 0.45–0.50, nên ngưỡng ghép phải để 0.3.

**Khi nào DBSCAN gộp hoặc tách vật?**
- **Gộp:** khi hai vật cách nhau dưới `eps` (người đứng sát ô tô, hai xe đỗ sát nhau), hoặc khi điểm đường sót lại làm "cầu nối" giữa hai vật. Khi đó chúng thành một cụm, một box to có IoU thấp với cả hai box nhãn, mất một TP và thêm một FN. `eps` lớn làm tăng nguy cơ này.
- **Tách:** khi khoảng cách giữa các điểm trên cùng một vật lớn hơn `eps`. Điều này xảy ra ở vật xa (mật độ điểm thấp, các vòng tia cách xa nhau), vật bị che khuất một phần, hoặc khi RANSAC xóa mất phần dưới làm thân vật đứt đoạn. Ở `eps` 0.4, recall trên seed tuning chỉ đạt 0.632 so với 0.711–0.737 ở `eps` 0.6–0.8, vì ô tô ở xa bị vỡ thành nhiều mảnh hoặc rơi xuống dưới `min_points`.

**`eps` nên đổi theo khoảng cách thế nào?** Khoảng cách giữa hai tia LiDAR liền kề tăng tuyến tính theo khoảng cách: `Δ ≈ r·Δθ`. Với LiDAR 64 tia, Δθ dọc khoảng 0.4°, nên ở 10 m hai vòng tia cách nhau khoảng 7 cm, còn ở 40 m là khoảng 28 cm, chưa kể bề mặt xiên. Vì vậy `eps` nên tăng gần tuyến tính theo khoảng cách, `eps(r) = eps0 + k·r`, hoặc chia vùng theo bán kính rồi dùng `eps` riêng cho từng vùng. Như vậy vật gần không bị gộp mà vật xa không bị tách. Một `eps` cố định buộc phải chọn giữa hai lỗi, như sweep đã cho thấy: 0.4 tách vật xa, 0.8 dễ gộp vật gần.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

**Cấu hình SGBM và lý do.** Tiêu chí chọn: `xyz_p95_m` nhỏ nhất trong các cấu hình có độ phủ ≥ 0.8 trên seed 0–4. Kết quả là `numDisparities = 32`, `blockSize = 7` (p95 0.6845 m, độ phủ 0.8922 trên seed tuning). Trên seed giữ lại 5–9, cấu hình này đạt AbsRel 0.0428, độ phủ 0.8935 và p95 0.6708 m, gần bằng số trên tập tuning, tức không bị overfit.
- `numDisparities = 16` có độ phủ cao hơn (0.92) nhưng AbsRel gần gấp đôi (0.074–0.084). Lý do: disparity tối đa 16 px chỉ đo được vật xa hơn `f·B/16 = 207.8·0.12/16 ≈ 1.56 m`, mà cảnh có vật gần (hộp ở 1.3 m, sàn ngay trước chân), nên các pixel đó bị khớp sai.
- `numDisparities = 32` cho `z_min = 0.78 m`, phủ được toàn bộ cảnh. Lên 48 không làm chính xác hơn mà còn mất độ phủ (0.845), vì dải ảnh bên trái rộng 48 px không có pixel tương ứng.
- `blockSize = 7` là điểm cân bằng. Block 3 ít ngữ cảnh nên nhiễu (p95 0.742 m). Block 9 làm mờ mép vật (AbsRel tăng lên 0.0456).

**Vì sao ảnh không kết cấu hỏng?** SGBM tìm điểm tương ứng bằng cách so độ sáng của các block dọc theo cùng một hàng. Trên mặt màu phẳng, mọi block trong vùng đều giống nhau, nên hàm chi phí phẳng: có nhiều disparity cho cùng chi phí, và khớp trở nên tùy ý hoặc bị thành phần làm mượt kéo theo hàng xóm. Chỉ ở mép vật và ranh giới đổ bóng mới có tín hiệu. Kết quả: độ phủ giảm từ 0.89 xuống 0.77, AbsRel tăng từ 0.043 lên 0.288 (gấp 6.7 lần) và p95 tăng từ 0.67 m lên 4.73 m. Robot chỉ dựa vào stereo sẽ "nhìn xuyên" qua tường trơn hoặc sàn bóng.

**Vì sao RMSE và p95 xếp hạng `nearest`/`linear` ngược nhau?** Ở mọi mật độ, `linear` có RMSE thấp hơn (ví dụ 5 %: 0.0811 so với 0.0917 m) nhưng p95 cao gấp khoảng 2 lần (0.1179 so với 0.0537 m).
- RMSE là trung bình, nên bị chi phối bởi số đông pixel trên mặt phẳng trơn. Ở đó nội suy tuyến tính ước depth mượt và đúng hơn bậc thang của `nearest` (median xyz 0.003 so với 0.005 m).
- Tại mép vật, `linear` nối thẳng giữa một điểm tiền cảnh và một điểm hậu cảnh, sinh ra các điểm "bay" lơ lửng giữa hai mặt, không thuộc vật nào. Số pixel này ít nên RMSE ít đổi, nhưng chúng chính là đuôi p95. `nearest` luôn gán depth của một bề mặt có thật, nên sai ở mép chỉ là sai vị trí biên, không tạo ra vật ma.

**Robot nên tin chỉ số nào?** Nên tin **p95 / sai số XYZ ở đuôi**. Va chạm và phanh gấp đến từ các điểm sai nhiều nhất, nằm ở mép vật. Điểm "bay" của `linear` có thể tạo vật cản ma giữa robot và tường, hoặc làm mép chướng ngại lùi ra xa hơn thực tế. Vì vậy với robot, `nearest` (hoặc nội suy có nhận biết cạnh) an toàn hơn, dù RMSE kém hơn.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.1 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |

Tham chiếu: cấu hình có F1 cao nhất trên seed 0–4 (`threshold 0.3`, `eps 0.8`, `ground_tuned_heldout`) đạt P 0.4933, R 0.8043, F1 0.6116 trên seed 5–9, nhưng low lost là **0.9237**.

**Lý do chọn (chỉ dùng seed 0–4).** Mình **không** chọn theo F1 thuần. Cấu hình F1 cao nhất (0.3 / 0.8, F1 0.505 trên tuning) đạt được precision cao chủ yếu vì xóa luôn 98 % điểm chướng ngại thấp (0.9798 trên tuning). Robot sẽ không thấy các vật cao 0.2–0.35 m và đâm vào chúng. Tiêu chí của mình gồm hai bước:
1. **Ràng buộc an toàn:** `low_obstacle_points_lost ≤ 0.25` trên seed 0–4. Chỉ các cấu hình `threshold = 0.1` thỏa mãn (0.2286), còn 0.15 đã mất 0.439.
2. **Trong nhóm đó chọn F1 cao nhất trên seed 0–4:** `eps = 0.4` đạt F1 0.231, so với 0.120 ở `eps` 0.6 và 0.139 ở `eps` 0.8. Với ngưỡng mặt đường thấp, nhiều điểm đường sót lại, nên `eps` lớn dễ nối chúng thành cụm rác (82.2 box/khung ở `eps` 0.6, so với 34.0 ở `eps` 0.4).

Cấu hình được chọn: **`threshold = 0.1`, `eps = 0.4`**. Seed 5–9 chỉ dùng để báo số một lần sau khi đã chốt. Trên seed 5–9: P 0.1648, R 0.6304, F1 0.2613, mean IoU 0.4995, low lost 0.2734 (0.2286 trên tuning, tức có hơi xấu đi trên tập giữ lại nhưng vẫn giữ được khoảng 73 % điểm vật thấp). So với mặc định, mình đánh đổi 0.051 F1 và 0.17 recall (ô tô xa bị tách ở `eps` 0.4) để giảm tỉ lệ mất vật thấp từ 45.5 % xuống 27.3 %. Precision thấp (nhiều box không nhãn) chấp nhận được với robot vì phần lớn FP là vật thật (cột, tường, vật thấp) mà robot vẫn phải tránh. Có thể xử lý tiếp bằng `eps` thay đổi theo khoảng cách (câu 4) để lấy lại recall ở xa.

**Một rủi ro khi chuyển sang dữ liệu thật (KITTI/VinFast).** Mặt đường thật không phải một mặt phẳng: có dốc, lề đường, ổ gà, đoạn chuyển dốc. Một mặt phẳng RANSAC toàn cục với ngưỡng chặt 0.1 m sẽ để lại nhiều điểm đường ở xa (ground_recall giảm mạnh hơn 0.9665), sinh rất nhiều box rác. Nó cũng có thể nghiêng theo dốc và xóa nhầm vật thấp ở phía dốc lên. Ngoài ra nhiễu đo của LiDAR thật (khoảng 2–3 cm) và tư thế cảm biến rung khi robot di chuyển làm dải ±0.1 m kém ổn định hơn so với dữ liệu tổng hợp. Hướng xử lý: tách mặt đường theo từng vùng (ví dụ Patchwork++, `--ground patchwork`), rồi đo lại sweep trên ít nhất 20 khung thật trước khi chốt ngưỡng.

## Bonus (nếu làm)

**Bonus A: Depth Anything V2 trên ảnh MuJoCo và ảnh TUM.** CPU, torch 2.15.0+cpu, transformers 5.27.0. Các lệnh và file kết quả:

```bash
python run_all.py depth --predictor hf --out results/depth_hf.json
python run_all.py depth --predictor hf --metric --model depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf --out results/depth_hf_metric.json
python run_all.py tum --predictor hf          # results/tum_hf.csv, results/tum_hf.json
```

**A1. Ảnh MuJoCo seed 0 (320 × 240, 69 870 pixel), so với predictor giả lập.**

| predictor | align | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|---|
| giả lập `relative` | lsq_disparity | 0.0397 | 0.2804 | 1.0000 | 0.3297 |
| DA-V2 Small (relative) | none | 1.0694 | 13.0733 | 0.0416 | 1.0000 |
| DA-V2 Small (relative) | median | 2.3099 | 34.4841 | 0.2754 | 5.4283 |
| DA-V2 Small (relative) | lsq_depth | 0.7322 | 2.7266 | 0.2227 | ≈ 0 |
| DA-V2 Small (relative) | **lsq_disparity** | **0.0661** | **0.4379** | **0.9979** | 0.0881 |
| giả lập `noisy` | none / median | 0.2000 / 0.0419 | 1.1610 / 0.2994 | 0.4993 / 1.0000 | 1.0 / 1.2671 |
| DA-V2 Metric-Indoor Small | **none** | **0.2489** | **1.0621** | **0.4346** | 1.0000 |
| DA-V2 Metric-Indoor Small | median | 0.1267 | 1.1110 | 0.7056 | 0.7532 |
| DA-V2 Metric-Indoor Small | lsq_depth | 0.1394 | 0.6602 | 0.8833 | 1.0012 |
| DA-V2 Metric-Indoor Small | lsq_disparity | 0.1625 | 1.2787 | 0.6777 | 1.0978 |

Sai số XYZ sau căn chỉnh (`xyz_after_lsq`): relative (căn trên disparity) median 0.2911 m / p95 **0.9946 m**; Metric-Indoor (căn trên depth) median 0.6137 m / p95 **1.1020 m**. So với giả lập: 0.6856 m (`relative`) và 0.6909 m (`noisy`). Thời gian suy luận một ảnh trên CPU: 18.95 s (relative) và 16.03 s (metric), gồm cả lúc nạp mô hình.

**Giải thích khác biệt.**
- **Mô hình relative chỉ dùng được khi căn trên disparity.** Đầu ra là inverse depth đúng tới một phép affine, giống predictor giả lập `relative`. Vì vậy `none` vô nghĩa (AbsRel 1.07), `median` còn tệ hơn (2.31) vì nghịch đảo của một giá trị affine có offset làm méo cả dải depth, và `lsq_depth` suy biến (s ≈ 0: đường thẳng tốt nhất trên depth gần như là hằng số). Chỉ `lsq_disparity` cho AbsRel 0.0661 và δ1 0.998, khớp với lý thuyết ở câu 2 và với số mẫu trong README (0.061).
- **Mô hình thật kém hơn giả lập** (0.0661 so với 0.0397, p95 0.99 m so với 0.69 m). Lỗi của mô hình thật **không phải nhiễu độc lập từng pixel** mà có cấu trúc: mép vật bị mờ (depth trộn tiền cảnh và hậu cảnh), và cảnh render màu phẳng, không kết cấu, nằm ngoài phân phối huấn luyện. Lỗi có cấu trúc này dồn vào đuôi p95. README cũng lưu ý đây không phải phép đánh giá công bằng cho mô hình.
- **Mô hình metric có thang đo tuyệt đối nhưng lệch.** Hàng `none` (AbsRel 0.2489, RMSE 1.06 m) là số dùng được khi chạy thật mà không cần GT. Mức này tương đương predictor `noisy` lệch ×0.8 (0.2000), nhưng hướng lệch ngược lại: median scale 0.7532 cho thấy mô hình **đoán xa hơn thực tế khoảng 33 %**, có thể do kích thước phòng và vật trong cảnh tổng hợp khác với dữ liệu trong nhà mà nó học. Căn trên depth giúp cải thiện (AbsRel 0.1394, δ1 0.883). Căn trên disparity lại làm tệ hơn (0.1625), vì đầu ra metric không có dạng affine trên inverse depth. Như vậy mỗi loại mô hình phải được căn theo đúng không gian của nó.
- Kể cả sau khi căn bằng GT, mô hình metric vẫn kém relative (AbsRel 0.139 so với 0.066, δ1 0.88 so với 0.998). Lý do: một phép affine trên depth không sửa được lỗi phụ thuộc khoảng cách của nó. Với robot có LiDAR thưa, phương án tốt hơn là **mô hình relative căn trên disparity bằng điểm LiDAR** (câu 2b). Mô hình metric chỉ nên dùng khi không có cảm biến đo khoảng cách nào, và khi đó phải chấp nhận RMSE khoảng 1 m.

**A2. TUM thật: Depth Anything (relative) căn scale/shift chỉ bằng 1 / 5 / 10 % điểm depth thật** (8 khung, chấm trên pixel không dùng làm đầu vào).

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: AbsRel / RMSE / xyz_p95 | 0.0281 / 0.1455 / 0.1416 | 0.0126 / 0.0917 / 0.0537 | 0.0088 / 0.0718 / 0.0329 |
| linear: AbsRel / RMSE / xyz_p95 | 0.0302 / 0.1268 / 0.2621 | 0.0146 / 0.0811 / 0.1179 | 0.0102 / 0.0639 / 0.0718 |
| hf_sparse_aligned: AbsRel / RMSE / xyz_p95 | 0.0399 / 0.1328 / 0.2806 | 0.0399 / 0.1336 / 0.2826 | 0.0399 / 0.1346 / 0.2868 |

**Nhận xét.**
- **Mô hình gần như không đổi theo mật độ điểm** (AbsRel khoảng 0.0399 ở cả 3 mức). Phép căn chỉ ước 2 tham số `s, t`, nên 1 % điểm (vài trăm điểm mỗi ảnh nửa độ phân giải) đã đủ. Sai số còn lại là lỗi cấu trúc của chính mô hình, thêm điểm neo không sửa được. Ngược lại, nội suy cải thiện mạnh khi có nhiều điểm hơn, vì nó dùng trực tiếp giá trị đo.
- Ở 1 %, mô hình có RMSE (0.1328) tốt hơn `nearest` (0.1455) và δ1 cao nhất (0.984 so với 0.979 / 0.973), nhờ hình dạng cảnh từ ảnh RGB lấp được vùng trống giữa các điểm thưa. Nhưng `xyz_p95` (0.28 m) kém cả hai cách nội suy. Từ 5 % trở lên, nội suy thuần thắng ở mọi chỉ số.
- **Kết luận cho robot:** Depth Anything căn bằng điểm thưa chỉ có ích khi depth **cực thưa** (≤ 1 %, ví dụ LiDAR vài tia hoặc vùng ngoài tầm cảm biến). Khi có cảm biến depth tương đối dày (Kinect, ≥ 5 %), nội suy `nearest` vừa chính xác hơn (p95 0.054 m so với 0.283 m ở mức 5 %), vừa nhanh hơn rất nhiều so với khoảng 16–19 s/ảnh trên CPU. Hướng tốt hơn là dùng mô hình để nội suy có nhận biết cạnh, tức giữ giá trị đo tại điểm có đo và chỉ dùng mô hình để lấp phần trống, thay vì thay toàn bộ ảnh bằng đầu ra mô hình.

## Dùng AI

Dùng Claude Code để hỗ trợ cài đặt các TODO 1–9 theo đặc tả trong README và docstring, chạy test, chạy `run_all.py` (gồm cả Bonus A với Depth Anything V2) và soạn bản nháp báo cáo từ số trong `results.json` / `results/*.csv`. Tiêu chí chọn cấu hình LiDAR (ràng buộc `low_obstacle_points_lost ≤ 0.25` trên seed 0–4) và các số trong báo cáo đã được đối chiếu với file kết quả.
