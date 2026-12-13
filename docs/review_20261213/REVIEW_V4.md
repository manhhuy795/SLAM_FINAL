# Đánh giá lại lần 2: trợ lực khởi động bánh xe AMR-01, bản v4 (13/12/2026)

> **Cập nhật sau lượt đánh giá này: code hiện tại là v5, bản đề nghị nạp.** Khác v4 ở 5 điểm: hết 1.5 s đẩy thì về PI thường (không giữ 115);
> mẫu lăn đầu tiên không tăng PWM; `KICK_LEAK` 4 → 1.5; `dt` của đoạn tăng nhanh bị chặn ở 0.06 s; phần giữ lại bị chặn ở MAXPWM.
> Mức 75 PWM và 400 PWM/s giữ nguyên: với `ramp` 0.20 đang dùng trên xe, hạ xuống 60 không giảm số lần `_envelope_guard` cắt lệnh (`v4/sim_replay_guard.cpp`).
> Test tích hợp cũ nay chạy hết. Nội dung bên dưới mô tả v4.

## 0. Nhiệm vụ của bạn

Lần trước bạn (hoặc một AI khác) đã đánh giá bản v3 và kết luận "sửa rồi nạp", với các lỗi B1–B6. Code đã được sửa thành **v4**.
Hãy kiểm tra v4 và trả lời: **nạp được chưa, hay phải sửa gì trước?** Mỗi lần nạp firmware rất mất công cho người dùng, nên mục tiêu là nạp đúng một lần.

- Chỉ phân tích và đề xuất. KHÔNG sửa file trong dự án, KHÔNG commit, KHÔNG SSH, KHÔNG nạp firmware. File tạm để ngoài dự án.
- Đừng tin sẵn tài liệu này: đọc code, chạy test, chạy mô phỏng, đọc log.
- v4 **chưa được nạp và chưa chạy trên xe**. Mọi con số về v4 ở đây là từ mô phỏng.

Bối cảnh (phần cứng, các lượt chạy R1–R6, phương pháp đo) nằm ở `docs/review_20261213/REVIEW.md`; các đoạn code trích trong file đó là của v3.

## 1. Các phiên bản

| Bản | Nội dung | Trạng thái |
|---|---|---|
| cũ | không trợ lực | đã chạy R1–R3 |
| v1 | giữ 100, trần 160 | đã nạp, chạy R4–R6 |
| v2 | giữ 125, trần 190 | không rõ người dùng đã nạp chưa |
| v3 | giữ 115, trần 190, xả 150 PWM/s | chưa chạy trên xe |
| **v4** | mục 2 | code hiện tại trong `firmware/` |

Trần 190 trên xe bị giới hạn bởi MAXPWM trong NVS, nhiều khả năng là 150. KP, KI, KV, MINPWM trong NVS chưa đọc được.

## 2. v4 xử lý từng lỗi ra sao

Code chính: `firmware/include/wheel_control.h`, hằng số ở dòng 27–42, logic trong `if (breakawayHoldPwm <= 0 || ...) {...} else {...}` và đoạn cập nhật `integral` ngay sau đó.

| Lỗi lần trước | Kiểm tra lại | Cách sửa trong v4 |
|---|---|---|
| B1: PWM rơi ở 1.5 s | Đúng. R5, t = 767.04 → 767.70: 150 → 103–105 | Hết `KICK_MAX_MS` thì chuyển phần đang đẩy vào `integral` ở mức giữ (115), rồi PI thường leo tiếp |
| B2: leo 120 PWM/s | Đúng. 92 %, 65 %, 70 % mẫu bánh đứng yên ở R4, R5, R6 có PWM < 85 | Khi bánh đứng yên, `allowedRise` cho tăng 400 PWM/s tới 75 PWM; trên 75 vẫn 120 PWM/s |
| B3: `holdExtra` trừ quá tay | Đúng về cơ chế, ảnh hưởng nhỏ | Phần PI tự giảm được trừ khỏi `holdExtra`; tốc độ xả tỉ lệ với mức vượt tốc, đạt 150 PWM/s khi vượt 30 % |
| B4: một mẫu ≥ 0.03 m/s xóa đồng hồ | Đúng với `stuckMs` | Chỉ tính là "đang lăn" khi có 2 mẫu liên tiếp hoặc 1 mẫu ≥ 50 % tốc độ lệnh. `stuckMs` không về 0 mà giảm dần, nhanh gấp 4 lần lúc tăng. `progressSince` (chốt kẹt) giữ nguyên như firmware cũ |
| B5: mất gói `CFG,BREAKAWAY,0` | Đúng | `ros2_ws/src/amr_hardware/amr_hardware/node.py`: nếu chưa có ACK thì gửi lại ngay trước khi nhả ESTOP, không chặn xe chạy |
| B6.1: NACK không ghi log | Đúng | Ghi log, không lặp nếu ACK từ chối đã ghi |
| B6.2: `SMOOTH_PI,0` không xóa mức giữ | Đúng | `firmware/src/configuration.cpp` xóa `rosBreakawayHoldPwm` |
| B6.3: `true` không đặt lại mức giữ trong YAML | Chủ ý, không sửa | `true` nghĩa là bật với mức trong YAML (mặc định 0 = 115) |
| B6.4: 2 test cũ lỗi | Đúng | Xem mục 5 |

Thêm một sửa đổi ngoài danh sách: ngưỡng "đang lăn" là `min(0.03, 50 % tốc độ lệnh)`. Trước đó, với lệnh rất nhỏ, bánh chạy đúng tốc độ vẫn bị coi là đứng yên.

### Không làm theo đề xuất, và lý do
- **Giảm `kickPwm` đều 60 PWM/s khi chưa tới tốc độ:** PI chỉ leo khoảng 10 PWM/s, nên tổng lực tụt dưới lực lăn trong khoảng 0.4 s. Suy luận, chưa mô phỏng.
- **Bù ma sát riêng cho chiều lùi:** số liệu xác nhận chiều lùi đứng yên nhiều hơn 1.5–2 lần, nhưng chưa tách được ma sát khỏi việc lệnh lùi thường đến ngay sau khi đảo chiều hoặc gỡ kẹt.
- **Nâng MAXPWM:** ghi vào NVS, cần người dùng cho phép riêng.
- **Lọc lại `range_min` trong `scan_fix.py`:** nơi dùng tự bỏ điểm dưới `range_min` hoặc 0.16 m; các điểm bị dịch xuống dưới ngưỡng nằm phía trước, trong phạm vi footprint 0.21 m.

## 3. Mô phỏng phát lại

Nằm trong `docs/review_20261213/v4/`. `sim_replay.cpp` cho từng bánh chạy theo đúng tốc độ lệnh ghi ở R1 (0 kg) và R3 (1.3 kg). Ma sát, quán tính và KI được dò để firmware cũ và v1 khớp các số đo trong log; mỗi mức tải dùng 3 bộ thông số.

```
cd docs/review_20261213/v4
g++ -std=c++11 -O2 -static sim_replay.cpp -o <thư mục tạm>/sim_replay.exe     # chạy exe từ thư mục v4
<thư mục tạm>/sim_replay.exe             # bảng dưới
<thư mục tạm>/sim_replay.exe 2 1         # dò lại một bộ thông số: <hạt giống> <0 = 0 kg, 1 = 1.3 kg>
py -3.11 docs/review_20261213/v4/real_metrics.py     # số đo thật, chạy từ gốc dự án
```

Phần trăm thời gian một bánh đứng yên khi có lệnh / thời gian khởi hành trung vị / phần trăm bánh-lượt chạy bị chốt kẹt:

| | cũ | v1 | v3 | v4 |
|---|---|---|---|---|
| 0 kg | 38 / 0.82 s / 15 % | 29 / 0.75 / 0 % | 30 / 0.75 / 0.4 % | **15 / 0.30 / 0 %** |
| 1.3 kg | 34 / 1.15 / 19 % | 25 / 0.88 / 0 % | 24 / 0.88 / 0 % | **11 / 0.40 / 0 %** |
| nặng hơn (ma sát tăng bằng tay) | 81 / 2.25 / 100 % | 39 / 1.13 / 10 % | 34 / 1.10 / 7 % | **18 / 0.53 / 6 %** |

Vọt quá 1.45 lần tốc độ lệnh trong 0.75 s sau khi nhích, ở 0 kg: cũ 21 %, v1 14 %, v3 13 %, **v4 22 %**.
Với bánh rất nhẹ (ma sát giảm bằng tay 15 PWM): cũ 83 %, v1 82 %, v4 69 %.

Độ khớp với số đo thật:

| | Bánh đứng yên, thật / mô phỏng | Khởi hành trung vị | Nhích rồi dừng | Vọt sau khi nhích |
|---|---|---|---|---|
| R1 (cũ, 0 kg) | 34 / 38 % | 0.90 / 0.82 s | 16 / 26 % | 23 / 21 % |
| R4 (v1, có vẻ 0 kg) | 31 / 29 % | 0.86 / 0.75 s | 23 / 26 % | 27 / 14 % |
| R3 (cũ, 1.3 kg) | 35 / 34 % | 0.93 / 1.15 s | 16 / 23 % | 13 / 0 % |
| R5, R6 (v1, 1.3 kg) | 31, 28 / 25 % | 1.06, 1.00 / 0.88 s | 43, 32 / 29 % | 6, 7 / 0 % |

## 4. Điểm yếu đã biết

1. Mô phỏng được dò bằng firmware cũ và v1, nên kết quả của v4 là **ngoại suy**. Khởi hành nhanh tới 75 PWM chưa từng thử trên xe.
2. Mô phỏng ở 1.3 kg gần như không vọt tốc, trong khi xe thật có 6–13 %. Vì vậy rủi ro vọt tốc của v4 khi có tải có thể bị đánh giá thấp.
3. Ở 0 kg, v4 vọt sau khi nhích nhiều hơn v1 (22 % so với 14 %), ngang firmware cũ.
4. 8–18 % lần bánh nhích được ghi nhận lúc PWM dưới 75 (`real_metrics.py`, log 4 Hz nên PWM lúc nhích chỉ là gần đúng). Những lần đó rơi vào đoạn tăng 400 PWM/s.
5. KP, KV, MINPWM trong mô phỏng là ước đoán. Nếu MINPWM thật cao hơn 75, phần trên 75 vẫn leo 120 PWM/s nên lợi ích ít đi.
6. Mô phỏng từng bánh riêng: không có tương tác hai bánh, quay lệch thân xe, Nav2 phản hồi hay `_envelope_guard`.
7. Mức giữ 100/115/125 gần như không khác nhau trong mô phỏng ở 0 và 1.3 kg. Chưa có bằng chứng 115 là tốt nhất.
8. Encoder đứt hẳn: bánh được đẩy tới MAXPWM trong tối đa 1.5 s, sau đó còn 115 rồi PI leo tiếp (v3 rơi về khoảng 91), cho tới khi chốt kẹt khoảng 3.6 s.
9. Trường hợp R5 (hai bánh đứng yên ở 150 PWM gần CENTER) v4 không giải quyết; nghi do cơ khí.

## 5. Test

| Bộ test | Kết quả |
|---|---|
| `firmware/tests` (pytest) | 151 đạt, 1 lỗi |
| `ros2_ws/src/amr_hardware/test` (lệnh trong `CLAUDE.md`) | 117 đạt, 2 bỏ qua |
| `pi_bringup/test` và `tools` | 58 đạt |
| PlatformIO, env `esp32-s3-devkitc-1` | biên dịch được, chưa nạp |
| Trợ lực tắt, so với v3 cũng tắt | 159 600 mẫu ngẫu nhiên, không mẫu nào khác (chỉ so lệnh chạy thường, không so các chế độ bench) |

Lỗi còn lại: `test_firmware_integration_with_historical_cpr`, có từ trước việc này. Test này dừng ở assert cũ, đã được sửa các mức thời gian ghi cứng theo mức chốt kẹt cũ (nay là `ROS2_STALL_MS` = 3000) và một mã NACK đã đổi.
Nó đi thêm được khoảng 1 400 dòng rồi dừng ở `PID_TEST`: bài thử USB chỉ dài 3 s nên không kịp chốt kẹt ở 3 s. Assert này được để đỏ có chủ ý; **các assert phía sau nó chưa chạy**.

Test mới hoặc viết lại: khối "Breakaway assist" trong `firmware/tests/test_low_speed_control.cpp`, `test_breakaway_cfg_is_ram_only_and_reaches_wheel_pid` trong `firmware/tests/test_motor_diag.py`, `test_breakaway_cfg_is_explicit_and_its_rejection_never_blocks` trong `test_core.py`.

## 6. Câu hỏi cần trả lời

1. B1–B6 đã được sửa đúng chưa? Các sửa đổi có sinh lỗi mới không (đảo chiều, dừng, đổi tốc độ lệnh đột ngột, `dt` bất thường, lệnh rất nhỏ)?
2. Tăng 400 PWM/s tới 75 có an toàn không: dòng khởi động, sụt áp, giật cơ khí, vọt tốc, `_envelope_guard`, `OVERSPEED`? Nên chọn mức và tốc độ nào?
3. Xe thật ở 1.3 kg có thể vọt tốc nhiều hơn mô phỏng đến mức nào (điểm yếu 2)? Có cần giảm ngưỡng nhả hoặc tăng tốc độ xả không?
4. Chờ 2 mẫu mới nhả có làm xe vọt hoặc quay lệch khi một bánh đã lăn còn bánh kia đang kẹt không?
5. Giới hạn 1.5 s và mức giữ 115 sau đó có chấp nhận được khi encoder hỏng không?
6. Các test mới có thật sự bắt được B1, B3, B4 không? Thử đưa lỗi cũ trở lại một bản sao để kiểm tra.
7. Các sửa đổi ở hai test cũ có hợp lý không, hay đang che một lỗi an toàn?
8. Mô phỏng có sai sót nào làm v4 trông tốt hơn thực tế không?

## 7. Cách trả lời

1. Kết luận một câu: **nạp** hoặc **sửa rồi nạp** (nêu đúng các sửa đổi bắt buộc).
2. Danh sách lỗi theo mức nghiêm trọng, mỗi lỗi có file, dòng, cách tái hiện và cách sửa nhỏ nhất.
3. Tách rõ điều đã tự kiểm chứng với điều suy luận. Tách lỗi phải sửa trước khi nạp với cải tiến có thể làm sau.
4. Danh sách kiểm tra ngắn cho lần chạy đầu tiên sau khi nạp: kê bánh, rồi 26 chặng.
