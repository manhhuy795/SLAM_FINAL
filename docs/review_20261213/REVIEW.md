# Yêu cầu đánh giá độc lập: trợ lực khởi động bánh xe AMR-01 (13/12/2026)

> **Cập nhật 13/12/2026, sau lượt đánh giá độc lập:** tài liệu này mô tả v3, bản chưa từng chạy trên xe. Code hiện tại là **v4**:
> PWM tăng nhanh tới 75 khi bánh đứng yên (400 PWM/s, trên 75 vẫn 120 PWM/s); nhả trợ lực sau 2 mẫu lăn hoặc 1 mẫu ≥ 50 % tốc độ lệnh;
> hết 1.5 s đẩy thì về mức giữ, không rơi về PI trần; một lần giật không làm mới thời gian đẩy; phần PI tự giảm không bị trừ lần hai.
> Các số dòng và đoạn code `wheel_control.h` trích bên dưới là của v3.
> Yêu cầu đánh giá v4: `REVIEW_V4.md` cùng thư mục.

## 0. Nhiệm vụ của bạn (AI đánh giá)

Hãy kiểm tra độc lập phần việc mô tả dưới đây. **Đừng tin các kết luận có sẵn**: tự đọc code, tự chạy script và test, và tìm cách bác bỏ chúng.

Giới hạn:
- **Chỉ phân tích và đề xuất.** Không sửa file, không commit hay push.
- Không SSH vào robot, không nạp firmware, không ghi cấu hình ESP32 (`CFG`).
- Không đọc hay in nội dung `.env`, `backend.env`, `wifi_secrets.h`.

Mong nhận được:
1. Lỗi thật trong code: file, dòng, tình huống gây lỗi, mức nghiêm trọng.
2. Trả lời các câu hỏi ở mục 8.
3. Kết luận: **nên nạp v3**, **sửa rồi nạp**, hay **bỏ hướng này**, kèm lý do.

Ghi rõ điều gì bạn đã tự kiểm chứng và điều gì chỉ suy luận.

## 1. Bối cảnh

- Robot hai bánh chủ động, bánh tự do. Raspberry Pi 5 (ROS 2 Jazzy, Nav2 RPP, slam_toolbox localization, EKF) nối UART với ESP32-S3 điều khiển động cơ. PWM theo thang 0..255, vòng điều khiển 50 ms.
- Bài đo: 26 chặng giữa các trạm (`SUITE_ALL_X1`), dung sai dừng 6 cm, có và không có tải 1.3 kg.
- Mục tiêu: tổng 9/10, không mục nào dưới 8, ổn định khi không tải, tải nhẹ và tải nặng.
- Vấn đề: bánh hay đứng yên dù đang có lệnh. Có lượt bị hủy vì `LEFT_WHEEL_STALL` / `RIGHT_WHEEL_STALL`.

Nguyên nhân được cho là: khi bánh đứng yên, firmware cũ chỉ tăng khoảng 13 PWM mỗi giây, trong khi bánh cần khoảng 85–145 PWM để nhích. Nav2 bỏ cuộc sau 3.5 s, firmware báo kẹt khi bánh không tiến triển quá 3 s.

## 2. Các phiên bản

| Bản | Giữ lực sau khi nhích | Trần đẩy | Nhả lực dư | Tình trạng |
|---|---|---|---|---|
| Cũ | không có trợ lực | – | – | đã chạy R1–R3 |
| v1 | 100 | 160 | không | đã chạy R4–R6 |
| v2 | 125 | 190 | không | **không rõ người dùng đã nạp chưa**, chưa có log |
| **v3 (code hiện tại)** | 115, chỉnh được 80–150 | 190 | 150 PWM/s | đã biên dịch, **chưa chạy trên robot** |

Bảng này cần cho việc đánh giá: **mọi số liệu trên robot thật đều là của bản cũ hoặc v1, không phải v3.**

## 3. Code cần đánh giá

Tất cả đều chưa commit. Lưu ý: `git diff` còn chứa thay đổi có từ trước, không thuộc phần này (`RAMP`, `RAMP_PROP`, IMU, spin sync, camera...).

### 3.1 Firmware

`firmware/include/wheel_control.h`, trong `WheelControl::step` (tham số mới `breakawayHoldPwm`, 0 = tắt):

```cpp
constexpr float KICK_MOVING_MPS = 0.03f, KICK_DELAY_MS = 150, KICK_RATE_PWM_S = 100;
constexpr float KICK_MAX_MS = 1500, KICK_CAP_PWM = 190, KICK_KEEP = 0.85f, KICK_HOLD_DEFAULT_PWM = 115;
constexpr float KICK_BLEED_PWM_S = 150;

if (breakawayHoldPwm <= 0 || !productionVel || !smoothPi || piTrial) {
  kickPwm = stuckMs = holdExtra = 0;
} else if (rawForwardSpeed < KICK_MOVING_MPS) {
  stuckMs += dt * 1000;
  if (stuckMs > KICK_MAX_MS) kickPwm = 0;
  else if (stuckMs >= KICK_DELAY_MS)
    kickPwm = std::min(kickPwm + KICK_RATE_PWM_S * dt,
                       std::max(0.0f, std::min(c.maximum, KICK_CAP_PWM) - base - integral));
} else {
  if (kickPwm > 0) {
    const float held = std::max(integral, std::min(KICK_KEEP * std::fabs(output), breakawayHoldPwm) - base);
    holdExtra += held - integral;
    integral = held;
  }
  kickPwm = stuckMs = 0;
  if (holdExtra > 0 && rawForwardSpeed > std::fabs(target)) {
    const float cut = std::min(holdExtra, KICK_BLEED_PWM_S * dt);
    integral -= cut;
    holdExtra -= cut;
  }
}
```

Ngoài ra:
- Tích phân đứng yên khi `kickPwm > 0`; `desired = clamp(base + integral + kickPwm, lower, upper)`.
- Độ tăng lực vẫn bị giới hạn 120 PWM/s như cũ; giảm lực thì có hiệu lực ngay.
- `kickPwm`, `stuckMs`, `holdExtra` về 0 khi lệnh bằng 0 và khi đảo chiều.

Công tắc: `firmware/src/configuration.cpp`, khóa `BREAKAWAY`, chỉ lưu RAM, mặc định tắt khi ESP32 khởi động. `0` = tắt, `1` = mức 115, `80..150` = mức tự chọn. Bị từ chối nếu `smooth_pi` đang tắt. Giá trị được truyền vào ở `wheelPid` trong `firmware/src/control.cpp`.

### 3.2 Phía Pi

- `ros2_ws/src/amr_hardware/amr_hardware/node.py`: tham số `firmware_breakaway_assist`, `firmware_breakaway_hold_pwm`; gửi trong `_send_firmware_config` lúc kết nối và sau khi ESP32 khởi động lại. Luôn gửi, kể cả `0`. Bị từ chối thì chỉ ghi log, không chặn xe chạy (`_on_nack`, `_on_cfg_ack`).
- `launch/hardware.launch.py`, `config/hardware.yaml`, `pi_bringup/start_robot.sh`: biến `FW_BREAKAWAY` = `true`, `false` hoặc 80–150. Giá trị sai thì cảnh báo và tắt trợ lực.
- `pi_bringup/flight_recorder.py`: ghi trạng thái công tắc.

### 3.3 Cơ chế an toàn liên quan (không sửa)

- Firmware: báo kẹt khi không tiến triển quá 3 s; báo vượt tốc khi tốc độ lọc > max(0.26 m/s, 2 × lệnh) trong 180 ms; báo sai chiều encoder; mất lệnh 500 ms thì dừng.
- Pi (`_envelope_guard`): đặt lệnh về 0 khi bánh nhanh hơn max(0.11 m/s, 1.45 × lệnh).

## 4. Số liệu trên robot thật (12/12/2026)

Chạy lại từ thư mục gốc: `py -3.11 docs/review_20261213/compare_motion.py`

| Lượt | Bản, tải | Kết quả | Hai bánh đứng yên | Ít nhất một bánh đứng yên | Kẹt ≥ 2 s | Kẹt lâu nhất | Chặng phải gỡ kẹt | Sai số TB | Giây/chặng |
|---|---|---|---|---|---|---|---|---|---|
| R1 16:56 | cũ, 0 kg | 26/26 | 19% | 44% | 3 | 3.7 s | 1 | 3.69 cm | 14.3 |
| R2 17:06 | cũ, 1.3 kg | **hủy**, xong 9 | 31% | 54% | 8 | 5.1 s | 3 | 3.16 | 19.7 |
| R3 21:37 | cũ, 1.3 kg | 26/26 | 21% | 46% | 6 | 2.8 s | 4 | 2.82 | 16.6 |
| R4 22:18 | v1, tải chưa rõ | 26/26 | 15% | 42% | 0 | 1.3 s | 1 | 2.99 | 13.3 |
| R5 22:26 | v1, 1.3 kg | **hủy**, xong 13 | 19% | 41% | 1 | 3.9 s | 2 | 3.55 | 14.9 |
| R6 22:45 | v1, 1.3 kg | 26/26 | 13% | 41% | 0 | 1.1 s | 3 | 3.78 | 16.1 |

Phần trăm tính trên thời gian có lệnh chạy. Sai số và thời gian lấy từ `logs/benchmarks/nav_20261212_*/arrivals.csv`.

Sau khi bánh nhích từ lực ≥ 118 PWM, trong 0.75 s tiếp theo:

| Lượt | Số lần | Dừng lại | Vượt 1.45 × lệnh |
|---|---|---|---|
| R3 (cũ) | 10 | 60% | 40% |
| R5 (v1) | 24 | 54% | 4% |
| R6 (v1) | 37 | 59% | 3% |

Diễn giải của tác giả:
- v1 bỏ được phần lớn các lần kẹt dài. Nhưng tỉ lệ "ít nhất một bánh đứng yên" gần như không đổi (46% → 41%).
- Ở R6 (t ≈ 406–410 s và 434–437 s trong log), bánh nhích rồi dừng liên tục ở 100–147 PWM. Tác giả cho là do v1 hạ lực về 100 quá sớm, nên nâng mức giữ.
- Ở R5 (t ≈ 766–770 s), **cả hai bánh đứng yên ở 150 PWM** khoảng 0.7–1 s, sau đó báo kẹt. 150 nhiều khả năng là `MAXPWM` trong NVS, suy ra từ việc PWM dừng đúng ở mức này. v3 **không** giải quyết trường hợp này.

## 5. Mô phỏng

`docs/review_20261213/sim_breakaway.cpp` (cách biên dịch ghi ở đầu file). Một bánh, ma sát dính trượt, có mô phỏng `_envelope_guard`. Trung bình ba mức lệnh 0.125, 0.169, 0.24 m/s, `KI=35`. Mỗi ô là kết quả với `VISC=60` / `VISC=25`.

| Tải 1.3 kg | Bánh đứng yên | Lần bị cắt lệnh mỗi lượt 8 s | Báo kẹt |
|---|---|---|---|
| Cũ | 58 / 66% | 0.31 / 0.67 | 53 / 55% |
| v1 (100, không nhả) | 17 / 23% | 0.41 / 0.98 | 0 / 0.2% |
| v2 (125, không nhả) | 18 / 25% | 0.55 / 1.22 | 0.2 / 0% |
| v3 (115, có nhả) | 14 / 18% | 0.05 / 0.31 | 0 / 0.4% |

| Mức "heavier" | Bánh đứng yên | Sai lệch tốc độ | Nhích rồi dừng lại |
|---|---|---|---|
| v1 | 25 / 27% | 53 / 51% | 53 / 48% |
| v2 | 20 / 25% | 40 / 44% | 12 / 17% |
| v3 | 18 / 21% | 46 / 47% | 10 / 16% |

## 6. Test

| Bộ test | Kết quả |
|---|---|
| `firmware/tests` (pytest) | 150 đạt, **2 lỗi** |
| `firmware/tests/test_wheel_control.cpp` | đạt |
| `ros2_ws/src/amr_hardware/test` (lệnh trong `CLAUDE.md`) | 117 đạt, 2 bỏ qua |
| `pi_bringup/test` và `tools` | 58 đạt |
| Biên dịch `pio run -e esp32-s3-devkitc-1` | thành công |

Hai lỗi là `test_calibrated_cpr_odometry_replay_and_motor_safety` và `test_firmware_integration_with_historical_cpr`. Cả hai hỏng ở cùng assert khi chạy trên commit `0f3c880`, trước mọi thay đổi này. Tuy vậy chúng **dừng giữa chừng**, nên các kiểm tra an toàn phía sau trong cùng bài test không được chạy.

Test mới: `test_low_speed_control.cpp` (khối "Breakaway assist"), `test_breakaway_assist_cfg_is_ram_only_and_reaches_wheel_pid`, `test_breakaway_cfg_is_explicit_and_its_rejection_never_blocks`.

## 7. Điểm yếu tác giả đã biết

1. **Mô phỏng không khớp robot.** Bản cũ báo kẹt hơn 50% số lượt mô phỏng ở mức 1.3 kg, còn robot thật chạy đủ 26 chặng ở R3. Với v1 ở mức 1.3 kg, mô phỏng cho 12–17% lần nhích rồi dừng lại, robot thật là 54–59%. Lợi ích của mức giữ 115 so với 100 chỉ hiện rõ ở mức "heavier".
2. **Mức 115 có thể bị chọn sai do thiên lệch mẫu.** Nó dựa trên PWM khi bánh **đã lăn đều** (p90 = 111, p97 = 115 ở R6). Những lúc bánh kẹt hoặc bò ở 110–137 PWM bị loại khỏi phép đo, nên lực thật sự cần có thể cao hơn.
3. **Giới hạn 1.5 s bị xóa chỉ sau một mẫu ≥ 0.03 m/s.** Khi bánh nhích rồi dừng liên tục, tổng thời gian ở lực cao không bị giới hạn. Chưa đo nhiệt và dòng của động cơ hay driver.
4. **Encoder hỏng hoàn toàn:** bánh thật có thể quay mạnh trong tối đa 1.5 s, rồi chạy theo PI thường tới khi báo kẹt.
5. **Mất gói cấu hình:** công tắc không được xác nhận thì xe vẫn chạy. Nếu gói `BREAKAWAY,0` bị mất, trợ lực có thể vẫn bật; trạng thái chỉ hiện là `pending`.
6. **So sánh không được kiểm soát:** mỗi điều kiện 1–2 lượt, điện áp khác nhau (11.6–12.3 V), vị trí tải không được ghi. R4 ghi 1.3 kg nhưng lực lăn giống không tải, người dùng chưa xác nhận. Không rõ có chỉnh cơ khí giữa R5 và R6 không.
7. **Tham số NVS chưa đọc được:** `KP`, `KI`, `KV`, `MINPWM` chỉ là ước lượng trong mô phỏng. `smooth_pi` đang bật là chắc, vì firmware chỉ nhận `BREAKAWAY,1` khi nó bật và đã trả lời `accepted`.
8. **Độ phân giải log:** bản ghi động cơ khoảng 4 Hz, trong khi vòng điều khiển là 20 Hz.

## 8. Câu hỏi cần trả lời

1. Nguyên nhân gốc là lực tăng chậm, hay là cơ khí (tải lệch, bánh tự do, sàn, hộp số)? Số liệu có phân biệt được không?
2. Mức giữ nên là 100, 115, 125 hay tính theo cách khác, ví dụ theo lực vừa làm bánh nhích?
3. Điều kiện nhả trợ lực (một mẫu ≥ 0.03 m/s) có quá nhạy không? Có nên đòi hai mẫu liên tiếp, hoặc tốc độ theo tỉ lệ với lệnh?
4. `holdExtra` có thể trừ quá tay khi PI đã tự giảm tích phân, hoặc khi cộng dồn qua nhiều lần nhích không?
5. Trợ lực độc lập ở từng bánh có làm xe quay lệch khi hai bánh nhích không cùng lúc không?
6. Có tình huống nào trợ lực gây vượt tốc, che lỗi kẹt, hoặc giữ lực sau lệnh dừng không?
7. Trường hợp R5 (đứng yên ở 150 PWM) nên xử lý bằng cơ khí, nâng `MAXPWM`, hay đổi cách gỡ kẹt của Nav2?
8. Cần bao nhiêu lượt, trong điều kiện nào, để kết luận v3 tốt hơn v1?
9. Có cách đơn giản và chắc hơn không, ví dụ bù ma sát (feed-forward) theo chiều và tốc độ, hoặc xung rung?

## 9. Phần phụ: sửa sai số lắp LiDAR (đã chạy trên robot)

Đánh giá nếu còn thời gian.

- LiDAR thật lệch so với vị trí khai báo: 9.3°, x −2.8 cm, y +1.3 cm. `pi_bringup/scan_fix.py` xoay và dời tia về vị trí khai báo (`LIDAR_FIX_YAW_DEG`, `LIDAR_FIX_X`, `LIDAR_FIX_Y` trong `start_robot.sh`). Không sửa TF, vì slam_toolbox sẽ áp vị trí mới vào mọi lần quét đã lưu và làm nhòe bản đồ.
- `ros2_ws/src/web_bridge/config/bridge.yaml`: web đọc `/scan_fixed` thay cho `/scan`.
- Công cụ đo: `tools/calibrate_lidar_mount.py`, test ở `tools/test_calibrate_lidar_mount.py`.
- Kết quả ghi nhận: lệch ngang hệ thống giảm từ 3.4 cm xuống 0.3 cm; còn dư 0.4° và 0.8 cm.
- Phần dấu thời gian quét (`stamp_midpoint_fraction`) trong cùng file **không** thuộc việc này.

## 10. File bằng chứng

- `docs/review_20261213/compare_motion.py`, `docs/review_20261213/sim_breakaway.cpp`
- `logs/flight_20261212_165537.jsonl` (R1), `..._170602.jsonl` (R2), `..._213620_partial.jsonl` (R3), `..._221737_partial.jsonl` (R4 và R5), `..._224443_partial.jsonl` (R6). `_partial` là bản chép khi robot còn ghi log, nhưng đã đủ các lượt chạy.
- Log nằm ngoài git. Nếu chỉ có bản clone, hãy hỏi người dùng để lấy.
- Log rất lớn: lọc bằng script, đừng đọc nguyên file.
