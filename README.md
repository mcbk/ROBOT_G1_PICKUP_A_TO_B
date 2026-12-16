# G1 mang hộp từ A đến B

Chương trình `g1_carry.py` cho Unitree G1 EDU 29 bậc tự do, viết theo tài liệu trong `Document/`.
Mã **chưa chạy trên robot thật**. Các góc khớp `OPEN`, `CLAMP`, `LIFT` là giá trị khởi đầu, cần tinh chỉnh.

## Cài đặt (Ubuntu 20.04/22.04, IP máy 192.168.123.99/24)

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python && pip3 install -e .
ping 192.168.123.164
ip a        # lấy tên cổng mạng, ví dụ enp3s0
```

Trong app Unitree Explore: tắt `g1_arm_example`. Với chế độ tự hành thì bật `unitree_slam` và `lidar_driver`.
Dùng tay cầm đưa robot vào chế độ đi thường (FSM 501), không dùng chế độ chạy (801).

## Lộ trình chạy

| Bước | Lệnh | Điều kiện |
|---|---|---|
| 1. Kiểm tra mạng | `python3 g1_carry.py enp3s0 state` | Chỉ đọc, không gửi lệnh |
| 2. Thử tay | `python3 g1_carry.py enp3s0 arms` | Robot treo trên khung. Phím `o`/`c`/`l` đưa tay về OPEN/CLAMP/LIFT, `g`/`h` gắp/đặt |
| 3. Bàn phím | `python3 g1_carry.py enp3s0 keyboard` | `w s a d q e` đi, space dừng, `g` gắp, `h` đặt, `x` thoát |
| 4. Tay cầm | `python3 g1_carry.py enp3s0 remote` | Lái bằng cần gạt, Y gắp, B đặt, SELECT thoát |
| 5. Tự hành | `map-start`, `map-save`, `where`, rồi `auto` | Sửa `TO_A`, `TO_B` trong file bằng tọa độ đo được |

Tăng tải dần: hộp rỗng, 0,5 kg, 1 kg, 1,5 kg rồi 2 kg.
Ở bước 2, nếu cẳng tay **mở ra** khi vào CLAMP thì đổi `YAW_SIGN = -1.0` ở đầu file.

## An toàn

- Luôn có một người cầm tay điều khiển. Chừa trống ít nhất 2 m quanh robot.
- Dừng bằng Ctrl+C. Chương trình sẽ hỏi đỡ hộp ra rồi mới nhả tay về bộ điều khiển có sẵn.
- Không dùng `kill -9` khi tay đang giữ đồ.
- L2+B (Damping) làm robot đang đứng tự do ngã.
