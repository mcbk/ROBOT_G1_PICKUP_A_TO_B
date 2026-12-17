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
| 2b. Từng khớp | `python3 g1_carry.py enp3s0 joint` | Robot treo trên khung. Xem mục bên dưới |
| 3. Bàn phím | `python3 g1_carry.py enp3s0 keyboard` | `w s a d q e` đi, space dừng, `g` gắp, `h` đặt, `x` thoát |
| 4. Tay cầm | `python3 g1_carry.py enp3s0 remote` | Lái bằng cần gạt, Y gắp, B đặt, A đưa tay lên bê, X hạ tay, SELECT thoát |
| 5. Tự hành | `map-start`, `map-save`, `where`, rồi `auto` | Sửa `TO_A`, `TO_B` trong file bằng tọa độ đo được |

Tăng tải dần: hộp rỗng, 0,5 kg, 1 kg, 1,5 kg rồi 2 kg.
Ở bước 2, nếu cẳng tay **mở ra** khi vào CLAMP thì đổi `YAW_SIGN = -1.0` ở đầu file.

## Điều khiển từng khớp tay (`joint`)

| Phím | Tác dụng |
|---|---|
| ← / → (hoặc `b` / `n`) | Chọn khớp trước / sau (14 khớp tay, chỉ số 15 đến 28) |
| ↑ / ↓ (hoặc `+` / `-`) | Tăng / giảm góc khớp đang chọn |
| `1` / `2` / `3` | Bước 1° / 5° / 10° (mặc định 5°) |
| `r` | Đưa khớp đang chọn về góc lúc bắt đầu |
| `z` | Đưa mọi khớp tay về góc lúc bắt đầu |
| `m` | Bật/tắt đối xứng: chỉnh một tay, tay kia chỉnh theo (mặc định bật) |
| `o` / `c` / `l` | Lưu tư thế hiện tại làm OPEN / CLAMP / LIFT vào `poses.json` |
| `a` / `d` | Lưu làm CARRY (tay lên, ngửa bàn tay, dùng cho nút A) / DOWN (hạ tay, dùng cho nút X) |
| `p` | In góc của tất cả khớp tay |
| `x` | Thoát (tay về tư thế ban đầu rồi nhả arm_sdk) |

Dòng trạng thái cập nhật khoảng 10 lần mỗi giây, hiện các giá trị của khớp đang chọn:
- góc thực tế (độ và rad);
- góc đích;
- vận tốc;
- mô-men ước tính;
- nhiệt độ động cơ.

Dữ liệu cũng được ghi vào file `joint_log_<ngày>_<giờ>.csv` trong thư mục đang chạy.

### Dạy tư thế gắp sát thân

Tay đưa xa ra trước làm trọng tâm dồn về trước và robot mất cân bằng.
Nên dạy tư thế trên robot thật, khi robot treo trên khung:

1. Chạy `joint`, giữ đối xứng bật, bước 1° hoặc 5°.
2. **OPEN:** cánh tay gần như thẳng đứng, sát thân, cẳng tay đưa ra trước, hai cẳng tay cách nhau rộng hơn hộp khoảng 10–12 cm. Nhấn `o`.
3. **CLAMP:** đặt hộp vào giữa, khép vai yaw cho tới khi chạm hộp, rồi khép **thêm khoảng 10°** để tạo lực ép. Nhấn `c`.
4. **LIFT:** từ CLAMP, nâng vai pitch thêm 5–10°, giữ hộp sát thân. Nhấn `l`.
5. Thoát bằng `x`, rồi kiểm tra bằng `arms` (phím `o`/`c`/`l`/`g`/`h`).

`poses.json` nằm cạnh `g1_carry.py` và mọi chế độ tự nạp file này khi khởi động. Muốn dùng lại tư thế mặc định trong code thì xóa file đi.

### Tư thế bê (CARRY) và hạ tay (DOWN)

| Lệnh | Tay cầm (`remote`) | Bàn phím (`keyboard`, `arms`) |
|---|---|---|
| Đưa tay lên, ngửa bàn tay để bê (CARRY) | A | `u` |
| Hạ tay xuống (DOWN) | X | `j` |

- Hai tư thế phải được dạy trước trong `joint`. Nhấn `a` để lưu CARRY, `d` để lưu DOWN.
- Chưa dạy CARRY thì nút A không làm gì và màn hình nhắc cần dạy.
- Chưa dạy DOWN thì nút X đưa tay về tư thế lúc bắt đầu chương trình.
- Khi dạy CARRY, ngửa bàn tay bằng cổ tay roll (khớp 19, đối xứng sang 26).

**Tránh quệt bàn tay vào đùi:** tay đi theo hai giai đoạn.
- **Lên (A):** nâng vai pitch, vai roll và khuỷu trước để bàn tay rời khỏi đùi, sau đó mới xoay vai yaw và cổ tay.
- **Xuống (X) và khi thoát chương trình:** xoay cổ tay về trước, sau đó mới hạ vai và khuỷu.
- **Tùy chọn CLEAR:** nếu vẫn vướng, dạy thêm tư thế trung gian (tay đã nhấc khỏi đùi, cổ tay chưa xoay) bằng phím `k` trong `joint`. Khi đã có CLEAR, tay luôn đi qua CLEAR cả khi lên lẫn khi xuống.

Cơ chế bảo vệ:
- Góc đích bị giới hạn trong tầm khớp theo URDF, chừa thêm 0,1 rad mỗi đầu.
- Khi góc thực lệch khỏi đích quá 20°, chương trình không tăng góc thêm theo hướng đó. Lệch như vậy thường do khớp bị cản hoặc chạm vật.
- Khớp di chuyển tối đa 0,5 rad/s.

## Chạy trên robot thật qua SSH (PC2)

Chạy chương trình trực tiếp trên máy tính phát triển trong robot (PC2, IP `192.168.123.164`), điều khiển qua SSH từ laptop.
Tên cổng mạng, phiên bản Python và mật khẩu cần kiểm tra trên máy của bạn.

### 1. Kết nối SSH

Lần đầu, nối cáp mạng vào robot và đặt IP laptop là `192.168.123.99/24`:

```bash
ping 192.168.123.164
ssh unitree@192.168.123.164      # mật khẩu mặc định thường là 123, xem tài liệu kèm máy
```

Để robot đi lại không vướng cáp, cho PC2 vào cùng mạng WiFi với laptop (chạy trên PC2):

```bash
nmcli dev wifi list
sudo nmcli dev wifi connect "<TÊN_WIFI>" password "<MẬT_KHẨU>"
ip a     # ghi lại IP WiFi của PC2
```

Rút cáp rồi SSH qua IP WiFi: `ssh unitree@<IP_WIFI_PC2>`.

### 2. Cài SDK trên PC2 (một lần)

PC2 dùng CPU ARM (aarch64). Chạy trên PC2:

```bash
python3 --version                                  # cần >= 3.8
python3 -c "import unitree_sdk2py" && echo "SDK đã có"
```

Nếu chưa có SDK:

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python && pip3 install -e .
```

Nếu pip báo lỗi CycloneDDS, build CycloneDDS nhánh `releases/0.10.x` rồi đặt `CYCLONEDDS_HOME` theo README của SDK.

### 3. Đưa chương trình lên PC2

```bash
# PC2 có internet:
git clone https://github.com/mcbk/ROBOT_G1_PICKUP_A_TO_B.git ~/g1_carry
# PC2 không có internet, chép từ laptop:
scp g1_carry.py unitree@192.168.123.164:~/g1_carry/
```

Lần sau chỉ cần `git pull` hoặc `scp` lại.

### 4. Tìm tên cổng mạng nội bộ trên PC2

Chạy trên PC2:

```bash
ip -br a | grep 192.168.123
```

Lấy tên cổng mang IP `192.168.123.164`, thường là `eth0`, làm tham số đầu tiên của chương trình. Đừng dùng cổng WiFi.

### 5. Chạy trong tmux

`tmux` giữ chương trình chạy khi SSH bị rớt, nên tay vẫn giữ hộp:

```bash
sudo apt install -y tmux     # nếu chưa có
tmux new -s g1
cd ~/g1_carry
python3 g1_carry.py eth0 state
```

- Nếu SSH rớt: SSH lại rồi chạy `tmux attach -t g1` để quay về màn hình cũ.
- Ở chế độ `keyboard`, mỗi lệnh đi chỉ có hiệu lực 0,6 giây, nên mất phím thì robot tự dừng.

Phím mũi tên và chế độ đọc phím vẫn hoạt động qua SSH. Chạy lần lượt theo bảng **Lộ trình chạy** ở trên, thay `enp3s0` bằng tên cổng trên PC2 (ví dụ `eth0`).

### 6. Lấy file log góc khớp về laptop

Chạy trên laptop:

```bash
scp "unitree@192.168.123.164:~/g1_carry/joint_log_*.csv" .
```

### Kiểm tra trước mỗi lần chạy

- Trong app Unitree Explore, tắt `g1_arm_example`. Nếu chạy `auto`, bật `unitree_slam` và `lidar_driver`.
- Dùng tay cầm đưa robot vào FSM 501, không dùng chế độ chạy (801).
- Để dừng, dùng Ctrl+C trong cửa sổ SSH.

Lỗi thường gặp:

| Hiện tượng | Nguyên nhân thường gặp |
|---|---|
| Không nhận `rt/lowstate` | Sai tên cổng: dùng cổng có IP `192.168.123.164`, không phải cổng WiFi |
| Tay không cử động | `g1_arm_example` vẫn đang chạy |

## An toàn

- Luôn có một người cầm tay điều khiển. Chừa trống ít nhất 2 m quanh robot.
- Dừng bằng Ctrl+C. Chương trình sẽ hỏi đỡ hộp ra rồi mới nhả tay về bộ điều khiển có sẵn.
- Không dùng `kill -9` khi tay đang giữ đồ.
- L2+B (Damping) làm robot đang đứng tự do ngã.
