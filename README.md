# G1 mang hộp từ A đến B

`g1_carry.py` điều khiển robot **Unitree G1 EDU 29 bậc tự do** gắp một hộp ở điểm A, mang tới điểm B rồi đặt xuống.
Chương trình được viết theo tài liệu trong [`Document/`](Document/).

**Trạng thái hiện tại**
- Các chế độ `state`, `joint`, `arms` và việc dạy tư thế đã chạy trên robot thật.
- Việc robot **đi được trong khi chương trình giữ tay và eo** chưa được xác nhận. Xem mục [Vấn đề đã biết](#13-vấn-đề-đã-biết).
- Chế độ tự hành `auto` chưa được thử.

## Mục lục

1. [Cách chương trình hoạt động](#1-cách-chương-trình-hoạt-động)
2. [An toàn: đọc trước khi chạy](#2-an-toàn-đọc-trước-khi-chạy)
3. [Chuẩn bị](#3-chuẩn-bị)
4. [Cài đặt trên robot (PC2)](#4-cài-đặt-trên-robot-pc2)
5. [Các chế độ chạy](#5-các-chế-độ-chạy)
6. [Chạy lần đầu: từng bước](#6-chạy-lần-đầu-từng-bước)
7. [Dạy tư thế tay](#7-dạy-tư-thế-tay)
8. [Vận hành: mang hộp từ A đến B](#8-vận-hành-mang-hộp-từ-a-đến-b)
9. [Tự hành bằng SLAM](#9-tự-hành-bằng-slam)
10. [Dừng chương trình](#10-dừng-chương-trình)
11. [Thông số có thể chỉnh](#11-thông-số-có-thể-chỉnh)
12. [Xử lý sự cố](#12-xử-lý-sự-cố)
13. [Vấn đề đã biết](#13-vấn-đề-đã-biết)
14. [Tham khảo](#14-tham-khảo)

---

## 1. Cách chương trình hoạt động

Chương trình **không** tự viết bộ điều khiển chân. Bộ điều khiển có sẵn của Unitree vẫn lo giữ thăng bằng và đi. Chương trình chỉ làm hai việc:

| Việc | Giao diện | Ghi chú |
|---|---|---|
| Điều khiển hai tay và eo | topic `rt/arm_sdk` | 50 lần mỗi giây. `motor_cmd[29].q` là trọng số trộn 0→1 giữa lệnh của chương trình và lệnh của Unitree |
| Ra lệnh đi | `LocoClient.SetVelocity` | Chỉ dùng ở chế độ `keyboard`. Ở `remote`, robot đi bằng cần gạt như bình thường |
| Đọc góc khớp và nút tay cầm | topic `rt/lowstate` | Trường `wireless_remote` chứa trạng thái nút |
| Đọc chế độ đi (FSM) | `LocoClient` API 7001 | Dùng để chẩn đoán |
| Tự hành | dịch vụ `slam_operate` | Chỉ dùng ở chế độ `auto` |

```
Laptop ──SSH qua WiFi──► PC2 trong robot ──eth0 (192.168.123.x)──► bộ điều khiển động cơ
  (gõ lệnh, xem kết quả)    (g1_carry.py chạy ở đây)                (rt/lowstate, rt/arm_sdk, LocoClient)
```

Một số điểm quan trọng rút ra khi chạy trên robot thật:
- **`arm_sdk` giành quyền cả 3 khớp eo (12–14).** Nếu chương trình không giữ eo, eo bị mềm và thân trên gục khi bê đồ. Vì vậy chương trình giữ eo ở tư thế lúc khởi động (`CONTROL_WAIST = True`).
- **Tay đưa xa ra trước làm robot mất thăng bằng.** Tư thế tay phải giữ sát thân, và nên dạy trên robot thật thay vì dùng góc mặc định.
- **Không dùng `rt/lowcmd` và không vào chế độ Debug.** Khi đó bộ điều khiển của Unitree tắt, robot đang đứng sẽ ngã.

## 2. An toàn: đọc trước khi chạy

- **Luôn có một người cầm tay điều khiển** và đứng ngoài tầm với của tay robot.
- **Lần đầu thử tay, treo robot trên khung bảo hộ**, chân không chạm đất.
- Khi cho robot đi, **chừa trống ít nhất 2 m** xung quanh.
- **Tăng tải dần:** hộp rỗng → 0,5 kg → 1 kg → 1,5 kg → 2 kg.
- **L2+B (Damping)** làm các khớp mềm đi. Robot đang đứng tự do sẽ ngã. Chỉ dùng khi robot đang treo.
- **Không tắt chương trình bằng `kill -9`** khi tay đang giữ đồ, vì tay sẽ không được nhả đúng cách. Dùng Ctrl+C, xem [mục 10](#10-dừng-chương-trình).
- **Luôn chạy trong `tmux`** để chương trình không bị cắt ngang khi SSH rớt.
- Tổ hợp phím chuyển chế độ trên tay cầm khác nhau tùy phiên bản firmware. Xem hướng dẫn đi kèm robot.

## 3. Chuẩn bị

**Phần cứng**
- Unitree G1 EDU, bản 29 bậc tự do (eo 3 bậc). Không cần bàn tay Dex3 hay Inspire: robot kẹp hộp bằng hai cẳng tay.
- Hộp mẫu theo tài liệu: 18 × 18 × 18 cm, tối đa 2 kg. Dán đệm cao su vào mặt trong cẳng tay hoặc hai mặt hộp để tăng ma sát.
- Ở điểm B: một bàn cao khoảng 75 cm, hoặc người đỡ hộp. Đo chiều cao đáy hộp khi robot đang bê rồi chỉnh bàn cho khớp.
- Khung treo bảo hộ cho các lần thử đầu.

**Phần mềm**
- PC2 trong robot: Ubuntu, CPU ARM (aarch64), Python ≥ 3.8.
- Laptop bất kỳ có SSH (Windows, macOS hoặc Linux) để điều khiển từ xa.

**Trong app Unitree Explore**
- **Tắt dịch vụ `g1_arm_example`** trước khi chạy chương trình. Nếu không tắt, tay sẽ không cử động.
- Nếu dùng chế độ `auto`: bật `unitree_slam` và `lidar_driver`, và không điều hướng bằng app cùng lúc.

## 4. Cài đặt trên robot (PC2)

Chương trình chạy **trên PC2** (máy tính phát triển trong robot). Laptop chỉ dùng để SSH vào và gõ lệnh.

### 4.1. Kết nối SSH

**Lần đầu, qua cáp mạng.** Đặt IP laptop là `192.168.123.99/24`, rồi chạy:

```bash
ping 192.168.123.164
ssh unitree@192.168.123.164      # mật khẩu mặc định thường là 123, xem tài liệu kèm máy
```

**Qua WiFi, để robot đi lại không vướng cáp.** Chạy trên PC2:

```bash
nmcli dev wifi list
sudo nmcli dev wifi connect "<TÊN_WIFI>" password "<MẬT_KHẨU>"
ip -br a        # ghi lại IP của wlan0
```

Từ đó về sau, SSH bằng IP WiFi: `ssh unitree@<IP_PC2>`.

> Trên Windows, gõ lệnh `ssh` trong **terminal** (VS Code: menu Terminal → New Terminal), không gõ trong ô chat.
> Dòng nhắc `PS C:\...>` nghĩa là bạn đang ở laptop. Dòng nhắc `unitree@ubuntu:~$` nghĩa là bạn đang ở trong robot.

**Không muốn gõ mật khẩu mỗi lần?** Cài khóa SSH. Chạy trên laptop, PowerShell:

```powershell
ssh-keygen -t ed25519
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh unitree@<IP_PC2> "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
```

### 4.2. Cài SDK (một lần)

Chạy trên PC2:

```bash
python3 --version                                          # cần >= 3.8
python3 -c "import unitree_sdk2py; print('SDK OK')"        # đã có SDK thì bỏ qua mục này
```

Nếu chưa có SDK:

```bash
sudo apt update && sudo apt install -y git cmake g++ python3-pip tmux
cd ~
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd ~/unitree_sdk2_python && pip3 install -e .
```

Nếu `pip3 install` báo `Could not locate cyclonedds`, hãy build CycloneDDS 0.10.x. Lỗi này hay gặp trên aarch64, và bước build mất khoảng 5–10 phút:

```bash
cd ~
git clone https://github.com/eclipse-cyclonedds/cyclonedds -b releases/0.10.x
cd cyclonedds && mkdir -p build install && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/cyclonedds/install -DBUILD_EXAMPLES=OFF
cmake --build . --target install -j4
echo 'export CYCLONEDDS_HOME=$HOME/cyclonedds/install' >> ~/.bashrc
export CYCLONEDDS_HOME=$HOME/cyclonedds/install
cd ~/unitree_sdk2_python && pip3 install -e .
```

Kiểm tra lại: `python3 -c "import unitree_sdk2py; print('SDK OK')"`.

### 4.3. Đưa chương trình lên robot

**Cách 1: PC2 có internet.** Chạy trên PC2:

```bash
git clone https://github.com/mcbk/ROBOT_G1_PICKUP_A_TO_B.git ~/g1_carry
# Lần sau cập nhật:
cd ~/g1_carry && git pull
```

**Cách 2: copy từ laptop.** Chạy trên laptop, trong thư mục dự án:

```powershell
ssh unitree@<IP_PC2> "mkdir -p ~/g1_carry"
scp g1_carry.py unitree@<IP_PC2>:~/g1_carry/
```

Lệnh `scp` chỉ ghi đè `g1_carry.py`. File `poses.json` chứa các tư thế đã dạy trên robot vẫn giữ nguyên.

Kiểm tra trên PC2:

```bash
python3 -m py_compile ~/g1_carry/g1_carry.py && echo "File OK"
```

### 4.4. Tìm tên cổng mạng nội bộ

Chạy trên PC2:

```bash
ip -br a | grep 192.168
```

```
eth0   UP   192.168.123.164/24 ...     <- cổng nội bộ: dùng tên này
wlan0  UP   192.168.0.x/24 ...         <- WiFi: chỉ để SSH, KHÔNG dùng cho chương trình
```

Tham số đầu tiên của chương trình **luôn là cổng nội bộ** (thường là `eth0`), kể cả khi bạn SSH vào bằng WiFi.
Nếu truyền nhầm `wlan0`, chương trình sẽ báo `Không nhận được rt/lowstate`.

## 5. Các chế độ chạy

Cú pháp chung, chạy trên PC2:

```bash
cd ~/g1_carry
python3 g1_carry.py <cổng mạng> <chế độ>        # ví dụ: python3 g1_carry.py eth0 state
```

| Chế độ | Làm gì | Tay | Chân | Điều kiện |
|---|---|---|---|---|
| `state` | Đọc góc khớp eo, tay và nút tay cầm | — | — | Bất kỳ |
| `diag` | Đọc chế độ đi (FSM) của robot và góc eo | — | — | Bất kỳ |
| `joint` | Chỉnh từng khớp tay bằng phím, dạy và lưu tư thế, ghi log CSV | Có | — | Robot treo |
| `arms` | Thử các tư thế, gắp, đặt, bê, hạ bằng phím | Có | — | Robot treo |
| `keyboard` | Lái bằng bàn phím và điều khiển tay | Có | Có | Robot đứng, chế độ đi thường |
| `remote` | Lái bằng cần gạt tay cầm, điều khiển tay bằng nút | Có | (cần gạt) | Robot đứng, chế độ đi thường |
| `auto` | Tự đi START → A → gắp → B → đặt bằng SLAM | Có | Có | Đã có bản đồ và tọa độ |
| `map-start`, `map-save`, `where` | Công cụ lập bản đồ SLAM | — | — | Xem [mục 9](#9-tự-hành-bằng-slam) |

Chạy trong `tmux` để chương trình không bị dừng khi SSH rớt:

```bash
tmux new -s g1          # tạo phiên mới
tmux attach -t g1       # quay lại phiên cũ sau khi SSH lại
```

## 6. Chạy lần đầu: từng bước

Làm theo thứ tự. **Bước nào đạt mới sang bước sau.**

### Bước 1: Kiểm tra mạng (`state`)

```bash
python3 g1_carry.py eth0 state
```

**Đạt khi:** màn hình in góc các khớp hai lần mỗi giây, và giá trị `nút=0x....` thay đổi khi bấm nút trên tay cầm.

| Nút | Giá trị |
|---|---|
| A | `0x0100` |
| B | `0x0200` |
| X | `0x0400` |
| Y | `0x0800` |
| SELECT | `0x0008` |

Nếu tay cầm của bạn cho giá trị khác bảng trên, hãy sửa các hằng số `A_BTN`, `B_BTN`, `X_BTN`, `Y_BTN` trong code.

### Bước 2: Kiểm tra chế độ đi (`diag`)

Dùng tay cầm cho robot đứng dậy và vào **chế độ đi thường**, rồi chạy:

```bash
python3 g1_carry.py eth0 diag
```

Lái thử bằng cần gạt. Màn hình in một dòng mỗi khi chế độ thay đổi, ví dụ:

```
14:05:12 FSM id=501 (Đi thường (29 DoF)) | fsm mode=0 | balance mode=1 | eo (độ) [0.3, -0.1, 0.5]
```

| FSM | Ý nghĩa |
|---|---|
| **500 / 501** | **Đi thường.** Đây là chế độ cần dùng. 501 là bản 29 bậc tự do |
| 801 | Chạy. **Không dùng**: khi tay do `arm_sdk` điều khiển, robot không nhận lệnh đi |
| 1 | Damping (khớp mềm) |
| 4 | Đứng khóa, chưa đi được |

**Đạt khi:** FSM là 500 hoặc 501 và robot đi được bằng cần gạt.

### Bước 3: Kiểm tra chiều quay từng khớp (`joint`, robot treo)

```bash
python3 g1_carry.py eth0 joint
```

Nhấn `1` để chọn bước 1°. Chọn từng khớp bằng ←/→, nhích bằng ↑/↓, quan sát chiều quay, rồi nhấn `r` đưa khớp đó về. Chi tiết phím xem [mục 7.2](#72-phím-trong-chế-độ-joint).

### Bước 4: Dạy tư thế tay (`joint`, robot treo)

Xem [mục 7](#7-dạy-tư-thế-tay).

### Bước 5: Thử gắp, đặt, bê, hạ (`arms`, robot treo)

```bash
python3 g1_carry.py eth0 arms
```

Lúc khởi động, màn hình phải in các dòng `Dùng tư thế ... đã dạy`.

| Phím | Tác dụng |
|---|---|
| `o` / `c` / `l` | Đưa tay tới OPEN / CLAMP / LIFT |
| `g` | Gắp: mở tay → chờ đặt hộp → kẹp → kiểm tra → nâng |
| `h` | Đặt: chờ → hạ tay → mở tay |
| `u` | Đưa tay lên tư thế bê (CARRY) |
| `j` | Hạ tay (DOWN) |
| `x` | Thoát |

**Đạt khi:**
1. Nhấn `g` khi **không có hộp**, màn hình báo `Chưa kẹp được hộp` và tay mở ra.
2. Nhấn `g` và đặt **hộp rỗng** vào tay, màn hình báo `Đã kẹp, sai lệch khớp kẹp: trái 0.1xx rad, phải 0.1xx rad`, tay nâng được hộp và hộp không trượt khi kéo nhẹ.
3. Nhấn `u` và `j`, bàn tay không quệt vào đùi.

### Bước 6: Thử trên sàn (`remote`)

Hạ robot xuống sàn, cho robot vào chế độ đi thường, rồi chạy:

```bash
python3 g1_carry.py eth0 remote
```

Thử lần lượt, mỗi bước ổn mới sang bước sau:
1. Chưa bấm nút nào: robot có đứng vững không, có đi được bằng cần gạt không?
2. Bấm Y khi không có hộp: robot có giữ thăng bằng khi tay chuyển động không?
3. Bấm Y với hộp rỗng: robot có đứng vững khi nâng không? Sau đó lái thật chậm.
4. Tăng dần khối lượng hộp.

## 7. Dạy tư thế tay

Các góc mặc định trong code chỉ là ước tính. **Cách đáng tin cậy nhất là dạy tư thế trên robot thật**: chỉnh tay bằng phím tới đúng chỗ rồi lưu lại.

### 7.1. Các tư thế

| Tư thế | Dùng khi | Phím lưu | Bắt buộc? |
|---|---|---|---|
| **OPEN** | Mở tay chờ đặt hộp | `o` | Nên dạy |
| **CLAMP** | Kẹp hộp | `c` | Nên dạy |
| **LIFT** | Nâng hộp sau khi kẹp | `l` | Nên dạy |
| **CARRY** | Đưa tay lên, ngửa bàn tay để bê (nút A) | `a` | Bắt buộc nếu dùng nút A |
| **DOWN** | Hạ tay (nút X) | `d` | Không. Chưa dạy thì tay về tư thế lúc khởi động |
| **CLEAR** | Điểm trung gian để bàn tay không quệt vào đùi | `k` | Không. Chỉ dạy khi tay vẫn vướng đùi |

Tư thế được lưu vào `~/g1_carry/poses.json`, nằm cạnh `g1_carry.py`. **Mọi chế độ tự nạp file này khi khởi động**, nên không cần sửa code.
Lưu lại một tư thế chỉ ghi đè tư thế đó. Muốn bỏ một tư thế đã dạy, xóa mục tương ứng trong `poses.json`. Muốn quay về toàn bộ tư thế mặc định, xóa cả file.

### 7.2. Phím trong chế độ `joint`

| Phím | Tác dụng |
|---|---|
| ← / → (hoặc `b` / `n`) | Chọn khớp trước / sau |
| ↑ / ↓ (hoặc `+` / `-`) | Tăng / giảm góc khớp đang chọn |
| `1` / `2` / `3` | Bước 1° / 5° / 10° (mặc định 5°) |
| `m` | Bật/tắt **đối xứng**: chỉnh một tay, tay kia tự chỉnh theo (mặc định bật) |
| `r` | Đưa khớp đang chọn về góc lúc khởi động |
| `z` | Đưa mọi khớp tay về góc lúc khởi động |
| `o` `c` `l` `a` `d` `k` | Lưu tư thế hiện tại làm OPEN, CLAMP, LIFT, CARRY, DOWN, CLEAR |
| `p` | In góc tất cả khớp tay |
| `x` | Thoát |

Dòng trạng thái cập nhật khoảng 10 lần mỗi giây:

```
[18] L_elbow  thực 11.5° (+0.200 rad) | đích 30.0° | dq +0.00 | tau +2.1Nm 38°C | bước 1° | đối xứng
```

- `thực`: góc đo được từ robot.
- `đích`: góc bạn đang ra lệnh.
- `dq`: vận tốc khớp.
- `tau`: mô-men ước tính.
- Số cuối là nhiệt độ động cơ.

Mỗi lần chạy, dữ liệu được ghi vào `joint_log_<ngày>_<giờ>.csv` trong thư mục đang chạy.

**Bảng khớp tay:**

| Tay trái | Tay phải | Khớp | Ghi chú |
|---|---|---|---|
| 15 | 22 | Vai pitch | Đưa tay ra trước hoặc ra sau |
| 16 | 23 | Vai roll | Dang tay ra hoặc khép vào thân |
| 17 | 24 | Vai yaw | Xoay cánh tay. Khép cẳng tay vào khi khuỷu đang gập |
| 18 | 25 | Khuỷu | Gập hoặc duỗi |
| 19 | 26 | Cổ tay roll | Ngửa hoặc úp bàn tay |
| 20 | 27 | Cổ tay pitch | |
| 21 | 28 | Cổ tay yaw | |

Các khớp eo (12–14) được giữ cố định ở góc lúc khởi động và không chỉnh được trong `joint`.

### 7.3. Quy trình dạy (robot treo trên khung)

```bash
python3 g1_carry.py eth0 joint
```

Giữ chế độ đối xứng bật. Dùng bước 5° để chỉnh nhanh, bước 1° để chỉnh tinh.

1. **OPEN:** cánh tay gần thẳng đứng, **sát thân**. Cẳng tay đưa ra trước ngang bụng, hai cẳng tay cách nhau rộng hơn hộp khoảng 10–12 cm. Nhấn `o`.
2. **CLAMP:** đặt hộp vào giữa hai cẳng tay, có người đỡ đáy hộp.
   - Khép tay bằng vai yaw (17) hoặc vai roll (16), tùy khớp nào làm cẳng tay khép vào hộp hiệu quả hơn.
   - Nhích tới khi **cả hai cẳng tay chạm hộp**. Dấu hiệu: góc `thực` đứng yên dù góc `đích` vẫn tăng.
   - Khép **thêm khoảng 10°** để tạo lực ép, rồi nhấn `c`.
3. **LIFT:** từ CLAMP, nâng vai pitch (15) thêm 5–10°, giữ hộp sát thân. Nhấn `l`.
4. **CARRY** (nếu dùng nút A): nâng vai pitch (15), chỉnh khuỷu (18) cho cẳng tay nằm ngang, ngửa bàn tay bằng cổ tay roll (19). Nhấn `a`.
5. **DOWN** (tùy chọn): đưa tay về vị trí hạ mong muốn. Nhấn `d`.
6. **CLEAR** (chỉ khi bàn tay vẫn quệt đùi): từ tư thế tay buông, nâng vai pitch và dang vai roll ra một chút, cho tới khi bàn tay cách đùi khoảng 10 cm. **Không xoay cổ tay.** Nhấn `k`.
7. Nhấn `x` để thoát, rồi kiểm tra bằng `arms` như ở [bước 5](#bước-5-thử-gắp-đặt-bê-hạ-arms-robot-treo).

**Lưu ý khi dạy:**
- **Giữ tay sát thân.** Tay càng đưa ra xa, trọng tâm càng dồn về trước và robot càng dễ mất thăng bằng, nhất là khi có tải.
- **Lực kẹp đến từ phần khép thêm sau khi chạm hộp.** Khép thêm khoảng 10° (≈ 0,17 rad) cho lực ép khoảng 40 N mỗi bên, đủ cho hộp 2 kg. Khép thêm ít hơn 6° thì lực ép yếu.
- **Nếu dùng Y (kẹp) rồi A (bê):** dạy CARRY khi **đang có hộp trong tay**, để tư thế bê vẫn giữ lực ép hoặc đỡ được đáy hộp. Nếu CARRY mở tay rộng hơn CLAMP, hộp sẽ rơi.

### 7.4. Tay di chuyển thế nào

- **Mọi chuyển động** đều được nội suy với tốc độ tối đa `ARM_SPEED` (mặc định 0,3 rad/s). Chương trình chuyển sang bước tiếp ngay khi tay tới đích.
- **Gắp (Y / `g`):** tới OPEN → chờ `PICK_WAIT_S` giây để đặt hộp → tới CLAMP → kiểm tra đã kẹp được chưa → tới LIFT. Mất khoảng 4 giây.
- **Kiểm tra kẹp:** chương trình xem các khớp có góc khác nhau giữa OPEN và CLAMP.
  - Nếu khớp đó tới đích hết cỡ (sai lệch < 0,04 rad), tay đã khép hết mà không chạm gì: chương trình báo `Chưa kẹp được hộp` và mở tay.
  - Nếu khớp bị hộp chặn lại (sai lệch lớn), hộp đã được kẹp: chương trình nâng hộp.
- **Đặt (B / `h`):** chờ `PLACE_WAIT_S` giây → tới CLAMP (hạ xuống) → tới OPEN (mở tay). Mất khoảng 3,5 giây.
- **Bê (A / `u`) và hạ (X / `j`)** đi theo hai giai đoạn để bàn tay không quệt vào đùi:
  - **Lên:** vai pitch, vai roll và khuỷu tới đích trước, sau đó mới xoay vai yaw và cổ tay.
  - **Xuống:** xoay cổ tay và vai yaw về trước, sau đó mới hạ vai và khuỷu.
  - **Đã dạy CLEAR:** tay đi qua CLEAR cả khi lên lẫn khi xuống.
- **Khi thoát chương trình:** tay hạ về tư thế lúc khởi động theo kiểu "xuống" ở trên, rồi trả quyền điều khiển cho Unitree trong khoảng 2 giây.

## 8. Vận hành: mang hộp từ A đến B

### 8.1. Bằng tay cầm (`remote`), cách khuyên dùng

```bash
python3 g1_carry.py eth0 remote
```

Robot đi bằng cần gạt như bình thường. Chương trình chỉ thêm các nút điều khiển tay:

| Nút | Tác dụng |
|---|---|
| Cần gạt | Đi, xoay (bộ điều khiển của Unitree) |
| **Y** | Gắp hộp (kẹp bằng cẳng tay) |
| **B** | Đặt hộp |
| **A** | Đưa tay lên tư thế bê, ngửa bàn tay (CARRY) |
| **X** | Hạ tay (DOWN) |
| **SELECT** | Thoát chương trình |

Chương trình chỉ xử lý khi bạn **bấm rồi thả đúng một nút**. Tổ hợp như L2+B (Damping) không bị hiểu thành lệnh đặt hộp.
Màn hình cũng báo khi robot đổi chế độ đi, và cảnh báo nếu robot rời chế độ đi thường.

**Quy trình:**
1. Chạy lệnh trên, đợi khoảng 2 giây cho tới khi dòng hướng dẫn nút hiện ra.
2. Lái tới điểm A, thả cần gạt cho robot đứng yên.
3. Bấm **Y**. Trong 1,5 giây chờ, đặt hộp vào giữa hai cẳng tay và đỡ đáy hộp cho tới khi tay nâng xong.
4. Lái **chậm** tới điểm B, rồi thả cần gạt.
5. Bấm **B**. Sau 1 giây, tay hạ xuống và mở ra để đặt hộp lên bàn.
6. Bấm **SELECT**, rồi nhấn Enter trong cửa sổ SSH để nhả tay.

**Không lái robot trong lúc tay đang gắp hoặc đặt** (khoảng 4 giây).

### 8.2. Bằng bàn phím (`keyboard`)

```bash
python3 g1_carry.py eth0 keyboard
```

| Phím | Tác dụng |
|---|---|
| `w` / `s` | Tiến / lùi |
| `a` / `d` | Sang trái / phải |
| `q` / `e` | Xoay trái / phải |
| Space | Dừng |
| `g` / `h` | Gắp / đặt |
| `u` / `j` | Đưa tay lên bê / hạ tay |
| `x` | Thoát |

- Mỗi lần bấm phím đi, robot chỉ đi trong 0,6 giây: **giữ phím** để đi liên tục. Nếu mất kết nối, robot tự dừng.
- Mỗi lần bấm, màn hình in lệnh đã gửi và mã trả về, ví dụ `phím w: vx=0.2 vy=0 wz=0 -> code 0`. Mã khác 0 nghĩa là robot từ chối lệnh, xem [mục 12](#12-xử-lý-sự-cố).
- Lúc khởi động, chương trình in chế độ FSM của robot và cảnh báo nếu robot không ở chế độ đi thường.

## 9. Tự hành bằng SLAM

Chưa được thử trên robot thật.

**Giới hạn của dịch vụ SLAM, theo tài liệu hãng:**
- Trong nhà, sàn phẳng, cảnh tĩnh và nhiều đặc trưng, mỗi chiều dưới 45 m.
- Mỗi điểm đích cách vị trí hiện tại tối đa 10 m, và robot đi theo **đường thẳng**.
- Vật cản thấp dưới khoảng 50 cm có thể không được phát hiện. Không để người, kính hoặc bậc thang trên đường đi.

**Quy trình:**
1. Đánh dấu điểm START trên sàn, đặt robot tại đó, chạy `python3 g1_carry.py eth0 map-start`.
2. Lái robot **chậm** bằng tay cầm đi hết khu vực, rồi chạy `python3 g1_carry.py eth0 map-save`. Bản đồ được lưu vào `/home/unitree/carry_map.pcd`.
3. Đưa robot về START, quay đúng hướng như lúc bắt đầu, chạy `python3 g1_carry.py eth0 where`. Lái tới A rồi tới B, ghi lại tọa độ `x`, `y` và quaternion `q_z`, `q_w` được in ra.
4. Sửa `TO_A` và `TO_B` trong `g1_carry.py`. Mỗi điểm cách điểm trước dưới 10 m, và đường thẳng giữa hai điểm phải trống:
   ```python
   TO_A = [P(1.0, 0.0)]
   TO_B = [P(3.0, 0.0), P(3.0, 2.0, 0.707, 0.707)]   # P(x, y, q_z, q_w)
   ```
5. Đưa robot về START và chạy `python3 g1_carry.py eth0 auto`. Nhấn Enter khi đường đi đã trống.

Nếu cần đi vòng tránh vật cản, cần chuyển sang ROS 2 với Nav2. Nếu cần robot tự tìm hộp, cần thêm camera (ví dụ D435i) và AprilTag. Bản này giả định có người đặt hộp vào tay robot tại A.

## 10. Dừng chương trình

| Chế độ | Thoát bình thường | Thoát khẩn |
|---|---|---|
| `joint`, `arms`, `keyboard` | `x` | Ctrl+C |
| `remote` | SELECT | Ctrl+C |
| `auto` | — | Ctrl+C (điều hướng SLAM được tạm dừng) |
| `state`, `diag` | Ctrl+C | Ctrl+C |

Sau khi thoát, chương trình in **`Đỡ hộp ra, rồi nhấn Enter để nhả tay`**. Nếu tay đang giữ hộp, đỡ hộp trước rồi mới nhấn Enter. Tay sẽ hạ về tư thế lúc khởi động rồi trả quyền cho Unitree. Nếu bạn nhấn Ctrl+C lần nữa ở bước này, chương trình vẫn nhả tay.

**Nếu mất cửa sổ đang chạy:**
- SSH lại, chạy `tmux attach -t g1`, rồi nhấn Ctrl+C.
- Hoặc từ một cửa sổ SSH khác: `pkill -INT -f g1_carry.py`. Lệnh này gửi tín hiệu giống Ctrl+C.
- **Không dùng `kill -9`.**

## 11. Thông số có thể chỉnh

Các thông số nằm ở đầu `g1_carry.py`.

| Thông số | Mặc định | Ý nghĩa |
|---|---|---|
| `ARM_SPEED` | 0.3 rad/s | Tốc độ tối đa của khớp tay. Tăng thì nhanh hơn nhưng robot khó giữ thăng bằng hơn |
| `PICK_WAIT_S` | 1.5 s | Thời gian để người đặt hộp vào tay khi gắp |
| `PLACE_WAIT_S` | 1.0 s | Thời gian chờ trước khi hạ tay đặt hộp |
| `SETTLE_S` | 0.3 s | Chờ thêm sau khi tay tới đích |
| `CLAMP_SETTLE_S` | 0.5 s | Chờ lực ép ổn định trước khi kiểm tra kẹp. Không nên giảm dưới 0.3 |
| `CLAMP_MIN_ERR` | 0.04 rad | Ngưỡng sai lệch để coi là đã chạm hộp |
| `CONTROL_WAIST` | `True` | Giữ eo qua `arm_sdk`. **Không đặt `False`**: eo sẽ mềm và thân trên gục |
| `WAIST_KP`, `WAIST_KD` | 200, 5 | Độ cứng giữ eo |
| `WEIGHT_RAMP_S` | 2.0 s | Thời gian chuyển quyền điều khiển tay giữa chương trình và Unitree |
| `YAW_SIGN` | 1.0 | Đổi thành −1 nếu tư thế CLAMP mặc định làm cẳng tay mở ra. Không ảnh hưởng tư thế đã dạy |
| `LIMIT_MARGIN` | 0.10 rad | Khoảng chừa ở mỗi đầu tầm khớp |
| `MAX_LEAD` | 0.35 rad | Trong `joint`, không cho góc đích vượt xa góc thực quá 20° |
| `MAP`, `START`, `TO_A`, `TO_B` | — | Bản đồ và tọa độ cho chế độ `auto` |

**Cơ chế bảo vệ có sẵn:**
- Góc đích bị giới hạn trong tầm khớp theo URDF của G1, chừa thêm `LIMIT_MARGIN`.
- Trong `joint`, nếu góc thực lệch khỏi đích quá 20°, chương trình không cho tăng góc thêm theo hướng đó. Lệch như vậy thường do khớp bị cản.
- Quyền điều khiển tay được chuyển từ từ trong 2 giây, cả khi nhận lẫn khi trả, nên tay không giật.
- Lệnh đi ở `keyboard` chỉ có hiệu lực 0,6 giây.

## 12. Xử lý sự cố

| Hiện tượng | Nguyên nhân thường gặp | Cách xử lý |
|---|---|---|
| `Không nhận được rt/lowstate` | Truyền sai tên cổng mạng | Dùng cổng có IP `192.168.123.164`, thường là `eth0`. Không dùng `wlan0` |
| `ModuleNotFoundError: unitree_sdk2py` | Chưa cài SDK | Xem [mục 4.2](#42-cài-sdk-một-lần) |
| Lỗi `termios` hoặc `tty` khi chạy | Chạy trên Windows | Chương trình chỉ chạy trên Linux. Chạy trên PC2 qua SSH |
| Tay không cử động | `g1_arm_example` vẫn bật | Tắt trong app Unitree Explore |
| **Thân trên gục khi bê đồ** | Eo không được giữ | Kiểm tra `CONTROL_WAIST = True` |
| **Robot không đi** | Sai chế độ đi, hoặc việc giữ eo chặn bộ điều khiển đi | Chạy `diag` (xem bước 2). FSM phải là 500/501. Xem [mục 13](#13-vấn-đề-đã-biết) |
| `SetVelocity lỗi, code = ...` | Robot từ chối lệnh đi | Kiểm tra FSM bằng `diag`. Mã 31xx là lỗi kết nối hoặc hết thời gian chờ |
| Robot mất thăng bằng khi tay đưa lên | Tay quá xa thân, hoặc di chuyển quá nhanh | Dạy lại tư thế sát thân hơn, giảm `ARM_SPEED` |
| `Chưa kẹp được hộp`, sai lệch ≈ 0 dù có hộp | CLAMP không khép tới hộp | Dạy lại CLAMP khép sâu hơn. Thử khép bằng vai roll thay vì vai yaw |
| `Lực ép có thể yếu` hoặc hộp trượt | Khép thêm sau khi chạm hộp chưa đủ | Dạy lại CLAMP, khép thêm 5–10°. Dán đệm cao su |
| Bàn tay quệt vào đùi khi bấm A hoặc X | Đường đi của tay đi sát đùi | Dạy tư thế CLEAR (phím `k`) |
| Nút A không làm gì | Chưa dạy CARRY | Dạy CARRY (phím `a` trong `joint`) |
| Bấm nút tay cầm không có tác dụng | Mã nút khác bảng ở bước 1 | Chạy `state`, xem giá trị `nút=`, rồi sửa `A_BTN`… trong code |
| `SLAM API ... thất bại` | Chưa bật dịch vụ SLAM hoặc sai đường dẫn bản đồ | Bật `unitree_slam` và `lidar_driver`, kiểm tra `MAP` |

## 13. Vấn đề đã biết

**Robot có đi được khi chương trình giữ eo hay không: chưa xác nhận.**
- Nếu không giữ eo, thân trên gục khi bê đồ. Đã thấy trên robot thật.
- Nếu giữ eo, có thể bộ điều khiển đi của Unitree không bước được, vì nó cần dùng eo để giữ thăng bằng.

Cách kiểm tra:
1. Chạy `diag` để chắc robot ở FSM 500/501 và đi được khi chưa chạy chương trình.
2. Chạy `remote` và thử lái **trước khi** bấm Y.

Nếu robot đi được ở bước 1 nhưng không đi được ở bước 2, cần đổi cách giữ eo. Ví dụ: chỉ giữ eo khi đang gắp hoặc đặt, còn khi đi thì trả eo cho Unitree.

## 14. Tham khảo

- Tài liệu gốc của dự án: [`Document/Unitree G1 EDU Mang đồ từ điểm A đến điểm B.docx`](Document/)
- SDK Python của Unitree: <https://github.com/unitreerobotics/unitree_sdk2_python>
- Trung tâm tài liệu G1 của Unitree: <https://support.unitree.com/home/en/G1_developer>
- `xr_teleoperate`, ví dụ điều khiển tay qua `arm_sdk`: <https://github.com/unitreerobotics/xr_teleoperate>
