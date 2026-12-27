# Đo góc lệch của pallet và vật bất kỳ bằng camera 3D hoặc lidar

Cắm camera 3D hoặc nối lidar, khai báo kích thước của vật, ứng dụng báo ngay vật đang **lệch bao nhiêu độ**, lệch ngang bao nhiêu và còn cách bao xa. Kết quả hiện trên trình duyệt và gửi được cho robot để chạy PID hoặc dẫn đường.

![Ứng dụng đang đo góc lệch của pallet](knowledge/ung-dung/do-goc.gif)

- **Vật nào cũng được:** pallet, thùng, tủ, bàn, xe đẩy, kệ kho, trạm sạc, file CAD, hoặc quét thẳng bằng camera.
- **Không phải huấn luyện AI**, không cần card đồ họa, không cần mạng khi chạy.
- **Camera:** Intel RealSense dòng D400, Orbbec, Luxonis OAK-D.
- **Lidar:** loại 3D quay từ 16 tia, Livox Mid-360, và lidar 2D. [Cách nối lidar](#dùng-lidar-thay-cho-camera).
- **Máy tính:** Windows 10/11 hoặc Ubuntu, chạy trong Docker. Windows chưa có Docker vẫn chạy được.

> [!IMPORTANT]
> Mọi con số trong tài liệu này đo trên dữ liệu mô phỏng có nhiễu giống camera stereo và lidar. Ứng dụng chưa được thử với camera, lidar và robot thật. Trước khi cho xe tự chạy, hãy so kết quả với thước theo [mục Đo kiểm bằng thước](#bước-6-đo-kiểm-bằng-thước-trước-khi-cho-xe-chạy).

**Mục lục:** [Cài đặt](#cài-đặt) · [Hướng dẫn sử dụng](#hướng-dẫn-sử-dụng) · [Nối với robot](#bước-5-nối-với-robot) · [Đo kiểm bằng thước](#bước-6-đo-kiểm-bằng-thước-trước-khi-cho-xe-chạy) · [Dùng lidar](#dùng-lidar-thay-cho-camera) · [Khi chưa nhận ra vật](#khi-ứng-dụng-chưa-nhận-ra-vật) · [Độ chính xác](#độ-chính-xác) · [Giới hạn](#giới-hạn) · [Docking, ROS 2, Nav2](#tự-lái-vào-vật-pid-ros-2-nav2) · [Cách hoạt động](#cách-hoạt-động) · [Dành cho lập trình viên](#dành-cho-lập-trình-viên)

---

## Cài đặt

### Windows

1. Cài Docker Desktop rồi khởi động lại máy. Muốn chạy thẳng trên Windows, không qua Docker, thì bỏ qua bước này; cách dùng y như nhau.

   ```powershell
   winget install Docker.DockerDesktop
   ```

2. Tải mã nguồn. Chưa có Git thì bấm **Code → Download ZIP** ở đầu trang này rồi giải nén.

   ```powershell
   git clone https://github.com/duchoang206/Docking-using-camera-3D.git
   ```

3. Cắm camera vào cổng USB 3.
4. Mở thư mục vừa tải, bấm đúp **`start.bat`**. Lần đầu nó tải khoảng 200 MB nên mất vài phút, các lần sau mở trong vài giây.
5. Trình duyệt tự mở trang <http://127.0.0.1:8765>. Để cửa sổ `start.bat` mở trong lúc dùng, vì nó đang đọc camera.

Windows hỏi "Windows protected your PC" khi mở file tải từ mạng: bấm **More info → Run anyway**.

Camera hãng khác thì ghi tên hãng sau `start.bat`:

```powershell
.\start.bat orbbec
```

```powershell
.\start.bat oakd
```

### Ubuntu

1. Cài Docker theo [hướng dẫn của Docker](https://docs.docker.com/engine/install/ubuntu/), và thêm quyền cho tài khoản của bạn (đăng xuất rồi đăng nhập lại):

   ```bash
   sudo usermod -aG docker $USER
   ```

2. Tải mã nguồn, cắm camera, rồi chạy:

   ```bash
   git clone https://github.com/duchoang206/Docking-using-camera-3D.git
   cd Docking-using-camera-3D
   ./start.sh              # camera khác: ./start.sh orbbec    hoặc  ./start.sh oakd
   ```

3. Mở <http://localhost:8765>.

### Chưa có camera

Trên màn hình chính bấm **Chạy thử với camera ảo** hoặc **Chạy thử với lidar ảo**. Kéo ba thanh trượt để đổi vị trí thật của vật rồi so với số ứng dụng đo được. Mọi chức năng khác dùng như thiết bị thật.

### Các phần nối với nhau thế nào

![Sơ đồ nối camera, lidar, Docker, trình duyệt và robot](knowledge/ung-dung/cach-noi.png)

Docker trên Windows không đọc được camera cắm USB. Vì vậy trên Windows, cửa sổ `start.bat` đọc camera rồi chuyển hình vào Docker; trên Ubuntu thì Docker đọc thẳng camera. Lidar luôn đi qua [`lidar_bridge`](#dùng-lidar-thay-cho-camera), hệ điều hành nào cũng vậy.

### Việc hay cần

| Muốn | Làm |
|---|---|
| Tắt ứng dụng | `docker compose stop` trong thư mục mã nguồn. Chạy không qua Docker thì đóng cửa sổ `start.bat` |
| Tự chạy khi bật máy Windows | Bấm `Win + R`, gõ `shell:startup`, đặt lối tắt của `start.bat` vào thư mục vừa mở |
| Xem bằng điện thoại, máy khác | Đặt biến `BIND=0.0.0.0` trước khi chạy (xem ngay dưới), rồi mở `http://<IP của máy>:8765` |
| Chạy thẳng trên Windows dù có Docker | `.\start.bat -NoDocker` |
| Đổi cổng 8765 | Đặt biến `PORT` trước khi chạy |
| Cập nhật bản mới | `git pull` rồi chạy lại `start.bat` hoặc `./start.sh` |
| Chép vật đã khai báo sang máy khác | Mở <http://localhost:8765/api/backup.zip> để tải hết về một file. Dữ liệu nằm ở thư mục `do-goc-lech` trong thư mục người dùng (Windows) hoặc Docker volume `do-goc-lech_data` (Ubuntu) |

```powershell
$env:BIND = "0.0.0.0"; .\start.bat
```

```bash
BIND=0.0.0.0 ./start.sh
```

Giao diện không có mật khẩu: chỉ mở cho máy khác trong mạng nội bộ bạn tin.

---

## Hướng dẫn sử dụng

### Bước 1. Đặt camera

![Cách đặt camera: cao 150 đến 500 mm, chúc xuống 5 đến 15 độ, cách vật 0,5 đến 2,5 m](knowledge/ung-dung/dat-camera.png)

- Gắn cứng vào xe, nhìn thẳng về phía trước, thấy trọn mặt trước của vật.
- Phải thấy được **mặt sàn** trước vật. Ứng dụng dựa vào sàn để tự tính độ cao và độ nghiêng của camera, bạn không phải đo.
- Đo chuẩn nhất khi mặt trước vật cách camera **1 đến 1,3 m**. Xa hơn 1,7 m thì camera thật nhiễu nhiều, số dao động mạnh.
- Để trống ít nhất **10 cm** hai bên vật. Đồ khác đứng sát hơn thì ứng dụng hay từ chối.

### Bước 2. Khai báo vật

Bấm **Khai báo vật mới**, chọn loại, nhập kích thước. Hình bên phải đổi theo số bạn nhập; phần màu cam là **mặt trước**, tức mặt quay về phía camera.

![Màn hình khai báo xe đẩy](knowledge/ung-dung/khai-bao.png)

| Loại | Dùng cho | Cần đo |
|---|---|---|
| **Pallet** | Pallet gỗ, nhựa có hai hốc càng. Có sẵn EUR, 1200×1000, 1100×1100 | Rộng, sâu, cao. Pallet đặc biệt: thêm bề rộng ba chân trong *Kích thước chi tiết* |
| **Thùng, tủ, khối hộp** | Mọi vật có mặt trước phẳng | Rộng, sâu, cao |
| **Bàn, kệ, xe đẩy bốn chân** | Vật có chân và mặt phẳng ở trên | Rộng, sâu, cao, cạnh chân |
| **Kệ kho** | Một khoang kệ | Lọt lòng, cạnh cột, độ cao các dầm |
| **Trạm sạc rãnh chữ V** | Trạm tự chế, định vị chính xác nhất | Rộng miệng, sâu, cao |
| **Tự ghép từ các khối hộp** | Vật hình lạ, xấp xỉ bằng vài khối | Vị trí và kích thước từng khối |
| **File CAD (STL, OBJ)** | Đã có bản vẽ 3D | Đơn vị, trục hướng lên, mặt trước |
| **Quét bằng camera** | Không muốn đo, hoặc không biết xếp vào loại nào | Không phải đo |

![Các loại vật khai báo được](knowledge/ung-dung/cac-loai-vat.png)

Bấm **Lưu và đo**. Ứng dụng nhớ mọi vật đã khai, lần sau chỉ chọn tên trong ô **Đang đo**.

**Quét thay vì đo.** Đặt vật ngay trước camera, cách 1 đến 2 m, mặt phẳng nhất quay về camera, xung quanh trống 10 cm. Vạch cam đi qua vật thì bấm **Quét vật**. Camera chỉ thấy mặt trước nên chiều sâu của vật không được ghi lại; góc lệch không bị ảnh hưởng.

![Màn hình quét vật bằng camera](knowledge/ung-dung/quet.png)

### Bước 3. Đọc góc lệch

![Màn hình đo](knowledge/ung-dung/man-hinh-do.png)

Viền cam bám đúng mặt trước vật trong hình nghĩa là ứng dụng đã nhận ra vật. Không chắc chắn thì nó không đưa ra số nào mà nói lý do.

<img src="knowledge/ung-dung/quy-uoc-dau.png" alt="Quy ước dấu của góc lệch, lệch ngang và khoảng cách" width="640">

| Số | Dấu dương nghĩa là |
|---|---|
| **Góc lệch** | Xe phải xoay sang **trái** bấy nhiêu độ thì song song với hướng vào vật |
| **Lệch ngang** | Xe đang ở bên trái đường tâm của vật, phải dịch sang **phải** |
| **Khoảng cách** | Từ camera tới mặt trước vật, đo vuông góc với mặt đó |

Trên giao diện, chiều được ghi bằng chữ ("Xoay xe sang trái"), còn số gửi cho robot thì mang dấu.

### Bước 4. Đặt mốc 0

Camera lắp lệch 1° thì mọi kết quả lệch theo 1°, tức sai ngang 2,6 cm khi đứng cách vật 1,5 m. Chỉ cần sửa một lần:

1. Đưa xe đứng thẳng và đúng tâm một vật đã khai báo, cách 1 đến 1,3 m, dùng thước đo hai bên cho bằng nhau.
2. Bấm **Đặt chỗ này làm mốc 0**, giữ yên xe và vật vài giây trong lúc ứng dụng đo 30 khung hình.

Góc và lệch ngang tại chỗ đó về 0, từ đó mọi kết quả được bù phần lắp lệch. Lắp lại camera thì làm lại bước này.

### Bước 5. Nối với robot

Vào **Cài đặt → Gửi kết quả cho robot**. Có ba cách lấy kết quả, dùng cách nào cũng được:

| Cách | Cấu hình | Nhận được |
|---|---|---|
| **UDP** | Điền `địa chỉ:cổng` của robot, ví dụ `192.168.1.50:5005` | Mỗi khung hình một gói JSON |
| **HTTP** | Mở ứng dụng với `BIND=0.0.0.0` ([cách đặt](#việc-hay-cần)) | `GET http://<IP máy đo>:8765/api/pose` trả JSON mới nhất |
| **Cổng nối tiếp** | `COM5` hoặc `/dev/ttyUSB0` | Mỗi khung một dòng `$DOCK` cho vi điều khiển |

![Màn hình cài đặt](knowledge/ung-dung/cai-dat.png)

Gói JSON (đơn vị ghi trong tên; các trường còn lại là mét và radian):

```json
{"ok": true, "status": "OK", "angle_deg": 8.03, "lateral_mm": 150.9, "distance_mm": 1499.8,
 "remaining": 1.1498, "lateral": 0.1509, "heading": -0.1402, "age": 0.108, "seq": 15,
 "object": [1.5061, 0.0601, 0.1402], "goal": [1.1596, 0.0112, 0.1402], "staging": [-0.0782, -0.1634, 0.1402]}
```

| Trường | Nghĩa |
|---|---|
| `ok` | `false` là chưa có kết quả tin được, **robot phải dừng**. Lý do nằm ở `status` |
| `angle_deg`, `lateral_mm`, `distance_mm` | Ba số trên màn hình, có dấu theo bảng ở bước 3 |
| `remaining`, `lateral`, `heading` | Sai số đưa vào PID: quãng còn lại tới chỗ dừng (theo ô *Xe dừng cách mặt vật*), lệch ngang, góc xe so với đường vào (dương là xe đang quay sang trái, tức ngược dấu `angle_deg`) |
| `object`, `goal`, `staging` | `[x, y, góc]` của vật, của chỗ dừng và của điểm chuẩn bị cách vật 1,6 m, tính từ xe: x tới trước, y sang trái. Dùng cho dẫn đường |

Ví dụ nhận bằng Python trên robot:

```python
import json, socket

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 5005))
sock.settimeout(0.5)                       # quá 0,5 giây không có gói mới thì dừng xe
while True:
    try:
        m = json.loads(sock.recv(4096))
    except TimeoutError:
        m = {"ok": False}
    if not m["ok"]:
        stop()                             # hàm dừng xe của bạn
        continue
    steer = max(-0.5, min(0.5, -4.0 * m["lateral"]))        # lệch ngang -> góc cần lái (rad)
    w = 2.0 * (steer - m["heading"])                        # -> tốc độ quay (rad/s)
    v = max(0.02, min(0.2, 0.6 * m["remaining"]))           # -> tốc độ tới (m/s)
    drive(v, w) if m["remaining"] > 0.01 else stop()
```

Đây là bản rút gọn, cùng hệ số với bộ PID đã thử trong mô phỏng. Bản đầy đủ chạy chậm lại khi xe chưa thẳng hàng: [pid.py](ros2_ws/src/camera3d_docking/camera3d_docking/core/pid.py). Với Arduino và ESP32 có sẵn chương trình mẫu: [esp32_docking.ino](knowledge/bai-toan/esp32_docking/esp32_docking.ino).

Vài điều cần biết khi nối:

- Trong Docker, `127.0.0.1` là chính container. Chương trình nhận chạy ngay trên máy đó thì điền `host.docker.internal:5005`.
- Cổng nối tiếp trên Windows chỉ dùng được khi chạy không qua Docker (`.\start.bat -NoDocker`).
- Quá gần thì camera không còn thấy đủ mặt trước, nên đặt *Xe dừng cách mặt vật* từ 300 mm trở lên. Muốn vào sâu hơn, như đưa càng vào pallet, thì phải có odometry: xem [Tự lái vào vật](#tự-lái-vào-vật-pid-ros-2-nav2).
- Camera không nằm giữa xe thì điền *Nằm trước tâm xe*, *Nằm bên trái tâm xe* trong **Cài đặt**, mọi số sẽ tính từ tâm xe.
- Ứng dụng không tránh vật cản. Xe phải có nút dừng khẩn và cảm biến an toàn riêng.

### Bước 6. Đo kiểm bằng thước trước khi cho xe chạy

Trang **Đo kiểm** so số ứng dụng đo được với số bạn đo bằng thước, qua 100 khung hình liền nhau, rồi lưu thành bảng.

![Trang Đo kiểm: nhập số đo bằng thước, ứng dụng báo góc sai bao nhiêu](knowledge/ung-dung/do-kiem.png)

1. Dán một vạch băng dính thẳng trên sàn, ngay dưới mặt trước camera và vuông góc với hướng camera nhìn.
2. Đặt vật song song với vạch, ở giữa hình, cách vạch 1 đến 1,3 m. Bấm **Đặt mốc 0** và giữ yên vài giây.
3. Xoay hoặc dời vật. Đo từ vạch tới góc trước bên trái, rồi tới góc trước bên phải, cả hai đo vuông góc với vạch. Nhập hai số đó, ứng dụng tự tính góc thật.
4. Bấm **Đo 100 khung hình**. Làm lại với các góc và chỗ lệch khác.

Nên đo đủ các chỗ sau, mỗi chỗ một lần, cả hai chiều:

| Kê vật | Với vật rộng 800 mm, hai góc trước chênh nhau |
|---|---|
| Thẳng, đúng tâm | 0 mm |
| Dời ngang 20 mm, rồi 40 mm | 0 mm |
| Xoay 0,5°, rồi 1° | 7 mm, 14 mm |
| Xoay 5°, rồi 10° | 70 mm, 139 mm |
| Lấy vật ra, đặt một **vật khác** vào | Chọn **Vật khác** trên trang: đạt khi không khung hình nào nhận ra |

Một lần đo **đạt** khi góc sai không quá 0,5°, ngang sai không quá 5 mm và nhận ra vật ở ít nhất 99% số khung hình. Đó là mức hãng Hikrobot đặt ra cho phần nhận dạng pallet của họ. Thước dây sai 1 mm ở mỗi đầu thì góc thật đã sai 0,1°, nên đừng tin chênh lệch nhỏ hơn thế.

- Mọi lần cùng lệch về một phía: camera lắp hơi xoay, đặt lại mốc 0. Trang này tự nhắc.
- Góc đúng số nhưng ngược dấu: nhập nhầm bên trái, bên phải.
- Không đạt vì nhận ra quá ít: xem [mục dưới](#khi-ứng-dụng-chưa-nhận-ra-vật).

Đo xong bấm **Tải bảng (.csv)** để mở bằng Excel, và **Tải cả hình đã ghi (.zip)** để giữ lại: trong đó có hình thật của từng lần đo. Sửa bộ nhận dạng xong thì chấm lại trên đúng những hình đó bằng lệnh ở [mục lập trình viên](#dành-cho-lập-trình-viên).

---

## Dùng lidar thay cho camera

Xe đã có sẵn lidar thì dùng luôn được. Khai báo vật, đọc góc, đặt mốc 0 và nối robot đều như trên, chỉ khác cách đưa dữ liệu vào. Xem thử trước khi nối: bấm **Chạy thử với lidar ảo** ở màn hình chính, hoặc chọn loại lidar ảo trong **Cài đặt**.

![Màn hình đo bằng lidar 16 tia](knowledge/ung-dung/do-bang-lidar.png)

Chưa mua gì thì nên chọn camera 3D: nhiều điểm hơn hẳn và rẻ hơn lidar 3D. [So sánh chi tiết](knowledge/XU_LY_LIDAR.md#camera-hay-lidar-lidar-loại-nào).

### Gắn lidar

![Cách gắn lidar 3D, Livox và lidar 2D](knowledge/lidar/08-gan-lidar.png)

| Loại | Tên dùng khi chạy lệnh | Gắn thế nào | Nhận ra pallet khi cách |
|---|---|---|---|
| 3D quay 16 tia | `3d-16` | Ngang, cao 200 đến 400 mm | 1 đến 2 m |
| 3D quay từ 32 tia | `3d-32` | Ngang, cao 200 đến 400 mm | 0,8 đến 3 m |
| Livox Mid-360 | `livox` | Chúc xuống khoảng 20°, cao 200 đến 400 mm | 0,5 đến 3 m |
| 2D, quét một mặt phẳng | `2d` | Thật ngang, tia trúng thân vật. Pallet EUR: cao 40 đến 100 mm | 0,5 đến 3 m |

### Đưa dữ liệu vào ứng dụng

Mỗi hãng lidar có một cách đọc riêng, nên ứng dụng nhận dữ liệu qua chương trình nhỏ `lidar_bridge`. Để ứng dụng chạy, rồi chọn một trong ba cách:

**Lidar có driver ROS 2** (hầu hết các hãng). Chạy driver của hãng, mở thêm một cửa sổ lệnh có ROS 2 rồi chạy:

```bash
cd ros2_ws/src/camera3d_docking
python3 -m camera3d_docking.tools.lidar_bridge --lidar 3d-16 --topic /velodyne_points
```

Tên topic xem bằng `ros2 topic list`. Thường là:

| Lidar | Topic |
|---|---|
| Velodyne | `/velodyne_points` |
| Ouster | `/ouster/points` |
| Hesai | `/lidar_points` |
| RoboSense | `/rslidar_points` |
| Livox (đặt `xfer_format: 0` trong file launch của driver) | `/livox/lidar` |
| Lidar 2D: RPLIDAR, SICK, Hokuyo | `/scan` |

**Lidar có thư viện Python.** Gửi thẳng từ chương trình của bạn, không cần ROS:

```python
import time
from camera3d_docking.core.lidar import LidarFrame
from camera3d_docking.tools.lidar_bridge import Sender

sender = Sender("http://127.0.0.1:8765", "3d-16", "Lidar của tôi")
while True:
    points = read_one_scan()        # hàm của bạn: mảng (N, 3), mét; x tới trước, y sang trái, z lên trên
    sender.send(LidarFrame(points, time.monotonic()))
```

**File đã ghi** (`.pcd`, `.csv`, `.npz`), phát lại như lidar thật:

```bash
python -m camera3d_docking.tools.lidar_bridge --lidar 3d-16 --file "quet_*.pcd"
```

Ứng dụng nằm ở máy khác thì thêm `--url http://<IP của máy>:8765`, và mở ứng dụng với `BIND=0.0.0.0` ([cách đặt](#việc-hay-cần)).

### Khai báo vị trí lidar

- **Lidar 3D, Livox:** không phải nhập gì, ứng dụng tự tính độ cao và độ nghiêng từ mặt sàn.
- **Lidar 2D** không thấy sàn. Vào **Cài đặt**, bỏ chọn *Tự tính độ cao và độ nghiêng từ mặt sàn*, rồi nhập *Độ cao* từ sàn tới tia quét.
- **Lidar gắn xoay** so với hướng xe chạy: điền *Xoay sang trái* bao nhiêu độ, quay lưng về phía sau là 180. Lệch vài độ thì không cần điền, bước [đặt mốc 0](#bước-4-đặt-mốc-0) sẽ bù.

### Khác với camera ở chỗ nào

- Cho xe đứng yên một giây rồi hãy lấy số. Lidar thưa điểm nên ứng dụng gộp 10 vòng quét.
- Mục *Quét bằng camera* không dùng được với lidar. Khai báo bằng kích thước hoặc file CAD.
- Lidar 2D chỉ thấy vật ở một độ cao, nên không phân biệt được thùng thấp với tủ cao cùng bề rộng.
- Lần nhận ra đầu tiên phải đứng ở quãng ghi trong bảng trên. Đã nhận ra rồi thì lại gần được.

Cách xử lý dữ liệu lidar, độ chính xác từng loại và các chỗ dễ sai: [Từ vòng quét lidar tới góc lệch](knowledge/XU_LY_LIDAR.md).

---

## Khi ứng dụng chưa nhận ra vật

| Màn hình báo | Thường do | Cách xử lý |
|---|---|---|
| Chưa thấy camera hoặc lidar | Dây, cổng USB, hoặc chương trình khác đang giữ camera | Cổng USB 3 và dây đi kèm máy; đóng RealSense Viewer; trên Windows để cửa sổ `start.bat` mở. Với lidar: để `lidar_bridge` chạy |
| Chưa thấy mặt sàn | Camera nhìn ngang, hoặc sàn bóng, sàn đen | Chúc camera xuống. Vẫn không được thì bỏ chọn *Tự tính độ cao* trong **Cài đặt** và nhập số đo |
| Chưa thấy vật | Vật quá gần, quá xa, hoặc ngoài khung hình | Để vật cách 0,5 đến 2,5 m, tốt nhất khoảng 1,2 m, thấy trọn mặt trước |
| Thấy vật nhưng chưa khớp khai báo | Kích thước khai sai, vật bị che, có đồ đứng sát hai bên, hoặc đứng quá gần | Đo lại mặt trước; để trống 10 cm hai bên; lùi ra; hoặc quét bằng camera |
| Chưa đủ để tính góc | Chỉ thấy một phần mặt phẳng, không thấy mép trái, mép phải | Lùi ra cho thấy cả hai mép |
| Có hai vật giống nhau | Hai vật cùng loại trong hình, cách nhau không rõ vật nào | Xoay camera để chỉ còn một vật |
| Hốc càng bị bịt | Trước mặt là thùng đặc, hoặc hốc pallet có đồ chắn | Đúng là pallet thì dọn hốc càng; là thùng thì khai lại loại *Thùng* |
| Camera quá gần vật | Mặt trước đã ra khỏi khung hình | Lùi ra |
| Chưa biết độ cao của lidar | Lidar 2D không thấy sàn | Bỏ chọn *Tự tính độ cao* trong **Cài đặt**, nhập độ cao từ sàn tới tia quét |
| Tia quét không trúng vật | Lidar 2D gắn cao hơn hoặc thấp hơn vật | Gắn lại ở độ cao trúng thân vật |

Góc nhảy lung tung hoặc hình nhiều lỗ đen: tránh nắng chiếu thẳng vào camera, tránh vật kính, inox bóng, vật màu đen. Vẫn chưa được thì vào **Cài đặt**, bấm **Tải dữ liệu vài giây cuối** và gửi file `.npz` kèm mô tả vào mục [Issues](https://github.com/duchoang206/Docking-using-camera-3D/issues); file đó đủ để người khác chạy lại đúng tình huống của bạn.

---

## Độ chính xác

Đo trên dữ liệu mô phỏng: ảnh độ sâu 424×240, nhiễu tăng theo khoảng cách như camera stereo, vật ở nhiều vị trí và góc xoay ngẫu nhiên.

**Pallet EUR giữa đồ đạc trong kho.** Mỗi cảnh 40 tư thế, cách 1 đến 2,5 m, xoay tới 30°. Cột sai số ghi mức thường gặp, rồi tới mức mà 95% số lần không vượt quá.

| Quanh pallet có gì | Nhận được | Nhận sai | Sai vị trí | Sai góc |
|---|---|---|---|---|
| Không có gì | 40/40 | 0 | 1,1 mm; 3,7 mm | 0,03°; 0,15° |
| Tường cách mặt sau 5 cm | 40/40 | 0 | 1,0 mm; 4,1 mm | 0,02°; 0,11° |
| Thùng hàng xếp ở trên | 40/40 | 0 | 3,0 mm; 7,1 mm | 0,04°; 0,26° |
| Hai chồng hàng hai bên cách 5 cm, tường phía sau | 40/40 | 0 | 0,9 mm; 4,1 mm | 0,03°; 0,25° |
| Như trên, thêm hàng xếp trên pallet | 40/40 | 0 | 3,2 mm; 7,4 mm | 0,05°; 0,39° |

**Vật khác.** Mỗi vật 48 lần đo, cách 0,9 đến 2,2 m, xoay tới 25°, camera cao 0,3 m và 0,8 m; một nửa số lần mép vật bị nhòe như camera stereo thật. Ba cột cuối là sai số **lớn nhất** đã gặp.

| Vật (rộng × sâu × cao, cm) | Nhận được | Góc | Lệch ngang | Khoảng cách |
|---|---|---|---|---|
| Pallet EUR | 48/48 | 0,3° | 3 mm | 4 mm |
| Xe đẩy có kệ dưới 60×90×90 | 45/48 | 0,6° | 3 mm | 7 mm |
| Bàn 120×60×75 | 46/48 | 0,2° | 3 mm | 8 mm |
| Vật hình chữ L 60×30×50 | 48/48 | 0,3° | 8 mm | 2 mm |
| Tủ 80×60×180 | 43/48 | 0,3° | 9 mm | 1 mm |
| Thùng 60×40×40 | 46/48 | 0,4° | 9 mm | 1 mm |
| Thùng 40×40×40 | 48/48 | 1,0° | 10 mm | 2 mm |
| Thùng 30×20×15 | 48/48 | 0,9° | 6 mm | 2 mm |
| Thùng 15×15×15 | 46/48 | 3,1° | 6 mm | 3 mm |
| Thùng rộng 160×60×80 | 42/48 | 0,1° | 24 mm | 1 mm |

Những lần không nhận được, ứng dụng báo lý do và không đưa ra số nào. Vật càng hẹp thì góc càng khó đo, thùng 15 cm từng có lần sai 4,5°; vật rất rộng đứng gần thì hai mép ra khỏi hình nên lệch ngang kém đi.

**Với nhiễu sát camera RealSense D435.** Hai bảng trên dùng nhiễu trắng, còn camera thật nhiễu thành từng mảng và có lỗ. Bảng này dựng lại kiểu nhiễu đó cho ba loại pallet ở nhiều vị trí, mức 95% số lần không vượt quá, theo khoảng cách:

| Cách camera | Nhận ra | Sai góc, mỗi khung hình | Sai góc, trung bình 6 khung |
|---|---|---|---|
| 0,9 đến 1,3 m | 100% | 0,4° | 0,3° |
| 1,3 đến 1,7 m | 97% | 0,7° | |
| 1,7 đến 2,4 m | 86% | 2,2° | |

Đó là điều kiện thường gặp. Pallet sẫm màu, bóng hoặc nắng chiếu vào thì ở 0,9 đến 1,3 m vẫn nhận ra 100% nhưng sai tới 0,7° mỗi khung.

**Bằng lidar.** Pallet EUR đứng một mình, cách 1,5 m, xoay tới 20°, xe đứng yên. Hai cột cuối là mức mà 95% số lần không vượt quá.

| Lidar | Nhận ra | Góc | Lệch ngang | Khoảng cách |
|---|---|---|---|---|
| 3D 16 tia | 60/60 | 0,16° | 2 mm | 1 mm |
| 3D 32 tia | 60/60 | 0,07° | 1 mm | 1 mm |
| Livox | 60/60 | 0,15° | 2 mm | 4 mm |
| 2D | 60/60 | 0,13° | 2 mm | 1 mm |

Theo từng khoảng cách, khi có đồ xung quanh và với vật khác: [tài liệu lidar](knowledge/XU_LY_LIDAR.md#đo-được-chính-xác-tới-đâu).

**Các phép thử khác, dùng camera:**

- **Đưa nhầm vật:** khai báo pallet, kệ hoặc trạm sạc nhưng trước camera là thùng đặc, tường, góc tường, hai thùng đặt cạnh nhau hay một vật khác trong ba loại đó. 960 lần thử, không lần nào nhận nhầm.
- **Đứng gần 0,7 đến 1,3 m,** khi đỉnh vật đã ra ngoài khung hình (bàn, kệ cao 2 m, hai loại xe đẩy, pallet): đúng 360/360 lần.
- **Tự lái vào pallet có hàng, chồng hàng khác ở hai bên cách 5 cm:** 10/10 lần tới đích với mỗi luật lái, lúc dừng lệch ngang dưới 1 mm và góc dưới 0,3°, theo hướng đi còn hụt 7 đến 16 mm. Xe trong mô phỏng có trễ và odometry trôi, nhưng bánh không trượt và sàn phẳng, nên xe thật sẽ kém hơn.
- **Tốc độ:** khoảng 25 ms mỗi khung trên laptop Intel i5-11400H, không dùng card đồ họa. Lần tìm đầu tiên mất 0,2 đến 0,5 giây.

---

## Giới hạn

- Góc lệch đo trong khoảng **±45°**. Vật tròn không có góc để đo.
- Khoảng cách **0,5 đến 2,5 m**, chuẩn nhất ở 1 đến 1,3 m. Càng xa nhiễu càng lớn.
- Phải thấy sàn, hoặc tự nhập độ cao và độ nghiêng của camera.
- Vật phẳng (thùng, tủ) xác định lệch ngang nhờ mép trái và mép phải, nên đồ khác phải cách ít nhất 10 cm. Hai thùng giống nhau để sát nhau thì không phân biệt được.
- Lúc bắt đầu, vật cần đo phải nằm trọn trong hình. Nếu nó ở ngay dưới chân camera mà phía sau có một vật giống hệt, ứng dụng sẽ đo vật phía sau. Nhìn đường viền trên ảnh để biết đang đo vật nào.
- Pallet khai sai bề rộng tới 5 cm vẫn được nhận, lệch ngang sai tới 2 cm. Sai từ 10 cm thì bị từ chối.
- Mảnh gỗ rộng 5 đến 10 cm nằm trong hốc càng **không** được phát hiện. Đừng dùng ứng dụng thay cho cảm biến an toàn.

---

## Tự lái vào vật: PID, ROS 2, Nav2

Ngoài ứng dụng đo góc, dự án có đủ phần để robot tự tiến vào pallet, rack hoặc trạm sạc. Có hai đường:

**Không dùng ROS.** Lệnh `live` đọc camera, giữ vị trí vật bằng odometry kể cả khi camera đã quá gần, và phát lệnh tốc độ `v`, `w` bằng PID hai tầng:

```bash
cd ros2_ws/src/camera3d_docking
python -m camera3d_docking.tools.live --camera realsense --template euro_pallet.npz --dock --udp 192.168.1.50:5005 --odom-udp 5006
```

**Dùng ROS 2 Jazzy.** Nhận `PointCloud2` từ driver của bất kỳ camera hoặc lidar 3D nào, và `LaserScan` từ lidar 2D:

```
Camera, lidar ─PointCloud2─▶ pose_estimator ─detected_dock_pose─▶ Nav2 docking_server ─▶ cmd_vel
                             (mẫu vật + ICP + Kalman)           └▶ docking_controller ─▶ cmd_vel
```

```bash
source env.sh && cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch camera3d_docking docking.launch.py points_topic:=<topic cloud>        # không có Nav2
ros2 launch camera3d_docking nav2_docking.launch.py points_topic:=<topic cloud>   # có Nav2
ros2 service call /docking_controller/start std_srvs/srv/Trigger
```

Dùng lidar thì thêm loại lidar vào hai lệnh `launch` ở trên:

```bash
ros2 launch camera3d_docking docking.launch.py sensor:=3d-16 points_topic:=/velodyne_points
ros2 launch camera3d_docking docking.launch.py sensor:=2d scan_topic:=/scan
```

Làm theo thứ tự trong [hướng dẫn đưa lên robot thật](docs/HUONG_DAN_TRIEN_KHAI.md): gắn camera, hiệu chuẩn, đo độ chính xác, chỉnh điều khiển, nghiệm thu. Xem mô phỏng Gazebo bằng `ros2 launch camera3d_docking_sim sim.launch.py`.

---

## Cách hoạt động

![Từ ảnh độ sâu tới vị trí vật](knowledge/bai-toan/02-depth-toi-vat.png)

1. **Ảnh độ sâu thành đám mây điểm.** Mỗi điểm ảnh có độ sâu Z đổi ra một điểm (X, Y, Z) bằng thông số ống kính.
2. **Tìm mặt sàn** để biết camera cao bao nhiêu, nghiêng bao nhiêu, rồi bỏ sàn và thưa bớt điểm.
3. **Dựng mẫu của vật** từ kích thước đã khai: các điểm trên bề mặt mà camera có thể thấy.
4. **Tìm chỗ khớp nhất** của mẫu trong đám mây, thử mọi vị trí và mọi góc trong ±45° bằng phép tương quan nhanh (FFT).
5. **Tinh chỉnh** bằng ICP tới sai số vài milimét.
6. **Kiểm tra trước khi tin:** mặt trước có thật không, chỗ phải trống (hốc càng) có trống không, có rộng hơn khai báo không, có đứng trên sàn không, có hai chỗ khớp như nhau không. Không qua thì báo lý do thay vì đưa ra số sai.

Công thức, chỗ dễ sai và cách kiểm tra từng bước: [Tám bài toán point cloud](knowledge/BAI_TOAN_POINT_CLOUD.md). Với lidar có thêm việc khử méo, gộp vòng quét và hỏi từng tia: [Sáu bài toán lidar](knowledge/XU_LY_LIDAR.md). Xem bằng hình: [knowledge](knowledge/README.md).

---

## Dành cho lập trình viên

```
├── start.bat, start.ps1, start.sh    chạy ứng dụng trên Windows, Ubuntu
├── Dockerfile, compose*.yaml         đóng gói Docker
├── requirements.txt                  thư viện của ứng dụng (numpy, scipy, pyserial)
├── knowledge/                        các bài toán point cloud từ camera và lidar, mọi hình của dự án kèm ghi chú
├── docs/                             hướng dẫn ROS 2 và đưa lên robot thật
├── tools/                            cài ROS 2 Jazzy, ghim phần mềm lên taskbar
└── ros2_ws/src/
    ├── camera3d_docking/camera3d_docking/
    │   ├── app/                      ứng dụng web: khai báo vật, đo, giao diện (chỉ dùng thư viện chuẩn)
    │   ├── cameras/                  đọc RealSense, Orbbec, OAK-D, file ghi, camera ảo, lidar ảo, dữ liệu gửi qua mạng
    │   ├── core/                     thuật toán, thuần numpy và scipy, không cần ROS
    │   ├── ros/                      node ROS 2
    │   └── tools/                    live, calibrate_camera, make_template, benchmark, sim_docking, camera_bridge, lidar_bridge
    └── camera3d_docking_sim/         mô phỏng Gazebo
```

Chạy không cần Docker, với Python 3.12:

```bash
pip install -r requirements.txt pyrealsense2 pytest pytest-xdist
cd ros2_ws/src/camera3d_docking
python -m camera3d_docking.app --open                       # ứng dụng
python -m pytest -n 6 test                                  # kiểm thử, khoảng 6 phút với 6 tiến trình
python -m camera3d_docking.tools.benchmark                  # đo độ chính xác với camera
python -m camera3d_docking.tools.benchmark --d435 typical   # nhiễu sát camera RealSense D435
python -m camera3d_docking.tools.benchmark --lidar 3d-16    # với lidar
python -m camera3d_docking.tools.benchmark --do-kiem do-goc-lech.zip   # hình thật đã ghi ở trang Đo kiểm
```

Dùng bộ nhận dạng trong chương trình của bạn:

```python
from camera3d_docking.cameras import open_camera
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.pipeline import DockingPipeline
from camera3d_docking.core.template import Template, resolve_template

pipe = DockingPipeline(Template.load(resolve_template("euro_pallet.npz")), Mount(x=0.25, z=0.30, pitch_deg=10))
with open_camera("realsense") as camera:
    for frame in camera:
        pipe.update(frame)
        fix = pipe.coordinates()
        if fix:
            print(fix.error)          # remaining, lateral, heading (m, m, rad)
```

Camera chưa hỗ trợ: viết một lớp con của `DepthCamera` khoảng 20 dòng, có ví dụ trong [tài liệu bài toán](knowledge/BAI_TOAN_POINT_CLOUD.md#dùng-camera-chưa-có-sẵn).

| Tài liệu | Nội dung |
|---|---|
| [MEMORY.md](MEMORY.md) | Bàn giao cho AI agent hoặc người mới: bản đồ mã nguồn, quy ước, vì sao làm vậy, lỗi đã gặp |
| [KE_HOACH.md](KE_HOACH.md) | Đang làm tới đâu, việc kế tiếp, kịch bản buổi thử camera thật |
| [knowledge/](knowledge/README.md) | Mọi hình của dự án kèm ghi chú: thuật toán, giao diện, nhật ký các lần sửa |
| [BAI_TOAN_POINT_CLOUD.md](knowledge/BAI_TOAN_POINT_CLOUD.md) | Tám bài toán từ ảnh độ sâu tới lệnh tốc độ, cách giải và chỗ dễ sai |
| [XU_LY_LIDAR.md](knowledge/XU_LY_LIDAR.md) | Sáu bài toán khi dữ liệu đến từ lidar 3D hoặc 2D, độ chính xác từng loại lidar |
| [HUONG_DAN_TRIEN_KHAI.md](docs/HUONG_DAN_TRIEN_KHAI.md) | Đưa lên robot thật với ROS 2, từng bước có tiêu chí nghiệm thu |
| [huong-dan/index.html](docs/huong-dan/index.html) | Hướng dẫn ROS 2 và mô phỏng cho người mới (tải về, mở bằng trình duyệt) |
| [Spec thiết kế](docs/superpowers/specs/2026-11-16-camera3d-docking-design.md) | Lý do từng lựa chọn, bài học từ các bài báo và dự án tham khảo |

**Khi dùng ROS 2:** numpy 2.x trong `~/.local` xung đột với ROS 2 Jazzy, nên hãy `source env.sh` trước khi làm việc. Các node của dự án tự tránh được, `rqt` thì không.
