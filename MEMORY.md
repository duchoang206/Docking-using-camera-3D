# MEMORY: bàn giao dự án cho AI agent

**Đọc hết file này trước khi làm việc trên dự án.** Nó ghi những điều khó thấy khi chỉ đọc mã nguồn: chủ dự án cần gì, đã làm tới đâu, điều gì đã kiểm chứng và điều gì chưa, vì sao chọn cách này, lỗi nào đã gặp.

- **Việc đang làm, và kịch bản buổi thử camera thật: [KE_HOACH.md](KE_HOACH.md).** Đọc ngay sau file này.
- Cập nhật lần cuối: **28/12/2026**, khớp với mã nguồn trong cùng commit.
- File này khác với mã nguồn thì tin mã nguồn, rồi sửa file này.
- Làm xong việc nào thì cập nhật mục [Tình trạng](#3-tình-trạng) và [KE_HOACH.md](KE_HOACH.md) trong cùng commit.
- Repo công khai: không ghi tên người, email, mật khẩu, địa chỉ mạng thật vào đây.

**Mục lục:** [1. Dự án](#1-dự-án-này-là-gì) · [2. Yêu cầu](#2-chủ-dự-án-cần-gì) · [3. Tình trạng](#3-tình-trạng) · [4. Việc đầu tiên trên PC](#4-việc-đầu-tiên-trên-pc) · [5. Lệnh](#5-lệnh-hay-dùng) · [6. Mã nguồn](#6-bản-đồ-mã-nguồn) · [7. Quy ước dấu, trục](#7-quy-ước-trục-dấu-đơn-vị) · [8. Chuỗi xử lý](#8-chuỗi-xử-lý) · [9. Dùng trong Python](#9-dùng-trong-python) · [10. Trạng thái, ngưỡng](#10-trạng-thái-và-ngưỡng) · [11. Giao tiếp](#11-giao-tiếp-với-robot-và-chương-trình-khác) · [12. Cấu hình](#12-cấu-hình-hay-phải-sửa) · [13. Vì sao](#13-vì-sao-làm-như-vậy) · [14. Lỗi đã gặp](#14-lỗi-đã-gặp-đừng-làm-lại) · [15. Giới hạn, lỗ hổng](#15-giới-hạn-và-lỗ-hổng-đã-biết) · [16. Số để so](#16-số-để-so-sau-khi-sửa-thuật-toán) · [17. Cách làm việc](#17-cách-làm-việc-trong-repo) · [18. Bẫy môi trường](#18-bẫy-môi-trường) · [19. Làm tiếp](#19-việc-nên-làm-tiếp) · [20. Tài liệu](#20-tài-liệu)

---

## 1. Dự án này là gì

Camera 3D hoặc lidar nhìn một vật đã biết hình dạng (pallet, thùng, xe đẩy, kệ, trạm sạc, file CAD). Chương trình so đám mây điểm với mẫu 3D của vật rồi báo **góc lệch, lệch ngang, khoảng cách**, đủ để PID hoặc Nav2 đưa robot vào đúng chỗ. Không huấn luyện AI, không cần card đồ họa.

Một bộ nhận dạng, ba cách dùng:

| Cách dùng | Dành cho | Khởi chạy | Kết quả ra |
|---|---|---|---|
| Ứng dụng đo góc lệch | Cắm camera là có số. Khai thêm cỡ xe thì robot gọi mã vật, ứng dụng lái xe vào | `start.bat` hoặc `./start.sh` | Trang web cổng 8765, UDP, HTTP, cổng nối tiếp |
| Lệnh `live` | Robot không có ROS | `python -m camera3d_docking.tools.live` | Tọa độ và lệnh tốc độ `v`, `w` qua UDP, cổng nối tiếp |
| ROS 2 Jazzy | Robot có ROS 2, có hoặc không có Nav2 | `ros2 launch camera3d_docking docking.launch.py` | Topic `detected_dock_pose`, `cmd_vel` |

> [!IMPORTANT]
> Mọi con số trong repo là **mô phỏng**. Chưa lần nào chạy với camera, lidar, robot thật. Đừng nói với chủ dự án là "đã chạy tốt" khi chưa thử trên thiết bị thật.

---

## 2. Chủ dự án cần gì

Các yêu cầu đã nhận, theo thứ tự:

| Yêu cầu | Tình trạng |
|---|---|
| Xử lý point cloud từ Intel RealSense và các camera độ sâu khác, ra tọa độ cho PID và dẫn đường | Xong, chưa thử camera thật |
| Một phần mềm đóng gói sẵn: nhập thông tin, cắm camera vào là biết góc lệch | Xong: `start.bat`, `start.sh` |
| Đóng gói Docker thành một ứng dụng, khai báo được pallet hay bất kỳ vật gì | Xong: tám loại khai báo |
| README chi tiết, có ảnh minh họa và cách dùng | Xong |
| Lưu mọi hình đã tạo và kiến thức vào `knowledge/` | Xong: 147 hình |
| Một phần riêng cho point cloud từ lidar | Xong: bốn loại lidar |
| Gộp vào `main` | Xong ngày 25/12/2026 |
| Thử với camera 3D thật ngày 28/12/2026 và đo góc bằng thước; đóng gói bài chấm điểm; tối ưu thêm | Phần mềm xong: trang **Đo kiểm**, `benchmark --d435`, `benchmark --do-kiem`, mỗi khung 25 ms, chịu được nhiễu giống D435. Chờ đo thật |
| Khai thông số của pallet, trolley rồi robot tự hiểu mà dock, như RCS-2000 của Hikrobot | Phần mềm xong: khai xe, mã vật, ba cách vào, `POST /api/dock`. Đạt trong mô phỏng, chưa thử xe thật ([README, bước 7](README.md#bước-7-cho-xe-tự-vào-vật)) |
| Kế hoạch nằm trên GitHub để AI agent trên PC đọc là hiểu ngay việc phải làm | Xong: [KE_HOACH.md](KE_HOACH.md) |

Cách làm hợp với chủ dự án:

- Trả lời bằng tiếng Việt, ngắn, nói kết quả trước.
- Thích thứ bấm là chạy, không thích hướng dẫn nhiều bước. Việc gì agent làm được thì làm luôn.
- Lựa chọn kỹ thuật thông thường thì tự quyết rồi báo lại. Chỉ hỏi khi câu trả lời đổi hẳn thứ được làm ra, hoặc khi liên quan tới an toàn của xe.
- Việc lớn làm trên nhánh riêng, được yêu cầu mới gộp vào `main`.

Mốc để so khi chạy thật: hãng Hikrobot công bố xe nâng F4-1000-C định vị ±10 mm, ±1°, có nhận dạng pallet ([tài liệu](https://a.storyblok.com/f/306385/x/933e1d91d8/applikation_transportroboter_mr-f4-1000-c_hikrobots.pdf)). RCS cho khai thông số gì, và Hikrobot nghiệm thu thế nào: có ghi trong trang kỹ thuật của hãng, đường dẫn ở [KE_HOACH.md](KE_HOACH.md).

Bên mình, mô phỏng 36 lần tự lái vào pallet chở hàng kẹp giữa hai chồng hàng, camera còn lắp lệch ngẫu nhiên tới 0,5°: 36/36 tới đích, lệch ngang tối đa 1,3 mm, góc tối đa 0,44°. Theo hướng đi thì dừng hụt 6 đến 16 mm, vì mặc định xe dừng khi còn 1 cm (`fsm.goal_tol_x`, `FsmParams.goal_tol_x`). Thử 3 mm: từ quá đích 1 mm tới hụt 9 mm, vẫn 36/36. Mặc định giữ 1 cm.

Chưa biết, tới lúc cần mới hỏi: đời máy RealSense, loại lidar, loại xe (hai bánh vi sai hay xe nâng), xe có odometry không, xe nhận lệnh qua ROS, UDP hay cổng nối tiếp.

---

## 3. Tình trạng

### Các nhánh

| Nhánh | Nội dung |
|---|---|
| `main` | Bản đang dùng, đầy đủ nhất |
| `feat/docking-app` | Đã gộp hết vào `main`. Không làm việc trên đây nữa |
| `feat/segmentation-mask` | Thử nghiệm mặt nạ AI ngày 17/11/2026, **chưa gộp**. Gộp vào `main` bây giờ sẽ xung đột 9 file. `main` đã nhận đúng 40/40 ở những cảnh mà nhánh này định sửa, nên chỉ cần tới nó khi cảnh thật vẫn bị nhầm |

Lịch sử: 17/11/2026 là bản gốc chỉ có ROS 2 và Gazebo. 23 đến 24/12/2026 thêm PID, đọc camera không cần ROS, ứng dụng web, Docker, lidar, và sửa lõi nhận dạng để chịu được đồ đạc quanh vật. 27 đến 28/12/2026 thêm nhiễu giống camera thật để thử, bám vật qua khung hình nhiễu, trang Đo kiểm, chạy nhanh hơn, và phần khai xe để ứng dụng tự lái vào vật theo mã.

### Đã kiểm chứng

| Phần | Cách kiểm chứng | Kết quả |
|---|---|---|
| Bộ kiểm thử trên Windows, cài đúng như README | `python -m pytest -n 6 test`, 28/12/2026 | 694 đạt, 0 hỏng, 8 bỏ qua (cần ROS, Linux hoặc numpy của apt), khoảng 5 phút |
| Bộ kiểm thử trên Linux, trong Docker, không có ROS | 24/12/2026 | 485 đạt, 0 hỏng |
| Node ROS 2 | Chạy với `rclpy` giả viết tạm (không có trong repo), 28/12/2026 | 31 đạt. Không thay được lần chạy với ROS thật |
| Giao diện web | Trình duyệt thật bấm tự động 54 bước qua mọi màn hình, trên bản vừa kéo từ GitHub về, chạy thẳng trên Windows, 28/12/2026. Bản trước cũng đã thử trong Docker trên Linux | 54/54 |
| Nâng cấp từ bản trước | Mở dữ liệu của bản 27/12/2026 bằng bản này: vật, cài đặt, vị trí lắp đều còn, vật cũ tự có mã | Chạy ngay, gọi P1 là vào |
| Chịu nhiễu giống D435 | 432 chỗ đứng ghi sẵn ở ba mức nhiễu tốt, thường gặp, xấu; có cả vật khác để thử nhầm | Đúng vật: nhận 412, 391, 315 trên 504 khung. Vật khác: nhận nhầm 0, 0, 6 trên 360 khung |
| Ứng dụng tự lái vào vật theo số đo đã khai | Vòng kín: camera ảo, xe có trễ, odometry trôi 0,5° mỗi mét, bánh sai 1%. Bắt đầu lệch tới 35 cm, 25° | [Mục 16](#16-số-để-so-sau-khi-sửa-thuật-toán): nhiễu nhẹ 80/80, nhiễu giống D435 40/40 lượt tới đích, lệch ngang tối đa 3,3 mm, góc tối đa 0,5° |
| Diễn tập buổi đo kiểm | Camera ảo nhiễu giống D435, lắp lệch ngẫu nhiên tới 1°: đặt mốc 0 rồi đo 0°, 5°, −10° ở quãng 1 đến 1,3 m | Mức thường gặp: góc sai tối đa 0,3° |
| Độ chính xác, tự lái | Camera ảo, lidar ảo | [Mục 16](#16-số-để-so-sau-khi-sửa-thuật-toán) |
| Gazebo | 17/11/2026, **với bản gốc**, trước khi sửa lõi | 4/4 tới đích, ngang ≤ 0,3 cm, góc ≤ 1,8° |

### Chưa kiểm chứng

- Camera RealSense, Orbbec, OAK-D thật. RealSense mới thử bằng file ghi tạo bởi SDK của Intel; Orbbec và OAK-D mới thử gọi SDK thật khi không cắm máy nào.
- Lidar thật và driver ROS của nó.
- Phần tự lái vào vật trên xe thật: chiều của `v`, `w`, độ trễ, odometry thật, xe có bánh lái (xe nâng).
- `colcon build`, `ros2 launch`, kiểm thử với `rclpy` thật, Nav2, Gazebo **ở phiên bản hiện tại**.
- Docker Desktop trên Windows, và phần tự cài `uv` bằng winget trong `start.ps1`.
- Chương trình ESP32 (`knowledge/bai-toan/esp32_docking/esp32_docking.ino`) chưa nạp vào mạch thật.

---

## 4. Việc đầu tiên trên PC

Mọi lệnh trong mục này chạy từ thư mục gốc của repo.

### Bước 1. Lấy bản mới nhất

Trên PC có thể còn bản 17/11/2026, trong thư mục tên `Docking using Camera 3D`. Tên có dấu cách nên luôn đặt đường dẫn trong dấu ngoặc kép.

```bash
git status                       # có thay đổi chưa commit thì hỏi chủ dự án, đừng ghi đè
git switch main
git pull --ff-only
```

### Bước 2. Chạy kiểm thử

**Ubuntu có ROS 2 Jazzy.** Bản mới thêm lệnh và gói con nên phải build lại:

```bash
source env.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
cd src/camera3d_docking && python3 -m pytest
```

Kết quả đúng là không bài nào hỏng. Đây là lần đầu các file `test_estimator_node.py`, `test_controller_node.py`, `test_lidar_node.py`, `test_conversions.py` của bản này chạy với ROS thật. Hỏng ở đây thì sửa trước mọi việc khác. Muốn nhanh hơn nhiều thì cài `python3-pytest-xdist` rồi thêm `-n 6`; bài ROS nào hỏng khi chạy song song thì chạy riêng lại bài đó trước khi kết luận.

Build báo lỗi do bản cũ còn sót: xóa ba thư mục sinh ra khi build `ros2_ws/build`, `ros2_ws/install`, `ros2_ws/log` rồi build lại.

**Windows, hoặc máy không có ROS:** xem [mục 5](#5-lệnh-hay-dùng). Kết quả mong đợi ở bảng [Đã kiểm chứng](#đã-kiểm-chứng).

### Bước 3. Chạy lại Gazebo (Ubuntu có ROS 2)

```bash
bash ros2_ws/src/camera3d_docking_sim/scripts/run_e2e.sh
```

Chạy ba điểm xuất phát, không mở cửa sổ. Phải ra `3/3 PASS`: ngang ≤ 2 cm, góc ≤ 2°, dọc ≤ 3 cm. Nhật ký ở `logs/e2e_case*.log`. Muốn nhìn tận mắt: `ros2 launch camera3d_docking_sim sim.launch.py`, rồi ở cửa sổ dòng lệnh khác `ros2 service call /docking_controller/start std_srvs/srv/Trigger` (cửa sổ nào cũng `source env.sh` trước).

### Bước 4. Cắm camera thật

1. Cắm vào cổng USB 3, chạy `start.bat` (Windows) hoặc `./start.sh` (Ubuntu), mở <http://localhost:8765>.
2. Đặt pallet thẳng trước camera, cách 1 đến 1,3 m. Viền cam phải bám đúng mặt trước pallet.
3. Làm theo [kịch bản buổi thử](KE_HOACH.md#buổi-thử-camera-thật): đặt mốc 0, rồi đo từng tư thế ở trang **Đo kiểm**.
4. **Giữ lại hình thật.** Đây là thứ dự án thiếu nhất. Bấm **Tải cả hình đã ghi (.zip)** ở trang Đo kiểm; sửa bộ nhận dạng xong thì chấm lại bằng `benchmark --do-kiem`. Muốn cả đoạn hình liền nhau thì vào **Cài đặt → Tải dữ liệu vài giây cuối**, hoặc `live --record`.

Kết quả thật khác mô phỏng thì ghi số vào file này, kèm điều kiện đo.

---

## 5. Lệnh hay dùng

**Ứng dụng:**

| Việc | Lệnh |
|---|---|
| Windows | Bấm đúp `start.bat`. Camera khác: `.\start.bat orbbec`, `.\start.bat oakd`. Không qua Docker: `.\start.bat -NoDocker` |
| Ubuntu, trong Docker | `./start.sh`, `./start.sh orbbec` |
| Cho máy khác trong mạng mở | Đặt `BIND=0.0.0.0` trước khi chạy. Không có mật khẩu nên chỉ dùng trong mạng tin cậy |
| Robot gửi odometry và gọi mã vật vào Docker | Chạy với `BIND=0.0.0.0` và `ODOM_PORT=5006`: hai kịch bản khởi động ghép thêm `compose.robot.yaml` để mở cổng UDP. Trong ứng dụng khai *Nhận odometry ở cổng UDP* là 5006 |
| Tắt, xem lỗi | `docker compose stop`, `docker compose logs -f` |

**Chạy không cần Docker, không cần ROS** (Python 3.12, nên dùng môi trường ảo riêng):

```bash
pip install -r requirements.txt pyrealsense2 pytest pytest-xdist
cd ros2_ws/src/camera3d_docking
python -m camera3d_docking.app --open --camera synthetic      # ứng dụng với camera ảo
python -m pytest -n 6 test                                    # mọi kiểm thử
```

**Công cụ.** Chạy trong `ros2_ws/src/camera3d_docking` bằng `python -m camera3d_docking.tools.<tên>`; máy có ROS thì `ros2 run camera3d_docking <tên>`. Thêm `--help` để xem đủ tùy chọn.

| Lệnh | Làm gì |
|---|---|
| `live` | Camera ảo, in tọa độ từng khung. Thử nhanh nhất để biết bộ nhận dạng còn chạy |
| `live --camera realsense --mount mount.json --dock --udp 192.168.1.50:5005 --odom-udp 5006` | Tự lái không cần ROS: gửi tọa độ và `v`, `w`, nhận odometry |
| `live --camera realsense --record ghi.npz` | Ghi tối đa 300 khung cuối |
| `live --camera replay --file ghi.npz` | Phát lại file ghi |
| `live --lidar 3d-16 --file "quet_*.pcd"` | Đo từ file lidar; bỏ `--file` là lidar ảo |
| `calibrate_camera --camera realsense --corners 1.500 0.400 1.500 -0.400 -o mount.json` | Tìm vị trí lắp camera từ hai góc trước của pallet đã đo bằng thước |
| `make_template pallet --width 1.0 --depth 1.2 -o p1000.npz` | Tạo mẫu theo kích thước (còn `rack`, `vdock`, `from-mesh`, `from-cloud`, `export-pcd`) |
| `benchmark`, thêm `--quick`, `--scene row_load`, `--lidar 3d-16` | Đo độ chính xác |
| `benchmark --d435 typical` (hoặc `good`, `poor`) | Như trên, với nhiễu giống camera RealSense D435 |
| `benchmark --do-kiem do-goc-lech.zip` | Chấm lại hình thật đã ghi ở trang Đo kiểm: sai số lúc đo và sai số của mã hiện tại. Nhận cả thư mục dữ liệu; trong Docker là `docker compose exec app python -m camera3d_docking.tools.benchmark --do-kiem /data` |
| `sim_docking --runs 10 --scene row_load` | Mô phỏng cả vòng kín tới lúc dừng, bằng số của node ROS |
| `sim_docking --runs 10 --way fork` | Như trên, nhưng vào đúng như ứng dụng: `fork`, `wheels` (xe có bánh dưới càng), `under`, `front`. Thêm `--d435 typical` để có nhiễu giống camera thật, 10 lượt mất chừng 6 phút |
| `camera_bridge` | Đọc camera ở máy này, gửi vào ứng dụng trong Docker |
| `lidar_bridge --lidar 3d-16 --topic /velodyne_points` | Đưa lidar từ ROS 2 (hoặc `--file`) vào ứng dụng |

**ROS 2:**

```bash
source env.sh                                                                      # luôn chạy trước
ros2 launch camera3d_docking estimator.launch.py points_topic:=<topic>             # chỉ nhận dạng
ros2 launch camera3d_docking docking.launch.py points_topic:=<topic>               # nhận dạng và tự lái
ros2 launch camera3d_docking nav2_docking.launch.py points_topic:=<topic>          # với Nav2
ros2 launch camera3d_docking docking.launch.py sensor:=2d scan_topic:=/scan        # lidar 2D
ros2 service call /docking_controller/start std_srvs/srv/Trigger
```

---

## 6. Bản đồ mã nguồn

```
start.bat, start.ps1, start.sh, Dockerfile, compose*.yaml   đóng gói ứng dụng
env.sh                      nạp ROS 2 và workspace
requirements.txt            thư viện của ứng dụng; ROS 2 thì dùng gói apt
tools/                      cài ROS 2 Jazzy, ghim phần mềm lên taskbar Ubuntu
docs/, knowledge/           tài liệu và hình, xem mục 20
ros2_ws/src/camera3d_docking/
├── camera3d_docking/
│   ├── core/               thuật toán, chỉ dùng numpy và scipy, không import ROS hay SDK camera
│   ├── cameras/            đọc camera thật, camera ảo, lidar ảo, file ghi, dữ liệu gửi qua mạng
│   ├── app/                ứng dụng web, chỉ dùng thư viện chuẩn; giao diện ở app/static
│   ├── ros/, nodes/        node ROS 2: ros/ là nội dung, nodes/ là điểm khởi chạy
│   └── tools/              các lệnh ở mục 5
├── config/                 estimator.yaml, controller.yaml, nav2_docking.yaml
├── launch/  templates/  rviz/
└── test/                   36 file kiểm thử
ros2_ws/src/camera3d_docking_sim/    thế giới Gazebo, robot mẫu, kịch bản chạy tự động
```

Các file trong `core/`, theo thứ tự dữ liệu đi qua:

| File | Có gì |
|---|---|
| `depth.py` | `DepthFrame`, `pixel_rays`: ảnh độ sâu thành điểm |
| `lidar.py` | `LidarFrame`, `MODELS`, `deskew`, `ScanBuffer`, `LidarPipeline`: mọi thứ riêng của lidar |
| `calibration.py` | `Mount`: vị trí lắp cảm biến; `find_floor`: tìm mặt sàn |
| `cloud.py`, `geometry.py` | Voxel, cắt hộp, RANSAC mặt phẳng; ma trận 4×4 |
| `shapes.py`, `synthetic.py` | Vật ghép từ khối hộp, bắn tia, camera ảo, cảnh thử có đáp án |
| `stereo.py` | Nhiễu giống camera stereo thật (`StereoNoise`, `LEVELS`): thành mảng, có lỗ, mép béo, một phần đứng yên |
| `template.py` | `Template`: điểm và pháp tuyến bề mặt của vật |
| `search.py` | Tìm thô bằng FFT |
| `registration.py` | ICP và các chỉ số chất lượng |
| `rays.py` | Tia đi qua chỗ nào, dừng ở đâu; mép nào là mép vật, mép nào do hình bị cắt hoặc bị vật khác che (`SideLimits`) |
| `estimator.py` | `DockPoseEstimator`, `Status`, `QualityParams`, hàm `_judge` quyết định tin hay không |
| `kalman.py` | Lọc vị trí vật trong hệ cố định |
| `pipeline.py` | `DockingPipeline`, `DockFix`, `OdomBuffer`: gộp mọi bước cho robot không có ROS |
| `pid.py`, `control.py` | PID hai tầng; luật Park–Kuipers và máy trạng thái `DockingFSM` |
| `protocol.py`, `fileio.py` | Dòng `$DOCK`, `$ODOM`, JSON; đọc PCD, STL, OBJ |

Các file trong `app/`:

| File | Có gì |
|---|---|
| `engine.py` | Luồng đo và mọi thao tác: chọn vật, đặt mốc, gọi xe vào, dừng, gửi kết quả |
| `server.py` | HTTP |
| `objects.py` | Các loại vật khai báo; mã vật và cách xe vào (`WAYS`, `DOCK`) |
| `dock.py` | Khai báo xe (`ROBOT`, `ROBOTS`); `plan()` tính chỗ dừng, độ cao càng, khe hở; `Run` là một lượt vào vật; `VirtualCar` là xe ảo |
| `check.py` | Trang Đo kiểm: đáp án từ thước, thống kê, lưu và chấm lại |
| `picture.py` | Vẽ ảnh |
| `static/` | `app.js` (trang Đo), `declare.js` (Vật), `check.js` (Đo kiểm), `settings.js` (Cài đặt), `plan.js` (hình nhìn từ trên), `enter.js` (hình *Xe dừng ở đây*) |

Muốn mở rộng:

| Thêm | Sửa ở đâu |
|---|---|
| Camera hãng khác | Lớp con của `DepthCamera` trong `cameras/` ([ví dụ](knowledge/BAI_TOAN_POINT_CLOUD.md#dùng-camera-chưa-có-sẵn)); `CAMERAS`, `LOCAL` trong `cameras/__init__.py`; ô chọn trong `SETTINGS` của `app/engine.py`; gói SDK trong `Dockerfile` và `start.ps1` |
| Loại lidar | `MODELS` trong `core/lidar.py`, `MOUNTS` trong `cameras/lidar.py`, `SETTINGS` trong `app/engine.py` |
| Loại vật khai báo | Chỉ `KINDS` trong `app/objects.py`. Giao diện tự dựng ô nhập từ bảng này |
| Ô cài đặt | Chỉ `SETTINGS` trong `app/engine.py` |
| Ô khai báo xe, mẫu xe có sẵn | `ROBOT`, `ROBOTS` trong `app/dock.py` |
| Cách xe vào vật | `WAYS`, `DOCK` trong `app/objects.py`; `plan()` trong `app/dock.py`; hình vẽ trong `static/enter.js` |
| Trạng thái báo cho người dùng | `Status` trong `core/estimator.py` và `ADVICE` trong `app/engine.py` |

---

## 7. Quy ước trục, dấu, đơn vị

Nhầm dấu là lỗi dễ gặp nhất khi nối với robot.

| Đại lượng | Quy ước |
|---|---|
| Đơn vị | Trong mã: mét, radian, giây. Tên có đuôi `_mm`, `_deg` và số người dùng nhập: milimét, độ |
| `base_link` | x tới trước, y sang trái, z lên trên. Gốc trên sàn, giữa trục hai bánh |
| Trục camera (quang học) | x sang phải, y xuống dưới, z tới trước |
| Trục lidar | Như `base_link` |
| Hệ của vật | Gốc ở giữa **mặt trước**, trên sàn. +x đi vào trong vật |
| Pose | `(x, y, yaw)`, `yaw` dương là quay trái |
| `angle_deg` | Dương: xe phải quay **trái** bấy nhiêu độ. Chính là `yaw` của vật trong `base_link` |
| `lateral`, `lateral_mm` | Dương: xe đang ở **bên trái** đường vào, phải dịch sang phải |
| `heading` | Dương: xe đang quay sang trái so với đường vào. Luôn bằng **âm** `angle_deg` |
| `remaining` | Quãng còn lại tới điểm dừng, dương là chưa tới |
| `distance_mm` | Từ tâm xe tới mặt trước vật, đo vuông góc với mặt đó. Chưa khai vị trí lắp thì là từ camera |
| `goal` | Chỗ `base_link` phải dừng, tính trong hệ của vật. `(-0.35, 0, 0)`: dừng trước mặt vật 35 cm. x dương: đi vào trong |
| `staging` | Điểm chuẩn bị, đứng thẳng trước vật, cách mặt vật 1,6 m. Trong ứng dụng là chỗ bắt đầu vào do `plan()` tính |
| `v`, `w` | Tốc độ xe phải chạy: m/s, âm là lùi; rad/s, dương là quay trái |
| "Đầu xe" trong ứng dụng | Luôn là **phía vào vật**. Xe vào bằng đuôi thì chỉ đổi dấu ở chỗ nhận và gửi: odometry cộng nửa vòng, `v` đổi dấu, tọa độ qua `dock.turned()` |
| `Mount.pitch_deg`, `yaw_deg` | `pitch_deg` dương: chúc xuống. `yaw_deg` = 180: nhìn ra sau |
| `stamp` | Lúc **chụp** hình, theo `time.monotonic()`, không phải lúc xử lý xong |

---

## 8. Chuỗi xử lý

1. **Ra điểm.** Ảnh độ sâu nhân bảng tia, hoặc vòng quét lidar đã khử méo và gộp 10 vòng.
2. **Về hệ của xe** theo vị trí lắp (`Mount`, hoặc TF trong ROS).
3. **Tìm mặt sàn** bằng RANSAC để tự sửa độ nghiêng và độ cao, rồi bỏ sàn, cắt vùng quan tâm, gom điểm theo ô 2 cm.
4. **Tìm thô:** chiếu điểm xuống lưới 3 cm theo ba dải độ cao, so với mẫu ở mọi vị trí và mọi góc ±45°, bước 3°, bằng FFT. Chỗ phải trống mà có điểm thì bị trừ điểm.
5. **Khớp tinh:** ICP điểm tới mặt phẳng, bốn ẩn x, y, z, yaw, ba tầng 15, 6, 3 cm.
6. **Kiểm tra:** `_judge` hỏi lần lượt các điều kiện ở [mục 10](#10-trạng-thái-và-ngưỡng). Không qua thì trả lý do, không trả số.
7. **Giữ vị trí:** Kalman trong hệ cố định `odom`. Khung sau khớp tinh ngay từ vị trí cũ, bỏ bước 4.
8. **Đổi ra tọa độ:** `goal`, `staging` và ba sai số cho PID.

Các số ở bước 3, 4, 5 là cho vật từ 40 cm trở lên. Vật nhỏ hơn thì `EstimatorParams.for_object` co các ô lưới, khoảng dò lại theo cỡ vật. `DockPoseEstimator`, `DockingPipeline`, `live` và node ROS 2 đều tự làm việc này.

Quá gần thì mặt trước ra khỏi hình: chương trình ngừng tìm, giữ vị trí cũ và đi tiếp bằng odometry (trạng thái `BLIND_HOLD`). Không có odometry thì camera phải dừng cách mặt vật ít nhất 0,3 m, và ít nhất 0,65 lần bề rộng vật.

Không có odometry mà mất dấu khi đang ở sát vật thì bộ nhận dạng tìm lại ngay, nhưng chỉ nhận chỗ nào hình cho thấy rõ là **hàng đầu** của vật (`wary` trong `estimator.py`).

Không dùng ROS thì cả chuỗi nằm trong `DockingPipeline` hoặc `LidarPipeline`. Node ROS tự ghép các bước đó với TF.

---

## 9. Dùng trong Python

Camera, không cần ROS:

```python
from camera3d_docking.cameras import open_camera
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.pipeline import DockingPipeline
from camera3d_docking.core.template import Template, resolve_template

template = Template.load(resolve_template("euro_pallet.npz"))       # có sẵn: euro_pallet, rack, v_dock
pipe = DockingPipeline(template, Mount(x=0.25, z=0.30, pitch_deg=10))   # tham số tự chọn theo cỡ vật
with open_camera("synthetic", frames=5) as camera:                   # máy thật: "realsense"
    for frame in camera:
        det = pipe.update(frame)          # có odometry thì truyền (x, y, yaw) LÚC CHỤP làm tham số thứ hai
        fix = pipe.coordinates()          # None: không có tọa độ tin được, xe phải dừng
        print(det.status.value, fix and fix.error)       # remaining, lateral, heading
```

Lấy vật đã khai trong ứng dụng làm mẫu cho `live` hoặc ROS:

```python
from pathlib import Path
from camera3d_docking.app.objects import ObjectStore, build

store = ObjectStore(Path.home() / "do-goc-lech")
for spec in store.all():
    build(spec, store.file(spec["id"])).template.save(f"{spec['id']}.npz")
```

Rồi dùng `live --template <file>.npz` hoặc `template:=<đường dẫn đầy đủ>` trong lệnh `ros2 launch`.

---

## 10. Trạng thái và ngưỡng

| Trạng thái | Nghĩa |
|---|---|
| `OK` | Tin được |
| `BLIND_HOLD` | Quá gần, đang giữ vị trí cũ. Bình thường ở đoạn cuối |
| `NO_POINTS` | Quá ít điểm trong vùng quan tâm |
| `NOT_FOUND` | Không có chỗ nào khớp |
| `LOW_QUALITY` | Có chỗ khớp nhưng không qua kiểm tra; `message` nói rõ điều nào |
| `BLOCKED` | Chỗ phải trống lại có vật: thùng đặc, hốc càng bị bịt |
| `DEGENERATE` | Mặt phẳng trơn, chưa thấy đủ mép để biết lệch ngang |
| `AMBIGUOUS` | Hai chỗ khớp ngang ngửa |

Ứng dụng có thêm `STARTING`, `PREPARING`, `NO_CAMERA`, `NO_FLOOR`, `NO_HEIGHT` (lidar 2D chưa khai độ cao), `SETUP_ERROR` (tia lidar 2D không trúng vật), `STALE` (quá 0,5 giây không có khung mới), `STOPPED`.

Ngưỡng mặc định trong `QualityParams`. Với ROS thì sửa trong `config/estimator.yaml`, trừ `max_extra_height` và `max_pierced` chưa mở ra thành tham số:

| Tham số | Giá trị | Từ chối khi |
|---|---|---|
| `min_coverage` | 0,35 | Thấy quá ít phần đáng lẽ thấy được |
| `min_inlier_ratio` | 0,7 | Nhiều điểm không nằm trên bề mặt mẫu |
| `max_rmse` | 0,015 m | Khớp lỏng |
| `max_sigma_xy`, `max_sigma_yaw_deg` | 0,02 m; 1,5°, vật hẹp hơn 40 cm thì nới dần tới 4° | Bất định lớn |
| `steady_yaw_deg` | 3° | Khung nhiễu khi đang bám: góc nhảy quá mức này so với khung trước |
| `max_blocked` | 0,8 | Chỗ phải trống bị chắn. Kệ có hàng giữa hai cột: đặt 1,1 để tắt |
| `max_dz` | 0,018 m | Vật không đứng trên sàn |
| `min_front` | 0,25 | Không thấy mặt trước |
| `max_extra_width` | 0,05 m | Vật rộng hơn mẫu |
| `max_extra_height` | 9 m; vật khai "không có gì ở trên": 0,05 m | Vật cao hơn mẫu |
| `max_pierced` | 0,12 | Tia lidar đi xuyên qua chỗ đáng lẽ là mặt trước |
| `ambiguity_ratio` | 0,9 | Chỗ thứ hai được từ 90% điểm |
| `min_observability` (ICP) | 0,008 | Xê dịch mẫu mà độ khớp không kém đi. Lúc tìm thì hỏi cả hai phía, lúc đang bám chỉ hỏi trung bình hai phía |

Các ngưỡng này đo được từ hàng trăm cảnh mô phỏng. Đổi ngưỡng thì chạy lại [mục 16](#16-số-để-so-sau-khi-sửa-thuật-toán).

Đúng vật mà vẫn bị từ chối thì xem [bảng trong README](README.md#khi-ứng-dụng-chưa-nhận-ra-vật) và [Xử lý sự cố](docs/HUONG_DAN_TRIEN_KHAI.md#xử-lý-sự-cố) trước khi nới ngưỡng.

### Khi ứng dụng lái xe vào vật

Trạng thái một lượt (`dock.state`): `WAIT_DETECTION` → `APPROACH` → `BLIND` → `DOCKED`. Lỗi thì `RETREAT` rồi thử lại, hết lượt thì `FAILED`. Bấm dừng hoặc đổi vật thì `IDLE`. Lý do nằm trong `message`.

| Ngưỡng, trong `app/dock.py` | Giá trị | Ý nghĩa |
|---|---|---|
| `MAX_SIDE`, `MAX_ANGLE` | 0,35 m; 25° | Lệch hơn thì không cho vào, khi có odometry |
| `MAX_SIDE_BY_SIGHT`, `MAX_ANGLE_BY_SIGHT` | 0,10 m; 10° | Như trên, khi không có odometry |
| `CLOSE`, `STRAIGHT`, `SETTLE` | 0,10 m; 1,0 m; 0,3 m | Mũi xe còn cách mặt vật `CLOSE` thì phải thẳng rồi, và có `STRAIGHT` để lấy thẳng; dừng trước mặt thì thêm `SETTLE`. Từ đây ra chỗ bắt đầu |
| `CAMERA_NEAR`, `CAMERA_FAR` | 1,0 m; 2,6 m | Lúc bắt đầu camera nên cách mặt vật trong khoảng này |
| Khe hở nhỏ nhất | Càng 3 mm, xe chui gầm 5 mm | Hẹp hơn thì báo không lọt, không cho chạy |
| `needs_odom` | Lúc dừng, camera còn cách mặt vật dưới 0,3 m hoặc dưới 0,65 lần bề rộng vật | Không có odometry thì từ chối |
| `HOLD` | 15 giây | Đang lái mà không thấy vật thì giữ vị trí theo odometry lâu nhất chừng này |
| `turn_clear` (trong `FsmParams`) | 0,3 m | Lùi ra để vào lại: mũi xe xa hơn chỗ phải thẳng chừng này mới được xoay |

`plan()` trả `problems` (không cho chạy) và `notes` (chạy được nhưng nên biết). Trang **Vật** hiện cả hai.

---

## 11. Giao tiếp với robot và chương trình khác

**Quy tắc an toàn chung:** `ok` là `false`, hoặc quá 0,5 giây không có gói mới, thì robot phải dừng.

### JSON (UDP mỗi khung một gói, hoặc `GET /api/pose`)

```json
{"ok": true, "status": "OK", "angle_deg": 8.01, "lateral_mm": 150.1, "distance_mm": 1499.8,
 "remaining": 1.1498, "lateral": 0.1501, "heading": -0.1397, "age": 0.1, "blind": false, "seq": 17,
 "object": [1.5061, 0.0602, 0.1397], "goal": [1.1595, 0.0115, 0.1397], "staging": [-1.019, -0.2949, 0.1397]}
```

Từ lúc có người gọi xe vào, gói này có thêm `v`, `w` và `dock`:

```json
{"v": 0.2, "w": 0.001,
 "dock": {"code": "P1", "name": "Pallet EUR, vào cạnh 800", "way": "fork", "state": "APPROACH", "title": "Đang vào",
          "message": "Đang tiếp cận", "running": true, "lift_mm": 85,
          "remaining_mm": 1497.9, "lateral_mm": -3.1, "angle_deg": -0.67}}
```

Chưa ai gọi thì không có `v`, `w`: ứng dụng chỉ đo, không ra lệnh. `ok` là `false` thì `v` và `w` luôn bằng 0. Có odometry thì có thêm `object_fixed`, `goal_fixed`, `staging_fixed`, tính trong hệ của odometry.

Lệnh `live` luôn gửi `v`, `w`, nhưng không có `dock` và ba trường `angle_deg`, `lateral_mm`, `distance_mm`.

**Robot gửi tới,** cổng UDP khai ở *Nhận odometry ở cổng UDP* (Docker: 5006, xem [mục 5](#5-lệnh-hay-dùng)):

| Gói | Nghĩa |
|---|---|
| `{"x": 1.2, "y": -0.035, "yaw": 0.087}` | Chỗ đứng của xe theo bánh xe, mét và radian, 10 đến 50 lần mỗi giây |
| `{"dock": "P1"}` | Vào vật mã P1. Gửi lặp lại trong 1 giây thì chỉ tính một lần |
| `{"dock": ""}` | Dừng xe |

### Cổng nối tiếp

Mỗi dòng là chữ, số nguyên; `CS` là XOR các ký tự giữa `$` và `*`, viết bằng hai chữ số hex:

```
$DOCK,seq,ok,remaining_mm,lateral_mm,heading_mrad,v_mm_s,w_mrad_s*CS      máy tính gửi robot
$ODOM,x_mm,y_mm,yaw_mrad*CS                                               robot gửi máy tính
$CALL,P1*4F                                                               robot gọi vào vật mã P1 (chỉ ứng dụng web)
$STOP*18                                                                  robot bảo dừng (chỉ ứng dụng web)
$TASK,P1,APPROACH,85*5B                                                   mã vật, trạng thái, lift_mm; gửi sau dòng $DOCK khi có lượt vào
```

### HTTP của ứng dụng

`POST` phải có `Content-Type: application/json` (hoặc `application/octet-stream` với dữ liệu nhị phân), thiếu thì trả 415. Lỗi trả `{"error": "..."}` bằng tiếng Việt.

| Đường dẫn | Làm gì |
|---|---|
| `GET /api/pose` | Kết quả mới nhất cho robot |
| `GET /api/state`, `/api/stream` | Trạng thái đầy đủ cho giao diện; `stream` đẩy liên tục (Server-Sent Events) |
| `GET /api/picture.png`, `/api/recording.npz` | Hình mới nhất; dữ liệu vài giây cuối để phát lại |
| `GET /api/kinds` | Các loại vật và ô cần nhập |
| `GET`, `POST /api/objects`; `DELETE /api/objects/<id>` | Xem, lưu, xóa vật đã khai |
| `POST /api/select` | Chọn vật đang đo: `{"id": "..."}` |
| `POST /api/dock` | Cho xe vào vật: `{"code": "P1"}`, trả về chỗ dừng đã tính. Dừng xe: `{"stop": true}`. Không cho vào được thì trả 400 kèm lý do |
| `POST /api/zero` | Đặt mốc 0: `{}`. Bỏ mốc: `{"clear": true}` |
| `POST /api/scan` | Quét vật trước camera: `{"name": "..."}` |
| `POST /api/check` | Đo kiểm một lần, trả kết quả khi xong: `{"left": 1161, "right": 1230, "note": "trái 5"}` là khoảng cách tới hai góc trước (mm); hoặc `{"angle": 5}`. Thêm `side`, `ahead` (mm, vị trí tâm mặt trước), `frames` (mặc định 100). `{"other": true}`: đã đặt vật khác vào, đạt khi không khung nào nhận ra |
| `GET`, `DELETE /api/checks`; `GET /api/checks.csv`; `DELETE /api/checks/<id>` | Các lần đo kiểm |
| `GET /api/backup.zip` | Toàn bộ thư mục dữ liệu: vật đã khai, cài đặt, các lần đo kiểm kèm hình thật |
| `GET`, `POST /api/settings` | `{"section": "camera", "values": {"kind": "realsense"}}`. Các phần: `camera`, `demo`, `mount`, `robot`, `output` |
| `POST /api/objects/file`, `/api/preview`, `/api/preview/file`; `GET /api/objects/<id>/view` | File CAD và hình xem trước |
| `POST /api/camera/hello`, `/api/camera/frame`, `/api/lidar/sweep` | Nhận hình từ `camera_bridge`, vòng quét từ `lidar_bridge` |

Ví dụ khai một thùng rồi đo nó, không cần mở giao diện (chạy được trên cả Windows và Ubuntu):

```python
import json, time, urllib.request

def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request("http://127.0.0.1:8765/api/" + path, data, {"Content-Type": "application/json"})
    return json.load(urllib.request.urlopen(request, timeout=10))

box = call("objects", {"name": "Thùng A", "code": "A1", "kind": "box", "params": {"width": 600, "depth": 400, "height": 400},
                       "dock": {"way": "front", "gap": 400}})          # code và dock bỏ trống được
call("select", {"id": box["id"]})
time.sleep(3)                       # chờ dựng mẫu
print(call("pose"))
```

Dùng `curl` trên Windows thì để JSON trong file UTF-8 rồi gửi bằng `--data-binary @vat.json`: chữ có dấu viết thẳng trên dòng lệnh sẽ bị hỏng.

`kind`: `pallet`, `box`, `legs`, `rack`, `vdock`, `blocks`, `mesh`, `scan`. Kích thước là milimét.

### ROS 2

| Node | Nhận | Phát | Dịch vụ |
|---|---|---|---|
| `pose_estimator` | `points` (`PointCloud2`) hoặc `scan` (`LaserScan`), TF `odom → base_link → cảm biến` | `detected_dock_pose` (`PoseStamped`, hệ `odom`), `~/status` (JSON), `~/pose_raw`, `~/aligned_template`, `~/roi_cloud` | `~/enable` (`SetBool`), `~/reset` (`Trigger`) |
| `docking_controller` | `detected_dock_pose`, `~/contact` (`Bool`) | `cmd_vel`, `~/state`, `~/path_error` (`Vector3Stamped`: remaining, lateral, heading), `~/staging_pose` | `~/start`, `~/cancel` (`Trigger`) |

Máy trạng thái: `IDLE → WAIT_DETECTION → APPROACH → BLIND → DOCKED`. Lỗi thì `RETREAT` rồi thử lại, hết lượt thì `FAILED`.

---

## 12. Cấu hình hay phải sửa

**Ứng dụng** lưu trong thư mục `do-goc-lech` của người dùng (Docker trên Ubuntu: volume `do-goc-lech_data`): `settings.json`, mỗi vật một file `objects/<id>.json`, các lần đo kiểm trong `do-kiem.json` và hình của chúng trong `do-kiem/<id>.npz`. Đổi trong giao diện là đủ. Khai xe nằm ở phần `robot` của `settings.json`; mã vật và cách vào nằm trong file của từng vật (`code`, `dock`).

**ROS 2**, trong `ros2_ws/src/camera3d_docking/config/`:

| Tham số | Mặc định | Khi nào đổi |
|---|---|---|
| `estimator.yaml`: `roi.min`, `roi.max` | `[0.25, -1.5, 0]`, `[3.5, 1.5, 2.0]` | Vật ngoài vùng này, hoặc có hai vật giống nhau. Tính từ `base_link`; camera nằm sau `base_link` thì x tính từ camera |
| `max_rate_hz`, `cloud_stride` | 10; 1 (lấy hết điểm) | Máy yếu: giảm còn 5 trước. `cloud_stride: 2` nhanh hơn khoảng 40% nhưng dễ không thấy vật |
| `hold_timeout`, `blind_zone_distance` | 2,0 s; 0,6 m | Giữ vị trí bao lâu, từ đâu thì ngừng đo |
| `lidar.scans` | 10 | Máy yếu: 5 |
| `controller.yaml`: `controller` | `smooth` | **Xe nâng: `pid`**, vì càng phải thẳng trước khi vào hốc |
| `dock_offset_x` | −0,35 | Khoảng từ `base_link` tới mũi xe cộng khe hở; dương nếu càng đi vào trong |
| `backward` | `false` | Xe lùi vào vật, cảm biến nhìn ra sau |
| `pid.kp_dist`, `kp_lat`, `kp_yaw`, `v_max` | 0,6; 4,0; 2,0; 0,2 | Giữ `kp_yaw` ≥ 2,5 · `v_max` · `kp_lat` |
| `law.v_max` | 0,2 m/s | Lần đầu trên xe thật: 0,1 m/s (và `pid.v_max`) |
| `fsm.goal_tol_x` | 0,01 m | Dừng khi còn chừng này. Muốn dừng sát hơn thì giảm, đã thử 0,003 trong mô phỏng |
| `fsm.align_at`, `fsm.retreat_distance` | 0; 0,5 m | Xe nâng: độ sâu càng vào hốc + 0,1; từ 0,8 m. Có `align_at` thì lúc lùi ra xe mới xoay lại cho thẳng |

Trong `estimator.yaml`, số 0 ở z của `roi.min`, `voxel_size`, `search.grid_res`, `icp.max_corr_dists`, `quality.max_sigma_yaw_deg` nghĩa là tự chọn theo cỡ vật. Điền số khác 0 thì node dùng đúng số đó cho mọi vật.

Template: tên file có sẵn, hoặc đường dẫn đầy đủ. Pallet rộng khác 80 cm phải có mẫu riêng.

---

## 13. Vì sao làm như vậy

| Quyết định | Lý do |
|---|---|
| Không huấn luyện AI | Đã biết hình dạng vật nên so hình học là đủ, chính xác tới milimét, chạy được trên máy yếu, đổi vật chỉ cần nhập kích thước |
| Thà từ chối còn hơn báo số sai | Xe chạy theo số sai thì đâm vào vật. Mọi thay đổi phải giữ nguyên tắc này |
| `core/` chỉ dùng numpy, scipy | Chạy giống nhau trên Windows, Ubuntu, ROS, Docker, và kiểm thử được không cần thiết bị |
| Mẫu và cảnh mô phỏng sinh từ cùng khối hộp | Có đáp án chính xác để đo sai số |
| Ứng dụng web và Docker | Chủ dự án muốn một phần mềm đóng gói sẵn. Web thì điện thoại cũng xem được |
| Máy chủ web viết bằng thư viện chuẩn | Ít phụ thuộc, image nhỏ, không phải lo phiên bản |
| Trên Windows, camera đọc bên ngoài Docker | Docker trên Windows không thấy camera USB |
| Lidar đi qua `lidar_bridge` | Mỗi hãng một giao thức riêng, mà hầu hết đã có driver ROS 2 |
| Cổng 8765 | 8080 hay bị chương trình khác chiếm |
| "Đặt mốc 0" sửa vị trí lắp chứ không trừ vào số đo | Nhờ vậy đúng ở mọi khoảng cách, không chỉ ở chỗ đặt mốc |
| Khai xe một lần, khai vật một lần, robot gọi mã | Đúng cách RCS-2000 làm. Chỗ dừng, độ cao càng, chỗ bắt đầu đều tính ra từ số đo, không ai phải dò bằng tay |
| Phải đánh dấu *Các số dưới đây đúng với xe thật* thì xe thật mới chạy | Mẫu xe có sẵn chỉ để thử. Chạy xe thật bằng số của xe khác là đâm vào vật |
| Hình vẽ báo không lọt thì không cho chạy | Bắt được số khai sai trước khi càng chạm vật |
| Trong ứng dụng, đầu xe luôn là phía vào vật | Chỉ có một bộ công thức. Xe vào bằng đuôi chỉ khác ở chỗ nhận và gửi |
| Ứng dụng không điều khiển càng, chỉ báo `lift_mm` | Mỗi xe một kiểu nâng. Robot tự nâng khi `state` là `DOCKED` |

---

## 14. Lỗi đã gặp, đừng làm lại

Đây là các lỗi thật đã sửa và có bài kiểm thử giữ lại; bỏ đoạn mã tương ứng thì lỗi quay lại. Riêng dòng 17, 18, 19 là quy tắc rút ra khi đo, và dòng 37 mới thử bằng trình duyệt bấm tự động, chưa có bài kiểm thử riêng trong repo.

**Nhận dạng:**

1. **Mặt trước đã ra khỏi hình thì không tìm lại** (`front_in_view`). Hàng khối gỗ thứ hai của pallet khớp y như hàng đầu, sai đúng 0,53 m mà mọi chỉ số vẫn đẹp.
2. **Vật đang bám còn khớp thì giữ,** kể cả khi khung đó báo `DEGENERATE`. Tìm lại dễ nhảy sang vật y hệt phía sau.
3. **Sát vật thì không tính lại mặt sàn.** "Sàn" thấy được lúc đó là ván đáy của pallet.
4. **Tìm thô phải chấm điểm theo từng dải độ cao.** Gộp chung thì mặt trên pallet, nhiều điểm hơn, kéo vị trí lệch 4 đến 5 cm.
5. **Luôn hỏi hốc càng có trống không.** Bản gốc chưa hỏi, nên nhận thùng đặc cùng cỡ là pallet 36/40 lần.
6. **Giữ mẫu đứng trên sàn** (`z_prior`, `max_dz`). Hàng che mặt trên thì mẫu bị nâng 5 đến 7 cm.
7. **Cắt hẹp hai bên và bỏ điểm khớp vào mặt quay lưng.** Nếu không, vật bên cạnh kéo lệch ngang 14 đến 64 cm.
8. **Mép dưới khung hình cắt ngang mặt trên pallet** trông y như mép trước, báo xa hơn thật 25 đến 45 cm. Chặn ở `_deck_cut_by_view`.
9. **Chỉ thấy một hàng chân thì chưa biết là chân trước hay chân sau.** Xe đẩy từng bị báo xa hơn thật 85 cm. Chặn ở `_one_row_off`.
10. **Phần ngoài khung hình không tính là thiếu,** nhưng chỉ khi mặt trước còn trong hình.
11. **Đừng dùng bộ số của pallet cho vật khác.** Lệnh `live` và node ROS 2 từng làm vậy: thùng 15 đến 30 cm bị từ chối gần hết, còn tủ cao 120 cm lại được nhận là thùng cao 40 cm đã khai. Viết mã mới thì đừng truyền `EstimatorParams()`; bỏ trống `params` là bộ nhận dạng tự chọn.
12. **Đừng lấy bớt điểm của camera.** Lệnh `live` và node ROS 2 từng chỉ lấy một phần tư: pallet chở hàng kẹp giữa hai chồng hàng thì 7 trong 160 chỗ đứng gần như không khung nào nhận ra, vì chồng hàng kề bên được điểm cao hơn pallet thật. Lấy hết thì nhận đủ ở cả 7 chỗ.

**Lidar:**

13. **Không có điểm chưa chắc là trống.** Phải có tia đi xuyên qua mới là trống (`core/rays.py`).
14. **Khử méo theo odometry lúc quét,** và giờ của lidar phải cùng đồng hồ với odometry. Dấu hiệu sai: đứng yên thì đúng, đang xoay thì lệch.
15. **Lidar 2D phải khai độ cao tia quét,** vì nó không thấy sàn.

**Camera và điều khiển:**

16. **Ghép hình với odometry lúc chụp,** không phải lúc xử lý xong. Đang quay 0,5 rad/s mà ghép trễ 0,1 giây thì sai 3°.
17. **RealSense: tắt lọc thời gian và lấp lỗ.** Lọc thời gian làm vị trí trễ khi xe chạy, lấp lỗ bịa điểm vào hốc càng.
18. **PID phải hai tầng,** lệch ngang ra góc lái rồi góc lái ra tốc độ quay. Đưa thẳng lệch ngang vào tốc độ quay thì xe dao động. Không dùng tích phân.
19. **Xuất phát cách điểm dừng từ 1,4 m** khi dùng PID. Gần hơn thì chưa kịp thẳng.

**Ứng dụng:**

20. **Giữ hai lớp chặn trong `app/server.py`:** kiểm tra `Host` (trang web lạ trỏ tên miền về máy này) và `Content-Type` (trang lạ gửi lén). Ứng dụng không có mật khẩu nên đây là lớp bảo vệ duy nhất.
21. **Luồng đo không được chết.** Lỗi ở một khung thì báo rồi thử lại.

**Khi hình nhiễu như camera thật** (thêm ngày 28/12/2026, giữ bởi `test_stereo.py`, `test_pipeline.py`, `test_app_engine.py`):

22. **Nhiễu trắng hiền hơn camera thật nhiều.** Muốn biết sửa có lợi thật không thì chạy thêm `benchmark --d435 typical`. Một phần nhiễu đứng yên theo thời gian, nên lấy trung bình nhiều khung không hết.
23. **Chỉ nới kiểm tra khi đang bám, không nới lúc tìm.** Đang bám thì một phía xê dịch thử khớp tốt hơn chỉ là do nhiễu, bỏ qua được nếu góc không nhảy quá 3°. Nới cả lúc tìm thì từng nhận pallet lệch ngang 32 cm.
24. **Thấy một mép thì chưa đủ để biết lệch ngang.** Thùng rộng lấp kín khung hình: mép kia thật ra là viền ảnh, từng báo lệch ngang sai 70 đến 217 mm.
25. **Mất dấu lúc ở sát vật thì phải tìm lại được,** không bắt lùi ra xa. Bản cũ báo "lùi ra xa hơn" mãi, kể cả khi vật nằm trọn trong hình. Nhưng phải đòi bằng chứng là hàng chân đầu (xem dòng 1 và 9).
26. **Đặt mốc 0 chỉ dùng hình chụp sau khi bấm.** Lấy trung bình các khung gần nhất thì lẫn cả hình lúc chưa kê lại vật, mốc lệch 0,65° và mọi lần đo sau lệch theo.

Số liệu trước và sau khi sửa: [BAI_TOAN_POINT_CLOUD.md](knowledge/BAI_TOAN_POINT_CLOUD.md#trước-và-sau).

**Khi ứng dụng lái xe vào vật** (giữ bởi `test_app_dock.py`, `test_app_docking.py`):

27. **Bảng tra điểm gần nhất phải giữ theo mẫu** (`Template.nearest_grid`). Dựng lại ở mỗi lần bắt đầu và mỗi lần dừng thì việc đo khựng 3 giây, đúng lúc xe cần số nhất.
28. **Đang bẻ lái thì mép vật hay ra khỏi hình,** nên khi lái phải chịu mất dấu 3 giây (`lost_timeout`), đi tiếp bằng odometry. Để 1 giây thì xe cứ lùi ra rồi vào lại.
29. **Không có odometry thì phải gần thẳng sẵn.** Bắt đầu lệch 35 cm, 25° chỉ tới đích 4/12 lần, trong 10 cm, 10° thì 18/18.
30. **Đọc odometry và lệnh dừng thêm một lần ngay trước khi tính tốc độ.** Tìm vật có thể mất vài trăm mili giây, trong lúc đó xe đã đi tiếp hoặc robot đã bảo dừng.
31. **Tâm xe có thể nằm trước lưng càng.** Xe nâng tự hành hay có bánh tải dưới càng, nên ô *Tâm xe tới mép phía vào* phải nhận số âm.
32. **Vùng tìm vật phải lùi theo camera** (`DockPoseEstimator.zone`) khi camera nằm sau tâm xe. Vùng này vốn bắt đầu cách tâm xe 25 cm, nên với xe ở dòng 31, camera còn cách pallet 1,15 m đã thôi đo: xe đi mò 1,1 m cuối, lệch tới 6 mm và 0,6°; chỉ đo góc thì báo không thấy vật. Sửa xong còn 0,3 mm và 0,04°.
33. **Dừng trước mặt cần đường lấy thẳng dài hơn** (`SETTLE`). Xe có trễ nên vượt quá đường tâm chừng 18 mm rồi mới quay lại. Xỏ càng và chui gầm còn được nắn tiếp trong lúc đi vào vật, cách này thì không.
34. **Đang xiên thì đừng lùi thẳng.** Xiên 27° mà lùi 0,8 m thì lệch ngang từ 10 thành 47 cm, vào lại lần nào cũng hỏng. Nay mũi xe ra xa vật 0,4 m rồi thì vừa lùi vừa xoay cho thẳng (`DockingFSM._straighten`). Gần hơn thì không được xoay, vì mũi càng sẽ quét vào vật.
35. **Mô phỏng phải dùng đúng số của ứng dụng.** Quên truyền `hold` (`dock.HOLD`, 15 giây) thì mô phỏng báo hỏng 17 trong 20 lượt mà ứng dụng vẫn vào được. Vì vậy `sim_docking --way` lấy mọi con số từ `dock.plan` và `dock.Run`.
36. **Mép trái ảnh của camera stereo có dải mù, rộng bằng khoảng cách hai ống kính đo ngay tại vật** (D435 5 cm, D455 gần 10 cm). Vật lấn vào đó thì chỗ bị cắt trông y như mép vật: thùng từng bị báo lệch ngang sai dần tới 2 cm ngay trước khi xe dừng, và quét vật thì ra mẫu hẹp hơn thật. Nay cạnh một mép, cùng hàng ảnh, phải thấy được thứ ở phía sau thì mới tính là mép thật (`SideLimits` trong `core/rays.py`). Cách này không cần biết đời camera, nhưng cần biết hướng camera: gọi `process` thì truyền `view` hoặc `R_base_optical`.
37. **Giao diện dựng theo trạng thái đang có, đừng chờ lúc trạng thái vừa đổi.** Ba thanh trượt của camera ảo từng chỉ được dựng khi camera bật đúng lúc đang mở trang Đo. Bật ở trang Cài đặt, hoặc tải lại trình duyệt ở trang khác, rồi sang trang Đo thì không có thanh nào.
38. **Mép bị che cũng trông y như mép thật.** Cột đứng trước che mất 2 đến 4 cm mép thùng thì lệch ngang từng bị báo sai 11 đến 24 mm, vì mẫu được đặt vào giữa hai chỗ cuối cùng thấy được. Nay đi từ mép ra ngoài trên cùng hàng ảnh, gặp thứ gần hơn trước khi gặp nền thì mép đó là `HIDDEN`: chỉ còn dùng để so bề rộng, còn chỗ đứng lấy theo mép kia. Đo lại còn 1 đến 3 mm; cho người đi ngang qua trước thùng thì khung sai nhiều nhất giảm từ 22 xuống 6 mm. Quét vật lúc mép bị che cũng ra mẫu hẹp hơn thật (55,8 thay vì 60 cm), nay bị từ chối. Pallet không dùng cách này nên không bị.

---

## 15. Giới hạn và lỗ hổng đã biết

**Giới hạn của phương pháp:**

- Góc trong ±45°, cách 0,5 đến 2,5 m; đo chuẩn nhất khi mặt trước cách camera 1 đến 1,3 m. Với nhiễu giống D435, quá 1,7 m thì góc sai tới 2,2° mỗi khung. Vật tròn không có góc để đo.
- Vật càng hẹp góc càng kém. Cách 0,9 đến 2,2 m, mỗi cỡ đo 24 lần: thùng 20 đến 35 cm sai tối đa 0,7°; thùng 15 cm có một lần sai 4,5° mà vẫn báo `OK`.
- Vật phải cách đồ khác 10 cm hai bên. Trong mô phỏng nhiễu nhẹ thì 6 cm (pallet 3 cm) vẫn được, nhưng với nhiễu giống D435 thì cách 5 cm hay bị từ chối. Hai thùng giống nhau để sát nhau thì không tách được.
- Góc nhỏ quanh 0,5 đến 1° bị báo thiếu khoảng 0,1°, vì điểm được gom theo ô 2 cm.
- Lúc bắt đầu, vật phải nằm trọn trong hình. Vật gần đã lọt dưới khung hình mà phía sau có vật y hệt thì chương trình đo vật phía sau.
- Vật mặt phẳng (thùng, tủ) lấn vào dải mù ở mép trái ảnh camera stereo thì bị từ chối, dù nhìn ảnh màu vẫn thấy đủ.
- Mảnh gỗ rộng 5 đến 10 cm trong hốc càng không bị phát hiện.
- Pallet có hàng cần camera thấp, từ 0,3 m trở xuống. Cao 0,8 m thì bị từ chối hết vì hàng che hốc càng.
- Lidar 3D 16 tia chỉ nhận ra pallet lần đầu ở 1 đến 2 m, 32 tia từ 0,8 m. Node ROS chỉ tìm vật ở phía +x của `base_link`.
- Không tránh vật cản. Xe phải có nút dừng khẩn và cảm biến an toàn riêng.
- Ứng dụng lái xe chỉ ở đoạn cuối, khi xe đã đứng trước vật. Đưa xe tới đó là việc của hệ dẫn đường.
- Xỏ càng và chui gầm bắt buộc có odometry. Odometry trôi bao nhiêu trong khoảng một mét cuối thì xe lệch bấy nhiêu.
- Lệnh `v`, `w` giả định xe quay được quanh tâm xe. Xe có góc lái tối đa nhỏ thì phải bắt đầu gần thẳng sẵn; chưa mô phỏng loại này.
- `plan()` không biết vật đang chở hàng gì, và không kiểm tra thân xe có đụng đồ bên cạnh hay không.

**Thiếu nhỏ:**

- `make_template` chưa có lệnh con cho thùng và bàn, xe đẩy. Lấy mẫu từ ứng dụng theo đoạn mã ở [mục 9](#9-dùng-trong-python).
- `package.xml` chưa khai `python3-serial`. Dùng `--serial-out` trên Ubuntu có ROS thì cài bằng apt.
- Repo chưa có CI, kiểm thử phải chạy tay.

---

## 16. Số để so sau khi sửa thuật toán

Sửa bất cứ gì trong `core/` thì chạy lại và so với bảng này. Trên laptop i5-11400H mỗi lệnh `benchmark` chạy 15 đến 30 giây, `sim_docking` hơn một phút. Bảng này đo lại ngày 27/12/2026.

| Lệnh (trong `ros2_ws/src/camera3d_docking`) | Phải ra |
|---|---|
| `python -m camera3d_docking.tools.benchmark --scene clean` | Nhận 40/40, sai 0. Vị trí: trung vị 1,1 mm, P95 3,7 mm. Góc: trung vị 0,03°, P95 0,15° |
| `--scene wall` (tường sau 5 cm) | 40/40, sai 0. P95 4,1 mm; 0,11° |
| `--scene load` (hàng xếp trên) | 40/40, sai 0. P95 7,1 mm; 0,26° |
| `--scene row` (hai chồng hàng hai bên cách 5 cm, tường sau) | 40/40, sai 0. P95 4,1 mm; 0,25° |
| `--scene row_load` (như trên, thêm hàng xếp trên) | 40/40, sai 0. P95 7,4 mm; 0,39° |
| `--scene solid` (thay pallet bằng thùng đặc) | **Nhận 0/40** |
| `--d435 typical` (nhiễu giống D435) | Nhận 37/40, sai 0. Trung vị 4,1 mm; 0,25°. P95 10,9 mm; 0,80° |
| `python -m camera3d_docking.tools.sim_docking --runs 10 --scene row_load` | 10/10 `DOCKED`, lúc dừng lệch ngang dưới 1 mm, góc dưới 0,3°, dọc còn hụt 7 đến 16 mm |

**Ứng dụng tự lái vào vật.** `sim_docking --way <cách> --runs 20`, và `--way <cách> --runs 10 --d435 typical`, đo ngày 28/12/2026. Mỗi ô: số lần vào được; lệch ngang và góc lớn nhất lúc dừng; còn hụt bao nhiêu theo hướng đi (âm là quá đích). Bắt đầu lệch tới 35 cm, 25°.

| `--way` | Nhiễu nhẹ | Nhiễu giống D435 |
|---|---|---|
| `fork` | 20/20; 0,3 mm, 0,12°; 8 đến 9 mm | 10/10; 0,4 mm, 0,14°; 9 đến 11 mm |
| `wheels` | 20/20; 0,3 mm, 0,05°; 8 đến 9 mm | 10/10; 1,4 mm, 0,14°; 9 đến 11 mm |
| `under` | 20/20; 3,3 mm, 0,47°; −3 đến 25 mm | 10/10; 3,0 mm, 0,46°; −4 đến 23 mm |
| `front` | 20/20; 0,9 mm, 0,35°; 6 đến 14 mm | 10/10; 0,7 mm, 0,47°; 5 đến 13 mm |

`fork` với nhiễu giống D435 phải lùi ra vào lại một lần ở 5/10 lượt: tới gần mà còn xiên 1 đến 1,5° thì chưa được xỏ càng.

"Sai" là lệch quá 2 cm hoặc 2°, hoặc nhận một thứ không phải vật cần tìm. **Số "sai" phải luôn bằng 0.** Bỏ lỡ một hai lần trong 40 thì chấp nhận được, nhận sai một lần cũng không.

Lidar, pallet cách 1,5 m, P95: 16 tia 0,16° và 2 mm; 32 tia 0,07° và 1 mm; Livox 0,15° và 2 mm; 2D 0,13° và 2 mm. Bảng đầy đủ trong [XU_LY_LIDAR.md](knowledge/XU_LY_LIDAR.md#đo-được-chính-xác-tới-đâu).

Tốc độ trên cùng máy, lúc đang bám: camera 24 đến 26 ms mỗi khung. Lidar tính cả khử méo và gộp vòng quét: 2D 16 ms, Livox 57 ms, 16 tia 61 ms, 32 tia 90 ms mỗi vòng, tức 32 tia đã sát mức 100 ms của lidar quay 10 vòng/giây. Lần tìm đầu 0,2 đến 0,5 giây.

Bảng "Vật khác" và 960 lần đưa nhầm vật trong README đo bằng script tạm, không có trong repo. Muốn đo lại thì viết mới từ `SyntheticCamera` (`cameras/virtual.py`), `SyntheticLidar` (`cameras/lidar.py`) và `build` (`app/objects.py`); `test/test_any_object.py` có sẵn mẫu.

---

## 17. Cách làm việc trong repo

**Mã nguồn:**

- Chú thích, thông báo, tài liệu viết tiếng Việt. Tên biến, hàm, lớp viết tiếng Anh.
- `core/` không import ROS, SDK camera hay thư viện nào ngoài numpy, scipy (chỉ `template.py` hỏi `ament_index_python` xem mẫu nằm đâu, không có thì bỏ qua). `app/` không thêm thư viện web. SDK camera chỉ import lúc mở đúng loại camera đó.
- Thông báo lỗi cho người dùng phải nói cần làm gì, không chỉ nói hỏng ở đâu.
- Viết bài kiểm thử trước, thấy nó hỏng, rồi mới sửa mã. Sửa lỗi nào cũng phải có bài giữ lỗi đó.
- Kiểm thử bằng cảnh mô phỏng có đáp án, không giả lập kết quả của bộ nhận dạng.
- Dòng mã tầm 120 ký tự trở xuống.

**Commit:** tiếng Việt, dạng `feat(core): ...`, `fix(app): ...`, `docs: ...`. Chạy hết kiểm thử trước khi đẩy lên. Không đưa `.pcd`, `.mcap`, `.db3` vào git (đã chặn trong `.gitignore`); mẫu `.npz` và file ghi nhỏ thì được.

**Tài liệu:**

- Câu ngắn, từ dễ hiểu, số thập phân viết dấu phẩy. Con số nào cũng phải đo được thật, và nói rõ là mô phỏng hay thực tế.
- Đổi thuật toán làm đổi số thì sửa cả README, `knowledge/` và file này.
- Hình vẽ lại bằng script, không sửa tay: `knowledge/bai-toan/figs.py`, `knowledge/lidar/figs.py` (khoảng 10 phút), `knowledge/ung-dung/figs.py`, `docs/huong-dan/scripts/figs.py`. Hình mới thì thêm vào `knowledge/README.md` kèm một câu ghi chú.

---

## 18. Bẫy môi trường

| Ở đâu | Bẫy | Cách tránh |
|---|---|---|
| Ubuntu có ROS | numpy 2.x cài bằng pip trong `~/.local` làm hỏng scipy và ROS 2 Jazzy, báo `dtype size changed` | `source env.sh` (đặt `PYTHONNOUSERSITE=1`). Cần thêm thư viện thì tạo môi trường ảo, đừng `pip install --user` |
| Ubuntu có ROS | Python của ROS không có `pyrealsense2` | Trong ROS dùng driver `realsense2_camera`. Muốn đọc thẳng camera thì dùng Docker hoặc môi trường ảo |
| Đường dẫn có dấu cách | Lệnh vỡ | Luôn đặt trong dấu ngoặc kép. `sim.launch.py` đã xử lý riêng cho Gazebo |
| Windows, Docker | Container không đọc được camera USB và cổng `COM` | Camera: để cửa sổ `start.bat` mở. Cổng `COM`: `.\start.bat -NoDocker` |
| Docker | `127.0.0.1` là chính container | Gửi UDP cho chương trình trên cùng máy: `host.docker.internal:<cổng>` |
| `start.ps1` | PowerShell 5.1 đọc sai tiếng Việt nếu file không có BOM | Giữ UTF-8 **có BOM**. `start.bat` giữ CRLF và không dấu |
| File `.sh` | CRLF làm hỏng | `.gitattributes` đã ép LF, đừng bỏ |
| RealSense | Không mở được | Cổng và cáp USB 3, đóng RealSense Viewer |
| Kiểm thử ROS | Mô phỏng đang chạy lẫn vào bài kiểm thử | `test/conftest.py` đã tách `ROS_DOMAIN_ID` cho từng tiến trình |

---

## 19. Việc nên làm tiếp

Việc của đợt này nằm trong [KE_HOACH.md](KE_HOACH.md). Sau đó, theo thứ tự:

1. **Chạy với ROS 2 thật:** build, kiểm thử, Gazebo ([mục 4](#4-việc-đầu-tiên-trên-pc)). Phần này không cần thiết bị nào.
2. **Đo với camera thật** theo [kịch bản](KE_HOACH.md#buổi-thử-camera-thật), giữ file `.zip`. Sai quá mức thì xem lại vị trí lắp và mốc 0 trước khi nghi thuật toán.
3. **Thử đưa nhầm vật** với camera thật: thùng, tường, pallet khác cỡ. Tất cả phải bị từ chối.
4. **Chạy trên xe.** Dùng ứng dụng thì làm theo [từng bước này](KE_HOACH.md#thử-trên-xe-thật), bắt đầu ở 50 mm/s. Dùng ROS thì theo B1 đến B10 của [hướng dẫn triển khai](docs/HUONG_DAN_TRIEN_KHAI.md), bắt đầu ở 0,1 m/s. Tay luôn để ở nút dừng. Đạt là 19/20 lần, sai số cuối ≤ 2 cm và 1,5°. Muốn ngang mức Hikrobot công bố thì siết xuống 1 cm và 1°.
5. **Lidar thật,** nếu xe có. Tin góc trước; khoảng cách có thể lệch đều 1 đến 3 cm, phải so với thước.
6. Tùy chọn: CI chạy kiểm thử mỗi lần đẩy lên; lệnh `make_template box`; mặt nạ AI nếu cảnh thật vẫn bị nhầm.

---

## 20. Tài liệu

| File | Đọc khi |
|---|---|
| [KE_HOACH.md](KE_HOACH.md) | Đang làm tới đâu, buổi thử camera thật, phần dock theo thông số |
| [README.md](README.md) | Cài, dùng ứng dụng, nối robot, bảng độ chính xác |
| [knowledge/BAI_TOAN_POINT_CLOUD.md](knowledge/BAI_TOAN_POINT_CLOUD.md) | Sửa thuật toán: tám bài toán, công thức, chỗ dễ sai |
| [knowledge/XU_LY_LIDAR.md](knowledge/XU_LY_LIDAR.md) | Làm với lidar: sáu bài toán, độ chính xác từng loại |
| [knowledge/README.md](knowledge/README.md) | Tìm hình, xem nhật ký các lần sửa |
| [docs/HUONG_DAN_TRIEN_KHAI.md](docs/HUONG_DAN_TRIEN_KHAI.md) | Đưa lên robot thật: B1 đến B10, tiêu chí nghiệm thu, xử lý sự cố |
| [docs/huong-dan/index.html](docs/huong-dan/index.html) | Hướng dẫn ROS 2 và Gazebo cho người mới, mở bằng trình duyệt |
| [Bản thiết kế gốc](docs/superpowers/specs/2026-11-16-camera3d-docking-design.md), [kế hoạch gốc](docs/superpowers/plans/2026-11-16-camera3d-docking.md) | Lý do ban đầu, bài học từ các bài báo. Viết trước khi sửa lõi nên vài ngưỡng đã khác; tin mã nguồn |
| [references/README.md](references/README.md) | Sáu dự án đã tham khảo |
