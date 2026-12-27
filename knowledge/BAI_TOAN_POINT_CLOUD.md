# Từ ảnh độ sâu tới lệnh tốc độ: tám bài toán point cloud

Tài liệu này giải thích cách dự án đi từ ảnh của camera 3D tới tọa độ cho PID và dẫn đường. Mỗi bài toán có bốn phần: đầu vào và đầu ra, cách giải, chỗ dễ sai, và cách tự kiểm tra. Muốn dùng ngay mà chưa cần hiểu thuật toán thì đọc [README](../README.md).

Dữ liệu đến từ **lidar** thì đọc bài này trước, rồi đọc tiếp [sáu bài toán lidar](XU_LY_LIDAR.md) để biết phần nào phải làm khác.

![Tám bài toán nối nhau](bai-toan/01-ban-do-bai-toan.png)

| # | Bài toán | Vào | Ra | Mã nguồn (`core/`) |
|---|---|---|---|---|
| 1 | [Ảnh độ sâu thành point cloud](#1-ảnh-độ-sâu-thành-point-cloud) | Ảnh độ sâu, thông số ống kính | Điểm (X, Y, Z) theo mét | `depth.py` |
| 2 | [Đưa về hệ của robot](#2-đưa-về-hệ-của-robot) | Point cloud, vị trí camera trên xe | Điểm tính từ tâm xe | `calibration.py` |
| 3 | [Bỏ sàn, giảm số điểm](#3-bỏ-sàn-giảm-số-điểm) | ~100.000 điểm | ~2.000 điểm của các vật | `cloud.py`, `estimator.py` |
| 4 | [Tìm vật và tính vị trí](#4-tìm-vật-và-tính-vị-trí) | Điểm, mẫu của vật | (x, y, góc) của vật | `template.py`, `search.py`, `registration.py` |
| 5 | [Chặn nhận nhầm](#5-chặn-nhận-nhầm) | Vị trí vừa tính | Tin được hay không, vì sao | `estimator.py` |
| 6 | [Giữ vị trí theo thời gian](#6-giữ-vị-trí-theo-thời-gian) | Vị trí từng khung, odometry | Vị trí mượt, còn dùng được khi mất hình | `kalman.py`, `pipeline.py` |
| 7 | [Đổi ra tọa độ cần dùng](#7-đổi-ra-tọa-độ-cần-dùng) | Vị trí vật | Sai số cho PID, điểm đến cho dẫn đường | `control.py`, `pipeline.py`, `protocol.py` |
| 8 | [Điều khiển](#8-điều-khiển) | Sai số | Tốc độ tới `v`, tốc độ quay `w` | `pid.py`, `control.py` |

Thư mục mã nguồn: `ros2_ws/src/camera3d_docking/camera3d_docking/`. Mọi số đo trong bài lấy từ dữ liệu mô phỏng, chưa đo trên camera và robot thật.

---

## Dùng camera nào cũng được

Mọi camera độ sâu đều cho ra cùng một thứ: mỗi điểm ảnh một độ sâu Z. Vì vậy chỉ bài toán 1 phụ thuộc hãng camera, bảy bài còn lại dùng chung.

| Camera | Cài SDK | Đã kiểm tra tới đâu |
|---|---|---|
| Intel RealSense D400 | `pip install pyrealsense2` | Đọc file ghi bằng SDK thật của Intel, sai số ≤ 1,5 mm. Chưa cắm máy thật |
| Orbbec Gemini, Femto, Astra | `pip install pyorbbecsdk2` | SDK nạp được, báo đúng khi không có máy. Chưa cắm máy thật |
| Luxonis OAK-D | `pip install depthai` | SDK nạp được, báo đúng khi không có máy. Chưa cắm máy thật |
| Hãng khác, có driver ROS 2 | Driver của hãng | Trỏ `points_topic` vào topic PointCloud2 của driver |

```python
from camera3d_docking.cameras import open_camera

with open_camera("realsense") as camera:       # orbbec, oakd, synthetic (camera ảo), replay (file ghi)
    for frame in camera:
        points = frame.cloud()                 # (cao, rộng, 3), mét; NaN ở điểm không đo được
```

### Dùng camera chưa có sẵn

Viết một lớp con của `DepthCamera`: đổi độ sâu ra mét, và đưa thông số ống kính **của đúng ảnh độ sâu đó** vào `pixel_rays`.

```python
import time

import numpy as np

from camera3d_docking.cameras.base import DepthCamera
from camera3d_docking.core.depth import DepthFrame, pixel_rays


class MyCamera(DepthCamera):
    name = "camera của tôi"

    def __init__(self, sdk):
        self.sdk, self.seq = sdk, 0
        k = sdk.intrinsics()                   # thông số ống kính của ảnh độ sâu, không phải của ảnh màu
        self.rays = pixel_rays(k.width, k.height, k.fx, k.fy, k.cx, k.cy, k.distortion)

    def read(self, timeout=2.0):
        raw = self.sdk.wait_depth(timeout)     # uint16, milimét
        self.seq += 1
        return DepthFrame(raw.astype(np.float32) * 0.001, self.rays, time.monotonic(), self.seq)

    def close(self):
        self.sdk.stop()
```

Muốn gọi bằng tên như các hãng có sẵn thì thêm một dòng vào bảng `CAMERAS` trong [`cameras/__init__.py`](../ros2_ws/src/camera3d_docking/camera3d_docking/cameras/__init__.py).

---

## 1. Ảnh độ sâu thành point cloud

**Vào:** ảnh độ sâu, thông số ống kính `fx, fy, cx, cy`. **Ra:** điểm (X, Y, Z) trong hệ camera, mét.

Điểm ảnh ở cột `u`, hàng `v` có độ sâu `Z` là điểm:

```
X = Z · (u − cx) / fx          sang phải
Y = Z · (v − cy) / fy          xuống dưới
Z = Z                          tới trước
```

Hai tỷ số `(u − cx)/fx` và `(v − cy)/fy` không đổi giữa các khung hình, nên chương trình tính sẵn một bảng (`pixel_rays`) rồi mỗi khung chỉ nhân một lần. Camera có méo ống kính cũng chỉ khác ở bảng này.

![Ảnh độ sâu, point cloud trong hệ robot, và pallet nhận được](bai-toan/02-depth-toi-vat.png)

**Chỗ dễ sai**

- `Z` là khoảng cách đo dọc trục nhìn, không phải độ dài tia tới điểm. Lấy nhầm thì mặt phẳng bị cong.
- Đơn vị: RealSense thường 1 đơn vị = 1 mm, nhưng D405 là 0,1 mm. Phải đọc hệ số từ SDK.
- Ảnh độ sâu đã căn theo ảnh màu thì phải dùng thông số của ảnh màu.
- Đừng bật bộ lọc thời gian (temporal filter) khi xe chạy: nó trộn hình cũ vào hình mới nên vị trí bị trễ.

**Tự kiểm tra:** cho camera nhìn vuông góc một bức tường cách 1 m rồi lưu cloud (`live --save-pcd`). Mọi điểm phải nằm trên một mặt phẳng, cách 1 m.

---

## 2. Đưa về hệ của robot

**Vào:** điểm trong hệ camera. **Ra:** điểm trong `base_link`: gốc ở giữa trục hai bánh trên mặt sàn, x tới trước, y sang trái, z lên trên.

Có sáu ẩn số, chia làm hai nhóm độc lập:

| Ẩn số | Lấy từ đâu |
|---|---|
| Độ cao, chúc xuống, nghiêng sang bên | **Mặt sàn** camera nhìn thấy: khớp một mặt phẳng là ra cả ba |
| x, y, xoay ngang | Một vật đã biết chỗ đứng: đo bằng thước tới hai góc trước của pallet |

```bash
python -m camera3d_docking.tools.calibrate_camera --camera realsense --corners 1.500 0.400 1.500 -0.400 -o mount.json
```

Bốn số sau `--corners` là x, y của góc trước bên trái rồi góc trước bên phải. Trong ứng dụng, nút **Đặt chỗ này làm mốc 0** làm cùng việc này mà không cần thước dài.

**Chỗ dễ sai**

- **Xoay ngang là quan trọng nhất** và mặt sàn không cho biết: lệch 1° thì sai ngang 2,6 cm khi đứng cách vật 1,5 m.
- Xoay camera đi một chút (va chạm, siết lại ốc) là phải làm lại.
- Có hai cách viết hệ trục cho cùng một camera: hệ quang học (z tới trước, y xuống) và hệ thân máy (x tới trước, z lên). Trộn lẫn thì cloud nằm ngang 90°.

**Tự kiểm tra:** sàn phải nằm ở z = 0 ở mọi khoảng cách. Đặt vật thẳng trước xe thì lệch ngang và góc phải về 0.

---

## 3. Bỏ sàn, giảm số điểm

**Vào:** khoảng 100.000 điểm. **Ra:** khoảng 2.000 điểm thuộc các vật đứng trên sàn.

1. **Cân bằng sàn.** Tìm mặt phẳng sàn bằng RANSAC (bốc ngẫu nhiên ba điểm, dựng mặt phẳng, đếm xem bao nhiêu điểm nằm trên đó, giữ mặt phẳng nhiều phiếu nhất). Xoay cloud cho sàn nằm ngang, bù được xe lắc và lốp xẹp.
2. **Cắt vùng quan tâm:** trước xe 0,25 đến 3,5 m, hai bên 1,5 m, cao hơn sàn 3 cm.
3. **Voxel:** chia không gian thành ô 2 cm, mỗi ô giữ một điểm trung bình. Vừa giảm số điểm vừa giảm nhiễu. Vật dưới 40 cm thì ô nhỏ hơn, tới 0,8 cm, nếu không vật chỉ còn vài chục điểm.

**Chỗ dễ sai**

- Không cân bằng sàn thì xe chúi đầu 1° làm sàn ở cách 2 m nhô lên 3,5 cm và thành "vật".
- Cắt sàn thấp quá thì còn sàn, cao quá thì mất chân pallet. Mức 3 cm hợp với pallet cao 14,4 cm; vật thấp thì mức này tự giảm theo cỡ vật.
- Khi càng đã vào pallet, camera chỉ còn thấy ván đáy. Đừng tính lại sàn lúc đó, nếu không ván bị coi là sàn.

**Tự kiểm tra:** trạng thái `NO_FLOOR`, hoặc độ nghiêng báo về trên 2° khi xe đứng yên, là vị trí camera khai sai.

---

## 4. Tìm vật và tính vị trí

**Vào:** ~2.000 điểm và mẫu của vật. **Ra:** (x, y, góc) của tâm mặt trước vật.

**Mẫu của vật** là các điểm trên bề mặt mà camera có thể thấy, dựng từ kích thước khai báo, file CAD, hoặc từ chính camera. Vì đã biết hình dạng vật nên không cần huấn luyện AI: bài toán chỉ còn là "mẫu này đặt ở đâu thì khớp nhất".

Giải bằng hai bước, thô rồi tinh:

**a) Tìm thô bằng tương quan.** Nhìn từ trên xuống, chia cloud thành lưới ô 3 cm và ba dải độ cao. Đặt thử mẫu ở **mọi** ô, **mọi** góc từ −45° đến +45°, chấm điểm xem mẫu trùng với cloud bao nhiêu. Phép này là tích chập nên tính bằng FFT, hết khoảng 0,2 giây cho toàn bộ. Có trừ điểm ở **chỗ phải trống**: hốc càng mà đầy điểm thì đó không phải pallet.

**b) Khớp tinh bằng ICP điểm tới mặt phẳng.** Từ vài chỗ tốt nhất ở bước a, lặp lại: tìm điểm gần nhất trên mẫu cho mỗi điểm đo, rồi xê dịch mẫu cho tổng khoảng cách nhỏ nhất. Chỉ cho xê dịch x, y, z và góc xoay, vì vật đứng trên sàn. Sai số còn vài milimét.

Khung sau chỉ cần bước b, bắt đầu từ vị trí của khung trước, nên nhanh hơn nhiều: khoảng 20 đến 45 ms mỗi khung trên laptop i5-11400H.

**Vật mặt phẳng** (thùng, tủ) nhìn thẳng có một khó khăn riêng: xê dịch mẫu sang ngang thì mặt phẳng vẫn khớp, ICP không biết đâu là giữa. Chương trình tìm **hai mép trái và phải** của mặt trước rồi đặt mẫu vào chính giữa. Camera stereo làm mép vật dày thêm vài điểm ảnh, nhưng dày đều hai bên nên lấy điểm giữa thì triệt tiêu được.

**Chỗ dễ sai**

- ICP chỉ tìm được chỗ khớp **gần nhất**, bắt đầu cách xa là sai. Vì vậy phải có bước a.
- Vật tròn (thùng phuy) xoay kiểu gì cũng như nhau: không có góc để đo. Chương trình trả `DEGENERATE` thay vì bịa số.
- Đếm điểm mà không cân bằng thì mặt trên của pallet (rất nhiều điểm) lấn át mặt trước, kéo kết quả về phía xe 4 đến 5 cm.

**Tự kiểm tra:** `python -m camera3d_docking.tools.benchmark` so vị trí tính được với vị trí thật ở 40 tư thế.

---

## 5. Chặn nhận nhầm

**Vào:** vị trí khớp nhất. **Ra:** tin được hay không, và lý do.

Luôn có một chỗ "khớp nhất", kể cả khi trước mặt không có vật cần tìm. Nguyên tắc của dự án: **thà báo không chắc chắn còn hơn đưa ra số sai**. Mỗi vị trí phải qua hết các câu hỏi sau:

| Câu hỏi | Chặn được |
|---|---|
| Phần đáng lẽ thấy được của vật có thật sự thấy không? | Khớp vào vài mẩu rời rạc |
| Điểm đo được quanh đó có nằm trên bề mặt mẫu không? | Vật khác hình dạng |
| Chỗ phải trống có trống không? | Thùng đặc cùng cỡ pallet, hốc càng bị chắn |
| Mặt trước có thật không? | Nhận hàng khối phía sau thành mặt trước |
| Mặt trước có rộng hoặc cao hơn khai báo không? | Khai sai kích thước, vật khác áp sát |
| Vật có đứng trên sàn không? | Kệ kho giả làm pallet lơ lửng 2 cm |
| Xê dịch mẫu thì độ khớp có kém đi rõ không? | Tường phẳng, vật tròn |
| Có vật nào **gần hơn** giải thích được cả các điểm này không? | Nhận hai chân sau xe đẩy thành hai chân trước |
| Ngay trước mép trước có còn trong hình không? | Camera ở ngay trên pallet: chỗ mặt trên bị khung hình cắt ngang trông y như mép trước |
| Dời vật đi một hàng chân thì có gì phản đối không? | Bật lên lúc xe đang nằm sẵn trong lòng xe đẩy, kệ, pallet ([cách hỏi](XU_LY_LIDAR.md#5-hỏi-từng-tia)) |
| Có chỗ thứ hai khớp ngang ngửa không? | Hai vật giống nhau đứng cạnh nhau |

![Nhận nhầm hàng khối sau của pallet khi camera đã qua mặt trước](bai-toan/05-nhan-nham-hang-khoi-sau.png)

Hình trên là một lỗi nguy hiểm: càng xe đã vào hốc, camera vượt qua mặt trước pallet và chỉ còn thấy hàng khối thứ hai. Hàng này giống hệt hàng đầu nên mọi chỉ số vẫn đẹp, nhưng vị trí sai đúng 0,53 m và xe sẽ đi quá đích. Cách chặn: khi mặt trước đã ra khỏi khung hình thì không tìm lại nữa, giữ vị trí cũ và đi tiếp bằng odometry.

**Phần nằm ngoài khung hình thì không tính là thiếu.** Xe đẩy cao 1,6 m đứng cách 1 m thì camera không thể thấy đỉnh. Nếu tính là thiếu, chỗ khớp đúng bị loại còn chỗ khớp nhầm lại được nhận. Chương trình biết giới hạn khung hình nên chỉ đòi thấy phần thấy được, và chỉ nới như vậy khi mặt trước còn trong hình.

**Tự kiểm tra:** thử với thứ **không phải** vật cần tìm. `benchmark --scene solid` thay pallet bằng thùng đặc cùng cỡ: phải bị từ chối 40/40.

---

## 6. Giữ vị trí theo thời gian

**Vào:** vị trí ở từng khung hình, odometry của xe. **Ra:** vị trí mượt, có cả khi camera tạm mất dấu.

Vật đứng yên, xe mới di chuyển. Vì vậy chương trình giữ vị trí vật trong hệ **cố định** (`odom`) chứ không giữ trong hệ của xe. Bộ lọc Kalman trung bình các phép đo, phép đo nào nhảy quá xa thì bỏ. Mất hình thì vị trí trong `odom` vẫn đúng, chỉ cần odometry biết xe đã đi bao xa.

**Chỗ dễ sai**

- Ảnh chụp xong tới lúc có kết quả mất khoảng 0,1 giây, xe đã đi thêm 2 cm. Phải ghép ảnh với odometry **lúc chụp**, không phải lúc nhận kết quả.
- Đoạn cuối gần như chắc chắn mất hình: camera cách mặt trước dưới 0,3 đến 0,5 m là không thấy đủ. Không có odometry thì phải dừng ở đó.
- Odometry trôi khoảng 1° mỗi mét. Đoạn mù càng ngắn càng tốt.

**Tự kiểm tra:** che camera một giây khi xe đang chạy. Vị trí phải đứng yên trong `odom`, không nhảy.

---

## 7. Đổi ra tọa độ cần dùng

**Vào:** vị trí vật (x, y, ψ) trong `base_link`. **Ra:** ba sai số cho PID, điểm đến cho dẫn đường.

![Các tọa độ: vật, chỗ dừng, điểm chuẩn bị và ba sai số](bai-toan/03-toa-do.png)

Gọi (x, y, ψ) là chỗ xe phải dừng, nhìn từ xe:

```
remaining =  cos ψ · x + sin ψ · y       quãng còn lại dọc đường vào
lateral   =  sin ψ · x − cos ψ · y       xe lệch sang trái đường vào (dương)
heading   = −ψ                           xe quay sang trái so với đường vào (dương)
```

Khi dẫn đường từ xa, đừng cho xe chạy thẳng tới vật. Cho nó tới **điểm chuẩn bị** (`staging`) thẳng trước vật 1,6 m rồi mới chuyển sang PID. Điểm này tính trong `odom` hoặc `map` nên đưa thẳng được cho Nav2.

```python
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.pipeline import DockingPipeline
from camera3d_docking.core.template import Template, resolve_template

pipe = DockingPipeline(Template.load(resolve_template("euro_pallet.npz")), Mount.load("mount.json"),
                       goal=(-0.35, 0.0, 0.0), staging=1.6)
pipe.update(frame, odom=(x, y, yaw))           # odom: lúc chụp frame; không có thì bỏ trống
fix = pipe.coordinates(odom=(x, y, yaw))       # odom: bây giờ
if fix is None:
    stop()                                     # chưa có tọa độ tin được
else:
    remaining, lateral, heading = fix.error    # cho PID
    goal_for_nav2 = fix.staging_fixed          # (x, y, góc) trong odom
```

`goal` là chỗ xe dừng tính trong hệ của **vật**: `(-0.35, 0, 0)` là dừng cách mặt trước 35 cm. Xe nâng đưa càng vào 0,5 m thì đặt `(+0.5, 0, 0)`.

Gửi sang máy khác bằng `live`:

| Đường truyền | Lệnh | Nội dung |
|---|---|---|
| UDP | `live --udp 192.168.1.50:5005` | JSON, mét và radian |
| Cổng nối tiếp | `live --serial-out COM5` | `$DOCK,seq,ok,remaining_mm,lateral_mm,heading_mrad,v_mm_s,w_mrad_s*CS` |
| Nhận odometry | `live --odom-udp 5006` hoặc cổng nối tiếp | `{"x": m, "y": m, "yaw": rad}` hoặc `$ODOM,x_mm,y_mm,yaw_mrad*CS` |

Chương trình mẫu cho ESP32, nhận `$DOCK`, chạy PID, gửi lại `$ODOM`: [esp32_docking.ino](bai-toan/esp32_docking/esp32_docking.ino). Chương trình biên dịch được và chạy khớp trong mô phỏng, chưa nạp vào mạch thật.

**Chỗ dễ sai:** nhầm dấu. Trước khi cho xe chạy, đẩy xe sang trái bằng tay và xem `lateral` có dương lên không.

---

## 8. Điều khiển

**Vào:** remaining, lateral, heading. **Ra:** tốc độ tới `v`, tốc độ quay `w`.

Xe hai bánh vi sai không đi ngang được. Muốn sửa lệch ngang phải **quay đi rồi quay lại**, nên cần PID hai tầng:

```
góc cần lái = −4.0 · lateral              cắt ở ±30°
w           =  2.0 · (góc cần lái − heading)
v           =  0.6 · remaining            từ 0,02 đến 0,2 m/s, chậm lại khi xe chưa thẳng
bánh trái, bánh phải = v ∓ w · (khoảng cách hai bánh) / 2
```

Đưa thẳng `lateral` vào `w` (một tầng) thì xe dao động, vì từ tốc độ quay tới lệch ngang phải qua hai lần tích phân.

![So sánh đường đi của PID và luật Park–Kuipers](bai-toan/04-pid-so-voi-luat-cu.png)

Mã nguồn có sẵn hai luật. Bảng đo trong mô phỏng: pallet chở hàng kẹp giữa hai chồng hàng, 10 lần xuất phát ngẫu nhiên, lệch tới 28 cm và 20°:

| | PID hai tầng (`controller: pid`) | Park–Kuipers (`controller: smooth`, giống Nav2) |
|---|---|---|
| Vào đúng chỗ | 10/10 | 10/10 |
| Lệch khi còn cách đích 0,5 m | ≤ 1,8 mm, ≤ 0,31° | ≤ 40 mm, ≤ 14° |
| Lệch lúc dừng: ngang, góc | ≤ 0,6 mm, ≤ 0,23° | ≤ 0,5 mm, ≤ 0,17° |
| Theo hướng đi, dừng hụt (mặc định dừng khi còn 1 cm) | 7 đến 16 mm | 7 đến 16 mm |
| Thời gian | khoảng 14 giây | khoảng 12 giây |

Cả hai đều dừng đúng chỗ. Nhưng **xe nâng phải thẳng trước khi càng vào hốc**, nên dùng PID. Park–Kuipers hợp với trạm sạc, nơi chỉ cần đúng ở điểm cuối.

**Chỗ dễ sai**

- Xuất phát cách chỗ dừng ít nhất **1,4 m**. Gần hơn thì chưa kịp thẳng: ở 1,2 m góc còn lệch tới 4°.
- Giữ `kp_yaw ≥ 2,5 · v_max · kp_lat`. Tăng tốc độ mà không tăng `kp_yaw` thì xe lắc.
- Để hệ số tích phân bằng 0: quãng đường ngắn, tích phân chỉ làm xe đi quá.
- Mất tọa độ thì dừng. Đừng giữ lệnh cũ.

**Tự kiểm tra trước khi có xe:** `python -m camera3d_docking.tools.sim_docking --runs 10 --scene row_load` chạy cả vòng kín, có trễ camera, trễ động cơ và odometry trôi.

---

## Trước và sau

Phiên bản đầu của thuật toán chạy tốt khi pallet đứng một mình, nhưng nhầm khi có vật xung quanh. Mỗi cảnh 40 tư thế:

| Cảnh | Bản đầu: nhận, trong đó sai | Hiện tại: nhận, trong đó sai |
|---|---|---|
| Đứng một mình | 40, sai 0 | 40, sai 0 |
| Tường cách mặt sau 5 cm | 25, sai 8 | 40, sai 0 |
| Thùng hàng xếp ở trên | 9, sai 9 | 40, sai 0 |
| Chồng hàng hai bên cách 5 cm, tường phía sau | 0 | 40, sai 0 |
| Như trên, thêm hàng xếp trên pallet | 1, sai 1 | 40, sai 0 |
| Thay pallet bằng thùng đặc cùng cỡ | 36, sai 36 | 0 |
| Thay trạm sạc chữ V bằng thùng đặc cùng cỡ | 23, sai 23 | 0 |

"Sai" là lệch quá 2 cm hoặc 2°, hoặc nhận một thứ không phải vật cần tìm.

Nguyên nhân tìm được và cách sửa:

| Hiện tượng | Nguyên nhân | Cách sửa |
|---|---|---|
| Vị trí lệch về phía xe 4 đến 5 cm | Mặt trên pallet nhiều điểm hơn mặt trước nên quyết định kết quả tìm thô | Chấm điểm theo từng dải độ cao rồi lấy trung bình |
| Trượt ngang 14 đến 64 cm sang vật bên cạnh | ICP kéo cả điểm của vật bên cạnh vào | Cắt hẹp hai bên, bỏ các điểm khớp vào mặt quay lưng về camera |
| Mẫu bị nâng lên 5 đến 7 cm khi có hàng | Hàng che mặt trên, không còn gì giữ độ cao | Giữ mẫu đứng trên sàn |
| Thùng đặc được nhận là pallet | Không hỏi hốc càng có trống không | Kiểm tra chỗ phải trống |
| Đi quá đích 0,53 m | Hàng khối sau giống hàng khối trước | Mặt trước ra khỏi hình thì không tìm lại |
| Xe đẩy đứng gần bị báo xa hơn thật 85 cm | Mặt bàn ngoài khung hình bị tính là thiếu, hai chân sau được nhận thành chân trước | Không đòi thấy phần ngoài hình; từ chối nếu có vật gần hơn giải thích được |
| Bật lên lúc xe nằm trong lòng xe đẩy thì báo xe đẩy còn ở phía trước 85 cm | Chân trước đã ở sau lưng camera, hai chân sau khớp vào mẫu rất đẹp | Dời thử vật đi một hàng chân: không điểm nào, tia nào phản đối thì từ chối. Thử 180 lần: trước sai 59, nay 0 |
| Pallet ở ngay dưới camera bị báo xa hơn thật 25 đến 45 cm | Mép dưới khung hình cắt ngang mặt trên pallet, chỗ bị cắt trông y như mép trước | Ngay trước mép trước phải còn trong hình, không thì từ chối |
| Lệnh `live` và node ROS 2 từ chối gần hết các thùng 15 đến 30 cm, còn tủ cao 120 cm thì nhận là thùng cao 40 cm | Dùng nguyên ô lưới, ngưỡng của pallet và chỉ lấy một phần tư số điểm. Ứng dụng không bị vì đã chọn theo cỡ vật | Lõi tự chọn theo cỡ vật khi không được truyền tham số |
| Pallet chở hàng kẹp giữa hai chồng hàng: 7 trong 160 chỗ đứng, lệnh `live` và node ROS 2 gần như không khung nào nhận ra | Chỉ lấy một phần tư số điểm nên chồng hàng kề bên được điểm cao hơn pallet thật, chiếm hết các chỗ được xét | Lấy hết điểm của camera, như ứng dụng |
| Đang bám thùng ở sát thì nhảy sang thùng y hệt ở phía sau | Hai mép thùng đang bám đã ra khỏi hình nên chỗ đúng bị loại vì chưa đủ để tính lệch ngang | Vật đang bám còn khớp thì giữ, đợi khung sau, không tìm lại |

---

## Giới hạn đã biết

- Góc đo trong ±45°, khoảng cách 0,5 đến 3 m.
- Vật tròn không có góc. Hai vật giống nhau áp sát thì không tách được.
- Hai vật giống hệt đứng trước sau, vật gần đã lọt xuống dưới khung hình ngay từ lần nhìn đầu: chương trình báo vật phía sau, vì vật gần không còn đủ mặt trước để tính. Bắt đầu đo khi vật cần tìm còn nằm trọn trong hình thì không bị; vào gần rồi mới lọt khỏi hình thì chương trình vẫn bám đúng vật cũ.
- Mảnh gỗ rộng 5 đến 10 cm nằm trong hốc càng không bị phát hiện, vì mép vật nhòe của camera stereo trông giống như vậy.
- Hình bị nhòe mép từ 3 điểm ảnh trở lên thì nhiều pallet trống bị từ chối. Đây là lựa chọn: từ chối nhầm còn hơn nhận nhầm.
- Pallet chở hàng cần camera **thấp**, từ 0,3 m trở xuống. Camera cao 0,5 m thì 5/12 lần bị từ chối, cao 0,8 m thì 12/12, vì hàng che mất hốc càng.
- Không tránh vật cản. Phải có cảm biến an toàn riêng.

## Làm trên robot thật theo thứ tự nào

1. Ghi vài giây dữ liệu ở 1, 1,5, 2, 2,5 m: `live --camera realsense --record ghi.npz`. Có file này thì chạy lại, chỉnh lại lúc nào cũng được.
2. Hiệu chuẩn vị trí camera (bài toán 2).
3. So vị trí với thước ở 6 đến 10 chỗ. Sai quá 1,5 cm thì xem lại bước 2 trước khi nghi thuật toán.
4. Thử với thứ không phải vật cần tìm: thùng, tường, pallet khác cỡ. Tất cả phải bị từ chối.
5. Cho xe chạy không tải, tốc độ 0,1 m/s, tay để ở nút dừng.
6. Chạy 20 lần liên tiếp, ghi lại sai số từng lần rồi mới tăng tốc độ.

Bản chi tiết có tiêu chí nghiệm thu: [HUONG_DAN_TRIEN_KHAI.md](../docs/HUONG_DAN_TRIEN_KHAI.md).
