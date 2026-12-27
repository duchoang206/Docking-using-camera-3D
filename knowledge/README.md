# Knowledge: hình ảnh và kiến thức của dự án

Thư mục này lưu mọi hình đã tạo khi làm dự án, kèm điều rút ra từ từng hình. Muốn cài và dùng ứng dụng thì đọc [README chính](../README.md).

| Bạn muốn | Xem |
|---|---|
| Hiểu cách đi từ ảnh độ sâu tới lệnh tốc độ | [Tám bài toán point cloud](BAI_TOAN_POINT_CLOUD.md) |
| Hiểu phần khác đi khi dữ liệu đến từ lidar | [Sáu bài toán lidar](XU_LY_LIDAR.md) |
| Hiểu nhanh qua hình | [Hình giải thích thuật toán](#hình-giải-thích-thuật-toán), [hình về lidar](#hình-về-lidar) |
| Xem ứng dụng trông thế nào | [Giao diện ứng dụng](#giao-diện-ứng-dụng), [khi dùng lidar](#giao-diện-khi-dùng-lidar) |
| Chương trình mẫu cho ESP32 | [esp32_docking.ino](bai-toan/esp32_docking/esp32_docking.ino) |
| Hướng dẫn ROS 2 và Gazebo có hình | [docs/huong-dan/index.html](../docs/huong-dan/index.html) (tải về, mở bằng trình duyệt) |

---

## Hình giải thích thuật toán

Vẽ lại từ mã nguồn: `python knowledge/bai-toan/figs.py`.

### Bản đồ tám bài toán

![Bản đồ tám bài toán](bai-toan/01-ban-do-bai-toan.png)

Chỉ bước đầu phụ thuộc hãng camera. Từ bước 2 trở đi mọi loại camera dùng chung một chương trình, nên đổi camera không phải làm lại thuật toán.

### Từ ảnh độ sâu tới vị trí vật

![Ảnh độ sâu, point cloud, pallet nhận được](bai-toan/02-depth-toi-vat.png)

Trái: ảnh độ sâu, càng đậm càng xa. Giữa: cùng ảnh đó đổi ra điểm 3D trong hệ của robot, màu xám là sàn. Phải: các điểm đo được (xanh) và mẫu pallet đã khớp (cam), nhìn từ trên xuống. Camera chỉ thấy mặt trước, nhưng ba chân pallet đủ để biết cả góc lẫn vị trí ngang.

### Các tọa độ và ba sai số

![Các tọa độ](bai-toan/03-toa-do.png)

PID cần ba số: còn bao xa, lệch ngang bao nhiêu, quay lệch bao nhiêu. Dẫn đường cần một điểm đến: điểm chuẩn bị đứng thẳng trước vật, không phải chính vật.

### PID hai tầng so với Park–Kuipers

![PID và Park–Kuipers](bai-toan/04-pid-so-voi-luat-cu.png)

Cả hai đều tới đích chính xác. PID thẳng hàng từ khi còn cách đích 0,5 m, còn Park–Kuipers vẫn đang quay. Xe nâng phải thẳng trước khi càng vào hốc, nên dùng PID.

### Nhận nhầm hàng khối phía sau

![Nhận nhầm hàng khối sau](bai-toan/05-nhan-nham-hang-khoi-sau.png)

Càng đã vào hốc thì camera vượt qua mặt trước pallet, chỉ còn thấy hàng khối thứ hai giống hệt hàng đầu. Tìm lại lúc này thì sai đúng 0,53 m mà mọi chỉ số vẫn đẹp. Bài học: **điểm khớp cao chưa có nghĩa là đúng**, phải hỏi thêm mặt trước có còn trong hình không.

---

## Hình về lidar

Vẽ lại từ mã nguồn: `python knowledge/lidar/figs.py`, khoảng 10 phút vì hai hình phải đo lại hàng nghìn vòng quét. Giải thích đầy đủ: [Sáu bài toán lidar](XU_LY_LIDAR.md).

### Bản đồ sáu bài toán

![Sáu bước xử lý dữ liệu lidar](lidar/01-ban-do.png)

Lidar cho sẵn (x, y, z) nên bỏ được bước đổi ảnh độ sâu ra điểm. Đổi lại có sáu việc mới, hầu hết vì điểm thưa và vì quét hết một vòng mất thời gian.

### Bốn loại lidar nhìn cùng một pallet

![Bốn loại lidar nhìn cùng một pallet](lidar/02-bon-loai-lidar.png)

Lidar quay để lại các hàng điểm cố định, gộp bao nhiêu vòng cũng không lấp được khoảng trống giữa hai hàng. Livox quét mỗi vòng một chỗ khác nên càng gộp càng kín. Lidar 2D chỉ có một hàng.

### Khử méo

![Vòng quét để nguyên và đã khử méo](lidar/03-khu-meo.png)

Xe vừa chạy vừa xoay thì điểm đầu và điểm cuối vòng quét được đo từ hai chỗ khác nhau. Để nguyên thì tường bị nghiêng, vật lệch sang bên vài cm.

### Gộp vòng quét

![Gộp vòng quét](lidar/04-gop-vong-quet.png)

Mỗi điểm lidar sai 1 đến 3 cm dù vật ở gần hay xa. Lấy trung bình dọc theo tia thì mặt trước vật hết nhòe, góc chính xác lên nhiều lần. Từ 10 vòng trở đi thì lợi thêm ít.

### Hỏi từng tia

![Tia lọt qua hốc pallet, và tia dừng ở khối đặc](lidar/05-hoi-tung-tia.png)

Không có điểm trong hốc càng chưa có nghĩa là hốc trống, có thể chỉ là không tia nào đi vào. Phải thấy tia lọt qua mới tin.

### Chân trước hay chân sau

![Xe đẩy ở sát lidar: hai chỗ đều khớp với những gì lidar thấy](lidar/09-mot-hang-chan.png)

Vật ở sát thì chỉ còn đo được hai chân sau, trông y như hai chân trước của một xe đẩy ở xa hơn 85 cm. Dời thử vật đi một hàng chân mà không tia nào phản đối thì phải từ chối.

### Lidar 2D quét ở độ cao nào

![Lidar 2D gắn ở ba độ cao](lidar/06-lat-cat-2d.png)

Gắn cao thêm 7 cm là thấy một vật khác hẳn, cao hơn nữa thì không thấy gì.

### Độ chính xác theo khoảng cách

![Độ chính xác theo khoảng cách](lidar/07-do-chinh-xac.png)

Pallet đứng một mình, xe đứng yên quét 10 vòng, mỗi chỗ thử 60 lần. Hai hình bên phải là mức mà 95% số lần không vượt quá.

Lidar 16 tia chỉ hợp với quãng 1 đến 2 m: gần hơn thì tia lướt qua phía trên hốc càng, xa hơn thì mặt trước pallet chỉ còn một hàng điểm. Lidar 2D đều nhất, vì mọi tia đều trúng khối gỗ. Livox đứng xa hơn 2 m thì góc kém đi rõ, có lần sai 1,6°.

### Cách gắn

![Cách gắn từng loại lidar](lidar/08-gan-lidar.png)

Livox gắn ngang thì gần như chỉ nhìn lên, nên phải chúc xuống 20°. Lidar 2D phải gắn thấp mới quét trúng khối gỗ của pallet.

---

## Sơ đồ sử dụng ứng dụng

Vẽ lại: `python knowledge/ung-dung/figs.py`.

![Các phần nối với nhau](ung-dung/cach-noi.png)

Docker trên Windows không đọc được camera USB, nên cần một cửa sổ nhỏ đọc camera rồi chuyển hình vào. Trên Ubuntu thì Docker đọc thẳng. Lidar thì mỗi hãng một cách đọc, nên luôn đi qua chương trình `lidar_bridge`.

![Đặt camera](ung-dung/dat-camera.png)

Camera phải thấy sàn: sàn cho biết độ cao và độ nghiêng của camera mà không cần đo. Pallet chở hàng cần camera thấp, vì camera cao sẽ bị hàng che mất hốc càng.

<img src="ung-dung/quy-uoc-dau.png" alt="Quy ước dấu" width="560">

Góc và lệch ngang dễ nhầm dấu nhất khi nối với bộ điều khiển. Đẩy xe bằng tay và nhìn số trước khi cho xe chạy.

![Sáu loại vật khai báo được](ung-dung/cac-loai-vat.png)

Phần màu cam là mặt trước, mặt quay về camera. Đây là phần quyết định độ chính xác, nên đo kỹ kích thước mặt này.

---

## Giao diện ứng dụng

Chụp khi chạy thẳng trên Windows với camera ảo. Bấm vào hình để xem lớn.

<a href="ung-dung/do-kiem.png"><img src="ung-dung/do-kiem.png" alt="Trang Đo kiểm: so số đo của camera với thước" width="560"></a>

Trang Đo kiểm: nhập số đo bằng thước, ứng dụng đo 100 khung hình rồi báo sai bao nhiêu. Góc 0,5° và 1° bị báo thiếu khoảng 0,1°, vì điểm được gom theo ô 2 cm trước khi khớp.

<a href="ung-dung/cho-xe-vao.gif"><img src="ung-dung/cho-xe-vao.gif" alt="Xe ảo tự vào pallet" width="560"></a>

Cho xe vào vật: bấm một nút, hoặc robot gọi mã vật. Hình nhìn từ trên vẽ đúng cỡ xe đã khai. Tới gần thì camera không còn thấy mặt trước pallet, xe đi nốt đoạn cuối theo số đo của bánh xe. [Một khung hình phóng to](ung-dung/xe-dang-vao.png).

<a href="ung-dung/ba-cach-vao.png"><img src="ung-dung/ba-cach-vao.png" alt="Ba cách xe vào vật: xỏ càng, chui gầm, dừng trước mặt" width="760"></a>

Ba cách vào. Chỗ dừng, độ cao càng, khe hở đều tính ra từ số đo của xe và của vật. Phần tô đậm trên vật là những khối nằm ngang tầm với càng hoặc thân xe, tức là những chỗ có thể đụng.

<a href="ung-dung/khai-xe.png"><img src="ung-dung/khai-xe.png" alt="Khai số đo xe" width="560"></a>

Khai số đo xe một lần. Dấu cộng là tâm xe, chấm tròn là camera. Xe nâng có bánh tải nằm dưới càng thì tâm xe ở phía trước lưng càng, số đầu tiên là số âm.

<!-- GIAO_DIEN -->
| | | |
|---|---|---|
| <a href="giao-dien/0-chua-co-camera.webp"><img src="giao-dien/0-chua-co-camera.webp" alt="Chưa cắm camera: nói rõ thiếu gì và có nút chạy thử bằng camera ảo" width="270"></a><br>Chưa cắm camera: nói rõ thiếu gì và có nút chạy thử bằng camera ảo | <a href="giao-dien/1-do-pallet.webp"><img src="giao-dien/1-do-pallet.webp" alt="Đang đo pallet: lệch 8°, phải xoay xe sang trái" width="270"></a><br>Đang đo pallet: lệch 8°, phải xoay xe sang trái | <a href="giao-dien/1b-do-pallet-phai.webp"><img src="giao-dien/1b-do-pallet-phai.webp" alt="Lệch −15°: phải xoay xe sang phải" width="270"></a><br>Lệch −15°: phải xoay xe sang phải |
| <a href="giao-dien/2-khai-bao-box.webp"><img src="giao-dien/2-khai-bao-box.webp" alt="Khai báo thùng, tủ" width="270"></a><br>Khai báo thùng, tủ | <a href="giao-dien/3-do-box.webp"><img src="giao-dien/3-do-box.webp" alt="Đo thùng" width="270"></a><br>Đo thùng | <a href="giao-dien/2-khai-bao-legs.webp"><img src="giao-dien/2-khai-bao-legs.webp" alt="Khai báo bàn, xe đẩy bốn chân" width="270"></a><br>Khai báo bàn, xe đẩy bốn chân |
| <a href="giao-dien/3-do-legs.webp"><img src="giao-dien/3-do-legs.webp" alt="Đo xe đẩy: chỉ thấy bốn chân vẫn ra góc" width="270"></a><br>Đo xe đẩy: chỉ thấy bốn chân vẫn ra góc | <a href="giao-dien/2-khai-bao-rack.webp"><img src="giao-dien/2-khai-bao-rack.webp" alt="Khai báo kệ kho" width="270"></a><br>Khai báo kệ kho | <a href="giao-dien/3-do-rack.webp"><img src="giao-dien/3-do-rack.webp" alt="Đo kệ kho cách 2,1 m" width="270"></a><br>Đo kệ kho cách 2,1 m |
| <a href="giao-dien/2-khai-bao-vdock.webp"><img src="giao-dien/2-khai-bao-vdock.webp" alt="Khai báo trạm sạc rãnh chữ V" width="270"></a><br>Khai báo trạm sạc rãnh chữ V | <a href="giao-dien/3-do-vdock.webp"><img src="giao-dien/3-do-vdock.webp" alt="Đo trạm sạc" width="270"></a><br>Đo trạm sạc | <a href="giao-dien/2-khai-bao-blocks.webp"><img src="giao-dien/2-khai-bao-blocks.webp" alt="Tự ghép vật lạ từ các khối hộp" width="270"></a><br>Tự ghép vật lạ từ các khối hộp |
| <a href="giao-dien/3-do-blocks.webp"><img src="giao-dien/3-do-blocks.webp" alt="Đo vật tự ghép" width="270"></a><br>Đo vật tự ghép | <a href="giao-dien/2-khai-bao-mesh.webp"><img src="giao-dien/2-khai-bao-mesh.webp" alt="Nạp file CAD: ứng dụng rải điểm lên bề mặt để làm mẫu" width="270"></a><br>Nạp file CAD: ứng dụng rải điểm lên bề mặt để làm mẫu | <a href="giao-dien/3-do-mesh.webp"><img src="giao-dien/3-do-mesh.webp" alt="Đo vật từ file CAD" width="270"></a><br>Đo vật từ file CAD |
| <a href="giao-dien/4-quet.webp"><img src="giao-dien/4-quet.webp" alt="Quét vật: vạch cam phải đi qua vật" width="270"></a><br>Quét vật: vạch cam phải đi qua vật | <a href="giao-dien/4-da-quet.webp"><img src="giao-dien/4-da-quet.webp" alt="Kết quả quét: kiểm tra kích thước rồi lưu" width="270"></a><br>Kết quả quét: kiểm tra kích thước rồi lưu | <a href="giao-dien/5-cai-dat.webp"><img src="giao-dien/5-cai-dat.webp" alt="Cài đặt camera, vị trí lắp, đường gửi cho robot" width="270"></a><br>Cài đặt camera, vị trí lắp, đường gửi cho robot |
| <a href="giao-dien/8-khai-xe.webp"><img src="giao-dien/8-khai-xe.webp" alt="Khai số đo xe: bấm mẫu gần giống rồi sửa từng số" width="270"></a><br>Khai số đo xe: bấm mẫu gần giống rồi sửa từng số | <a href="giao-dien/8-xe-dang-vao.webp"><img src="giao-dien/8-xe-dang-vao.webp" alt="Xe đang tự vào pallet, vẽ đúng cỡ đã khai" width="270"></a><br>Xe đang tự vào pallet, vẽ đúng cỡ đã khai | <a href="giao-dien/8-xe-da-vao.webp"><img src="giao-dien/8-xe-da-vao.webp" alt="Đã vào đúng chỗ, báo độ cao cần nâng" width="270"></a><br>Đã vào đúng chỗ, báo độ cao cần nâng |
| <a href="giao-dien/6-dien-thoai-do.webp"><img src="giao-dien/6-dien-thoai-do.webp" alt="Màn hình đo trên điện thoại" width="270"></a><br>Màn hình đo trên điện thoại | <a href="giao-dien/6-dien-thoai-vat-moi.webp"><img src="giao-dien/6-dien-thoai-vat-moi.webp" alt="Khai báo vật trên điện thoại" width="270"></a><br>Khai báo vật trên điện thoại | <a href="giao-dien/6-dien-thoai-caidat.webp"><img src="giao-dien/6-dien-thoai-caidat.webp" alt="Cài đặt trên điện thoại" width="270"></a><br>Cài đặt trên điện thoại |
<!-- /GIAO_DIEN -->

### Giao diện khi dùng lidar

Vẫn các màn hình đó, chỉ thay ảnh độ sâu bằng đám mây điểm nhìn từ phía sau xe.

<!-- LIDAR -->
| | | |
|---|---|---|
| <a href="giao-dien/7-chua-co-thiet-bi.webp"><img src="giao-dien/7-chua-co-thiet-bi.webp" alt="Chưa nối gì: hai nút chạy thử với camera ảo và lidar ảo" width="270"></a><br>Chưa nối gì: hai nút chạy thử với camera ảo và lidar ảo | <a href="giao-dien/7-lidar-3d-16.webp"><img src="giao-dien/7-lidar-3d-16.webp" alt="Lidar 16 tia: pallet chỉ có vài hàng điểm vẫn ra góc" width="270"></a><br>Lidar 16 tia: pallet chỉ có vài hàng điểm vẫn ra góc | <a href="giao-dien/7-lidar-3d-32.webp"><img src="giao-dien/7-lidar-3d-32.webp" alt="Lidar 32 tia" width="270"></a><br>Lidar 32 tia |
| <a href="giao-dien/7-lidar-livox.webp"><img src="giao-dien/7-lidar-livox.webp" alt="Livox: điểm rải đều, mỗi vòng một chỗ khác" width="270"></a><br>Livox: điểm rải đều, mỗi vòng một chỗ khác | <a href="giao-dien/7-lidar-2d.webp"><img src="giao-dien/7-lidar-2d.webp" alt="Lidar 2D: chỉ một hàng điểm, ngang tầm khối gỗ" width="270"></a><br>Lidar 2D: chỉ một hàng điểm, ngang tầm khối gỗ | <a href="giao-dien/7-lidar-ke.webp"><img src="giao-dien/7-lidar-ke.webp" alt="Đo kệ kho bằng lidar 32 tia" width="270"></a><br>Đo kệ kho bằng lidar 32 tia |
| <a href="giao-dien/7-lidar-2d-chua-do-cao.webp"><img src="giao-dien/7-lidar-2d-chua-do-cao.webp" alt="Lidar 2D chưa khai độ cao: nói rõ phải làm gì" width="270"></a><br>Lidar 2D chưa khai độ cao: nói rõ phải làm gì | <a href="giao-dien/7-cai-dat-lidar.webp"><img src="giao-dien/7-cai-dat-lidar.webp" alt="Cài đặt khi dùng lidar: độ cao và độ nghiêng tự tính từ mặt sàn" width="270"></a><br>Cài đặt khi dùng lidar: độ cao và độ nghiêng tự tính từ mặt sàn |  |
<!-- /LIDAR -->

<details>
<summary><b>Cũng các màn hình đó, chạy trong Docker</b></summary>

Kết quả giống nhau: Docker không làm sai số tăng, mỗi khung hình vẫn mất khoảng 25 ms. Chụp ngày 24/12/2026, trước khi có trang Đo kiểm và phần cho xe vào.

<!-- DOCKER -->
| | | | |
|---|---|---|---|
| <a href="giao-dien-docker/0-chua-co-camera.webp"><img src="giao-dien-docker/0-chua-co-camera.webp" alt="Chưa cắm camera: nói rõ thiếu gì và có nút chạy thử bằng camera ảo" width="200"></a><br>Chưa cắm camera: nói rõ thiếu gì và có nút chạy thử bằng camera ảo | <a href="giao-dien-docker/1-do-pallet.webp"><img src="giao-dien-docker/1-do-pallet.webp" alt="Đang đo pallet: lệch 8°, phải xoay xe sang trái" width="200"></a><br>Đang đo pallet: lệch 8°, phải xoay xe sang trái | <a href="giao-dien-docker/1b-do-pallet-phai.webp"><img src="giao-dien-docker/1b-do-pallet-phai.webp" alt="Lệch −15°: phải xoay xe sang phải" width="200"></a><br>Lệch −15°: phải xoay xe sang phải | <a href="giao-dien-docker/2-khai-bao-box.webp"><img src="giao-dien-docker/2-khai-bao-box.webp" alt="Khai báo thùng, tủ" width="200"></a><br>Khai báo thùng, tủ |
| <a href="giao-dien-docker/3-do-box.webp"><img src="giao-dien-docker/3-do-box.webp" alt="Đo thùng" width="200"></a><br>Đo thùng | <a href="giao-dien-docker/2-khai-bao-legs.webp"><img src="giao-dien-docker/2-khai-bao-legs.webp" alt="Khai báo bàn, xe đẩy bốn chân" width="200"></a><br>Khai báo bàn, xe đẩy bốn chân | <a href="giao-dien-docker/3-do-legs.webp"><img src="giao-dien-docker/3-do-legs.webp" alt="Đo xe đẩy: chỉ thấy bốn chân vẫn ra góc" width="200"></a><br>Đo xe đẩy: chỉ thấy bốn chân vẫn ra góc | <a href="giao-dien-docker/2-khai-bao-rack.webp"><img src="giao-dien-docker/2-khai-bao-rack.webp" alt="Khai báo kệ kho" width="200"></a><br>Khai báo kệ kho |
| <a href="giao-dien-docker/3-do-rack.webp"><img src="giao-dien-docker/3-do-rack.webp" alt="Đo kệ kho cách 2,1 m" width="200"></a><br>Đo kệ kho cách 2,1 m | <a href="giao-dien-docker/2-khai-bao-vdock.webp"><img src="giao-dien-docker/2-khai-bao-vdock.webp" alt="Khai báo trạm sạc rãnh chữ V" width="200"></a><br>Khai báo trạm sạc rãnh chữ V | <a href="giao-dien-docker/3-do-vdock.webp"><img src="giao-dien-docker/3-do-vdock.webp" alt="Đo trạm sạc" width="200"></a><br>Đo trạm sạc | <a href="giao-dien-docker/2-khai-bao-blocks.webp"><img src="giao-dien-docker/2-khai-bao-blocks.webp" alt="Tự ghép vật lạ từ các khối hộp" width="200"></a><br>Tự ghép vật lạ từ các khối hộp |
| <a href="giao-dien-docker/3-do-blocks.webp"><img src="giao-dien-docker/3-do-blocks.webp" alt="Đo vật tự ghép" width="200"></a><br>Đo vật tự ghép | <a href="giao-dien-docker/2-khai-bao-mesh.webp"><img src="giao-dien-docker/2-khai-bao-mesh.webp" alt="Nạp file CAD: ứng dụng rải điểm lên bề mặt để làm mẫu" width="200"></a><br>Nạp file CAD: ứng dụng rải điểm lên bề mặt để làm mẫu | <a href="giao-dien-docker/3-do-mesh.webp"><img src="giao-dien-docker/3-do-mesh.webp" alt="Đo vật từ file CAD" width="200"></a><br>Đo vật từ file CAD | <a href="giao-dien-docker/4-quet.webp"><img src="giao-dien-docker/4-quet.webp" alt="Quét vật: vạch cam phải đi qua vật" width="200"></a><br>Quét vật: vạch cam phải đi qua vật |
| <a href="giao-dien-docker/4-da-quet.webp"><img src="giao-dien-docker/4-da-quet.webp" alt="Kết quả quét: kiểm tra kích thước rồi lưu" width="200"></a><br>Kết quả quét: kiểm tra kích thước rồi lưu | <a href="giao-dien-docker/5-cai-dat.webp"><img src="giao-dien-docker/5-cai-dat.webp" alt="Cài đặt camera, vị trí lắp, đường gửi cho robot" width="200"></a><br>Cài đặt camera, vị trí lắp, đường gửi cho robot | <a href="giao-dien-docker/6-dien-thoai-do.webp"><img src="giao-dien-docker/6-dien-thoai-do.webp" alt="Màn hình đo trên điện thoại" width="200"></a><br>Màn hình đo trên điện thoại | <a href="giao-dien-docker/6-dien-thoai-vat-moi.webp"><img src="giao-dien-docker/6-dien-thoai-vat-moi.webp" alt="Khai báo vật trên điện thoại" width="200"></a><br>Khai báo vật trên điện thoại |
| <a href="giao-dien-docker/6-dien-thoai-caidat.webp"><img src="giao-dien-docker/6-dien-thoai-caidat.webp" alt="Cài đặt trên điện thoại" width="200"></a><br>Cài đặt trên điện thoại | <a href="giao-dien-docker/7-chua-co-thiet-bi.webp"><img src="giao-dien-docker/7-chua-co-thiet-bi.webp" alt="Chưa nối gì: hai nút chạy thử với camera ảo và lidar ảo" width="200"></a><br>Chưa nối gì: hai nút chạy thử với camera ảo và lidar ảo | <a href="giao-dien-docker/7-lidar-3d-16.webp"><img src="giao-dien-docker/7-lidar-3d-16.webp" alt="Lidar 16 tia: pallet chỉ có vài hàng điểm vẫn ra góc" width="200"></a><br>Lidar 16 tia: pallet chỉ có vài hàng điểm vẫn ra góc | <a href="giao-dien-docker/7-lidar-3d-32.webp"><img src="giao-dien-docker/7-lidar-3d-32.webp" alt="Lidar 32 tia" width="200"></a><br>Lidar 32 tia |
| <a href="giao-dien-docker/7-lidar-livox.webp"><img src="giao-dien-docker/7-lidar-livox.webp" alt="Livox: điểm rải đều, mỗi vòng một chỗ khác" width="200"></a><br>Livox: điểm rải đều, mỗi vòng một chỗ khác | <a href="giao-dien-docker/7-lidar-2d.webp"><img src="giao-dien-docker/7-lidar-2d.webp" alt="Lidar 2D: chỉ một hàng điểm, ngang tầm khối gỗ" width="200"></a><br>Lidar 2D: chỉ một hàng điểm, ngang tầm khối gỗ | <a href="giao-dien-docker/7-lidar-ke.webp"><img src="giao-dien-docker/7-lidar-ke.webp" alt="Đo kệ kho bằng lidar 32 tia" width="200"></a><br>Đo kệ kho bằng lidar 32 tia | <a href="giao-dien-docker/7-lidar-2d-chua-do-cao.webp"><img src="giao-dien-docker/7-lidar-2d-chua-do-cao.webp" alt="Lidar 2D chưa khai độ cao: nói rõ phải làm gì" width="200"></a><br>Lidar 2D chưa khai độ cao: nói rõ phải làm gì |
| <a href="giao-dien-docker/7-cai-dat-lidar.webp"><img src="giao-dien-docker/7-cai-dat-lidar.webp" alt="Cài đặt khi dùng lidar: độ cao và độ nghiêng tự tính từ mặt sàn" width="200"></a><br>Cài đặt khi dùng lidar: độ cao và độ nghiêng tự tính từ mặt sàn |  |  |  |
<!-- /DOCKER -->

</details>

---

## Nhật ký hình

Các bản nháp theo thứ tự thời gian, ghi lại lỗi đã gặp và cách sửa.

<details>
<summary><b>Mở nhật ký hình</b></summary>

<!-- NHAT_KY -->
| | | | |
|---|---|---|---|
| <a href="nhat-ky/01-ban-do-1.webp"><img src="nhat-ky/01-ban-do-1.webp" alt="1. Bản đồ bài toán, bản đầu. Tên bước 1 dài, đè sang ô bên cạnh" width="200"></a><br>1. Bản đồ bài toán, bản đầu. Tên bước 1 dài, đè sang ô bên cạnh | <a href="nhat-ky/02-depth-1.webp"><img src="nhat-ky/02-depth-1.webp" alt="2. Ảnh độ sâu → cloud → vật, bản đầu. Tiêu đề hai khung đè nhau" width="200"></a><br>2. Ảnh độ sâu → cloud → vật, bản đầu. Tiêu đề hai khung đè nhau | <a href="nhat-ky/03-toa-do-1.webp"><img src="nhat-ky/03-toa-do-1.webp" alt="3. Các tọa độ, bản đầu. Nhãn điểm chuẩn bị đè lên nhãn góc" width="200"></a><br>3. Các tọa độ, bản đầu. Nhãn điểm chuẩn bị đè lên nhãn góc | <a href="nhat-ky/04-pid-1.webp"><img src="nhat-ky/04-pid-1.webp" alt="4. PID so với Park–Kuipers, bản đầu. Vẽ góc không dấu nên không thấy xe quay sang bên nào" width="200"></a><br>4. PID so với Park–Kuipers, bản đầu. Vẽ góc không dấu nên không thấy xe quay sang bên nào |
| <a href="nhat-ky/05-khoi-sau-1.webp"><img src="nhat-ky/05-khoi-sau-1.webp" alt="5. Nhận nhầm hàng khối sau, bản đầu. Đồ thị bên phải đứt đoạn" width="200"></a><br>5. Nhận nhầm hàng khối sau, bản đầu. Đồ thị bên phải đứt đoạn | <a href="nhat-ky/06-ban-do-2.webp"><img src="nhat-ky/06-ban-do-2.webp" alt="6. Đã rút ngắn chữ trong ô" width="200"></a><br>6. Đã rút ngắn chữ trong ô | <a href="nhat-ky/07-depth-2.webp"><img src="nhat-ky/07-depth-2.webp" alt="7. Thêm hệ trục, tiêu đề vẫn đè" width="200"></a><br>7. Thêm hệ trục, tiêu đề vẫn đè | <a href="nhat-ky/08-toa-do-2.webp"><img src="nhat-ky/08-toa-do-2.webp" alt="8. Tách nhãn, thêm cung chỉ góc lệch" width="200"></a><br>8. Tách nhãn, thêm cung chỉ góc lệch |
| <a href="nhat-ky/09-pid-2.webp"><img src="nhat-ky/09-pid-2.webp" alt="9. Vẽ góc có dấu: thấy rõ PID quay đi rồi quay lại" width="200"></a><br>9. Vẽ góc có dấu: thấy rõ PID quay đi rồi quay lại | <a href="nhat-ky/10-khoi-sau-2.webp"><img src="nhat-ky/10-khoi-sau-2.webp" alt="10. Nối liền đồ thị: sai số nhảy lên 0,53 m" width="200"></a><br>10. Nối liền đồ thị: sai số nhảy lên 0,53 m | <a href="nhat-ky/11-khoi-sau-3.webp"><img src="nhat-ky/11-khoi-sau-3.webp" alt="11. Sửa chỗ đặt chữ “camera”" width="200"></a><br>11. Sửa chỗ đặt chữ “camera” | <a href="nhat-ky/12-pid-3.webp"><img src="nhat-ky/12-pid-3.webp" alt="12. Ghi chú đường “còn 0,5 m: càng bắt đầu vào hốc”" width="200"></a><br>12. Ghi chú đường “còn 0,5 m: càng bắt đầu vào hốc” |
| <a href="nhat-ky/13-depth-3.webp"><img src="nhat-ky/13-depth-3.webp" alt="13. Tách ba khung" width="200"></a><br>13. Tách ba khung | <a href="nhat-ky/14-app-chua-co-camera.webp"><img src="nhat-ky/14-app-chua-co-camera.webp" alt="14. Lần chạy đầu tiên của giao diện" width="200"></a><br>14. Lần chạy đầu tiên của giao diện | <a href="nhat-ky/15-app-do-1.webp"><img src="nhat-ky/15-app-do-1.webp" alt="15. Đo lần đầu. Hai con số trong hình nhìn từ trên đè nhau" width="200"></a><br>15. Đo lần đầu. Hai con số trong hình nhìn từ trên đè nhau | <a href="nhat-ky/16-app-khai-pallet.webp"><img src="nhat-ky/16-app-khai-pallet.webp" alt="16. Khai báo pallet, bản đầu. Số đo đặt đè lên hình" width="200"></a><br>16. Khai báo pallet, bản đầu. Số đo đặt đè lên hình |
| <a href="nhat-ky/17-app-cai-dat.webp"><img src="nhat-ky/17-app-cai-dat.webp" alt="17. Trang cài đặt, bản đầu" width="200"></a><br>17. Trang cài đặt, bản đầu | <a href="nhat-ky/18-app-do-2.webp"><img src="nhat-ky/18-app-do-2.webp" alt="18. Thu nhỏ thước đo góc. Hai con số vẫn sát nhau" width="200"></a><br>18. Thu nhỏ thước đo góc. Hai con số vẫn sát nhau | <a href="nhat-ky/19-app-khai-xe-day.webp"><img src="nhat-ky/19-app-khai-xe-day.webp" alt="19. Đưa số đo ra ngoài hình" width="200"></a><br>19. Đưa số đo ra ngoài hình | <a href="nhat-ky/20-app-tu-ghep.webp"><img src="nhat-ky/20-app-tu-ghep.webp" alt="20. Tự ghép: khối thứ hai tự đặt cạnh khối thứ nhất" width="200"></a><br>20. Tự ghép: khối thứ hai tự đặt cạnh khối thứ nhất |
| <a href="nhat-ky/21-app-do-3.webp"><img src="nhat-ky/21-app-do-3.webp" alt="21. Sửa vị trí số khoảng cách" width="200"></a><br>21. Sửa vị trí số khoảng cách | <a href="nhat-ky/22-app-do-21-do.webp"><img src="nhat-ky/22-app-do-21-do.webp" alt="22. Thử góc lớn 21°" width="200"></a><br>22. Thử góc lớn 21° | <a href="nhat-ky/23-app-camera-ao.webp"><img src="nhat-ky/23-app-camera-ao.webp" alt="23. Gom ba thanh trượt vào một hàng, thêm nút chuyển sang camera thật" width="200"></a><br>23. Gom ba thanh trượt vào một hàng, thêm nút chuyển sang camera thật | <a href="nhat-ky/24-dt-do-1.webp"><img src="nhat-ky/24-dt-do-1.webp" alt="24. Trên điện thoại: phần đầu màn hình đo" width="200"></a><br>24. Trên điện thoại: phần đầu màn hình đo |
| <a href="nhat-ky/25-dt-do-2.webp"><img src="nhat-ky/25-dt-do-2.webp" alt="25. Trên điện thoại: ảnh độ sâu và hai số phụ" width="200"></a><br>25. Trên điện thoại: ảnh độ sâu và hai số phụ | <a href="nhat-ky/26-dt-vat.webp"><img src="nhat-ky/26-dt-vat.webp" alt="26. Trên điện thoại: danh sách vật" width="200"></a><br>26. Trên điện thoại: danh sách vật | <a href="nhat-ky/27-toi-do.webp"><img src="nhat-ky/27-toi-do.webp" alt="27. Giao diện tối, theo cài đặt của máy" width="200"></a><br>27. Giao diện tối, theo cài đặt của máy | <a href="nhat-ky/28-toi-khai-tram-sac.webp"><img src="nhat-ky/28-toi-khai-tram-sac.webp" alt="28. Trạm sạc ở giao diện tối. Chỉ mép trước được tô cam, bản sau tô cả rãnh chữ V" width="200"></a><br>28. Trạm sạc ở giao diện tối. Chỉ mép trước được tô cam, bản sau tô cả rãnh chữ V |
| <a href="nhat-ky/29-app-do-thung.webp"><img src="nhat-ky/29-app-do-thung.webp" alt="29. Đo thùng carton: viền cam đi theo bốn cạnh mặt trước" width="200"></a><br>29. Đo thùng carton: viền cam đi theo bốn cạnh mặt trước | <a href="nhat-ky/30-app-quet-loi.webp"><img src="nhat-ky/30-app-quet-loi.webp" alt="30. Lỗi: ảnh camera tràn khung ở màn hình quét" width="200"></a><br>30. Lỗi: ảnh camera tràn khung ở màn hình quét | <a href="nhat-ky/31-app-quet.webp"><img src="nhat-ky/31-app-quet.webp" alt="31. Đã sửa: ảnh nằm gọn, có vạch ngắm" width="200"></a><br>31. Đã sửa: ảnh nằm gọn, có vạch ngắm | <a href="nhat-ky/32-app-da-quet-1.webp"><img src="nhat-ky/32-app-da-quet-1.webp" alt="32. Kết quả quét, đo được 599 × 397 mm trên thùng thật 600 × 400" width="200"></a><br>32. Kết quả quét, đo được 599 × 397 mm trên thùng thật 600 × 400 |
| <a href="nhat-ky/33-app-da-quet-2.webp"><img src="nhat-ky/33-app-da-quet-2.webp" alt="33. Thêm lời nhắc kiểm tra kích thước" width="200"></a><br>33. Thêm lời nhắc kiểm tra kích thước | <a href="nhat-ky/34-app-khai-sai.webp"><img src="nhat-ky/34-app-khai-sai.webp" alt="34. Nhập sai thì báo giới hạn cho phép ngay tại chỗ" width="200"></a><br>34. Nhập sai thì báo giới hạn cho phép ngay tại chỗ | <a href="nhat-ky/35-app-gui-robot.webp"><img src="nhat-ky/35-app-gui-robot.webp" alt="35. Phần gửi cho robot, có gói tin mẫu" width="200"></a><br>35. Phần gửi cho robot, có gói tin mẫu | <a href="nhat-ky/36-e2e-khai-ke.webp"><img src="nhat-ky/36-e2e-khai-ke.webp" alt="36. Chạy tự động qua mọi màn hình: khai báo kệ kho" width="200"></a><br>36. Chạy tự động qua mọi màn hình: khai báo kệ kho |
| <a href="nhat-ky/37-e2e-do-xe-day.webp"><img src="nhat-ky/37-e2e-do-xe-day.webp" alt="37. Chạy tự động: đo xe đẩy" width="200"></a><br>37. Chạy tự động: đo xe đẩy | <a href="nhat-ky/38-e2e-do-pallet.webp"><img src="nhat-ky/38-e2e-do-pallet.webp" alt="38. Chạy tự động: đo pallet" width="200"></a><br>38. Chạy tự động: đo pallet | <a href="nhat-ky/39-e2e-tu-ghep.webp"><img src="nhat-ky/39-e2e-tu-ghep.webp" alt="39. Chạy tự động: tự ghép hai khối" width="200"></a><br>39. Chạy tự động: tự ghép hai khối | <a href="nhat-ky/40-e2e-cai-dat-loi.webp"><img src="nhat-ky/40-e2e-cai-dat-loi.webp" alt="40. Lỗi: đặt mốc 0 xong, ô nhập hiện số có hơn mười chữ số lẻ. Bản sau đã làm tròn" width="200"></a><br>40. Lỗi: đặt mốc 0 xong, ô nhập hiện số có hơn mười chữ số lẻ. Bản sau đã làm tròn |
| <a href="nhat-ky/41-e2e-cad-loi.webp"><img src="nhat-ky/41-e2e-cad-loi.webp" alt="41. Lỗi: nạp file CAD xong không thấy hình xem trước" width="200"></a><br>41. Lỗi: nạp file CAD xong không thấy hình xem trước | <a href="nhat-ky/42-e2e-cad.webp"><img src="nhat-ky/42-e2e-cad.webp" alt="42. Đã sửa: hiện các điểm bề mặt và ba kích thước" width="200"></a><br>42. Đã sửa: hiện các điểm bề mặt và ba kích thước | <a href="nhat-ky/43-e2e-da-quet.webp"><img src="nhat-ky/43-e2e-da-quet.webp" alt="43. Vật quét được tô cam vì toàn bộ là mặt trước" width="200"></a><br>43. Vật quét được tô cam vì toàn bộ là mặt trước | <a href="nhat-ky/44-e2e-dien-thoai.webp"><img src="nhat-ky/44-e2e-dien-thoai.webp" alt="44. Danh sách vật trên điện thoại, bỏ chữ thừa" width="200"></a><br>44. Danh sách vật trên điện thoại, bỏ chữ thừa |
| <a href="nhat-ky/45-ban-do-3.webp"><img src="nhat-ky/45-ban-do-3.webp" alt="45. Đổi tên bước 1 thành “Depth → point cloud”" width="200"></a><br>45. Đổi tên bước 1 thành “Depth → point cloud” | <a href="nhat-ky/46-depth-4.webp"><img src="nhat-ky/46-depth-4.webp" alt="46. Bản gần cuối. Sàn còn che nhãn trục y, bản cuối đã cắt bớt sàn" width="200"></a><br>46. Bản gần cuối. Sàn còn che nhãn trục y, bản cuối đã cắt bớt sàn | <a href="nhat-ky/47-dat-camera-1.webp"><img src="nhat-ky/47-dat-camera-1.webp" alt="47. Sơ đồ đặt camera, bản đầu. Tầm nhìn vẽ tràn ra ngoài" width="200"></a><br>47. Sơ đồ đặt camera, bản đầu. Tầm nhìn vẽ tràn ra ngoài | <a href="nhat-ky/48-quy-uoc-dau-1.webp"><img src="nhat-ky/48-quy-uoc-dau-1.webp" alt="48. Quy ước dấu, bản đầu. Chữ “hướng xe” đè lên vật" width="200"></a><br>48. Quy ước dấu, bản đầu. Chữ “hướng xe” đè lên vật |
| <a href="nhat-ky/49-depth-5.webp"><img src="nhat-ky/49-depth-5.webp" alt="49. Vẽ to phần point cloud: sàn lại chạm nhãn trục y, bản cuối thu nhỏ lại" width="200"></a><br>49. Vẽ to phần point cloud: sàn lại chạm nhãn trục y, bản cuối thu nhỏ lại | <a href="nhat-ky/50-lidar-diem-1.webp"><img src="nhat-ky/50-lidar-diem-1.webp" alt="50. Đám mây điểm của bốn loại lidar (cột) với bốn loại vật (hàng), bản đầu. Điểm tối và nhỏ nên khó nhìn" width="200"></a><br>50. Đám mây điểm của bốn loại lidar (cột) với bốn loại vật (hàng), bản đầu. Điểm tối và nhỏ nên khó nhìn | <a href="nhat-ky/51-lidar-diem-2.webp"><img src="nhat-ky/51-lidar-diem-2.webp" alt="51. Nhìn gần hơn, điểm sáng hơn" width="200"></a><br>51. Nhìn gần hơn, điểm sáng hơn | <a href="nhat-ky/52-lidar-app-1.webp"><img src="nhat-ky/52-lidar-app-1.webp" alt="52. Giao diện khi dùng lidar, bản đầu. Lỗi: thanh trượt vẫn ghi vị trí cũ (8°) trong khi vật đã dời sang 11° và 7°" width="200"></a><br>52. Giao diện khi dùng lidar, bản đầu. Lỗi: thanh trượt vẫn ghi vị trí cũ (8°) trong khi vật đã dời sang 11° và 7° |
| <a href="nhat-ky/53-lidar-app-2.webp"><img src="nhat-ky/53-lidar-app-2.webp" alt="53. Cài đặt và lời nhắc nhập độ cao cho lidar 2D" width="200"></a><br>53. Cài đặt và lời nhắc nhập độ cao cho lidar 2D | <a href="nhat-ky/54-lidar-app-3.webp"><img src="nhat-ky/54-lidar-app-3.webp" alt="54. Đo kệ kho bằng lidar" width="200"></a><br>54. Đo kệ kho bằng lidar | <a href="nhat-ky/55-lidar-hinh-1.webp"><img src="nhat-ky/55-lidar-hinh-1.webp" alt="55. Sáu hình giải thích phần lidar, bản đầu. Hai khung khử méo trông gần như nhau" width="200"></a><br>55. Sáu hình giải thích phần lidar, bản đầu. Hai khung khử méo trông gần như nhau | <a href="nhat-ky/56-lidar-hinh-2.webp"><img src="nhat-ky/56-lidar-hinh-2.webp" alt="56. Phóng to hàng khối gỗ để thấy chỗ lệch, bỏ khoảng trống thừa" width="200"></a><br>56. Phóng to hàng khối gỗ để thấy chỗ lệch, bỏ khoảng trống thừa |
| <a href="nhat-ky/57-lidar-hang-chan-1.webp"><img src="nhat-ky/57-lidar-hang-chan-1.webp" alt="57. Chân trước hay chân sau, bản đầu. Có điểm lơ lửng không thuộc chân nào, chữ đè lên chân xe" width="200"></a><br>57. Chân trước hay chân sau, bản đầu. Có điểm lơ lửng không thuộc chân nào, chữ đè lên chân xe |  |  |  |
<!-- /NHAT_KY -->

</details>
