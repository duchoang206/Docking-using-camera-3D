# Từ vòng quét lidar tới góc lệch: sáu bài toán

Tài liệu này dành cho trường hợp point cloud đến từ **lidar** thay vì camera 3D. Nó nối tiếp [tám bài toán point cloud](BAI_TOAN_POINT_CLOUD.md): đưa về hệ của robot, giữ vị trí theo thời gian, đổi ra tọa độ và điều khiển vẫn như cũ, ở đây chỉ nói phần khác. Muốn dùng ngay thì đọc [README, mục Dùng lidar](../README.md#dùng-lidar-thay-cho-camera).

![Sáu bước xử lý dữ liệu lidar](lidar/01-ban-do.png)

| # | Bài toán | Vì sao phải làm | Mã nguồn |
|---|---|---|---|
| 1 | [Đọc vòng quét](#1-đọc-vòng-quét) | Mỗi hãng ghi điểm và giờ đo một kiểu | `cameras/lidar.py`, `ros/conversions.py` |
| 2 | [Khử méo](#2-khử-méo) | Quét hết một vòng mất 0,1 giây, xe đã đi thêm vài cm | `core/lidar.py`: `deskew` |
| 3 | [Gộp vòng quét](#3-gộp-vòng-quét) | Điểm thưa, và mỗi điểm sai 1 đến 3 cm | `core/lidar.py`: `ScanBuffer` |
| 4 | [Tìm vật](#4-tìm-vật) | Lidar 2D chỉ thấy một lát cắt ngang của vật | `core/lidar.py`: `slice_at`, `tuned` |
| 5 | [Hỏi từng tia](#5-hỏi-từng-tia) | Điểm quá thưa nên không đếm điểm để biết hốc có trống không | `core/rays.py`: `RayView`, `core/registration.py` |
| 6 | [Giữ vị trí khi đến gần](#6-giữ-vị-trí-khi-đến-gần) | Sát quá thì lidar không đo được | `core/lidar.py`: `LidarOdometry`, `core/pipeline.py` |

Mọi số đo trong bài lấy từ lidar mô phỏng, chưa đo trên lidar thật.

---

## Camera hay lidar, lidar loại nào

![Bốn loại lidar nhìn cùng một pallet](lidar/02-bon-loai-lidar.png)

Cùng một pallet cách 1,5 m. Phần xám là gỗ ở mặt trước, chấm xanh là chỗ tia chạm vào.

| | Camera 3D | Lidar 3D 32 tia | Lidar 3D 16 tia | Livox | Lidar 2D |
|---|---|---|---|---|---|
| Số điểm trên mặt trước pallet, mỗi khung hình hoặc mỗi vòng quét | khoảng 1.500 | 470 | 220 | 100 | 55 |
| Nhìn được | Phía trước, khoảng 87° | Cả vòng | Cả vòng | Cả vòng | Khoảng 270° |
| Phải gắn thế nào | Chúc xuống 5 đến 15° | Ngang | Ngang | Chúc xuống khoảng 20° | Thật ngang, ngang tầm vật |
| Tự biết độ cao nhờ thấy sàn | Có | Có | Có | Có | Không, phải nhập |

Chưa mua gì thì nên chọn camera 3D: dày điểm hơn hẳn và rẻ hơn lidar 3D. Xe đã có sẵn lidar, hoặc chạy dưới nắng, thì dùng lidar. Trong các lidar, loại 32 tia dễ dùng nhất. Lidar 2D rẻ mà góc rất chính xác, đổi lại phải gắn đúng tầm vật và chỉ biết vật ở một độ cao.

![Cách gắn từng loại lidar](lidar/08-gan-lidar.png)

---

## 1. Đọc vòng quét

**Vào:** bản tin của driver, file, hoặc mảng điểm từ thư viện của hãng. **Ra:** điểm (x, y, z) theo mét trong trục của lidar, kèm giờ đo từng điểm nếu có.

Lidar 3D cho sẵn (x, y, z). Lidar 2D cho một dãy cự ly; tia ở góc `a` có cự ly `r` là điểm:

```
x = r · cos a        tới trước
y = r · sin a        sang trái
z = 0                cộng thêm độ cao gắn lidar mới ra độ cao thật
```

Giờ đo từng điểm cần cho bước khử méo. Mỗi hãng ghi một kiểu, mà bản tin không kèm đơn vị:

| Driver | Trường | Nghĩa |
|---|---|---|
| Velodyne | `time` | Giây, so với giờ của cả vòng |
| Ouster | `t` | Nano giây, tính từ đầu vòng |
| Hesai, RoboSense | `timestamp` | Giờ tuyệt đối, giây |
| Livox | `timestamp` | Giờ tuyệt đối, nano giây |
| Lidar 2D | `time_increment` | Giây giữa hai tia liền nhau |

Chương trình nhìn khoảng cách giữa điểm đầu và điểm cuối rồi suy ra đơn vị, vì một vòng quét chỉ có thể dài 0,01 đến 1 giây.

**Chỗ dễ sai**

- Trục của lidar khác trục của camera. Lidar: x tới trước, y sang trái, z lên. Camera: x sang phải, y xuống, z tới trước. Trộn lẫn thì đám mây nằm ngang.
- Driver của Livox có hai kiểu bản tin. Phải đặt `xfer_format: 0` thì mới ra PointCloud2.
- Có driver khai trường giờ nhưng để toàn số 0. Chương trình coi như không có giờ.

**Tự kiểm tra:** lưu một đám mây bằng `live --lidar 3d-16 --file quet.pcd --save-pcd ra.pcd` rồi mở xem. Sàn phải nằm ở z = 0, tường phải thẳng đứng.

---

## 2. Khử méo

**Vào:** một vòng quét, đường xe đi trong lúc quét. **Ra:** vòng quét như thể mọi điểm được đo cùng một lúc.

Lidar quay hết một vòng mất 0,05 đến 0,1 giây, nên điểm đầu và điểm cuối được đo từ hai chỗ đứng khác nhau. Xe xoay 0,5 rad/s (29° mỗi giây) thì hai chỗ đứng đó lệch nhau 2,9°, tức 7 cm khi vật cách 1,5 m.

![Vòng quét để nguyên và đã khử méo](lidar/03-khu-meo.png)

Xe trong hình chạy 0,5 m/s và xoay 45° mỗi giây. Với từng điểm, chương trình làm ba việc:

1. Hỏi odometry: lúc đo điểm này xe đứng ở đâu?
2. Đặt điểm vào hệ cố định theo chỗ đứng đó.
3. Tính ngược về chỗ xe đứng ở thời điểm chung của cả vòng.

Đo với node ROS 2, xe vừa chạy 0,4 m/s vừa xoay 25° mỗi giây:

| Lidar | Driver có ghi giờ từng điểm | Không có giờ |
|---|---|---|
| 16 tia | 2 mm; 0,1° | 4 mm; 0,3° |
| 32 tia | 1 mm; 0,0° | 5 mm; 0,2° |
| Livox | 3 mm; 0,1° | 11 mm; 0,5° |
| Lidar 2D | 1 mm; 0,1° | 4 mm; 0,1° |

**Chỗ dễ sai:** giờ của odometry và giờ của lidar phải cùng một đồng hồ. Lệch 0,1 giây là khử nhầm nguyên một vòng.

**Tự kiểm tra:** cho xe xoay tại chỗ nhìn vào một bức tường, lưu đám mây. Tường phải thẳng, không cong và không gãy khúc ở chỗ nối đầu với cuối vòng.

---

## 3. Gộp vòng quét

**Vào:** 10 vòng quét gần nhất. **Ra:** một đám mây dày hơn và ít nhiễu hơn.

Hai tia liền nhau của lidar 16 tia cách nhau 2°, ở cự ly 1,5 m là 5 cm, nên mặt trước pallet cao 14 cm chỉ có hai đến ba hàng điểm. Mỗi điểm lại sai 1 đến 3 cm, dù vật gần hay xa.

- Đặt các vòng quét vào cùng một chỗ theo odometry.
- Các điểm nhìn theo cùng một hướng và cùng nằm trên một mặt thì lấy trung bình. Nhiễu của lidar nằm dọc theo tia, nên lấy trung bình dọc theo tia là khử đúng chỗ: 20 điểm thì nhiễu còn khoảng một phần tư.
- Cự ly nhảy xa hơn ba lần nhiễu là hai vật khác nhau, không trộn. Tia trúng nửa mép vật nửa nền phía sau cho một điểm lơ lửng ở giữa; những điểm như vậy ít hơn hẳn nên bị bỏ.

![Gộp vòng quét làm mặt trước vật hết nhòe và góc chính xác hơn](lidar/04-gop-vong-quet.png)

**Chỗ dễ sai**

- Để nguyên các điểm nhiễu mà khớp thì những điểm nhô ra trước kéo cả vật lại gần hơn thật khoảng 1,5 cm.
- Lidar quay đang đứng yên thì vòng nào cũng quét đúng các hàng cũ: gộp làm giảm nhiễu chứ không lấp khoảng trống giữa hai tia. Livox thì mỗi vòng quét một chỗ khác nên càng gộp càng kín.
- Gộp nhiều quá thì vật vừa bị dời đi vẫn còn điểm cũ ở chỗ cũ. 10 vòng là 1 giây, đủ ít nhiễu mà chưa quá chậm.

**Tự kiểm tra:** để xe đứng yên trước vật, góc báo về phải ổn định trong ±0,2°.

---

## 4. Tìm vật

**Vào:** đám mây đã gộp, mẫu của vật. **Ra:** (x, y, góc) của tâm mặt trước vật.

Vẫn là hai bước như với camera: tìm thô bằng tương quan, khớp tinh bằng ICP. Có ba chỗ phải chỉnh cho lidar:

- **Bỏ khỏi mẫu các mặt quay lưng về xe.** Chân xe đẩy dày 5 cm, với nhiễu 1,5 cm thì điểm của mặt trước dễ khớp nhầm sang mặt sau.
- **Hỏi tia trước khi khớp tinh.** Lidar thấy cả tường và kệ xung quanh, mà các thứ đó nhiều điểm hơn vật nên chiếm gần hết các chỗ giống nhất. Chương trình giữ lại 40 chỗ, dùng tia để chọn vài chỗ thật sự có mặt trước vật (bài toán 5), rồi mới khớp tinh.
- **Lidar 2D: so lát cắt với lát cắt.** Mẫu được cắt ở đúng độ cao của tia quét, vì đó là tất cả những gì lidar thấy.

![Lidar 2D gắn ở ba độ cao khác nhau](lidar/06-lat-cat-2d.png)

Pallet EUR cao 144 mm, khối gỗ nằm từ 22 đến 100 mm. Quét ở 60 mm thì thấy ba khối gỗ và hai hốc càng. Quét ở 130 mm chỉ còn mép các tấm ván. Cao hơn 144 mm thì không trúng gì.

**Chỗ dễ sai với lidar 2D**

- Nó không thấy sàn, nên độ cao từ sàn tới tia quét phải đo bằng thước rồi nhập vào.
- Phải gắn thật ngang. Nghiêng 1° thì ở cách 2 m tia đã cao hoặc thấp hơn 3,5 cm và trúng chỗ khác của vật. Khai nghiêng quá 5° thì chương trình từ chối.

**Tự kiểm tra:** `python -m camera3d_docking.tools.benchmark --lidar 2d` so vị trí tính được với vị trí thật ở 40 tư thế.

---

## 5. Hỏi từng tia

**Vào:** vị trí khớp nhất, các tia đã quét. **Ra:** tin được hay không, và lý do.

Với camera, hốc càng không có điểm nào nghĩa là hốc trống. Với lidar thì chưa chắc: có thể không tia nào đi vào đó. **Giữa hai tia là không biết, không phải trống.** Vì vậy với mỗi chỗ cần biết, chương trình tìm tia đi sát nhất (trong vòng 1 cm) rồi xem tia đó dừng ở đâu.

![Tia lọt qua hốc pallet, và tia dừng ở khối đặc](lidar/05-hoi-tung-tia.png)

| Chỗ được hỏi | Tia dừng ngay ở đó | Tia đi tiếp | Không có tia nào |
|---|---|---|---|
| Miệng hốc càng | Hốc bị bịt, hoặc là thùng đặc: từ chối | Hốc trống | Chưa biết: từ chối, xe đứng lại ở quãng đo được |
| Giữa khối gỗ, chân xe | Đúng là có vật ở đó | Khớp nhầm chỗ: từ chối | Bỏ qua |

Đưa nhầm vật trước lidar (thùng đặc cùng cỡ, pallet khác cỡ, góc tường, tủ cao, hoặc không có gì): 1.440 lần thử, không lần nào nhận nhầm.

**Chân trước hay chân sau?** Vừa bật lên mà xe đẩy đã ở sát thì chân trước nằm ngoài tầm đo, chỉ còn thấy hai chân sau. Hai chân sau khớp vào mẫu đẹp y như hai chân trước, nên xe đẩy bị báo ở xa hơn thật đúng 85 cm, và robot sẽ đâm vào nó. Kệ và pallet cũng có hàng cột, hàng khối gỗ giống nhau như vậy.

![Xe đẩy ở sát lidar: hai chỗ đều khớp với những gì lidar thấy](lidar/09-mot-hang-chan.png)

Cách phát hiện: dời thử vật đi đúng một hàng chân rồi hỏi lại các tia. Có tia phản đối (đi xuyên qua chỗ phải có chân, hoặc có điểm chỉ khớp với chỗ cũ) thì chỗ cũ đúng. Không tia nào phản đối thì chưa biết chỗ nào đúng: từ chối và báo lùi ra.

Thử 910 lần, vật cách lidar từ 0 đến 95 cm hoặc xe đã nằm sẵn trong lòng vật: chưa có câu hỏi này thì nhận nhầm 176 lần, có rồi thì không lần nào. Camera 3D cũng nhầm y như vậy khi bật lên lúc xe nằm trong lòng vật (59 trên 180 lần), và nay dùng chung cách chặn này.

**Đã nhận đúng từ xa thì vào gần không hỏi lại, và không nhảy sang vật khác.** Càng gần càng ít tia chui được vào hốc, và khe hở với hàng bên cạnh nhìn xiên cũng không tách được nữa. Những điều đã biết chắc khi còn ở xa (hốc trống, đúng kích thước, chân nào là chân trước) thì giữ nguyên. Có lúc vật đang bám vẫn ở đó nhưng chưa đủ mép để tính chính xác; khi đó chương trình đợi vòng quét sau chứ không tìm lại, vì tìm lại dễ nhận sang vật y hệt ở phía sau.

**Chỗ dễ sai:** lidar 2D chỉ thấy một độ cao. Khai báo thùng cao 400 mm mà trước mặt là tủ cao 2 m, rộng bằng nhau, thì nó không phân biệt được.

---

## 6. Giữ vị trí khi đến gần

**Vào:** vị trí đo được từ xa, đường xe đi. **Ra:** vị trí vật ở đoạn cuối, khi lidar không đo được nữa.

Lidar quay không đo được gần hơn 30 đến 40 cm, Livox và lidar 2D khoảng 10 cm. Mặt trước vật đã gần hơn mức đó thì chương trình **không đo nữa**. Điểm còn lại là của các vòng quét cũ và của hàng bên cạnh: khớp vào vẫn đẹp nhưng lệch tới 8 cm. Từ đó vị trí được giữ bằng odometry, như [bài toán 6 của camera](BAI_TOAN_POINT_CLOUD.md#6-giữ-vị-trí-theo-thời-gian).

**Không có odometry từ bánh xe** thì chương trình tự tính xe đã đi bao xa: so vòng quét mới với các mặt đứng xung quanh (tường, kệ, chân bàn), nhìn từ trên xuống. Đường đi này đủ để khử méo và gộp các vòng quét. Xe chạy 0,3 m/s và xoay 10° mỗi giây, sai số lớn nhất của vị trí vật:

| Xung quanh có gì | 16 tia | 32 tia | Livox | Lidar 2D |
|---|---|---|---|---|
| Phòng có bốn bức tường | 1 cm; 0,5° | 1 cm; 0,3° | 2 cm; 1,2° | 1 cm; 0,3° |
| Hành lang trơn | 4 cm; 1,1° | 4 cm; 1,0° | 4 cm; 2,2° | 3 cm; 1,3° |
| Sân trống | 4 cm; 1,1° | 4 cm; 1,0° | 4 cm; 2,2° | 3 cm; 0,9° |

Trong hành lang trơn, tường hai bên trông giống nhau ở mọi chỗ nên không biết xe đã tiến tới bao nhiêu. Khi đó chương trình không đoán: nó coi như xe đứng yên và bỏ các vòng quét cũ. Muốn chính xác thì cho xe đứng lại một giây rồi mới lấy số.

---

## Đo được chính xác tới đâu

![Số lần nhận ra vật, sai góc và sai lệch ngang theo khoảng cách](lidar/07-do-chinh-xac.png)

Pallet EUR đứng một mình trong phòng, lệch tâm tới 25 cm và xoay tới 20°, xe đứng yên quét 10 vòng. Mỗi ô 60 lần. Số trong bảng là mức mà 95% số lần không vượt quá:

| Cách mặt trước | 16 tia | 32 tia | Livox | Lidar 2D |
|---|---|---|---|---|
| 0,5 m | không nhận ra | không nhận ra | 60/60 · 0,2° · 2 mm | 60/60 · 0,2° · 1 mm |
| 0,75 m | 44/60 · 0,1° · 1 mm | 58/60 · 0,1° · 1 mm | 60/60 · 0,2° · 2 mm | 60/60 · 0,2° · 1 mm |
| 1,0 m | 60/60 · 0,2° · 1 mm | 60/60 · 0,1° · 1 mm | 60/60 · 0,2° · 2 mm | 60/60 · 0,2° · 1 mm |
| 1,5 m | 60/60 · 0,2° · 2 mm | 60/60 · 0,1° · 1 mm | 60/60 · 0,2° · 2 mm | 60/60 · 0,2° · 2 mm |
| 2,0 m | 60/60 · 0,2° · 3 mm | 60/60 · 0,1° · 2 mm | 60/60 · 0,3° · 3 mm | 60/60 · 0,2° · 2 mm |
| 2,5 m | 49/60 · 0,3° · 3 mm | 60/60 · 0,2° · 2 mm | 56/60 · 0,9° · 4 mm | 60/60 · 0,3° · 3 mm |
| 3,0 m | 5/60 | 60/60 · 0,2° · 3 mm | 59/60 · 0,8° · 5 mm | 60/60 · 0,4° · 4 mm |

**Có vật xung quanh.** Pallet cách 1,0 đến 2,4 m, mỗi ô 24 lần:

| Quanh pallet có gì | 16 tia | 32 tia | Livox | Lidar 2D |
|---|---|---|---|---|
| Tường cách mặt sau 5 cm | 22/24 · 0,2° · 3 mm | 24/24 · 0,1° · 2 mm | 24/24 · 0,2° · 4 mm | 24/24 · 0,2° · 3 mm |
| Thùng hàng xếp ở trên | 19/24 · 1,9° · 14 mm | 24/24 · 0,5° · 7 mm | 24/24 · 0,5° · 6 mm | 23/24 · 0,2° · 5 mm |
| Hai chồng hàng hai bên cách 5 cm, tường phía sau | 17/24 · 0,2° · 6 mm | 23/24 · 0,1° · 2 mm | 23/24 · 0,3° · 3 mm | 23/24 · 0,2° · 4 mm |
| Như trên, thêm hàng xếp trên pallet | 10/24 · 0,1° · 14 mm | 24/24 · 0,6° · 6 mm | 23/24 · 0,5° · 8 mm | 23/24 · 0,3° · 4 mm |

**Vật khác.** Khoảng cách từ 0,8 đến 3 m, mỗi ô 120 lần:

| Vật | 16 tia | 32 tia | Livox | Lidar 2D |
|---|---|---|---|---|
| Pallet EUR | 93/120 · 0,4° · 3 mm | 116/120 · 0,2° · 3 mm | 120/120 · 0,6° · 6 mm | 120/120 · 0,4° · 5 mm |
| Xe đẩy 60×90×90 cm | 115/120 · 0,4° · 10 mm | 120/120 · 0,4° · 10 mm | 120/120 · 0,8° · 6 mm | 114/120 · 0,7° · 5 mm |
| Thùng 60×40×40 cm | 120/120 · 0,4° · 10 mm | 120/120 · 0,3° · 10 mm | 119/120 · 0,7° · 6 mm | 120/120 · 0,4° · 6 mm |
| Trạm sạc chữ V | 114/120 · 0,7° · 2 mm | 120/120 · 0,4° · 1 mm | 120/120 · 0,8° · 3 mm | 120/120 · 0,5° · 2 mm |
| Kệ kho | 120/120 · 0,2° · 4 mm | 120/120 · 0,1° · 4 mm | 120/120 · 0,2° · 3 mm | 120/120 · 0,5° · 9 mm |

**Tự lái vào pallet** giữa hai chồng hàng cách 5 cm, có hàng xếp trên, 10 lần xuất phát ngẫu nhiên:

| Lidar | Tới đích | Lệch ngang lúc dừng | Lệch góc lúc dừng |
|---|---|---|---|
| 16 tia | 10/10 | 3 mm | 0,5° |
| 32 tia | 10/10 | 2 mm | 0,4° |
| Livox | 10/10 | 2 mm | 0,5° |
| Lidar 2D | 10/10 | 1 mm | 0,2° |

**Mô phỏng chưa có gì.** Lidar ảo chỉ có nhiễu ngẫu nhiên và mép nhòe. Lidar thật còn đo dài hoặc ngắn hơn một đoạn cố định, thường 1 đến 3 cm, thay đổi theo màu và độ bóng của bề mặt; lấy trung bình không khử được phần này. Thử cho lidar ảo đo dài hoặc ngắn hơn 2 cm: khoảng cách sai theo đúng chừng đó, lệch ngang sai tới 5 đến 9 mm, còn góc gần như không đổi. Vì vậy với lidar thật thì tin góc trước, còn khoảng cách phải so với thước rồi hãy dùng.

---

## Giới hạn đã biết

- **Chưa thử trên lidar thật và robot thật.** Mọi con số ở trên là mô phỏng.
- Lidar 3D quay chỉ nhận ra pallet lần đầu khi đứng đủ xa: 32 tia từ khoảng 0,8 m, 16 tia từ 1 đến 2 m. Gần hơn thì mọi tia lướt qua phía trên hốc càng. Loại 16 tia ở xa hơn 2,5 m thì mặt trước pallet chỉ còn một hàng điểm, phần lớn bị từ chối. Đã nhận ra rồi thì tiến vào gần vẫn bám được.
- Livox chúc xuống 20° không còn thấy khối gỗ của pallet khi gần hơn khoảng 40 cm.
- Lidar 2D chỉ biết vật ở một độ cao: không phân biệt được thùng thấp với tủ cao cùng bề rộng, và không thấy hàng nhô ra ở độ cao khác.
- Thùng, tủ, xe đẩy phải cách đồ xung quanh ít nhất 6 cm. Hở 5 cm thì xe đẩy bị từ chối, còn thùng ở gần hơn 20 cm có lần đo lệch ngang 2 cm.
- Lúc bật chương trình, xe phải đứng trước vật. Đang nằm trong lòng xe đẩy, kệ thì chương trình từ chối cho tới khi lùi ra.
- Node ROS 2 chỉ tìm vật ở phía trước xe (chiều +x của `base_frame`).
- Ứng dụng chưa nhận lidar gắn lộn ngược.
- Không đọc thẳng gói tin mạng của từng hãng: cần driver ROS 2, thư viện Python của hãng, hoặc file đã ghi.
- Quét vật để làm mẫu thì vẫn phải dùng camera 3D. Có mẫu rồi thì lidar dùng chung được.

## Làm với lidar thật theo thứ tự nào

1. Chạy thử với [lidar ảo cùng loại](../README.md#dùng-lidar-thay-cho-camera) trước, để biết màn hình trông thế nào khi mọi thứ đúng.
2. Gắn lidar thật chắc rồi nối vào. Đặt vật cách 1,5 m. Hình đám mây phải thấy sàn phẳng, vật đứng thẳng, viền cam nằm đúng trên vật.
3. Bù phần lắp lệch. Dùng ứng dụng thì [đặt mốc 0](../README.md#bước-4-đặt-mốc-0). Dùng ROS 2 hoặc lệnh `live` thì tìm vị trí lắp bằng `calibrate_camera --lidar`, cách làm ở [hướng dẫn triển khai](../docs/HUONG_DAN_TRIEN_KHAI.md#dùng-lidar-thay-cho-camera-3d).
4. So với thước ở 1, 1,5, 2 và 2,5 m. Khoảng cách lệch đều một đoạn ở mọi chỗ là sai số cố định của lidar: trừ đi ở ô *Nằm trước tâm xe*.
5. Thử với thứ không phải vật cần tìm: thùng, tường, pallet khác cỡ. Tất cả phải bị từ chối.
6. Cho xe chạy 0,1 m/s, tay để ở nút dừng. Lỗi hay gặp nhất lúc này là giờ của lidar và odometry không cùng đồng hồ: đứng yên thì đúng, đang xoay thì lệch.
