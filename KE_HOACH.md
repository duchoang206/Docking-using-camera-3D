# Kế hoạch: đo thử với camera thật, rồi dock theo thông số khai báo

Dành cho AI agent trên PC và người làm tiếp. Đọc [MEMORY.md](MEMORY.md) trước, file này sau.

- Cập nhật: **28/12/2026**. Làm xong việc nào thì đánh dấu `[x]` và ghi kết quả ngay tại đây, trong cùng commit.
- Mỗi lúc chỉ một agent sửa mã. Trước khi bắt đầu: `git pull --ff-only`. Làm xong phần nào thì đẩy phần đó.
- Mọi số đo trong repo tới lúc này là **mô phỏng**. Số đo thật đầu tiên sẽ đến từ buổi thử dưới đây.

## Đang ở đâu

| Việc | Tình trạng |
|---|---|
| 1. Tăng tốc bộ nhận dạng | [x] Từ 39 xuống 25 ms mỗi khung |
| 2. Chịu được nhiễu của camera RealSense D435 | [x] Xong trong mô phỏng, chờ camera thật |
| 3. Trang **Đo kiểm** để so với thước, có lưu hình thật | [x] |
| 4. Buổi thử với camera thật, đo góc | [ ] Ngày 28/12/2026, cần người kê vật và cầm thước |
| 5. Khai thông số pallet, trolley, xe rồi robot tự hiểu cách vào, như RCS-2000 của Hikrobot | [ ] Đang làm, xem [phần dưới](#dock-theo-thông-số-khai-báo-như-rcs-2000) |

---

## Buổi thử camera thật

Mục tiêu: biết góc đo được sai bao nhiêu trên thiết bị thật, và giữ lại hình thật để chỉnh bộ nhận dạng.

### Chuẩn bị trên máy

- [ ] Lấy bản mới: `git switch main`, rồi `git pull --ff-only`. Có thay đổi chưa commit thì hỏi chủ dự án, đừng ghi đè.
- [ ] Cắm camera vào cổng **USB 3**, đóng RealSense Viewer.
- [ ] Windows: bấm đúp `start.bat`. Ubuntu: `./start.sh`. Mở <http://localhost:8765>.
- [ ] Góc trên bên phải phải ghi tên camera và khoảng 10 hình mỗi giây.
- [ ] Trang **Vật**: khai đúng vật sẽ đo. Đo kỹ mặt trước: bề rộng, bề cao, vị trí chân. Có sẵn pallet EUR.

### Chuẩn bị chỗ đo

- [ ] Camera cao 150 đến 500 mm, chúc xuống 5 đến 15°, thấy được sàn. Kẹp chặt, không để rung.
- [ ] Dán vạch băng dính thẳng trên sàn, ngay dưới mặt trước camera, vuông góc với hướng nhìn.
- [ ] Đặt vật song song với vạch, ở giữa hình, cách vạch **1 đến 1,3 m**, trống ít nhất 10 cm hai bên.
- [ ] Trang **Đo kiểm**, bấm **Đặt mốc 0**, giữ yên vài giây.

### Đo

Mỗi dòng một lần bấm **Đo 100 khung hình**, nhập hai số đo bằng thước, và viết ghi chú như cột đầu:

| Ghi chú | Kê vật | Hai góc trước chênh nhau (vật rộng 800 mm) |
|---|---|---|
| thẳng | Như lúc đặt mốc 0 | 0 mm |
| ngang 20, ngang 40 | Dời song song sang trái 20 mm, rồi 40 mm | 0 mm |
| trái 0,5; trái 1; trái 5; trái 10 | Góc trước bên trái gần camera hơn | 7, 14, 70, 139 mm |
| phải 0,5; phải 1; phải 5; phải 10 | Góc trước bên phải gần camera hơn | 7, 14, 70, 139 mm |
| gần 0,8 m; xa 1,6 m; xa 2 m | Thẳng, đổi khoảng cách | 0 mm |
| sai vật | Đặt thùng, hoặc pallet khác cỡ, vào chỗ đó | Chọn **Vật khác**. Đạt khi không khung nào nhận ra |

Vật rộng khác 800 mm thì chênh lệch = bề rộng × sin(góc).

### Mức đạt

| Đại lượng | Đạt khi | Lấy từ đâu |
|---|---|---|
| Góc sai, trung bình 100 khung | ≤ 0,5° | Mức Hikrobot đặt cho phần [nhận dạng pallet](https://wiki-fmr.rms.hikrobotics.com/FMR/Technical-Support/Implementation-Plan/business/forklift-pallet-recognition) |
| Ngang sai | ≤ 5 mm | như trên |
| Nhận ra vật | ≥ 99% số khung | [Kiểm tra trước khi chạy](https://wiki-fmr.rms.hikrobotics.com/FMR/Technical-Support/Implementation-Plan/Pre-operation-precision-check-for-forklifts) của Hikrobot |
| Nhận nhầm vật khác | 0 lần | Quy tắc của dự án: thà từ chối còn hơn báo sai |

Trong mô phỏng với nhiễu giống D435, ở mức thường gặp: góc sai lớn nhất 0,3° ở quãng 1 đến 1,3 m.

### Đo xong

- [ ] Bấm **Tải cả hình đã ghi (.zip)**. File này là thứ dự án thiếu nhất, giữ kỹ. Nó có hình chụp chỗ thử nên hỏi chủ dự án trước khi đưa lên repo công khai.
- [ ] Bấm **Tải bảng (.csv)**, chép các dòng vào bảng [Kết quả thật](#kết-quả-thật).
- [ ] Sửa bộ nhận dạng thì chấm lại trên đúng những hình đó, trong `ros2_ws/src/camera3d_docking`:

```bash
python -m camera3d_docking.tools.benchmark --do-kiem đường/dẫn/do-goc-lech.zip
```

### Không đạt thì xem gì

| Thấy | Vì sao | Làm gì |
|---|---|---|
| Mọi lần cùng lệch về một phía | Camera lắp hơi xoay, hoặc mốc 0 đặt lúc vật chưa thẳng | Kê lại thật thẳng rồi **Đặt mốc 0** |
| Góc đúng số nhưng ngược dấu | Nhập nhầm trái, phải | Trái, phải tính theo hướng camera nhìn |
| Góc nhỏ đúng, góc lớn sai dần | Bề rộng khai sai, hoặc thước đo không vuông góc với vạch | Đo lại bề rộng; đo hai góc theo phương vuông góc với vạch |
| Dao động trên 0,3° | Quá xa, thiếu sáng, bề mặt bóng hoặc đen | Đưa lại 1 đến 1,3 m; bật đèn; dán băng giấy lên mặt trước |
| Hay báo chưa thấy, chưa khớp | Kích thước khai khác vật thật; vật khác ở gần | Đo lại chân, bề cao; để trống 10 cm. Vẫn không được thì tải `.zip` và chạy `benchmark --do-kiem` để xem lý do từng khung |
| Nhận nhầm vật khác | Lỗi nặng, phải sửa trước khi cho xe chạy | Ghi lại hình đó, viết bài kiểm thử tái hiện rồi mới sửa |

Đừng nới ngưỡng trong `QualityParams` chỉ để đạt: mỗi ngưỡng ở đó chặn một kiểu nhận nhầm đã gặp ([MEMORY.md, mục 14](MEMORY.md#14-lỗi-đã-gặp-đừng-làm-lại)).

### Kết quả thật

Chưa có. Điền sau buổi thử:

| Vật | Camera, độ cao, độ chúc | Cách | Góc thật | Góc sai | Dao động | Ngang sai | Nhận ra | Ghi chú |
|---|---|---|---|---|---|---|---|---|

---

## Dock theo thông số khai báo, như RCS-2000

Chủ dự án muốn: khai thông số của pallet, trolley và của xe, gán cho mỗi vật một mã, rồi robot chỉ cần gọi mã là tự vào đúng chỗ.

RCS của Hikrobot cho khai những gì: [vật](https://wiki-lmr.rms.hikrobotics.com/AMR/LMR/Technical-Support/Implementation-Plan/RCSWEB/Carrier) (cỡ ngoài, bề rộng và bề dài chân, chiều cao, kiểu pallet, độ cao càng, mã 1 đến 2 ký tự), và [xe với càng](https://wiki-fmr.rms.hikrobotics.com/FMR/Technical-Support/Implementation-Plan/web/F4-Carrier) (cỡ xe, khoảng từ tâm xe tới lưng càng và tới mũi, độ cao càng thấp nhất và cao nhất, khoảng từ mũi càng tới pallet).

Đang làm:

- [ ] Mỗi vật có mã và cách vào: **xỏ càng**, **chui gầm**, hoặc **dừng trước mặt**.
- [ ] Phần khai báo xe: dài, rộng, cao, tâm xe tới mũi, cỡ càng, tốc độ.
- [ ] Từ hai phần trên tự tính ra điểm dừng, điểm chuẩn bị, chỗ phải thẳng hàng, và báo trước nếu càng không lọt hốc hoặc xe không lọt gầm.
- [ ] Robot gọi `POST /api/dock {"code": "P1"}`; ứng dụng gửi tốc độ `v`, `w` cho tới khi vào đúng chỗ.
- [ ] Thử vòng kín bằng mô phỏng cho cả ba cách vào.

Không làm trong đợt này: bản đồ, điều phối nhiều xe, giao tiếp với máy chủ RCS thật.

---

## Điều chưa biết

Tới lúc cần mới hỏi chủ dự án:

- Đời máy camera, và camera lắp ở đâu trên xe.
- Loại xe: hai bánh vi sai, xe nâng, hay xe chui gầm. Cỡ xe và cỡ càng.
- Xe có odometry không, và nhận lệnh qua ROS, UDP hay cổng nối tiếp. Xỏ càng và chui gầm **bắt buộc có odometry**, vì đoạn cuối camera không còn thấy mặt trước vật.
