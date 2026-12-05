# NguyenDongKhanh_2311513
# ROBOT 6DOF SORTING SYSTEM – MATLAB

## 1. Giới thiệu đề tài

Thiết kế và mô phỏng cánh tay robot 6 bậc tự do phân loại sản phẩm theo màu sắc trên MATLAB, tham chiếu ứng dụng công nghiệp của robot ABB IRB 1200-5/0.9.

## 2. Chức năng hệ thống

- Mô phỏng cánh tay robot 3D với 6 bậc tự do.
- Động học thuận và động học nghịch.
- Bảng thông số Denavit–Hartenberg (DH).
- Hiển thị hệ tọa độ RF0–RF6.
- Hiển thị quỹ đạo chuyển động TCP.
- Phân loại sản phẩm theo màu sắc.
- Chế độ Manual, Auto và Teaching.
- Chức năng Teach & Playback.
- Thư viện 57 điểm tọa độ.
- Lưu và đọc chương trình Teaching.
- Giám sát dữ liệu Real-time.
- Emergency Stop và Safety Reset.
- Xuất dữ liệu CSV.

## 3. Thông số thiết kế

| Thông số | Giá trị |
|---|---|
| Số bậc tự do | 6 DOF |
| Robot công nghiệp tham chiếu | ABB IRB 1200-5/0.9 |
| Tải trọng danh định robot tham chiếu | 5 kg |
| Tầm với robot tham chiếu | 900 mm |
| Tổng tải thiết kế | 0,9 kg |
| Số loại sản phẩm | 3 |
| Số vị trí phân loại | 27 |
| Thư viện điểm | 57 |
| Chu kỳ lấy mẫu mục tiêu | 40 ms |
| Tần số lấy mẫu mục tiêu | 25 Hz |
| Phiên bản phần mềm | V3.1 |

Mô hình sử dụng bộ thông số DH giả định, không phải bản sao chính xác của robot ABB.

## 4. Yêu cầu phần mềm

- MATLAB R2020b trở lên (khuyến nghị).
- Không yêu cầu Toolbox bổ sung theo thiết kế hiện tại.

## 5. Hướng dẫn chạy

1. Tải toàn bộ source code.
2. Giải nén thư mục dự án.
3. Mở MATLAB.
4. Chọn thư mục dự án làm Current Folder.
5. Nhập lệnh `main` tại Command Window.

## 6. Cấu trúc dự án

- `main.m`: Chương trình mô phỏng chính.
- `robot_points.m`: Thư viện tọa độ robot.
- `robot_points.csv`: Bảng 57 điểm.
- `test_teaching.m`: Kiểm thử Teaching.
- `test_estop.m`: Kiểm thử dừng khẩn cấp.
- `test_rf.m`: Kiểm thử hệ tọa độ.
- `test_points.m`: Kiểm thử thư viện điểm.
- `validation_numeric.csv`: Dữ liệu kiểm chứng động học.
- `validation_teaching.csv`: Dữ liệu kiểm chứng quỹ đạo Teaching.

## 7. Hạn chế và hướng phát triển

Hệ thống hiện tại tập trung mô phỏng động học robot, chưa mô phỏng đầy đủ động lực học, tải trọng, mômen động cơ và va chạm hình học.

## 8. Thông tin tác giả

- Sinh viên: ...
- MSSV: ...
- Giảng viên hướng dẫn: ...
- Môn học: Robot công nghiệp.
- Năm thực hiện: 2026.
