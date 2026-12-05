ROBOT 6R V3.2 - POINT FILE + TEACHING / NO CHARTS
====================================
Giai nen, mo thu muc nay trong MATLAB, go main. Khong can toolbox.
V3.2 dua tren V3.1: bo 4 bieu do truc tuyen, mo rong vung 3D.
  EXPORT CSV chi luu du lieu, khong mo cua so do thi. LIVE DATA, RF,
  quy dao 3D, Teaching va cac chuc nang an toan duoc giu lai.
- robot_points.m: 57 diem Cartesian XYZ (mm trong phan khai bao).
  AUTO, DEMO TEACH va kiem tra tha phoi cung doc chung file nay.
- robot_points.csv: bang tham khao, KHONG phai file dau vao. Sau khi sua
  robot_points.m, go P=robot_points(); writetable(P.pointTable,'robot_points.csv');
- TEACHING: chon mode tren cua so chinh. Teach Pendant tu mo.
- Chon diem co san trong menu (HOME, PICK, APPROACH_PICK, PLACE_A1...)
  va MOVE XYZ; doi robot dung. Hoac jog J1-J6/MOVE TCP tren cua so chinh.
- Chon KEEP/CLOSE/OPEN, nhap Min time, RECORD POINT de ghi diem.
- SAVE MAT: luu chuong trinh vao teach_program.mat (hoac ten tu chon).
  LOAD MAT: nap lai chuong trinh; PLAY PROGRAM: chay theo thu tu da ghi.
- EXPORT POINT CSV: xuat danh sach diem da day, J1-J6 (deg), thoi gian,
  ma lenh kep 0=KEEP,1=CLOSE,2=OPEN va XYZ (mm). CSV nay chi de xem/phan tich;
  LOAD MAT dung file .mat. Khong tu luu vao dia khi RECORD POINT.
- DEMO SORT PROGRAM: tao chuong trinh cho phoi hien tai va o trong tiep theo.
  Can HOME truoc. Chuong trinh thuong 8 diem, co the nhieu hon neu can.
- RESET CELL giu danh sach diem trong RAM; SAVE MAT truoc khi thoat.
- E-stop giu tu the; Safety Reset roi Resume. Khong tu chay lai.
- test_points, test_teaching, test_rf, test_estop: cac lenh kiem thu tuy chon.
- Chua chay MATLAB GUI trong moi truong tao file. Cac bang validation CSV
  la ket qua kiem chung so cua mo hinh goc voi toa do mac dinh khong doi.
- Day la mo phong dong hoc giao duc, khong dieu khien robot vat ly.

CHI TIET TU PHIEN BAN V3.0 (cac chuc nang duoc giu lai):

ROBOT 6R SORTING LAB PRO V3.0 - MATLAB
================================

1. CHAY CHUONG TRINH
Giai nen ZIP, mo MATLAB desktop (khuyen nghi R2020b tro len), chon Current
Folder la Robot6DOF_Teaching_V32_NoCharts. Go main trong Command Window va Enter.
Khong can Robotics System Toolbox, Simulink hoac App Designer.
Khuyen nghi man hinh 1920x1080, hoac phat to cua so khi chay.

2. AUTO / MANUAL
AUTO: START de cap phoi va phan loai 3 mau. 9 o moi khay, tong 27 o.
PAUSE giu nguyen chu trinh. RESUME tiep tuc. RESET CELL xoa du lieu, phoi,
bo dem va khoi tao lai tu the Home (khong phai chuyen dong vat ly).
MANUAL: dieu khien 6 khop, nhap XYZ (mm), MOVE TCP, HOME, ADD PRODUCT,
GRIP / RELEASE. Vi du: XYZ=460,-240,360 de tiep can; 460,-240,160 de gap.
Manual khong tu dong dem phoi, khong mo phong trong luc. Auto bat dau tai Home.

3. E-STOP
Nhan nut do EMERGENCY STOP hoac ESC khi cua so chinh/Live Data dang nhan
ban phim. Robot va bang tai dung tai trang thai mo phong hien tai; phoi dang
gap van duoc giu. E-stop duoc khoa (latched), START, RESET CELL, chuyen che do,
manual jog, HOME, MOVE TCP, GRIP va Speed bi khoa. Telemetry van tiep tuc.
Nhan SAFETY RESET de bo khoa; neu chu trinh dang do, he thong van PAUSED.
Nhan RESUME rieng de tiep tuc. Khong tu khoi dong khi reset an toan.
PAUSE la tam dung thuong, khong khoa an toan nhu E-stop.
Luu y: E-stop la logic phan mem mo phong, khong phai mach an toan vat ly.
MATLAB xu ly callback theo event loop; thao tac tinh IK/ve hinh/dialog co the
lam cham phan hoi. Khong su dung ma nay dieu khien robot vat ly truc tiep.

4. DO HOA VA LIVE TELEMETRY
Vo tay robot tao hinh vuot, nap motor, vien kim loai, bulong, dem kep, bang
tai chuyen dong, den cam bien, den trang thai, vach san, chieu sang 3D.
ISO VIEW / TOP VIEW / FRONT: chuyen goc nhin. Show RF, Show paths: an/hien.
Khong hien thi bieu do 2D; du lieu goc, van toc, gia toc, TCP XYZ van duoc ghi.
LIVE DATA: bang 6 khop va thong tin I/O, sai so TCP (NaN neu khong co muc tieu
Cartesian). DH TABLE: bang DH va goc khop cap nhat.
Timer dat 0.04 s (muc tieu toi da xap xi 25 Hz, tan so thuc hien tren UI),
cap nhat bang va quy dao hien thi toi da xap xi 10 Hz ngoai cac su kien dieu khien.
Lay mau lien tuc ca khi Ready, Pause, E-stop va Complete. Thoi gian Wall la
thoi gian may tinh tu luc khoi tao/reset. Motion la thoi gian tich phan mo phong,
ngung khi Pause/E-stop, nhan he so Speed. Buoc mo phong gioi han 0.10 s truoc
khi nhan Speed de tranh buoc nhay sau khi giao dien bi cham.
Van toc/gia toc uoc tinh sai phan theo Wall time, khong phai du lieu encoder.
Khi Pause/E-stop, cac gia tri nay duoc dat 0 theo mo hinh giu vi tri ly tuong;
khong mo phong qua trinh ham. Manual jog tuc thoi co the tao dinh sai phan.
EXPORT CSV: luu CSV toan bo lich su ke tu Reset Cell, gom Wall time,
Motion time, goc/van toc/gia toc, XYZ, sai so, so dem, mode, I/O, E-stop, Pause,
trang thai gan phoi va vi tri phoi. Nen Pause truoc khi mo hop thoai xuat file.
Lich su luu trong RAM, Reset Cell xoa lich su. Export truoc khi reset/thoat.
API doc snapshot: getappdata(findobj('Tag','Robot6RPro'),'RobotTelemetry').

5. DH (a mm, alpha deg, d mm)
J1: 0, 90, 240; J2: 360, 0, 0; J3: 70, 90, 0;
J4: 0, -90, 340; J5: 0, 90, 0; J6: 0, 0, 120.
Giu nguyen mo hinh FK/IK va noi suy cua phien ban truoc.
validation_numeric.csv la du lieu kiem chung dong hoc doc lap cua ban truoc,
khong phai ket qua chay GUI moi. Chi kiem tra cao do va gioi han khop,
chua kiem tra va cham hinh hoc day du, dong luc hoc, luc kep hoac trong luc.

6. KIEM THU
Dong cac cua so Pro, go test_estop trong MATLAB de chay bai kiem thu callback
va telemetry: lay mau khi cho, E-stop khi cap phoi, khoa START/RESET, reset
an toan khong tu chay, RESUME, PAUSE va khoa manual. Script tu dong dong cua
so thu nghiem khi xong. Chua chay test trong MATLAB o moi truong tao file.
Kiem tra thu cong them E-stop khi dang gap/chuyen phoi; quan sat vi tri, den,
bo dem, I/O va LIVE DATA; reset an toan, cho vai giay, nhan RESUME va kiem tra.
Neu co loi MATLAB, gui anh Command Window va dong bao loi.


RF VISUALIZATION - V2.1
----------------------
FRAME (tren vung 3D): ALL RF0-RF6 hoac chon tung RF0 ... RF6.
60/100/150/200 mm: do dai mui ten minh hoa, khong thay doi kich thuoc DH.
+X do; +Y xanh la; +Z xanh duong; cham trang la goc RF.
Moi mui ten co nhan rieng +X0, +Y0, +Z0 ... +X6, +Y6, +Z6.
RF4/RF5 trung goc do hang 5 cua DH co a=d=0. O che do ALL, mui ten RF4
ngan hon va RF5 dai hon de phan biet; goc va huong truc khong bi doi.
Neu mui ten bi than robot che, chon RF INSPECTOR de xem doc lap.
RF INSPECTOR: chon RF, keo chuot de xoay goc nhin; hien thi vi tri goc
trong RF0 (mm) va ma tran quay R_0i (cot 1/2/3 = X_i/Y_i/Z_i).
Trong inspector, goc RF duoc dua ve tam (0,0,0) chi de quan sat huong;
vi tri that hien o bang ORIGIN IN RF0. Truc xam net dut la huong RF0.
Inspector cap nhat khoang 10 Hz theo timer/CPU, ke ca Pause/E-stop.
Show RF chi an/hien mui ten trong vung 3D chinh, khong khoa inspector.
ESC/nut E-STOP trong inspector cung kich hoat khoa an toan.
RobotTelemetry.rfTransforms la mang 4x4x7, T(:,:,i+1) ung voi RF_i.
Goc va huong cac truc lay tu dong hoc thuan DH; RF6 trung TCP theo mo hinh.
Theo DH chuan, truc quay J_i la Z_(i-1), khong phai Z_i.
Test tuy chon: dong mo phong, go test_rf de kiem tra mui ten, ma tran,
chon RF va giu nguyen tu the khi E-stop. Test chua chay tren MATLAB o moi
truong tao ban nay; can chay kiem tra tren MATLAB desktop.


7. TEACHING / TEACH PENDANT - V3.0
Chon TEACHING trong menu mode; cua so Teach Pendant tu mo. Neu dong cua so,
nhan TEACH PENDANT / PROGRAM de mo lai. Dieu khien J1-J6, MOVE TCP, HOME
tren cua so chinh. Nhap Min time (0.25-60 s), chon KEEP / CLOSE / OPEN,
nhan RECORD POINT. Lenh kep chi thuc thi khi playback den diem, khong phai
khi ghi diem. Point # la chi so diem muon thay the, xoa, di chuyen thu tu,
hoac GO TO POINT (chi di chuyen, khong thuc thi lenh kep).
PLAY PROGRAM: chay 1 lan tu tu the hien tai, theo thu tu P01...Pn.
PTP noi suy bac 5 trong khong gian khop, dung o tung diem; min time co the
keo dai theo gioi han toc do khop danh nghia 95 deg/s tai speed 1x.
Khong dam bao TCP di thang. Kiem tra gioi han khop va cao do lay mau,
khong phai kiem tra va cham day du. Giu speed 1x khi danh gia.
SAVE MAT / LOAD MAT: luu va nap danh sach diem + DH, kiem tra du lieu va DH.
RESET CELL xoa san pham va telemetry, giu chuong trinh teaching trong RAM.
CLEAR POINTS xoa chuong trinh; SAVE truoc khi thoat neu can.
E-STOP khoa chinh sua, jog, playback; SAFETY RESET khong tu resume.
Du lieu Real-time van lay mau; ESC hoat dong ca trong Teach Pendant.

DEMO: o Teaching, nhan HOME va cho den khi robot dung. Nhan DEMO SORT PROGRAM
(de xay dung chuong trinh cho mau san pham hien tai va o trong tiep theo).
Neu chua co phoi o pick, demo tao phoi. Demo tao 8 diem (HOME, APPROACH PICK,
PICK CLOSE, LIFT, APPROACH BIN, PLACE OPEN, RETRACT, HOME) hoac nhieu diem
hon neu can noi suy mau day. Nhan PLAY PROGRAM. Moi lan chay 1 san pham.
Muon phan loai phoi moi: ADD PRODUCT AT PICK, DEMO SORT PROGRAM, PLAY.
Phai tao demo moi neu mau hoac o trong thay doi. Teaching tu nhap khong tu
nhan dien mau de doi chuong trinh; AUTO la che do phan loai tu dong lien tuc.
CLOSE gan phoi neu TCP cach tam phoi <12 mm. OPEN chi tang bo dem neu phoi
nam trong sai so 12 mm so voi o trong tiep theo dung mau. Neu tha sai, phoi
nam tai diem tha (khong co trong luc) va khong tang bo dem.

8. BAI TOAN THUC TE / TAI TRONG THAM CHIEU
Phan loai chi tiet nhua ABS 40x40x40 mm theo 3 mau sau san xuat.
Khoi luong thiet ke toi da moi phoi 0.1 kg; bo kep va phu kien 0.8 kg.
Tong tai gia dinh 0.9 kg. Chon ABB IRB 1200-5/0.9 (6 truc, payload danh dinh
5 kg, tam voi 900 mm) lam robot tham chieu: 0.9/5 = 18%. Can kiem tra
load diagram, tam khoi luong, mo men quan tinh, tam voi va an toan thuc te.
Nguon ABB: https://www.abb.com/gb/en/areas/robotics/products/robots/articulated-robots/small-robots/irb-1200-hygienic
Luu y: DH va hinh hoc MATLAB la mo hinh 6R giao duc tu xay dung, KHONG phai
DH, CAD hay mo hinh dong luc hoc ABB. Chua mo phong khoi luong, mo men,
luc kep, luc quan tinh, do ben hoac tai trong. So lieu tai chi la thiet ke.

9. KIEM THU TEACHING
validation_teaching.csv: kiem chung so doc lap 27/27 vi tri bang Python,
bao gom IK va kiem tra cao do/gioi han khop tren PTP mau. Khong phai ket qua
chay MATLAB, khong bao dam khong va cham. validate_teaching.py tai lap bang
(Python + numpy + scipy, tuy chon, khong can de chay MATLAB).
Dong cua so va go test_teaching de chay kiem thu callback, E-stop/resume
va demo 1 phoi. Chua thuc thi test GUI tren MATLAB o moi truong tao file.

V3.2: test_no_charts kiem tra vung 3D va telemetry. Chua chay MATLAB GUI.
