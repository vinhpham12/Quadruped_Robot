# V12 — sửa cấn khung, bệ vòng bi và càng gối

Mở `full_robot_servo_direct_v12.SLDASM`. 27 file SLDPRT cùng thư mục đã được kiểm tra tham chiếu; không có lỗi feature. STEP, STL và cụm chân riêng cũng nằm trong thư mục này. V11 có lỗi giao khối đã xác nhận; dùng v12 cho hình học đã sửa.

## Lỗi xác nhận ở V11

- Mỗi shoulder_axle_attach giao với khung đáy khoảng 32,41 mm³ và với nắp thân khoảng 32,41 mm³.
- Gờ thêm vào shoulder_axle_attach còn giao với vòng bi 6902 khoảng 34,21 mm³ mỗi cụm.
- Ở tư thế đứng, đùi–chân dưới hở 0,60 mm. Khi xoay 30°/60°, tai phía sau của đùi giao với chân dưới khoảng 26,59/58,52 mm³.
- Gờ của shoulder_horn_attach lấn vào horn kim loại khoảng 1,85 mm³. Hai paw bên phải có vị trí lắp lệch 0,40 mm.

## Hình học đã sửa

- Dời bệ vòng bi vai ở hai đầu khung ra ngoài 3 mm mỗi đầu. Chiều dài khung là 250,20 mm, tăng 6 mm so với v11 (v10: 234,20; v11: 244,20).
- Mở khoảng tránh quanh phần quay ở bệ vai. Cổ trục vai và chi tiết giữ được kéo dài/dời theo: vòng bi đi 3 mm, đầu cổ trục/nắp/insert/vít tâm đi 3,18 mm để tăng khe nắp với vòng bi lên 0,30 mm.
- Nới càng gối 4 mm về phía bệ vòng bi. Vòng bi và vòng chặn ngoài đi 4 mm; đầu cổ trục, đệm vòng trong, insert và vít tâm đi 4,18 mm. Cổ trục có vai tựa vòng trong, không để thiếu đoạn đỡ vòng bi.
- Sửa phần gờ lấn vào horn; canh lại hai paw phải theo chân dưới.
- Tâm lỗ tai servo vẫn 49 × 10 mm theo servo V2 bạn import; vẫn dùng M3/M4 và insert M3×5×5, M4×6×6 như v11.

| Vị trí | Kích thước/khe CAD v12 |
|---|---|
| Khung và shoulder_axle_attach tại tư thế chuẩn | Khoảng 1,03 mm; không giao khối |
| Đùi và chân dưới | Khe nhỏ nhất khoảng 1,71 mm ở các góc đã kiểm tra |
| Ổ 6902 / vòng bi | Ø28,30 / Ø28: dư đường kính 0,30 mm |
| Cổ trục 6902 / lỗ vòng bi | Ø14,80 / Ø15: dư đường kính 0,20 mm |
| Chiều rộng ổ 6902 | 7,30 / vòng bi 7: dư dọc trục 0,30 mm, 0,15 mỗi đầu |
| Nắp 6902 / vòng bi | Khe nhỏ nhất 0,30 mm |
| Ổ 6705 / vòng bi | Ø32,30 / Ø32: dư đường kính 0,30 mm |
| Cổ trục 6705 / lỗ vòng bi | Ø24,80 / Ø25: dư đường kính 0,20 mm |
| Đệm vòng trong gối / vòng bi | Khe 0,30 mm |
| Vòng chặn ngoài gối / vòng bi | Mặt đã khoét lùi để hở dọc trục 0,30 mm; khoảng cách ngắn nhất tới mép khoét khoảng 0,224 mm |

Vai tựa của cổ trục tiếp xúc vòng trong vòng bi là tiếp xúc chủ ý. Các mặt bắt vít và gờ tựa tai cũng có thể tiếp xúc; không đồng nghĩa với giao khối. Khoảng dư đường kính bằng hai lần khe theo bán kính.

## Kiểm tra đã thực hiện

- Hình học 27 part hợp lệ; 262 component trong native SLDASM tham chiếu đúng 27 SLDPRT v12 tồn tại. Không có lỗi feature.
- 113 cặp chi tiết trong nhóm khung, chân, giá vai, horn, vòng bi, nắp, đệm và paw tại tư thế chuẩn: không còn giao khối trên 0,01 mm³. Kiểm tra này được thực hiện trước bước khoét tránh bổ sung trên khung; bước cuối chỉ bớt vật liệu khung và đã được kiểm tra lại bằng phép xoay/đường lắp bên dưới.
- 36 cặp vỏ chính servo–chi tiết in tại tư thế chuẩn: không giao khối. Cổ trục và nắp mới đã được kiểm tra riêng, không chỉ vỏ servo.
- Cặp đùi FR–chân dưới R: 15 góc từ −90° tới 120°, bước 15°, không giao khối; khe nhỏ nhất khoảng 1,71 mm.
- Riêng shoulder_axle_attach với hai nửa khung: 8 góc cách nhau 45° trên một vòng, không giao khối. Đây là phép kiểm tra chi tiết trục vai với khung, không phải khẳng định toàn bộ servo/chân quay được 360°.
- Đường đặt vòng bi 6902 vào khung đáy đang mở: các vị trí cao hơn 20/10/5/1/0 mm đều không giao khối với bệ khung.
- Đường luồn vòng bi 6705 theo trục qua cổ trục và vào bệ: các vị trí cách chỗ ngồi 15/10/5/1/0 mm đều không giao khối với đùi và chân dưới khi tháo chi tiết chặn.

Chi tiết: `all_part_pairs_v12.json`, `verification_v12.json`, `rotation_and_insertion_v12.json`, `native_reference_audit.txt`. Ảnh mặt cắt cùng tỷ lệ: `so_sanh_khe_vong_bi_v11_v12.png`.

## Thứ tự lắp vòng bi

1. Vai 6902: tháo nắp thân, chưa lắp nắp giữ vòng bi trên cổ trục. Luồn vòng bi lên cổ trục trước, đặt cụm vào bệ khung đáy, rồi lắp nắp thân và nắp giữ. Không ép vòng bi qua vành chặn của khung đã đóng kín.
2. Gối 6705: tháo vòng chặn ngoài và đệm/vít tâm. Luồn vòng bi từ phía ngoài vào ổ và qua cổ trục, lắp chi tiết chặn sau. Kiểm tra bằng tay để nắp/đệm không cọ vòng bi.
3. Có các mẫu thử lỗ/cổ trục trong `FIT_TEST`. In cùng PETG và thông số máy dự kiến, kiểm tra độ vào và độ rơ trước khi in cả bộ. Kích thước CAD không bảo đảm độ chính xác của bản in.

Assembly SolidWorks v12 hiện dùng servo V2 và các mate theo cụm lắp đã cập nhật. Cụm servo V2 trong CAD giữ nguyên kích thước 11 solid của file nhập. Chưa quét toàn bộ hành trình dây khi khớp xoay và chưa thử lắp thực tế.


## Lối thoát dây servo V2

- Giá trục vai có cửa thoát dây 7 × 7 mm. Dây uốn sang cạnh bên dưới cổ trục.
- Hai giá servo gối có lỗ xuyên 7 × 7 mm.
- Đầu dây thẳng trong file servo nhập biểu diễn đoạn dây ban đầu. Khi lắp dây thật ở vai, đưa dây theo đường uốn sang cửa thoát bên.
- Đã rebuild cụm lắp và xuất lại STL của `shoulder_axle_attach`, `leg_bottom_L`, `leg_bottom_R`. Kiểm tra đường dây trên hình học CAD và các STL kín.


## Horn 25T ở hông và gối

Mỗi chân dùng hai horn từ `MirrorSERVO ARM HORN 25T ALUMINIUM.step.SLDPRT`, tổng cộng tám chiếc. Chi tiết `servo_arm_horn_25T_mirror` trong v12 là bản sao hình học của horn này. Đầu bắt tại servo thân vẫn là horn đĩa.

Hốc trên mỗi đùi định hướng cánh theo chiều dài đùi. Dùng lỗ trên cánh cách tâm trục 24 mm. Hai lỗ tâm 20 và 24 mm cách nhau 4 mm, vì vậy vị trí lắp chỉ bố trí một đầu vít M3. Ở chiều sâu gối, mặt tựa đã chỉnh khoảng 0,20 mm theo tư thế lắp SolidWorks. Kiểm tra tuổi thọ và độ bám răng cần dùng horn và servo thực tế.

- Ở hông, luồn vít M3 × 6 qua lỗ Ø3,3 mm vào ren trên cánh horn. Hốc đầu vít Ø5,9 mm sâu khoảng 2,4 mm.
- Ở gối, đưa vít M3 × 4 từ mặt ngoài phẳng của đùi qua lỗ Ø3,3 mm, trùng tâm lỗ ren ở đầu cánh horn. Đầu vít tựa trên mặt phẳng. Gờ ở mặt đối diện đã được cắt phẳng.
- Bốn lỗ bắt horn đĩa cũ quanh tâm ở mỗi khớp đã được khôi phục thành mặt liền. Giữ đường tiếp cận vít tâm servo.

Đã xuất lại và kiểm tra lưới kín cho 14 mẫu STL để in. Riêng `torso_bottom.stl` được xuất từ STEP v12, với khe Ø0,05 mm tại tám cạnh mà lưới cũ có bốn tam giác gặp nhau. Các STL vòng bi, servo và vít là mô hình linh kiện mua sẵn.
