# R17 · Nạp, hiệu chỉnh và chạy thử xe STM32

## R17.14 · Bàn giao từ A* sang chế độ qua cổng

- Sau khi kết thúc đoạn A* cuối, firmware có thể bàn giao trong vùng **65 < Y ≤ 95 mm**, lệch tối đa **25 mm** so với tâm hành lang cổng đã chọn. Điều kiện kèm theo là hành lang thẳng từ vị trí hiện tại ra đích thông với vật cố định và vật A* đã ghi nhận.
- Trong bước bàn giao và khi kiểm tra đường thẳng qua cổng, thay ngưỡng A* **74 mm** quanh T16 bằng ngưỡng cổng **70 mm**, đo từ tâm trục bánh đến cạnh hoặc góc vật cản. Có thể xem cấu hình tại `ROBOT_R164_GATE_T16_CLEARANCE_MM` trong `Inc/robot_config.h`. Bộ điều khiển qua cổng căn về **−90°** trước khi tiến ra ngoài.

## R17.13 · Tăng khoảng hở của tuyến A* qua T15 và T17

- Khi lập đường vòng, A* chừa tối thiểu **85 mm** quanh T15 và T17, tính từ tâm trục bánh đến cạnh hoặc góc vật cản. Khi kiểm tra các đoạn xe sắp chạy, ngưỡng quanh hai vật này là **70 mm**. Hai giá trị nằm trong `Inc/robot_config.h`.
- Khi cần lập lại đường từ một vị trí nằm giữa hai ngưỡng, A* kiểm tra đoạn nối tới ô lưới đạt khoảng hở lập đường. Từ ô đó, các đoạn còn lại dùng ngưỡng 85 mm quanh T15 và T17.
- Khi dùng lại dữ liệu lần xe dừng tại **(1565,1; 533,8) mm**, tuyến A* đi qua **(1625; 475) mm**, rồi đến điểm vào cổng **(1575; 75) mm**. Khoảng cách danh định gần nhất tới T15 và T17 lần lượt là khoảng **101 mm** và **96 mm**. Đây là kết quả kiểm tra phần mềm. Khi thử trên sân, mở tab Dynamic để xem tuyến, kiểm tra khoảng hở ở hai góc và xác nhận `FINISH_REACHED`.

## R17.12 · Tuyến R17.6.1, cua W3 nâng cao và A* R17.10

- Bản đồ vật cản tĩnh, vùng U, vị trí xuất phát, tuyến S → W1 → W2 và bộ hợp nhất góc gyro–encoder lấy từ R17.6.1. Giữa W2 và W4, cua W3 có bán kính 105 mm và ra đoạn ngang Y=900 mm trước khi hạ về tuyến cũ tại W4. Trên bản đồ, khoảng cách nhỏ nhất từ tâm trục bánh đến cạnh T9 tăng từ 75 mm lên khoảng 94 mm. Khoảng cách đến T11 là 75 mm.
- Phần lập và bám đường vòng lấy từ R17.10. A* xét các cửa hợp lệ, đánh giá chiều dài và chi phí quay, dùng vùng vật ngẫu nhiên 150 × 150 mm với khoảng hở 85 mm. Khi quay, xe dùng gyro để điều khiển góc. ToF gần khi tiến giảm tốc, SW2, IR biên và các kiểm tra lỗi cảm biến vẫn hoạt động.
- Ngưỡng chênh góc tích lũy của R17.11 là 12° trong chế độ chạy liên tục. Dùng Mission Monitor từ thư mục `PC_BLE` trong bản này để xem tuyến W3 đã cập nhật.

## Lịch sử R17.6 · Tiếp tục bám đường khi ToF hụt tia

- Khi cả ba ToF vẫn gửi gói đúng hạn, một mẫu không hợp lệ của bất kỳ tia nào không tự giảm tốc, dừng hay đưa xe vào `RECOVERY`. Quy tắc áp dụng khi bám tuyến danh định, đi thẳng và quay theo A*, và khi ra cổng. Đoạn thẳng danh định đặt 24 RPM. A* giữ cấu hình tốc độ riêng cho đoạn thẳng, quay và qua cổng.
- Mẫu hợp lệ vẫn dùng để phát hiện vật gần, giảm tốc hoặc dừng. Nếu đã có cảnh báo vật gần, mẫu hụt tiếp theo không tự xóa cảnh báo. Mẫu lỗi vẫn xuất hiện trong log, và A* chỉ dùng mẫu hợp lệ để ghi vật mới. Đoạn đường đang thực thi tiếp tục dựa trên bản đồ, encoder và gyro.
- ToF ngừng gửi gói quá 400 ms hoặc bị offline vẫn kích hoạt khôi phục kết nối. Các kiểm tra gyro, pose, IR và SW2 vẫn áp dụng. Khi mất mẫu giữa, xe chỉ phát hiện vật mới trước mũi sau khi ToF trả lại số đo dùng được.

## Cập nhật R17.5 · Bù ToF và kéo dài đường qua đích

- Mẫu hợp lệ của ToF trái, giữa, phải được trừ lần lượt **21, 29, 18 mm**, theo phép đo ở 100, 200 và 300 mm. Số đã bù dùng cho dừng gần, chiếu tia và A*. Trong `live.csv`, các cột `*_raw_mm` giữ số đo gốc. Các cột `left_mm`, `front_mm`, `right_mm` ghi số đã bù của mẫu tốt gần nhất. Giá trị bù nằm trong `Inc/robot_config.h`.
- Với tuyến danh định và tuyến vòng A*, xe ra lệnh dừng khi tâm trục bánh đạt **Y ≤ −165 mm** tại cổng, thêm **100 mm** so với bản trước. Đường tham chiếu trên map kết thúc ở Y = −175 mm. Chuẩn X, góc và các kiểm tra ToF, gyro, SW2 vẫn áp dụng. Vùng nhận vạch đích kéo đến Y = −100 mm và chỉ có hiệu lực trong lúc qua đúng cổng.
- Khi thử, mở Mission Monitor từ thư mục `PC_BLE` trong ZIP này. Chừa đủ sàn bằng và khoảng trống sau vạch. Kiểm tra ngoài sân rằng đuôi xe đã qua vạch và trên monitor rằng trạng thái cuối là `FINISH_REACHED`.

## Lịch sử R17.4 · Hụt tia ToF trước W5

- Sau khi chờ do `RANGE_STALE` trên tuyến danh định, xe có thể chạy lại khi ToF giữa có ít nhất hai mẫu mới hợp lệ, khoảng cách trên 110 mm, hành lang thông và các điều kiện đứng yên, gyro, IR, SW2 đạt. Hai ToF bên cần còn gửi gói và vẫn được dùng để giảm tốc khi thấy vật gần. Khôi phục kết nối cảm biến và chuyển động do A* điều khiển vẫn dùng đủ ba ToF.
- Ở đoạn tiến vào W5, ToF giữa trả đều gói có trạng thái 2 hoặc 4 có thể kích hoạt một quãng bò giới hạn. Điều kiện gồm số đo giữa hợp lệ gần nhất từ **160 mm**, hai tia bên mới và trên **60 mm**, pose và hành lang phù hợp. Xe dùng tối đa **6 RPM**, với ngân sách **35 mm hoặc 5 giây** tính từ lần cấp phép đầu tiên trong lượt. Nếu vẫn mất số đo khi hết giới hạn, xe vào `RECOVERY`. Tốc độ danh định là **24 RPM**.
- Để kiểm tra đúng ca từng lỗi, chạy một lượt sân tĩnh với `ROBOT_COURSE_ASTAR=0U`. Trong `live.csv`, mẫu `front_valid=0` cùng `nav_state=1` và RPM đặt khác 0 quanh W5 cho biết xe đang bò với giới hạn. Khi hết giới hạn mà chưa có tia, `motion_state=6` và RPM về 0. Các mẫu lỗi vẫn hiện nguyên trạng trong log.

## Cập nhật R17.3 · Xác nhận ToF, tốc độ A* và đèn PC13

- Firmware và Mission Monitor dùng số đo ToF đã có trong project bạn gửi. Track là 86 mm, bán kính bánh 17 mm, CPR trái/phải là 2785/2771, mục tiêu trong sân/qua cửa là 24/15 RPM.
- Điểm mới cần ba mẫu hợp lệ trong phạm vi **200 mm tính từ tâm quang của từng ToF**. Phản xạ gần vật tĩnh trong vùng 60 mm được giữ như điểm nghi ngờ. Một cụm điểm mới cùng khu vực cần nằm ngoài vùng đó và được nhìn từ góc chênh ít nhất 15°. Firmware giữ tối đa một khối ngẫu nhiên trong mỗi lượt.
- Ngưỡng dừng trước 100 mm dùng số đo trực tiếp của ToF giữa. Khi kiểm tra cú quay A*, firmware chiếu điểm đo theo vị trí và góc lắp để kiểm tra vùng quét quanh tâm trục bánh. Cú quay đang `HOLD` tiếp tục sau **300 ms** liên tục khi cả ba mẫu còn mới, vùng quét thông và hệ thống cho phép quay. Mẫu lỗi làm lại thời gian xác nhận. Thời gian thoát `HOLD` mặc định 2,5 giây vẫn áp dụng cho lệnh đi thẳng. Ngưỡng dừng ToF, IR và SW2 vẫn áp dụng.
- Đoạn né thẳng có thể lên **24 RPM** như tuyến danh định khi ToF giữa đọc từ **230 mm** trở lên, hai ToF bên đọc trên **60 mm** và cả ba mẫu còn mới. Khi chưa đủ khoảng trống để chạy nhanh, tốc độ đoạn né thẳng giới hạn 12 RPM. Cú quay A* giới hạn 12 RPM hoặc 6 RPM khi chỉ được quay chậm. Cổng đích vẫn do bộ điều khiển qua vạch xử lý.
- A* thực hiện từng phần khi xe đứng yên. Mission Monitor hiển thị `PLANNING` trong lúc tìm. Bộ lập đường dùng cùng cây tìm kiếm để kiểm tra các cửa đích khác nếu cần.
- PC13 tắt lúc hiệu chỉnh và sáng khi cảm biến báo READY. Bấm rồi nhả SW1, đèn nháy khoảng 1 giây. Xe chỉ xuất phát khi đã đếm đủ và SW1 đã nhả ổn định 100 ms. SW2 hoặc mất điều kiện xuất phát hủy đếm. PC13 mặc định sáng mức thấp. Nếu board có LED sáng mức cao, đổi `R17_LED_ON` thành `GPIO_PIN_SET` trong `Src/robot_app.c`.

**Nạp bản này:** Giải nén riêng và import thư mục `Xe_do_duong_STM32_R17` qua **File → Import → Existing Projects into Workspace**. Nếu workspace đã có project R17 cùng tên, mở workspace khác. Chọn **Clean → Build** và nạp ELF vừa tạo.

**Thử lần đầu:** Kê bánh để kiểm tra đèn và SW1, rồi chạy sân tĩnh hai hoặc ba lượt với A* bật. Kỳ vọng `hit_count=0`, `replans=0` và `FINISH_REACHED`. Sau đó thêm một khối ngẫu nhiên chắn tuyến để kiểm tra `hit_count` chuyển 0 → 1, `PLANNING`, `PLAN_READY` và xe đi vòng. Lưu `live.csv` cùng `dynamic.csv`. Cột `max_update_ms` của log động giúp đo thời gian xử lý lâu nhất giữa hai lần trả quyền cho vòng lặp chính.

## 1. Tuyến và cách đặt xe

Hệ tọa độ dùng milimét. Góc dưới trái của sân là `(0,0)`, X tăng sang phải, Y tăng vào sân và chiều góc dương là ngược kim đồng hồ.

| Mốc | Tọa độ dựng tuyến (mm) | Xe làm gì |
| --- | --- | --- |
| S | (300, −50) | Đặt tâm trục bánh, hướng thẳng vào sân theo +Y |
| W1 | (425, 275) | Đi chéo từ S sau một lần xoay phải khoảng 21° |
| W2 | (425, 575) | Bám cung nối, qua mốc với hai bánh chạy tới |
| W3 | (548, 880) | Marker giữa cua mới, bo lên đoạn ngang Y=900 rồi hạ về W4 |
| W4 | (825, 875) | Bo sang đoạn chéo |
| W5 | (1275, 675) | Bo vào đoạn dài đi xuống, bỏ lượt rẽ W6–W7–W8 |
| Đích | (1332, −175) | Cắt vạch ở khoảng X=1320 rồi hãm khi Y ước lượng ≤ −165 mm |

Các W trong bảng là đỉnh dựng tuyến, riêng W3 ghi tọa độ marker trên cung bo. Tuyến danh định dài khoảng 2,598 m. Phần mềm dự phòng vùng quét xe bán kính 50 mm cộng phần hở, dù đường kính khung nhóm báo là 95 mm. Vật cản tĩnh và vùng U lấy từ bản R17.6.1. Tuyến danh định có khoảng cách từ tâm đến vật cản sát nhất khoảng 75 mm. Đối chiếu kích thước sân và vị trí khối thực với map trước khi lấy số này làm mốc.

1. Dán một thước giấy hoặc đánh dấu tạm trên sân tập ở X=300 mm, tính từ góc dưới trái.
2. Dùng đường thẳng song song +Y. Đặt **tâm đường nối hai bánh** ở Y=−50 mm, mũi nhìn theo đường thẳng. Thân, đầu cảm biến và bánh cần nằm sau vạch như luật thi. Thực hành đặt lại xe ở mốc này đến khi độ lặp tốt, mục tiêu ban đầu là sai số dưới 5 mm và khoảng 1°.
3. Đặt xe yên rồi cấp nguồn hoặc reset. Chờ MPU và ba ToF ổn định. Bấm SW1 một lần. SW1 là mốc gốc odometry, còn góc 90° đến từ cách bạn căn xe. Chương trình xoay phải khoảng 21° rồi bám tuyến.
4. Muốn làm lại lượt tập, dùng SW2 để dừng nếu xe còn chạy, đặt lại xe ở S rồi reset. Bấm SW1 giữa sân sẽ đặt sai mốc của bản đồ.

## 2. Kiểm tra cơ khí, dây và cảm biến

1. Siết hai động cơ, đánh dấu mỗi bánh và kiểm tra bánh đảo hoặc quệt khung. Đo đường kính ngoài của bánh, bề rộng toàn bộ xe và khoảng cách **tâm mặt lăn trái đến tâm mặt lăn phải**. Giá trị đang dùng là đường kính 34 mm và track 86 mm. Với bánh rộng khoảng 7 mm, riêng cụm bánh có bề rộng khoảng 93 mm nếu track đúng 86 mm. Đo cả chi tiết nhô ra và khoảng cách lớn nhất từ tâm trục bánh đến mép thân.
2. Giữ cách nối HC-05 bằng bốn jumper đã chạy ổn định. Giữ bằng chốt hoặc dây rút để đầu cắm không kéo mạch khi xe rung. Theo luồng telemetry, **PA9 TX của STM32 đi vào RXD của module**. Nếu giữ chân TXD module thì nối sang PA10 như dây đã thử. Đối chiếu VCC với đúng breakout đang dùng và nối chung GND. Điện áp UART đã dùng trong project là mức logic STM32. Tắt nguồn trước khi đổi dây hoặc chỉnh vị trí cảm biến.
3. Kê xe để bánh tự do hoặc ngắt nguồn motor theo cách nguồn của mạch bạn cho phép. Bật logic, vào Live Expressions hoặc Mission Monitor. Đưa miếng bìa trắng phẳng vào từng hướng và kiểm tra chỉ số trái, giữa, phải phản ứng đúng. Thử từng ToF ở 100, 200, 300 mm, đo từ **mặt phát/thu** tới bìa, giữ bìa vuông góc với hướng tia. Ghi số đo và tuổi mẫu. Kiểm tra lại hướng nhìn, bìa, độ cao cảm biến và cáp nếu kết quả nhảy.
4. Đưa băng đen dưới từng cảm biến IR. Kiểm tra trắng đọc 0, đen đọc 1 ở `robot_telemetry.line_left` và `robot_telemetry.line_right`. Làm trên đúng mặt sân, độ cao và ánh sáng dự kiến. Ở S khi xe đứng yên, cả hai phải đọc trắng. Khi xe đi thử qua vạch, xem IR và `front_valid` đồng thời để xác định nguồn dừng.
5. Trong lúc đọc Bluetooth, để xe yên rồi thử rung nhẹ dây khi bánh kê lên. Ghi `robot_telemetry.r15.i2c_failures` ở đầu và cuối, xem `gyro_sample_count` vẫn tăng và ba ToF vẫn cập nhật. Chạy thử chức năng ngắt bằng SW2 ở tốc độ thấp. Nếu cảm biến mất mẫu khi nối Bluetooth, sửa dây/nguồn trước khi đánh giá thuật toán.

### Đo vị trí lắp ba ToF

1. Đặt xe lên đường kẻ, nhìn từ trên xuống. Dùng trung điểm giữa hai tâm bánh làm O, đặt một trục hướng mũi và một trục ngang. Dùng thước đo từ O tới **tâm quang** theo hai thành phần. `forward_mm` dương về mũi. `left_mm` dương về trái, âm về phải. Không dùng khoảng cách chéo từ O tới cảm biến làm giá trị `forward_mm`.
2. Đo góc của trục quang với hướng mũi. Bên trái dương, bên phải âm. Project dùng các giá trị đo sau:

| ToF | Tiến (mm) | Trái (mm) | Góc |
| --- | ---: | ---: | ---: |
| Trái | 45 | +30 | +31° |
| Giữa | 55 | 0 | 0° |
| Phải | 45 | −30 | −31° |

3. Điền số đo vào chín macro `ROBOT_COURSE_{LEFT,FRONT,RIGHT}_{FORWARD_MM,LEFT_MM,ANGLE_DEG}` trong `Inc/continuous_course_config.h`. Chép cùng số vào `PC_BLE/sensor_mounts.json` và đặt `"calibrated": true` sau khi đã đo đủ. Header điều khiển cách STM32 chiếu tia. JSON điều khiển tia hiển thị trên PC.
4. Đặt bìa ở khoảng 200–300 mm trước từng tia. Trên map, kiểm tra đầu tia nằm trên mặt bìa theo tọa độ bạn đo. Nếu mặt bìa đúng nhưng tia hiển thị lệch sang bên, kiểm tra dấu của `left_mm`, góc và thứ tự L/F/R trước khi sửa phần điều khiển motor.

## 3. Import, build và nạp trên STM32CubeIDE

1. **Extract All** ZIP vào thư mục riêng, ví dụ `D:\Nhung\R17`. Trong thư mục con `Xe_do_duong_STM32_R17` cần thấy `.project`, `.cproject`, `Src`, `Inc`, `Drivers`, `Startup` và `PC_BLE`.
2. Chọn **File → Import → General → Existing Projects into Workspace**, chọn **Select root directory**, trỏ vào thư mục vừa giải nén. Tick **Xe_do_duong_STM32_R17**, rồi **Finish**.
3. Mở `Inc/continuous_course_config.h`. Để buổi thử đầu chỉ chạy đường danh định, đặt `ROBOT_COURSE_ASTAR 0U`. Giữ `ROBOT_CONTINUOUS_COURSE 1U`. Sửa các số đo ToF nếu đã có. Sau lượt cơ bản đổi A* về `1U`, **build và nạp lại**.
4. Chọn project rồi **Project → Build Configurations → Set Active → Debug**, **Project → Clean…**, sau đó **Build Project**. Kiểm tra console có `0 errors` và vùng RAM/FLASH không báo overflow. Project đã có cấu hình tối ưu kích thước và LTO. Giữ các cờ này khi build.
5. Nối ST-LINK với SWDIO, SWCLK, GND và điện áp tham chiếu đúng của mạch. Giữ bánh nhấc khỏi sàn khi nạp lần đầu. Chọn **Run As → STM32 C/C++ Application** để nạp. Nếu dùng nút **Debug**, bấm **Resume (F8)** sau điểm dừng ban đầu, rồi đọc **Live Expressions** khi MCU chạy. Làm lượt chạy trên sàn với Mission Monitor để xe không bị giữ bởi breakpoint. Build/nạp bằng ELF do chính CubeIDE vừa tạo trong `Debug`.
6. Ở chế độ Debug thêm các biểu thức dưới đây. Đặt hiển thị số thập phân cho trường `uint8_t` nếu giao diện còn in ký tự.

| Biểu thức | Kỳ vọng |
| --- | --- |
| `v53c1_snapshot.route_valid` | 1 sau boot |
| `robot_telemetry.r15.state` | 7 khi READY |
| `v53c1_snapshot.phase` | 16/17 lúc căn góc, 18 lúc bám tuyến, 19 lúc hãm cuối tuyến mặc định |
| `v53c1_snapshot.state` | 1 chờ, 2 chạy, 4 lỗi, 7 qua cổng trong nhánh né, 8 hoàn thành |
| `r162_snapshot.execute`, `r162_snapshot.anchored` | Khi A* bật, cả hai là 1 sau SW1 |
| `r162_snapshot.hit_count`, `replans`, `owns` | Có thể tăng hit khi vật cản ở bên. `owns=1` khi A* tiếp quản |
| `robot_telemetry.r15.i2c_failures`, `v53c1_snapshot.failure_motion_reason` | Chụp trước và sau phép thử để xác định lỗi cảm biến hay dừng chuyển động |

## 4. Mở Mission Monitor và lưu log trên Windows

Mở CMD hoặc PowerShell. Đổi đường dẫn ví dụ thành đường dẫn thật. Dùng MAC đã kết nối được trước đây. Có thể chạy `--scan` khi cần xác nhận MAC BLE.

**CMD**

```bat
cd /d "D:\Nhung\R17\Xe_do_duong_STM32_R17\PC_BLE"
py -m pip install -r requirements_web.txt
py monitor_hc05.py --scan
py web_gui.py --mac 96:03:A3:0E:B0:C1 --uuid FFE1
```

**PowerShell**

```powershell
Set-Location "D:\Nhung\R17\Xe_do_duong_STM32_R17\PC_BLE"
py -m pip install -r requirements_web.txt
py monitor_hc05.py --scan
py web_gui.py --mac 96:03:A3:0E:B0:C1 --uuid FFE1
```

Chờ trình duyệt mở `http://127.0.0.1:8000`. Mỗi lần chạy tạo một thư mục `PC_BLE/logs/R17_...` chứa live, waypoints, config, dynamic, sự kiện và dữ liệu bám tuyến. Dừng script bằng Ctrl+C sau phép thử. Để phát lại cùng version bản đồ, dùng `py web_gui.py --replay "logs\R17_..."`. Nếu dùng module phát BLE đã chạy các lần trước thì giữ UUID FFE1. Công cụ này đọc BLE GATT, còn tên module và cấu hình UART ở xe không cần đổi để dùng bản R17.

## 5. Hiệu chỉnh odometry và tốc độ theo thứ tự

1. **Chiều quay motor và encoder.** Khi quay tay mỗi bánh theo chiều xe tiến, riêng `robot_telemetry.left_ticks` hoặc `right_ticks` phải tăng. Hai bánh cùng đi tới thì cả hai đều tăng. Sửa `ROBOT_ENCODER_LEFT_POLARITY` hoặc `ROBOT_ENCODER_RIGHT_POLARITY` nếu ký hiệu sai. Khi có lệnh chạy tới mà bánh thật quay lùi, kiểm tra dây motor và macro `ROBOT_MOTOR_*_POLARITY`. Trên Mission Monitor, quay thử xe sang trái khi đứng yên để kiểm tra gyro tăng theo góc CCW, đảo dấu `ROBOT_GYRO_SIGN` chỉ khi đã xác định nó ngược.
2. **Counts trên một vòng bánh.** Kê xe, đọc tick đầu, xoay mỗi bánh đúng 5 vòng về trước rồi đọc lại. Lặp 3 lần. Lấy trung bình độ tăng chia 5 cho mỗi bánh. Giá trị của project là 2785 trái, 2771 phải. Ví dụ trái ghi 13.925 tick thì CPR trái = 2785. Chỉnh `ROBOT_ENCODER_LEFT_CPR` và `ROBOT_ENCODER_RIGHT_CPR` nếu vừa thay motor/encoder hoặc số lặp lại cho thấy khác. Sau thao tác quay tay, đặt xe ở S và reset để thử chạy.
3. **Đường kính lăn hiệu dụng.** Trên mặt sàn thi, đánh dấu một đường thẳng 500–1000 mm và lăn xe cho hai bánh quay tự do với phần điều khiển motor tắt. Ghi tick mỗi bánh giữa hai mốc. Với CPR đã đo, quãng đường mỗi bánh là `π × D_cũ × Δtick / CPR`. Tính trung bình hai bánh là `D_odom` (quãng đường). Đường kính hiệu dụng mới là `D_cũ × D_thực / D_odom`. Ví dụ dùng 34 mm, xe thực đi 1000 mm còn odometry tính 980 mm, đường kính hiệu dụng khoảng 34,69 mm và `ROBOT_WHEEL_RADIUS_M = 0.01735f`. Đo vài lượt mỗi chiều, chỉ đổi khi sai lệch lặp lại.
4. **Track hiệu dụng.** Đặt xe trên đúng sàn, dùng tờ giấy có mốc 0°/90° hoặc video chụp từ trên. Giữ MPU yên lúc bật. Thực hiện vài lần quay trái và phải, đo góc thật. Từ tick hai bánh và bán kính đã đo, tính `b = |s_phải − s_trái| / |góc_thật_rad|`. Với 90°, góc là `π/2`. Nếu chỉ so sánh góc **encoder thuần** với góc thật, công thức tương đương là `b_mới = b_cũ × |góc_encoder| / |góc_thật|`. Dùng `heading_encoder_rad`, kiểm tra chênh lệch ở phần quay, vì góc hợp nhất đã chịu ảnh hưởng của MPU. Sau đổi `ROBOT_WHEEL_BASE_M`, build/nạp lại và kiểm tra lần xoay vào sân khoảng 21° bằng mốc vật lý.
5. **MPU6050.** Reset ở S và giữ xe đứng yên đến READY. Dùng video hoặc thước góc đối chiếu góc gyro riêng `heading_gyro_rad` với góc thật khi quay một góc đủ lớn. Kiểm tra dấu và độ lệch lặp lại trước khi đổi `ROBOT_GYRO_SCALE`. Offset lúc boot do firmware tự lấy. Nếu gyro trôi khi xe đứng yên hoặc `i2c_failures` tăng, xử lý kết nối và nguồn trước khi hiệu chỉnh tỷ lệ.
6. **Bám cung và RPM.** Chạy 3 lượt chưa có khối ngẫu nhiên với cùng cách đặt S. Nhìn `left/right_rpm` và `left/right_target_rpm` trong log. Trên cung, bánh trong chậm hơn, bánh ngoài nhanh hơn và cả hai có mục tiêu tiến. Kiểm tra bằng video từ trên ở W1, W3, W5 và sát vùng U. Mục tiêu thử ban đầu là sai lệch ngang vật lý dưới khoảng 10 mm ở các đoạn chật. Nếu xe lắc hoặc bánh trong không bò được, giữ nguyên hệ số encoder/gyro đã đo và thử `ROBOT_COURSE_CRUISE_RPM` 14–15 RPM. Đổi từng giá trị, so sánh cùng đoạn và cùng pin. `ROBOT_COURSE_LOOKAHEAD_MM` bắt đầu ở 42 mm. Chỉ thử giảm/tăng 3–5 mm sau khi xác định dao động hay cắt cua từ video. Đừng đánh giá cung dựa duy nhất vào tọa độ xe tự ước lượng.

## 6. Thử lần lượt với và không có khối

1. Với A* để `0U`, chạy sân tĩnh. Xác nhận lần xoay đầu, đường chéo S → W1, các cung qua W2–W5, và xe đi thẳng qua mép sân phía đích. So sánh video với map và xem `COURSE_TRACK` ở các marker.
2. Bật A* về `1U`, nạp lại. Lặp lại sân tĩnh. `execute=1` và `anchored=1` sau SW1. `replans` nên bằng 0 nếu sân đúng map và đo ToF tốt. Kiểm tra toàn thân đã qua vạch bằng mốc vật lý khi GUI báo `FINISH_REACHED`.
3. Đặt **một** khối 100 × 100 mm tại vị trí tập trong góc phải hoặc ô đích, cho khối chắn tuyến nhưng còn lối khác. Ghi (X, Y) thực và quay video. Xe có thể giảm tốc khi tia nghi ngờ. Khi khối được xác nhận cắt hành lang, xe dừng chờ encoder đứng yên, rồi tìm đường A* trên lưới 50 mm. Đối chiếu `hit_count`, `goal_x` và **RPM đặt** trong Mission Monitor.
4. Thử từng vị trí đánh dấu khi có sân chính thức. Nếu chưa có vị trí thì thử ít nhất hai khối chắn đường ở đoạn góc phải và cổng. Đặt thêm một ca khối nằm bên lề để xem xe có cần tiếp quản hay chỉ quan sát. Với mỗi vị trí, reset xe tại S và thử lại 3 lần. Dùng `dynamic.csv` xem `plan_serial`, `hit_count`, `goal_x`, `reason`, cùng `live.csv` xem pose, ToF, tốc độ và trạng thái.
5. Nếu nghi ngờ xe chưa ra hết đích, đánh dấu Y=−165 mm bên ngoài **sân tập** và quay ngang vạch để đối chiếu vị trí trục bánh, đuôi xe và Y trong log. Xem ToF trước có tiếp tục đọc hợp lệ, và xem `FINISH_REACHED` có xuất hiện không.

| Dấu hiệu | Kiểm tra trước |
| --- | --- |
| SW1 bấm mà chưa chạy | `route_valid`, `r15.state`, start mask, IR đang trên vạch, ToF trước và SW2 |
| Chạy danh định nhưng chạm vật hoặc lệch dần | Cách đặt tâm/góc ở S, CPR, đường kính lăn, track và gyro |
| `HOLD` hoặc `RECOVERY` | ToF trước, tuổi mẫu, trạng thái nav, `sensor_cause` và `i2c_failures` |
| `POSE_PATH_UNSAFE` | So video với tâm ước lượng và bề mặt sân, kiểm tra tham số odometry và tọa độ tĩnh |
| A* báo `NO_PATH` hoặc `BAD_POSE` | Tọa độ điểm đo, bao chặn của khối, sai pose hiện tại và độ hở sân thực |
| A* báo `FRONT_BLOCKED` hoặc `SIDE_BLOCKED` | Đối chiếu ảnh tại thời điểm dừng với tia tươi và khoảng vật lý, xem kết quả lắp ToF |
| Qua vạch bằng mắt nhưng thiếu `FINISH_REACHED` | X và Y ước lượng, tuổi ToF, IR và góc tại cổng. Với tuyến danh định, cửa ở gần X=1320 và ngưỡng Y=−165 mm |

Hành trình dựa trên odometry tính từ S. W2 là marker bám tuyến. Sau khi định vị đúng ở S, sai số bánh, trượt và gyro vẫn có thể tích lũy. Mô phỏng máy tính dùng khối và tia lý tưởng. Bốn vị trí bốc thăm thực tế và tính lặp của xe cần được nghiệm thu trên sân.

### Kiểm tra khi đóng gói

- R17.12 được build bằng ARM GCC 14.2.1 với linker STM32F103C8 và cờ tối ưu kích thước. Mô phỏng kiểm tra tuyến danh định, nhiều vị trí khối chắn tuyến, SW2 khi lập đường và mất gói ToF. Các phép thử dùng mô hình, chưa chạy trên xe thật.
- `SETUP_DYNAMIC.bat` và `calibrate_r163.py` thuộc chế độ R16.7 dùng mốc W2. Với R17, chỉnh thông số theo mục 2 và 5.
