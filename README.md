# Xe tự hành dò đường | STM32

Dự án môn **Nhập môn Hệ thống nhúng**: thiết kế và lập trình xe tự hành hai bánh chủ động, nhận biết vật cản bằng ba cảm biến khoảng cách VL53L0X, ước lượng vị trí bằng encoder và MPU6050, bám tuyến danh định và lập lại đường bằng **A\*** khi phát hiện vật cản ảnh hưởng tới hành lang di chuyển.

Firmware chạy trên **STM32F103C8T6 (Blue Pill)**. Chương trình giám sát trên máy tính nhận dữ liệu qua **BLE GATT**, hiển thị trạng thái trên Web GUI và lưu các bản ghi CSV để phân tích thực nghiệm.

## 1. Chức năng đã triển khai

- Điều khiển hai động cơ DC qua **TB6612FNG** bằng PWM, có bộ điều khiển PI tốc độ cho từng bánh.
- Đọc encoder hai bánh để ước lượng vận tốc, quãng đường và vị trí tương đối (odometry).
- Đọc gyro trục Z của **MPU6050**, hiệu chuẩn offset và kết hợp với encoder để ước lượng hướng xe.
- Quản lý **ba VL53L0X** trên một bus I2C bằng chân XSHUT và địa chỉ riêng cho từng cảm biến.
- Kiểm tra tính hợp lệ và độ mới của dữ liệu cảm biến; xử lý dừng an toàn và khôi phục lỗi I2C/cảm biến theo các điều kiện firmware.
- Bám tuyến liên tục với các đoạn thẳng và đường cong, sau đó điều khiển xe qua cổng đích.
- Phát hiện vật cản chưa có trong bản đồ, cập nhật vùng cản và lập lại đường bằng **A\*** trên lưới hai chiều.
- Truyền telemetry bằng khung **RBT5** qua UART và module BLE; Web GUI nhận dữ liệu, hiển thị bản đồ, trạng thái, tuyến và lưu nhật ký.
- Phát lại phiên chạy đã ghi để phân tích mà không cần kết nối xe.

## 2. Phần cứng
| Thành phần | Cấu hình trong dự án | Vai trò |
| --- | --- | --- |
| Vi điều khiển | STM32F103C8T6, Blue Pill | Điều khiển trung tâm |
| Động cơ | 2 động cơ DC có encoder | Chuyển động vi sai |
| Driver | TB6612FNG | Điều khiển chiều quay và PWM |
| Đo khoảng cách | 3 × VL53L0X, trái, trước, phải | Phát hiện vật cản |
| Cảm biến quán tính | MPU6050 | Đo vận tốc góc quanh trục Z |
| Phát hiện biên | 2 tín hiệu IR | Kiểm tra vạch/biên |
| Giao tiếp | Module UART sang BLE GATT | Gửi telemetry về máy tính |
| Nạp và debug | ST-LINK, giao tiếp SWD | Nạp firmware và theo dõi biến |

### 3. Các kết nối chính
Bảng này phản ánh file `Inc/main.h`, `Src/tim.c`, `Src/robot_app.c` và cấu hình `.ioc`. Một số chân được cấu hình trực tiếp trong mã C sau khi sinh project từ CubeMX.
| Chức năng | Chân STM32 |
| --- | --- |
| I2C1 SCL / SDA | PB6 / PB7 |
| Encoder bánh phải, TIM2 CH1 / CH2 | PA0 / PA1 |
| Encoder bánh trái, TIM3 CH1 / CH2 | PA6 / PA7 |
| PWM động cơ, TIM4 CH3 / CH4 | PB8 / PB9 |
| Driver AIN1 / AIN2 | PB0 / PB1 |
| Driver BIN1 / BIN2 | PB11 / PB10 |
| VL53L0X XSHUT trái / trước / phải | PB3 / PA15 / PA12 |
| USART1 TX / RX | PA9 / PA10 |
| Nút SW1 / SW2 | PA3 / PA5 |
| IR trái / phải | PB15 / PB14 |
| LED trạng thái trên board | PC13 |
Không cấp nguồn cho động cơ từ chân GPIO của STM32. Kiểm tra chung mass, nguồn driver, mức điện áp và thứ tự dây theo sơ đồ lắp thực tế trước khi cấp nguồn.

## 4. Cấu hình firmware R17.14
| Thông số | Giá trị |
| --- | ---: |
| SYSCLK | 72 MHz |
| I2C1 | 100 kHz |
| USART1 | 38.400 baud |
| PWM TIM4 | 1 kHz |
| Bán kính bánh xe trong odometry | 17 mm |
| Khoảng cách hiệu dụng giữa hai bánh | 86 mm |
| Encoder trái / phải | 2.785 / 2.771 count/vòng |
| Chu kỳ cập nhật odometry | 20 ms |
| Chu kỳ thăm dò ToF | 5 ms |
| Ngưỡng dữ liệu ToF quá hạn | 400 ms |
| Ngưỡng dừng ToF phía trước | 100 mm |
| Tốc độ bám tuyến đặt | 24 RPM |
| Tốc độ qua cổng đặt | 15 RPM |
| Giới hạn điều khiển PWM | 400‰ |
| Kích thước lưới bản đồ | 36 × 24 ô |
| Cạnh một ô | 50 mm |
| Bán kính bao thân xe trong mô hình | 50 mm |

## 5. Kiến trúc điều khiển
flowchart TD
    Sensors["3 VL53L0X · MPU6050 · Encoders · IR"] --> Input["Thu mẫu và kiểm tra dữ liệu"]
    Input --> Pose["Odometry và ước lượng hướng"]
    Input --> Obstacle["Phát hiện vật cản và giám sát an toàn"]
    Pose --> Course["Bám tuyến danh định"]
    Obstacle --> Course
    Obstacle --> Astar["Cập nhật vật cản · lập đường A*"]
    Astar --> Motion["Thực thi đoạn đường và qua cổng"]
    Course --> Motion
    Motion --> PI["PI tốc độ trái / phải"]
    PI --> Motor["PWM · TB6612FNG · Động cơ"]
    Pose --> Telemetry["RBT5 · UART DMA · BLE"]
    Obstacle --> Telemetry
    Motion --> Telemetry
    Telemetry --> PC["Python · Web GUI · CSV"]

## 6. Cấu trúc repository
```text
Xe_do_duong_STM32_R17/
├── .project, .cproject           # Cấu hình project STM32CubeIDE
├── Xe_do_duong_STM32_R17.ioc     # Cấu hình STM32CubeMX
├── Inc/                           # Header ứng dụng, tham số hiệu chỉnh
│   ├── robot_config.h
│   ├── continuous_course_config.h
│   └── ...
├── Src/                           # Chương trình và các module điều khiển
│   ├── main.c
│   ├── robot_app.c
│   ├── laser_backend.c
│   ├── odometry.c
│   ├── sensor_fusion.c
│   ├── continuous_course.c
│   ├── r162_dynamic.c
│   ├── path_planner.c
│   ├── motor_control.c
│   ├── wheel_speed_pi.c
│   ├── r14_telemetry.c
│   └── ...
├── Drivers/                       # HAL, CMSIS, VL53L0X API
├── Startup/                       # Mã khởi động Cortex-M3
├── PC_BLE/                        # Phần mềm giám sát và phân tích log
│   ├── monitor_hc05.py           # Thu BLE và giải mã RBT5
│   ├── web_gui.py                # Web GUI và phát lại dữ liệu
│   ├── web_model.py
│   ├── analyze_run.py
│   ├── web/                      # HTML, CSS, JavaScript
│   ├── map.json
│   ├── sensor_mounts.json
│   ├── requirements.txt
│   ├── requirements_web.txt
│   └── logs/                     # Các phiên thực nghiệm CSV
├── Debug/                         # Sản phẩm build đã lưu
└── HUONG_DAN_R17.md               # Hướng dẫn nạp và thử trên xe
```
### 7. Build và nạp firmware
**Yêu cầu:** STM32CubeIDE có toolchain ARM, ST-LINK và kết nối SWD tới board STM32F103C8T6.
1. Clone repository hoặc tải ZIP và giải nén.
2. Trong STM32CubeIDE, chọn **File → Import → General → Existing Projects into Workspace**.
3. Chọn thư mục `Xe_do_duong_STM32_R17`, nơi chứa `.project` và `.cproject`.
4. Mở `Inc/continuous_course_config.h` để kiểm tra cấu hình `ROBOT_CONTINUOUS_COURSE` và `ROBOT_COURSE_ASTAR` trước khi chạy.
5. Chọn cấu hình **Debug**, thực hiện **Project → Clean** và **Build Project**.
6. Kiểm tra kết quả build và dung lượng FLASH/RAM, sau đó nạp qua ST-LINK bằng cấu hình Run/Debug của project.
7. Nếu nạp trong chế độ Debug và dừng ở điểm khởi đầu, nhấn **Resume (F8)** để chương trình tiếp tục.
Bản firmware trong ZIP có thư mục `Debug/` từ lần build trước. Khi thay đổi tham số hoặc mã nguồn, phải build lại và nạp đúng bản ELF mới tạo.

## 8. Web GUI và thu dữ liệu BLE
Chương trình PC được viết bằng **Python**, dùng `bleak` cho BLE GATT và `aiohttp` cho Web GUI. Các lệnh dưới đây dành cho **Windows** và chạy trong thư mục `PC_BLE`.

## 9. Các file cần chỉnh khi hiệu chuẩn
| File | Mục đích |
| --- | --- |
| `Inc/robot_config.h` | Bán kính bánh, encoder, giới hạn PWM, tham số cảm biến và bảo vệ |
| `Inc/continuous_course_config.h` | Chế độ A\*, tốc độ danh định, độ nhìn trước, vị trí và góc gá ToF |
| `Inc/continuous_course_points.h` | Các điểm tạo tuyến bám danh định |
| `PC_BLE/map.json` | Bản đồ hiển thị trên PC |
| `PC_BLE/sensor_mounts.json` | Vị trí và hướng gá ToF hiển thị trên PC |

## 10. Nhóm thực hiện
| Thành viên | Phụ trách |
| --- | --- |
| **Bùi Sỹ Lực** | Thiết kế cơ khí |
| **Vũ Xuân Hoàn** | Phần cứng và kết nối điện |
| **Nguyễn Văn Nam** | Phát triển phần mềm nhúng, thuật toán |
| **Cả ba thành viên** | Lắp ráp, kiểm thử và thực nghiệm |
