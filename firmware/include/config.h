#pragma once
// =============================================================================
//  XE CÂN BẰNG 2 BÁNH CHO SLAM 2D (camera nhìn trần, pi/slam)
//  ESP32 DevKit 38 chân + MPU-6050 + 2x A4988 + 2x Step 42 (bánh 65 mm)
//
//  ESP32 lo 3 việc:
//   1. Giữ thăng bằng (PID tầng 400 Hz, giống bản cũ).
//   2. Nhận lệnh vận tốc từ Raspberry Pi qua UART2.
//   3. Gửi sang Pi luồng IMU + số bước 2 bánh + góc chúi 200 Hz (odometry cho SLAM 2D).
//   4. Đọc các cảm biến siêu âm HC-SR04, dừng khẩn khi có vật sát phía trước, gửi số đo + vị trí lắp sang Pi.
//
//  Sửa thông số trong file này cho khớp với xe.
// =============================================================================

// ----------------------------- CHÂN KẾT NỐI ---------------------------------
#define PIN_I2C_SDA        21
#define PIN_I2C_SCL        22

#define PIN_L_STEP         26      // A4988 bánh TRÁI
#define PIN_L_DIR          25
#define PIN_R_STEP         19      // A4988 bánh PHẢI
#define PIN_R_DIR          18
#define PIN_MOTOR_EN       27      // ENABLE chung, có trở kéo lên 10k (LOW = chạy)
#define PIN_LED            2

// UART nối Raspberry Pi. Chọn theo cách đã đấu dây:
//   LINK_UART 0 : Pi GPIO14 (TXD, chân 8) -> ESP32 RX0 (GPIO3)
//                 Pi GPIO15 (RXD, chân 10) <- ESP32 TX0 (GPIO1), GND chung
//                 (dây hiện tại). Dùng chung với cổng USB nên KHI NẠP CODE phải
//                 thả chân TX của Pi: chạy pi/scripts/esp32_flash_mode.sh release
//                 trên Pi (hoặc rút dây chân 8), nạp xong chạy ... restore.
//   LINK_UART 2 : Pi chân 8 -> ESP32 GPIO16, Pi chân 10 <- ESP32 GPIO17.
//                 Khuyên dùng: cổng USB rảnh để nạp/debug.
#define LINK_UART          0
#if LINK_UART == 0
#define PIN_LINK_RX        3
#define PIN_LINK_TX        1
#else
#define PIN_LINK_RX        16
#define PIN_LINK_TX        17
#endif
#define LINK_BAUD          460800  // phải khớp pi/config/robot.yaml (serial.baud)

// --------------------------- SIÊU ÂM HC-SR04 (firmware 2.2) -----------------
// Mỗi dòng một cảm biến, theo thứ tự (chỉ số 0, 1, 2...). Thêm / bớt / dời cảm biến: sửa bảng này rồi nạp lại.
// Pi KHÔNG có cấu hình vị trí cảm biến: ESP32 gửi bảng này lên (khung SONAR_GEOM lúc khởi động, mỗi 2 s và khi
// Pi gửi INFO), robotd + slam_node dùng đúng như vậy.
//
//   { TRIG, ECHO, x_mm, y_mm, hướng_độ, nửa_góc_chùm_độ, dừng_khẩn_mm }
//   x_mm, y_mm : vị trí cảm biến so với TÂM TRỤC BÁNH, x tới trước, y sang TRÁI
//   hướng_độ   : trục chùm so với hướng xe, + = sang trái
//   dừng_khẩn  : cảm biến nhìn tới trước (|hướng| < 90°) chặn lệnh TIẾN, nhìn ra sau chặn lệnh LÙI khi đo gần hơn
//                ngưỡng này (0 = không dùng để dừng)
// HC-SR04 cấp 5 V: ECHO phải qua cầu chia áp 1k / 2k xuống 3,3 V. ECHO nên dùng chân chỉ-vào 34/35 (36/39 nếu board
// có) hoặc chân trống bất kỳ; TRIG chân ra bất kỳ (không trùng chân đã dùng ở trên). TRIG KHÔNG dùng 0, 2, 12, 15:
// TRIG của HC-SR04 có trở kéo lên, G12 cao lúc bật nguồn -> flash 1,8 V -> ESP32 khởi động lại liên tục.
//
// Bố trí hiện tại: 5 cảm biến trên khung tròn Ø14 cm (tâm = tâm trục bánh), mặt lưng mạch tiếp tuyến với vòng R = 70 mm,
// mạch dài 45 mm, các mạch kề nhau chạm mép: góc giữa hai trục = 2·atan(22,5/70) ≈ 35,6°. Đối xứng qua trục X của MPU.
//   3 trước: 0°, ±35,6°  ·  2 sau: 180° ± 17,8° (chạm mép nhau đúng trên trục X)
// Board không có G36/G39 (chân lớn nhất là 35) nên ECHO #3 = GPIO5, #4 = GPIO15. Cả hai là chân strapping nhưng cầu
// chia kéo chúng về GND lúc khởi động: GPIO5 thấp vẫn boot bình thường, GPIO15 thấp chỉ tắt dòng log ROM lúc boot.
#define SONAR_SENSORS                    \
  {32, 34,  57,  41,   36, 15, 150},     /* #0 trước-trái  */ \
  {33, 35,  70,   0,    0, 15, 170},     /* #1 trước-giữa  */ \
  { 4, 23,  57, -41,  -36, 15, 150},     /* #2 trước-phải  */ \
  {13,  5, -67,  21,  162, 15, 150},     /* #3 sau-trái    */ \
  {14, 15, -67, -21, -162, 15, 150}      /* #4 sau-phải    */
#define SONAR_MAX_RANGE_MM  2000      // xa hơn coi như "không có vang"
#define SONAR_GAP_US        5000      // nghỉ giữa 2 lần phát (chờ tiếng dội tắt, chống nhiễu chéo)
#define SONAR_FRESH_MS      300       // số đo cũ hơn không dùng để dừng khẩn
#define SONAR_RELEASE_MM    60        // đã dừng khẩn: chỉ nhả khi vật xa hơn ngưỡng + chừng này ...
#define SONAR_RELEASE_MS    400       // ... liên tục chừng này ms (không dừng / chạy / dừng lặp lại sát vật)
#define SONAR_SIDE_MS       200       // đang chạy: cảm biến KHÔNG nhìn về hướng chạy chỉ đo lại sau chừng này ms,
                                      // thời gian còn lại dành cho cảm biến phía trước mặt (đo dày hơn, dừng sớm hơn)
#define SONAR_GEOM_PERIOD_MS 2000     // gửi lại bảng vị trí cảm biến

// ------------------------------- CƠ KHÍ -------------------------------------
#define MOTOR_FULL_STEPS   200      // 1.8 độ/bước
#define MICROSTEP          16       // MS1 = MS2 = MS3 = 3V3
#define WHEEL_DIAMETER_M   0.065f   // bánh 65 mm

// Kiểm tra bằng env test_driver (lệnh "auto"): cả 2 bánh phải làm xe chạy TỚI.
#define LEFT_MOTOR_INVERT  true
#define RIGHT_MOTOR_INVERT false

// ------------------------------- MPU-6050 -----------------------------------
#define MPU_ADDR           0x68
// MPU nằm ngang, mũi tên X chỉ về TRƯỚC xe, mặt linh kiện quay LÊN (Z lên)
// => Y chỉ sang TRÁI. Khung này cũng là khung IMU mà slam_node dùng (gyro quay quanh Z = quay xe).
#define IMU_FWD_AXIS       0
#define IMU_UP_AXIS        2
#define IMU_GYRO_AXIS      1
#define IMU_ACC_SIGN       1
#define IMU_GYRO_SIGN      1

// ---------------------------- VÒNG ĐIỀU KHIỂN -------------------------------
#define LOOP_HZ            400
// Bộ lọc bù: hằng thời gian càng dài càng tin gyro. MPU cao ~0,2 m trên trục: với 0,5 s gia tốc tiếp tuyến lọt vào góc
// làm mất giảm chấn. 2 s (điều kiện lúc nhận dạng 09/12/2026). Bias gyro sai thì lệch bias × 2 s -> setup() chờ xe yên.
#define COMP_TAU           2.0f
#define COMP_ALPHA         (COMP_TAU / (COMP_TAU + 1.0f / LOOP_HZ))

#define FALL_ANGLE_DEG     45.0f
#define START_ANGLE_DEG    5.0f
#define START_HOLD_MS      500

// Giá trị của bản Balanced2Wheels đã đứng vững. 0.90 / 8.0 làm động cơ trượt bước
// (thiếu lực). Muốn tăng thì tăng dần MAX_ACCEL_MPS2 +0.5 / MAX_SPEED_MPS +0.05 mỗi lần.
// Vref cao làm A4988 rất nóng: BẮT BUỘC có tản nhiệt (tốt nhất thêm quạt).
#define MAX_SPEED_MPS      0.70f
#define MAX_ACCEL_MPS2     6.0f
#define MAX_TILT_TARGET    10.0f
#define SPEED_FILTER_TAU   0.10f
#define ACC_COMPENSATION   1

// NHẬN DẠNG 09/12/2026 (kích thích tổng sin 0,9–3 Hz trên lệnh tốc độ khi xe tự cân bằng, pin đầy):
//   bánh bám lệnh (1,00∠1°); thân xe: a = (g + d·s − L·s²)·θ với L ≈ 0,10 m, d ≈ 1,2 (đẩy ngược ~ giảm chấn ÂM, có lẽ
//   do động cơ bước đàn hồi / ma sát). d trừ thẳng vào Kd: bộ cũ (Kd 2) chỉ còn ~0,8 -> lắc 1,6–2,2 Hz, pin yếu (d lớn)
//   thì lao đi. Bộ này: giảm chấn ≥ 0,5 khi d 1,05–1,35, còn 0,4 khi d 1,5, ổn tới d 1,8; L 0,08–0,14 m.
//   Mô phỏng: tốc độ đạt 90 % sau ~0,7 s, vọt lố ~30 %, dừng gần như tại chỗ.
// CỘNG HƯỞNG 15–17 Hz (bánh – rotor – khung): Kd 2,5 KHÔNG notch rung mạnh (bản 2.3). Dò trên xe (đổi Kd lúc chạy,
// 09/12/2026): có notch, Kd 2,4 rung 4 °/s, Kd 2,8 rung 9–11, Kd 3,2 rung 17 -> CHỐT Kd 2,4 (mô hình vẫn ổn: Kd > d).
// Kiểm tra: analyze_balance.py "RUNG gyro 8-30 Hz" < 8 °/s.
#define NOTCH_HZ           16.0f    // lọc chặn lệnh gia tốc (Hz), 0 = tắt
#define NOTCH_Q            2.0f     // chặn ~12–20 Hz
// CHỐT 09/12/2026 theo tự tune trên xe (9 bộ, điểm 6,25 so với 6,82 của 16/2,4/4/3): Kd 2,8, Kp tốc độ 3.
#define ANGLE_KP           16.0f
#define ANGLE_KI           0.0f
#define ANGLE_KD           2.8f
#define SPEED_KP           3.0f
#define SPEED_KI           3.0f     // cũng là độ "cứng" giữ vị trí khi đứng yên (độ chúi / m trôi)
// Trim: góc cân bằng thật (độ) tự học khi tốc độ đã bám lệnh. Lệnh đổi lớn / dừng thì tích phân tốc độ đặt lại về
// trim chứ không về 0 (về 0 thì lệch điểm cân bằng 0,4° đã làm sai tốc độ ~4 cm/s và xe bò tới khi dừng).
#define TRIM_TAU_S         2.0f
#define TRIM_MAX_DEG       3.0f
// Lệnh tiến/lùi đổi ít hơn chừng này (goto gửi 20 lần/s, đổi chút một) thì giữ nguyên tích phân
#define CMD_RESET_DV       0.03f
// Góc (đo bởi bộ lọc bù) mà xe thật sự cân bằng, lấy làm 0 (âm = chúi trước). Đo 09/12/2026: tắt nguồn động cơ,
// cầm tay giữ xe đứng yên đúng điểm cân bằng 20 s -> gia tốc kế −3,45° (±0,5). Đo lúc xe tự cân bằng KHÔNG tin được:
// xe lắc / rung làm gia tốc kế lệch vài độ (bản 2.3 rung 15 Hz lệch tới +2°). Sai lệch nhỏ còn lại (pin, dây, sàn
// dốc) trim tự học (±TRIM_MAX_DEG).
// Chỉnh lại: tắt nguồn động cơ, cầm xe đứng yên ở điểm cân bằng, xem "Góc chúi" trên web, cộng số đó vào đây.
// Tự tune 09/12/2026 (góc trung bình khi xe tự đứng yên giữ vị trí): −3,40 -> −2,73.
#define ANGLE_OFFSET_DEG   -2.73f

// ------------------------- LỆNH CHẠY TỪ PI ----------------------------------
// Giới hạn trên của lệnh VEL:<v>,<t> (Pi/web có thể gửi giá trị nhỏ hơn).
// SLAM bằng camera cần chạy CHẬM: ảnh trần nhoè khi chạy / quay nhanh.
#define CMD_MAX_SPEED      0.35f    // m/s tiến/lùi
#define CMD_MAX_TURN       0.20f    // m/s chênh lệch tốc độ mỗi bánh khi quay
// Lệnh chữ (tương thích uart_link.py cũ / điều khiển giọng nói)
#define CMD_DRIVE_SPEED    0.15f
#define CMD_TURN_SPEED     0.05f
#define CMD_ROTATE_SPEED   0.06f
// Đổi lệnh mượt để camera không bị giật (m/s^2)
#define CMD_SPEED_SLEW     0.8f     // 0,4 làm lệnh đi tới / lùi đáp ứng chậm
#define CMD_TURN_SLEW      0.4f
// Pi gửi lệnh 10 lần/giây. Quá thời gian này không nghe gì -> tự dừng.
#define CMD_TIMEOUT_MS     500

// ------------------------- LUỒNG DỮ LIỆU SANG PI ----------------------------
#define TELEM_DIV          2        // gửi 1 mẫu / 2 vòng  ->  400/2 = 200 Hz

// ------------------------- PHÁT XUNG STEP (timer) ---------------------------
#define STEP_ISR_HZ        40000
#define MAX_STEP_RATE      16000

#define DEBUG_LOG          0

// ------------------------------- SUY RA -------------------------------------
#define STEPS_PER_REV      (MOTOR_FULL_STEPS * MICROSTEP)
#define STEPS_PER_METER    (STEPS_PER_REV / (3.14159265f * WHEEL_DIAMETER_M))
#define FW_VERSION         "iot-ck-3.1"   // 2.1: gói IMU 32 byte (+ pitch); 2.2: siêu âm; 2.3: PID mới + trim + nhả dừng khẩn có trễ; 2.4: hạ Kd; 2.5: notch 16 Hz chống rung, offset −3,4, dừng khẩn theo số đo gần nhất (không trung vị); 2.7: PID từ nhận dạng có kích thích (16/2,8/4/3, τ 2, notch 16), chờ xe yên khi đo gyro; 2.9: chốt bộ 16/2,4/4/3; 3.0: thử tune lúc chạy / tự tune; 3.1: chốt 16/2,8/3/3, offset −2,73, bỏ chế độ tune
