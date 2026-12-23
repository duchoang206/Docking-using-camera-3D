// Nhận tọa độ docking từ máy tính qua serial, chạy PID, trả odometry. Mở bằng Arduino IDE / PlatformIO.
//   Máy tính: python -m camera3d_docking.tools.live --camera realsense --mount mount.json --serial-out COM5
//
// BẠN PHẢI VIẾT hai hàm setWheelSpeed() và readOdometry() cho robot của mình. Chúng cố ý chưa có thân
// hàm để trình biên dịch báo lỗi nếu quên: odometry giả (toàn số 0) làm robot chạy mãi ở đoạn cuối.
#include <Arduino.h>

void setWheelSpeed(float left, float right);           // m/s: đưa vào vòng PID tốc độ bánh xe đã có
void readOdometry(float &x, float &y, float &yaw);     // m, m, rad: tính từ encoder, trái = dương

const float TRACK = 0.40f;                                         // khoảng cách hai bánh (m) - SỬA
const float KP_DIST = 0.6f, KP_LAT = 4.0f, KP_YAW = 2.0f;          // cùng giá trị với core/pid.py
const float V_MAX = 0.2f, V_MIN = 0.02f, W_MAX = 0.6f;             // m/s, m/s, rad/s
const float STEER_MAX = 0.52f, ACC_V = 0.5f, ACC_W = 1.5f;         // rad (30 độ), m/s2, rad/s2

struct { bool ok; float remaining, lateral, heading; uint32_t t; } dock;     // m, m, rad, ms

// $DOCK,seq,ok,remaining_mm,lateral_mm,heading_mrad,v_mm_s,w_mrad_s*CS
bool parseDock(const char *s) {
  if (s[0] != '$') return false;
  uint8_t cs = 0;
  const char *p = s + 1;
  while (*p && *p != '*') cs ^= (uint8_t)*p++;
  int ok, rem, lat, head;
  if (*p != '*' || strtol(p + 1, nullptr, 16) != cs) return false;           // dòng hỏng: bỏ qua
  if (sscanf(s, "$DOCK,%*d,%d,%d,%d,%d", &ok, &rem, &lat, &head) != 4) return false;
  dock = {ok == 1, rem / 1000.0f, lat / 1000.0f, head / 1000.0f, (uint32_t)millis()};
  return true;
}

void dockPid(float &v, float &w) {
  v = w = 0.0f;
  if (!dock.ok || millis() - dock.t > 300) return;                           // mất tọa độ: dừng
  if (dock.remaining <= 0.01f) return;                                       // đã tới
  float steer = constrain(-KP_LAT * dock.lateral, -STEER_MAX, STEER_MAX);    // lệch ngang -> góc lái
  float dev = steer - dock.heading;                                          // góc lái -> tốc độ quay
  w = constrain(KP_YAW * dev, -W_MAX, W_MAX);
  v = constrain(KP_DIST * dock.remaining, V_MIN, V_MAX);
  v = max(v * cosf(min(2.0f * fabsf(dev), 1.57f)), V_MIN);                   // chưa thẳng: đi chậm
}

void sendOdom(float x, float y, float yaw) {
  char b[48];
  snprintf(b, sizeof b, "ODOM,%ld,%ld,%ld", lroundf(1000 * x), lroundf(1000 * y), lroundf(1000 * yaw));
  uint8_t cs = 0;
  for (const char *p = b; *p; p++) cs ^= (uint8_t)*p;
  Serial.printf("$%s*%02X\n", b, cs);
}

void setup() { Serial.begin(115200); }

void loop() {
  static char line[96];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[n] = 0;
      parseDock(line);
      n = 0;
    } else if (n < sizeof line - 1) {
      line[n++] = c;
    }
  }
  static uint32_t last = 0;
  if (millis() - last < 20) return;                                          // 50 Hz
  last = millis();
  float v, w, x, y, yaw;
  static float vs = 0, ws = 0;                                               // giới hạn gia tốc
  dockPid(v, w);
  vs += constrain(v - vs, -0.02f * ACC_V, 0.02f * ACC_V);
  ws += constrain(w - ws, -0.02f * ACC_W, 0.02f * ACC_W);
  setWheelSpeed(vs - 0.5f * TRACK * ws, vs + 0.5f * TRACK * ws);
  readOdometry(x, y, yaw);
  sendOdom(x, y, yaw);
}
