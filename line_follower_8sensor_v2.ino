/*
 * ============================================================
 *  XE DÒ LINE - ESP32 + L298N + IR Sensor Array 8 mắt
 *  GPIO suy luận trực tiếp từ màu dây trong sơ đồ
 * ============================================================
 *
 * === CẢM BIẾN IR 8 MẮT (trái → phải) ===
 *  S1 (ngoài cùng trái)  → GPIO 23   [dây xanh lá nhạt]
 *  S2                    → GPIO 22   [dây xanh dương nhạt]
 *  S3                    → GPIO 19   [dây tím]
 *  S4                    → GPIO 18   [dây xanh lá]
 *  S5                    → GPIO  5   [dây vàng]
 *  S6                    → GPIO  4   [dây cam]
 *  S7                    → GPIO  2   [dây đỏ]
 *  S8 (ngoài cùng phải)  → GPIO 15   [dây hồng]
 *  VCC                   → 3.3V
 *  GND                   → GND
 *
 * === L298N MOTOR DRIVER ===
 *  ENA → GPIO 14   [PWM Motor A - bánh TRÁI]
 *  IN1 → GPIO 27   [Motor A]
 *  IN2 → GPIO 26   [Motor A]
 *  IN3 → GPIO 25   [Motor B]
 *  IN4 → GPIO 33   [Motor B]
 *  ENB → GPIO 12   [PWM Motor B - bánh PHẢI]
 *
 * === NGUỒN ===
 *  2x 18650 (~7.4V) → L298N 12V input
 *  L298N 5V out     → ESP32 VIN
 *  GND chung
 *
 * === QUY ƯỚC CẢM BIẾN ===
 *  LOW  = đang trên line (line tối, nền sáng)
 *  HIGH = không có line
 *
 * === THUẬT TOÁN ===
 *  Tính vị trí trọng tâm (weighted center) của line
 *  → Điều chỉnh tốc độ 2 bánh theo sai số tỉ lệ (P-control)
 *  → Khi mất line: quay theo hướng lệch cuối cùng để tìm lại
 * ============================================================
 */

// ─────────────────────────────────────────────
//  PIN CẢM BIẾN IR (S1=trái ngoài ... S8=phải ngoài)
// ─────────────────────────────────────────────
const int IR_PIN[8] = {23, 22, 19, 18, 5, 4, 2, 15};

//  Vị trí logic của từng cảm biến (âm=trái, dương=phải)
//  Dải -7 đến +7 giúp tính trọng tâm dễ dàng
const int SENSOR_POS[8] = {-7, -5, -3, -1, +1, +3, +5, +7};

// ─────────────────────────────────────────────
//  PIN MOTOR L298N
// ─────────────────────────────────────────────
#define ENA  14   // PWM bánh trái
#define IN1  27
#define IN2  26
#define IN3  25
#define IN4  33
#define ENB  12   // PWM bánh phải

// ─────────────────────────────────────────────
//  THAM SỐ – Điều chỉnh theo xe thực tế
// ─────────────────────────────────────────────
#define IR_ON_LINE    LOW    // Mức tín hiệu khi thấy line

#define BASE_SPEED    175    // Tốc độ đi thẳng (0–255)
#define MAX_SPEED     220    // Tốc độ tối đa bánh ngoài khi cua
#define MIN_SPEED       0    // Tốc độ tối thiểu bánh trong khi cua gắt
#define KP             24    // Hệ số P: tăng → cua gắt hơn, giảm → cua mềm hơn

#define SEARCH_SPEED  145    // Tốc độ quay khi tìm line
#define SEARCH_TIMEOUT 4000  // ms – tìm tối đa bao lâu trước khi dừng

// ─────────────────────────────────────────────
//  BIẾN TRẠNG THÁI
// ─────────────────────────────────────────────
float lastError   = 0;    // Sai số vị trí lần cuối (âm=trái, dương=phải)
bool  lineFound   = true;
unsigned long lostTime = 0;

// ─────────────────────────────────────────────
//  HÀM ĐIỀU KHIỂN MOTOR
// ─────────────────────────────────────────────

// dir: +1=tiến, -1=lùi, 0=dừng
void motorLeft(int speed, int dir) {
  analogWrite(ENA, constrain(speed, 0, 255));
  if      (dir > 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
  else if (dir < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else              { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  }
}

void motorRight(int speed, int dir) {
  analogWrite(ENB, constrain(speed, 0, 255));
  if      (dir > 0) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  }
  else if (dir < 0) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else              { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  }
}

void stopMotors() {
  motorLeft(0, 0);
  motorRight(0, 0);
}

// Quay tại chỗ để tìm line
void spinRight(int spd) { motorLeft(spd,  1); motorRight(spd, -1); }
void spinLeft (int spd) { motorLeft(spd, -1); motorRight(spd,  1); }

// ─────────────────────────────────────────────
//  ĐỌC CẢM BIẾN & TÍNH VỊ TRÍ TRỌNG TÂM
// ─────────────────────────────────────────────
struct LineInfo {
  float error;   // vị trí trọng tâm (-7 đến +7), 0 = chính giữa
  int   count;   // số cảm biến đang thấy line
  bool  allOff;  // true = không thấy line
};

LineInfo readLine() {
  LineInfo info = {0.0f, 0, false};
  int posSum = 0;

  for (int i = 0; i < 8; i++) {
    if (digitalRead(IR_PIN[i]) == IR_ON_LINE) {
      info.count++;
      posSum += SENSOR_POS[i];
    }
  }

  if (info.count == 0) {
    info.allOff = true;
    info.error  = lastError;   // Giữ hướng lần cuối
  } else {
    info.error = (float)posSum / info.count;
  }

  return info;
}

// ─────────────────────────────────────────────
//  THEO LINE – ĐIỀU KHIỂN P
// ─────────────────────────────────────────────
void followLine(float error) {
  // correction: âm → rẽ trái, dương → rẽ phải
  int correction = (int)(error * KP / 7.0f);

  int leftSpeed  = constrain(BASE_SPEED + correction, MIN_SPEED, MAX_SPEED);
  int rightSpeed = constrain(BASE_SPEED - correction, MIN_SPEED, MAX_SPEED);

  motorLeft (leftSpeed,  1);
  motorRight(rightSpeed, 1);
}

// ─────────────────────────────────────────────
//  XỬ LÝ MẤT LINE
// ─────────────────────────────────────────────
void handleLineLost() {
  // Lần đầu mất line
  if (lineFound) {
    lostTime  = millis();
    lineFound = false;
    stopMotors();
    delay(80);
    Serial.println("[LOST] Mất line! Đang tìm...");
  }

  // Hết giờ → dừng hẳn, chờ đặt xe lại
  if (millis() - lostTime > SEARCH_TIMEOUT) {
    stopMotors();
    Serial.println("[STOP] Hết thời gian tìm. Dừng.");
    delay(1500);
    lineFound = true;   // Reset để thử lại
    return;
  }

  // Quay về hướng xe đã lệch trước khi mất line
  if (lastError >= 0) {
    spinRight(SEARCH_SPEED);   // Lệch phải → quay phải
  } else {
    spinLeft(SEARCH_SPEED);    // Lệch trái → quay trái
  }

  // Kiểm tra liên tục trong lúc đang quay
  delay(15);
  LineInfo chk = readLine();
  if (!chk.allOff) {
    Serial.println("[FOUND] Tìm thấy line! Tiếp tục...");
    lineFound = true;
    stopMotors();
    delay(40);
  }
}

// ─────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // Cảm biến IR
  for (int i = 0; i < 8; i++) {
    pinMode(IR_PIN[i], INPUT);
  }

  // Motor driver
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  stopMotors();
  delay(2000);   // 2 giây để đặt xe lên đường line

  Serial.println("====================================");
  Serial.println(" LINE FOLLOWER 8-SENSOR READY");
  Serial.println(" GPIO: S1=23 S2=22 S3=19 S4=18");
  Serial.println("       S5=5  S6=4  S7=2  S8=15");
  Serial.println("====================================");
}

// ─────────────────────────────────────────────
//  LOOP CHÍNH
// ─────────────────────────────────────────────
void loop() {
  LineInfo line = readLine();

  // Debug: in trạng thái 8 cảm biến dạng bitmap
  if (Serial.availableForWrite()) {
    char buf[9];
    for (int i = 0; i < 8; i++) {
      buf[i] = (digitalRead(IR_PIN[i]) == IR_ON_LINE) ? '1' : '0';
    }
    buf[8] = '\0';
    Serial.printf("IR=[%s] cnt=%d err=%+.2f\n", buf, line.count, line.error);
  }

  // ── Không thấy line → tìm lại ──
  if (line.allOff) {
    handleLineLost();
    return;
  }

  // ── Có line ──
  lineFound = true;
  lastError = line.error;   // Cập nhật hướng lệch để dùng khi mất line

  // Tất cả 8 mắt sáng = ngã tư hoặc vạch dừng → đi thẳng qua
  if (line.count == 8) {
    motorLeft (BASE_SPEED, 1);
    motorRight(BASE_SPEED, 1);
    return;
  }

  // Điều khiển theo trọng tâm line
  followLine(line.error);
}
