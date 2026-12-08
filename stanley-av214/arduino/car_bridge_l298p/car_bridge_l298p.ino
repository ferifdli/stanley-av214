/*
  car_bridge_l298p.ino — firmware untuk Arduino Uno + shield Keyes L298P / FunduMoto
  (sesuai Dokumentasi Teknik RC-DOC-001).

  Protokol serial 115200 baud (sama dengan actuator.py):
    C <servo_us> <pwm>        servo setir (us) + PWM motor penggerak (-255..255)
    D <pwm_kiri> <pwm_kanan>  differential (tidak dipakai di mobil Ackermann ini)
    S                         stop
  Watchdog: motor berhenti bila tidak ada perintah > 300 ms.

  Pemetaan pin shield L298P (Keyes / FunduMoto):
    Motor A: PWM = D10, arah = D12
    Motor B: PWM = D11, arah = D13
  PENTING: library Servo.h memakai Timer1 dan MEMATIKAN PWM di D9 & D10 (= kecepatan Motor A).
  Karena itu pulsa servo dibangkitkan manual (tanpa Servo.h) setiap 20 ms.
*/

// ================== KONFIGURASI ==================
const int SERVO_PIN = 9;          // pin sinyal servo. Cek tulisan di header SERVO shield / ikuti kabel oranye servo
const int PWM_A = 10, DIR_A = 12; // Motor A
const int PWM_B = 11, DIR_B = 13; // Motor B
const int SIGN_A = 1;             // ubah ke -1 jika roda motor A berputar mundur saat perintah maju
const int SIGN_B = 1;             // ubah ke -1 jika roda motor B berputar mundur saat perintah maju
const int SERVO_MIN_US = 1000;    // batas aman; persempit setelah tahu titik mentok servo
const int SERVO_MAX_US = 2000;
const int SERVO_CENTER_US = 1500;
const unsigned long WATCHDOG_MS = 300;
// =================================================

int servoUs = SERVO_CENTER_US;
unsigned long lastCmd = 0, lastPulse = 0;
char buf[48];
uint8_t len = 0;

void setMotor(int pwmPin, int dirPin, int pwm) {
  pwm = constrain(pwm, -255, 255);
  digitalWrite(dirPin, pwm >= 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(pwm));
}

void drive(int a, int b) {
  setMotor(PWM_A, DIR_A, SIGN_A * a);
  setMotor(PWM_B, DIR_B, SIGN_B * b);
}

void stopAll() { drive(0, 0); }

void servoPulse() {               // pulsa 1000-2000 us tiap 20 ms (50 Hz)
  unsigned long now = micros();
  if (now - lastPulse >= 20000UL) {
    lastPulse = now;
    digitalWrite(SERVO_PIN, HIGH);
    delayMicroseconds(servoUs);
    digitalWrite(SERVO_PIN, LOW);
  }
}

void handle(char *line) {
  char cmd = line[0];
  if (cmd == 'S') { stopAll(); lastCmd = millis(); return; }
  char *p = line + 1;
  long a = strtol(p, &p, 10);
  long b = strtol(p, &p, 10);
  if (cmd == 'C') {
    servoUs = constrain((int)a, SERVO_MIN_US, SERVO_MAX_US);
    drive(b, b);                  // kedua motor belakang diberi PWM sama
    lastCmd = millis();
  } else if (cmd == 'D') {
    drive(a, b);
    lastCmd = millis();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PWM_A, OUTPUT); pinMode(DIR_A, OUTPUT);
  pinMode(PWM_B, OUTPUT); pinMode(DIR_B, OUTPUT);
  pinMode(SERVO_PIN, OUTPUT);
  stopAll();
  Serial.println("car_bridge_l298p ready");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) { buf[len] = 0; handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
  servoPulse();
  if (millis() - lastCmd > WATCHDOG_MS) stopAll();
}
