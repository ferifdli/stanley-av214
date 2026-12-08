/*
  car_bridge.ino — penerima perintah dari Raspberry Pi lewat USB serial.

  Protokol (115200 baud, satu baris per perintah):
    C <servo_us> <pwm>        servo setir (us) + PWM motor penggerak (-255..255)
    D <pwm_kiri> <pwm_kanan>  differential drive
    S                         stop
  Watchdog: motor berhenti otomatis bila tidak ada perintah > WATCHDOG_MS.

  >>> SESUAIKAN BAGIAN KONFIGURASI DENGAN WIRING MOBIL ANDA <<<
  Pilih SATU jenis driver motor di bawah.
*/
#include <Servo.h>

// ================== KONFIGURASI ==================
// Driver motor:
//   1 = L298N / TB6612 / L9110 (pin EN/PWM + IN1/IN2 langsung)
//   2 = L293D Motor Shield v1 (Adafruit AFMotor, butuh library "Adafruit Motor Shield library")
#define MOTOR_DRIVER 1

const int SERVO_PIN = 9;            // pada L293D shield v1: header "SERVO_2" = pin 9, "SERVO_1" = pin 10
const int SERVO_MIN_US = 1000;      // batas aman — persempit setelah tahu titik mentok servo
const int SERVO_MAX_US = 2000;
const int SERVO_CENTER_US = 1500;
const unsigned long WATCHDOG_MS = 300;

#if MOTOR_DRIVER == 1
// Kanal A = motor kiri / motor penggerak tunggal, Kanal B = motor kanan
const int ENA = 5, IN1 = 7, IN2 = 8;
const int ENB = 6, IN3 = 4, IN4 = 12;
#else
#include <AFMotor.h>
AF_DCMotor motorL(1);   // terminal M1
AF_DCMotor motorR(2);   // terminal M2  (ganti ke 3/4 jika motor di M3/M4)
#endif
// =================================================

Servo steer;
unsigned long lastCmd = 0;
char buf[48];
uint8_t len = 0;

void setMotor(int ch, int pwm) {
  pwm = constrain(pwm, -255, 255);
#if MOTOR_DRIVER == 1
  int en = ch == 0 ? ENA : ENB, a = ch == 0 ? IN1 : IN3, b = ch == 0 ? IN2 : IN4;
  digitalWrite(a, pwm > 0 ? HIGH : LOW);
  digitalWrite(b, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
#else
  AF_DCMotor &m = ch == 0 ? motorL : motorR;
  m.setSpeed(abs(pwm));
  m.run(pwm > 0 ? FORWARD : (pwm < 0 ? BACKWARD : RELEASE));
#endif
}

void stopAll() { setMotor(0, 0); setMotor(1, 0); }

void handle(char *line) {
  char cmd = line[0];
  if (cmd == 'S') { stopAll(); lastCmd = millis(); return; }
  long a = 0, b = 0;
  char *p = line + 1;
  a = strtol(p, &p, 10);
  b = strtol(p, &p, 10);
  if (cmd == 'C') {
    steer.writeMicroseconds(constrain(a, SERVO_MIN_US, SERVO_MAX_US));
    setMotor(0, b); setMotor(1, b);       // dua motor belakang diberi PWM sama
    lastCmd = millis();
  } else if (cmd == 'D') {
    setMotor(0, a); setMotor(1, b);
    lastCmd = millis();
  }
}

void setup() {
  Serial.begin(115200);
#if MOTOR_DRIVER == 1
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
#endif
  steer.attach(SERVO_PIN);
  steer.writeMicroseconds(SERVO_CENTER_US);
  stopAll();
  Serial.println("car_bridge ready");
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
  if (millis() - lastCmd > WATCHDOG_MS) stopAll();
}
