/*
  motor_pin_scan.ino — cari pemetaan pin motor shield L298P.
  Upload, buka Serial Monitor 115200, ANGKAT RODA, sambungkan BATERAI ke terminal daya shield.
  Sketch mencoba 4 pemetaan bergantian (masing-masing 3 s maju, 1 s diam).
  Catat nomor MAP yang membuat roda berputar.
*/
struct Map { const char *name; int pwmA, dirA, pwmB, dirB, brakeA, brakeB; };
// brake = -1 jika tidak ada
Map maps[] = {
  {"MAP 1: PWM 10/11, DIR 12/13 (Keyes/FunduMoto)",      10, 12, 11, 13, -1, -1},
  {"MAP 2: PWM 3/11, DIR 12/13, BRAKE 9/8 (Arduino R3)",  3, 12, 11, 13,  9,  8},
  {"MAP 3: PWM 5/6, DIR 4/7 (DFRobot)",                   5,  4,  6,  7, -1, -1},
  {"MAP 4: PWM 6/5, DIR 7/8",                             6,  7,  5,  8, -1, -1},
};
const int N = sizeof(maps) / sizeof(maps[0]);
const int ALL[] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};

void allOff() {
  for (int p : ALL) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

void setup() {
  Serial.begin(115200);
  allOff();
  delay(1000);
  Serial.println("motor_pin_scan mulai");
}

void loop() {
  for (int i = 0; i < N; i++) {
    Map &m = maps[i];
    allOff();
    if (m.brakeA >= 0) digitalWrite(m.brakeA, LOW);   // lepas rem
    if (m.brakeB >= 0) digitalWrite(m.brakeB, LOW);
    digitalWrite(m.dirA, HIGH);
    digitalWrite(m.dirB, HIGH);
    analogWrite(m.pwmA, 200);
    analogWrite(m.pwmB, 200);
    Serial.print(">>> SEKARANG ");
    Serial.println(m.name);
    delay(3000);
    allOff();
    delay(1000);
  }
  Serial.println("--- ulang dari MAP 1 ---");
}
