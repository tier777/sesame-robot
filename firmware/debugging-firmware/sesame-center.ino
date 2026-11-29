// Sesame: выставить сервы перед сборкой (ESP32 DevKit).
// При включении все 8 каналов сразу держат 90° — серву можно втыкать по одной на ходу,
// она встанет в 90 и будет держать. Потом надеваешь на вал бедро или лапу.
// Кнопка BOOT: на DevKit лежать (все 90) <-> стоять (бёдра буквой X, лапы вниз); на C3 — всегда назад в 90.
// В мониторе порта (115200) работают те же команды, что у тестера: '0,135', 'all,90', 'stop'.
#include <Arduino.h>
#include <ESP32Servo.h>

#if CONFIG_IDF_TARGET_ESP32C3
// C3 SuperMini для сборки ног: у C3 всего 6 каналов ШИМ, поэтому 6 пинов, все держат 90.
// Серву на сборку втыкай в любой из 3, 4, 5, 6, 7, 10.
const int servoPins[8] = {3, 4, 5, 6, 7, 10, -1, -1};
#else
const int servoPins[8] = {13, 12, 14, 27, 26, 25, 33, 32};
#endif
// канал:                  R1  R2 L1  L2  R4 R3  L3  L4
const char *names[8] = {"R1", "R2", "L1", "L2", "R4", "R3", "L3", "L4"};
const int REST[8]  = {90, 90, 90, 90, 90, 90, 90, 90};
const int STAND[8] = {135, 45, 45, 135, 0, 180, 0, 180};
const int MIN_PULSE = 732, MAX_PULSE = 2929;
#if CONFIG_IDF_TARGET_ESP32C3
const int BOOT_BTN = 9;   // кнопка BOOT на C3 SuperMini
#else
const int BOOT_BTN = 0;   // кнопка BOOT на DevKit
#endif

#if CONFIG_IDF_TARGET_ESP32C3
const int LED = 8;  // синий светодиод на C3 SuperMini, горит при LOW
void led(bool on) { digitalWrite(LED, on ? LOW : HIGH); }
// 3 быстрых мигания и горит ровно = все сервы стоят на 90 и держат
void ledAt90() { for (int k = 0; k < 3; k++) { led(true); delay(120); led(false); delay(120); } led(true); }
#else
void led(bool) {}
void ledAt90() {}
#endif

Servo servos[8];
int cur[8];
bool standing = false;

void moveTo(const int *target) {
  // по 2° за шаг, все сервы вместе — без рывков и просадок питания
  bool done = false;
  while (!done) {
    done = true;
    for (int i = 0; i < 8; i++) {
      if (servoPins[i] < 0 || cur[i] == target[i]) continue;
      cur[i] += (target[i] > cur[i]) ? min(2, target[i] - cur[i]) : -min(2, cur[i] - target[i]);
      servos[i].write(cur[i]);
      done = false;
    }
    delay(15);
  }
}

void attachAll() {
  for (int i = 0; i < 8; i++) {
    if (servoPins[i] < 0) continue;
    if (!servos[i].attached()) servos[i].attach(servoPins[i], MIN_PULSE, MAX_PULSE);
    servos[i].write(cur[i]);
    delay(150);  // по одной, чтобы не просадить питание
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BOOT_BTN, INPUT_PULLUP);
#if CONFIG_IDF_TARGET_ESP32C3
  pinMode(LED, OUTPUT);
  led(false);
#endif
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  for (int i = 0; i < 8; i++) cur[i] = 90;
  attachAll();
  ledAt90();
  Serial.println("Sesame center: все сервы держат 90. BOOT — лежать/стоять. Команды: id,angle | all,angle | stop");
}

void loop() {
  if (digitalRead(BOOT_BTN) == LOW) {
    delay(30);
    if (digitalRead(BOOT_BTN) == LOW) {
      attachAll();
#if CONFIG_IDF_TARGET_ESP32C3
      standing = true;  // на C3 только сборка: кнопка всегда возвращает в 90
#endif
      standing = !standing;
      Serial.println(standing ? "-> СТОЯТЬ" : "-> ЛЕЖАТЬ (все 90)");
      led(false);
      moveTo(standing ? STAND : REST);
      if (!standing) ledAt90();
      while (digitalRead(BOOT_BTN) == LOW) delay(10);
    }
  }

  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s == "stop") {
      for (int i = 0; i < 8; i++) if (servoPins[i] >= 0) servos[i].detach();
      Serial.println("Сервы отпущены");
      return;
    }
    int comma = s.indexOf(',');
    if (comma < 0) { Serial.println("Формат: id,angle | all,angle | stop"); return; }
    String id = s.substring(0, comma);
    int ang = constrain(s.substring(comma + 1).toInt(), 0, 180);
    if (id == "all") {
      attachAll();
      int t[8]; for (int i = 0; i < 8; i++) t[i] = ang;
      moveTo(t);
      Serial.printf("OK: все -> %d\n", ang);
    } else {
      int i = id.toInt();
      if (i < 0 || i > 7 || servoPins[i] < 0) { Serial.println("нет такого канала"); return; }
      if (!servos[i].attached()) servos[i].attach(servoPins[i], MIN_PULSE, MAX_PULSE);
      int t[8]; for (int k = 0; k < 8; k++) t[k] = cur[k];
      t[i] = ang;
      moveTo(t);
      Serial.printf("OK: Motor %d (%s) -> %d\n", i, names[i], ang);
    }
  }
}
