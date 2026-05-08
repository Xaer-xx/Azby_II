#include <QTRSensors.h>

QTRSensors qtr;
const uint8_t SensorCount = 16;
uint16_t sensorValues[SensorCount] = { 0 };

// Piny pre motory (nezmenené)
#define LEFT_FWD  5
#define LEFT_BWD  4
#define RIGHT_FWD 7
#define RIGHT_BWD 6

// ESP32-S3: LED_BUILTIN je zvyčajne pin 48 (RGB LED cez NeoPixel na DevKit)
// ak tvoja doska má iný, zmeň tu
#ifndef LED_BUILTIN
#define LED_BUILTIN 48
#endif

// LEDC nastavenia
#define PWM_FREQ       1000
#define PWM_RESOLUTION 8   // 8-bit = 0–255

int stav = 1;
long casstartu = 0;
int last_position = 7500;
int last_error = 0;

// ======================================================
// ==================== DOLADENIE =======================
// ======================================================

int baseSpeed          = 80;
float kp               = 0.06;
float kd               = 0.2;

int rych_tocenia       = 120;
int tehla              = 150;

int sharpTurnThreshold = 100;
int minTurnSpeed       = 80;

int lineThreshold      = 200;

int T_TURN_90   = 260;
int T_OBIST_BOK = 280;
int T_OBIST_DLZ = 680;

// ======================================================
// ==================== MOTORY ==========================
// ======================================================
void setMotors(int left, int right) {
  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);

  ledcWrite(LEFT_FWD,  left  > 0 ? left  : 0);
  ledcWrite(LEFT_BWD,  left  < 0 ? -left : 0);
  ledcWrite(RIGHT_FWD, right > 0 ? right : 0);
  ledcWrite(RIGHT_BWD, right < 0 ? -right : 0);
}

void zastavsa()               { setMotors(0, 0); }
void tocVpravo(int a, int ms) { setMotors(a, -a); delay(ms); zastavsa(); }
void tocVlavo(int a, int ms)  { setMotors(-a, a); delay(ms); zastavsa(); }
void idDopredu(int r, int ms) { setMotors(r, r); delay(ms); zastavsa(); }

// ======================================================
// ====== POMOCNÁ FUNKCIA: JE ČIARA VIDITEĽNÁ? ==========
// ======================================================
bool lineVisible() {
  for (uint8_t i = 0; i < SensorCount; i++) {
    if (sensorValues[i] > lineThreshold) return true;
  }
  return false;
}

// ======================================================
// ======= ADAPTÍVNA RÝCHLOSŤ — KVADRATICKÝ POKLES ======
// ======================================================
int getAdaptiveSpeed(int error) {
  int absError = abs(error);
  if (absError <= sharpTurnThreshold) return baseSpeed;

  float t = (float)(absError - sharpTurnThreshold) / (7500 - sharpTurnThreshold);
  t = constrain(t, 0.0f, 1.0f);
  return (int)(baseSpeed - (baseSpeed - minTurnSpeed) * t * t);
}

// ======================================================
// ========= PD REGULÁTOR - JADRO ROBOTA ================
// ======================================================
void pidStep() {
  uint16_t position = qtr.readLineBlack(sensorValues);

  if (!lineVisible()) {
    int correction = (int)(kp * last_error * 3.8f);
    setMotors(baseSpeed - correction, baseSpeed + correction);
    return;
  }

  int error      = (int)position - 7500;
  int correction = (int)(kp * error) + (int)(kd * (error - last_error));
  int speed      = getAdaptiveSpeed(error);

  setMotors(speed - correction, speed + correction);

  last_position = position;
  last_error    = error;
}

// ======================================================
// ====================== SETUP =========================
// ======================================================
void setup() {
  Serial.begin(115200);

  // --- LEDC inicializácia pre motorové piny ---
  ledcAttach(LEFT_FWD,  PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(LEFT_BWD,  PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(RIGHT_FWD, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(RIGHT_BWD, PWM_FREQ, PWM_RESOLUTION);

  // --- QTR senzory (piny nezmenené) ---
  qtr.setTypeRC();
  qtr.setSensorPins((const uint8_t[]){
    16, 17, 18, 8, 3, 9, 10, 11,
    12, 13, 14, 1, 2, 35, 36, 37
  }, SensorCount);
  qtr.setEmitterPins(21, 20);

  pinMode(LED_BUILTIN, OUTPUT);

  zastavsa();
  stav = 1;
  delay(2000);
}

// ======================================================
// ====================== LOOP ==========================
// ======================================================
void loop() {

  if (stav == 1) {
    Serial.println("Kalibrácia spustená...");
    digitalWrite(LED_BUILTIN, HIGH);
    for (uint16_t i = 0; i < 200; i++) {
      setMotors((i / 15) % 2 == 0 ? 60 : -60, (i / 15) % 2 == 0 ? -60 : 60);
      qtr.calibrate();
    }
    tocVlavo(60, 150);
    zastavsa();
    digitalWrite(LED_BUILTIN, LOW);
    stav = 2;
    Serial.println("Kalibrácia hotová. Start!");
    delay(1000);
    casstartu = millis();

  } else if (stav == 2) {
    pidStep();

  } else if (stav == 3) {
    zastavsa();
    static unsigned long poslednyBlik = 0;
    if (millis() - poslednyBlik > 500) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      poslednyBlik = millis();
    }
  }
}