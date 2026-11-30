#include <Wire.h>
#include <MPU6050_light.h>
#include <BleMouse.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#define ENABLE_PINS 1
#define ENABLE_MPU  1
#define ENABLE_BLE  1

#define DEBUG_SERIAL 0

#if DEBUG_SERIAL
  #define DBG_BEGIN(x)   Serial.begin(x)
  #define DBG_PRINT(x)   Serial.print(x)
  #define DBG_PRINTLN(x) Serial.println(x)
#else
  #define DBG_BEGIN(x)
  #define DBG_PRINT(x)
  #define DBG_PRINTLN(x)
#endif

// ---------------------------------------------------------------------
// PINAGEM
// ---------------------------------------------------------------------
#define SENSOR_ESQUERDO_PIN 5
#define SENSOR_DIREITO_PIN  10
#define SDA_PIN 8
#define SCL_PIN 7
#define LED_VERDE_PIN    1   // trocado (fiação física)
#define LED_VERMELHO_PIN 0   // trocado (fiação física)
#define LED_AZUL_PIN     3

// ---------------------------------------------------------------------
// LEDs: baixo consumo
//  - LED_BRIGHTNESS : duty do PWM (0-255). Quanto menor, menos corrente.
//  - LED_PULSE_MS   : duração de cada piscada.
//  - LED_PULSE_GAP_MS: intervalo entre piscadas duplas.
// ---------------------------------------------------------------------
#define LED_BRIGHTNESS   20
#define LED_PULSE_MS     25
#define LED_PULSE_GAP_MS 150
#define LED_PWM_FREQ     5000
#define LED_PWM_RES      8

#if ENABLE_PINS

enum LedIndex { LED_G = 0, LED_R = 1, LED_B = 2 };

enum LedMode {
  MODE_OFF = 0,   // tudo apagado
  MODE_CALIB,     // azul: calibrando
  MODE_UNSTABLE,  // vermelho rápido: instabilidade na calibração
  MODE_ERROR,     // vermelho piscada dupla: MPU não encontrada
  MODE_READY,     // verde: calibrado, aguardando
  MODE_CONNECTED  // verde: Bluetooth conectado
};

struct LedPattern {
  uint8_t  led;      // qual LED pisca
  uint16_t period;   // período do ciclo (ms)
  uint8_t  pulses;   // piscadas por ciclo
};

const LedPattern ledPatterns[] = {
  { LED_G,    1000, 0 },  // MODE_OFF (não usado)
  { LED_B,     500, 1 },  // MODE_CALIB
  { LED_R,     250, 1 },  // MODE_UNSTABLE
  { LED_R,    2000, 2 },  // MODE_ERROR
  { LED_G,    1000, 1 },  // MODE_READY
  { LED_G,    3000, 1 }   // MODE_CONNECTED
};

const uint8_t ledPins[3] = { LED_VERDE_PIN, LED_VERMELHO_PIN, LED_AZUL_PIN };
bool ledState[3] = { true, true, true };  // true força a primeira escrita de "apagar"
LedMode ledMode = MODE_OFF;
unsigned long ledCycleStart = 0;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define LED_PWM_ATTACH(idx) ledcAttach(ledPins[idx], LED_PWM_FREQ, LED_PWM_RES)
  #define LED_PWM_WRITE(idx, duty) ledcWrite(ledPins[idx], duty)
#else
  #define LED_PWM_ATTACH(idx) do { ledcSetup(idx, LED_PWM_FREQ, LED_PWM_RES); ledcAttachPin(ledPins[idx], idx); } while (0)
  #define LED_PWM_WRITE(idx, duty) ledcWrite(idx, duty)
#endif

void ledWrite(uint8_t idx, bool on) {
  if (ledState[idx] == on) return;
  ledState[idx] = on;
  LED_PWM_WRITE(idx, on ? LED_BRIGHTNESS : 0);
}

void ledAllOff() {
  for (uint8_t i = 0; i < 3; i++) ledWrite(i, false);
}

void ledInit() {
  for (uint8_t i = 0; i < 3; i++) LED_PWM_ATTACH(i);
  ledAllOff();
}

void ledSetMode(LedMode m) {
  if (m == ledMode) return;
  ledMode = m;
  ledAllOff();
  ledCycleStart = millis();
}

// Chamar com frequência: gera as piscadas sem bloquear
void ledService() {
  if (ledMode == MODE_OFF) return;
  const LedPattern &p = ledPatterns[ledMode];
  unsigned long t = (millis() - ledCycleStart) % p.period;
  bool on = false;
  for (uint8_t k = 0; k < p.pulses; k++) {
    unsigned long start = (unsigned long)k * (LED_PULSE_MS + LED_PULSE_GAP_MS);
    if (t >= start && t < start + LED_PULSE_MS) {
      on = true;
      break;
    }
  }
  ledWrite(p.led, on);
}

// delay() que mantém as piscadas funcionando
void ledDelay(unsigned long ms) {
  unsigned long s = millis();
  while (millis() - s < ms) {
    ledService();
    delay(1);
  }
}

#else  // ENABLE_PINS == 0 : stubs

enum LedMode { MODE_OFF = 0, MODE_CALIB, MODE_UNSTABLE, MODE_ERROR, MODE_READY, MODE_CONNECTED };
void ledInit() {}
void ledSetMode(LedMode) {}
void ledService() {}
void ledDelay(unsigned long ms) { delay(ms); }

#endif

// ---------------------------------------------------------------------

MPU6050 mpu(Wire);
BleMouse bleMouse("Air Mouse ESP32", "Seu Nome", 100);

bool mpuPronta = false;

const unsigned long LOOP_INTERVAL_MS = 8;
unsigned long lastLoopTime = 0;

const unsigned long debounceDelay = 50;

// Velocidade do cursor (reduzida)
const float speedSensitivity = 0.06;   // antes 0.1
const int maxSpeedPx = 25;             // antes 40

const float deadZoneDeg = 1.5;

const float curveExponent = 1.2;

const float motionFilterAlpha = 0.35;
float gyroZFiltered = 0;
float gyroXFiltered = 0;

float gyroZBaseline = 0;
float gyroXBaseline = 0;
const float baselineAlpha = 0.02;
const float driftThreshold = 6.0;

float accumX = 0;
float accumY = 0;

// ---------------------------------------------------------------------
// BOTÕES (sensores IR) com filtro de piscada
// Se os dois sensores disparam dentro de BLINK_WINDOW_MS, ambos são ignorados.
// ---------------------------------------------------------------------
#if ENABLE_PINS

const unsigned long BLINK_WINDOW_MS = 100;

struct Btn {
  uint8_t pin;
  uint8_t id;
  bool lastRaw;
  unsigned long lastChange;
  bool down;
  bool pending;
  bool pressed;
  unsigned long downTime;
};

Btn btns[2] = {
  { SENSOR_ESQUERDO_PIN, MOUSE_LEFT,  HIGH, 0, false, false, false, 0 },
  { SENSOR_DIREITO_PIN,  MOUSE_RIGHT, HIGH, 0, false, false, false, 0 }
};

void resetButtons() {
  for (int i = 0; i < 2; i++) {
    btns[i].down = false;
    btns[i].pending = false;
    btns[i].pressed = false;
  }
}

void updateButtons() {
  unsigned long now = millis();

  // 1) leitura com debounce
  for (int i = 0; i < 2; i++) {
    Btn &b = btns[i];
    bool raw = digitalRead(b.pin);
    if (raw != b.lastRaw) {
      b.lastChange = now;
      b.lastRaw = raw;
    }
    if (now - b.lastChange > debounceDelay) {
      bool d = (raw == LOW);
      if (d && !b.down) {
        b.down = true;
        b.pending = true;
        b.downTime = b.lastChange;
        DBG_PRINTLN("[SINAL] sensor ativado");
      } else if (!d && b.down) {
        b.down = false;
        b.pending = false;
        if (b.pressed) {
          bleMouse.release(b.id);
          b.pressed = false;
          DBG_PRINTLN("[ACAO MOUSE] SOLTO");
        }
      }
    }
  }

  // 2) decide: piscada (ambos) ou clique de verdade (só um)
  for (int i = 0; i < 2; i++) {
    Btn &b = btns[i];
    Btn &o = btns[1 - i];
    if (!b.pending) continue;

    long diff = (long)(b.downTime - o.downTime);
    if (o.down && abs(diff) <= (long)BLINK_WINDOW_MS) {
      // piscada: descarta os dois
      b.pending = false;
      o.pending = false;
      DBG_PRINTLN("[PISCADA] ignorado");
    } else if (now - b.downTime >= BLINK_WINDOW_MS + debounceDelay) {
      b.pending = false;
      b.pressed = true;
      bleMouse.press(b.id);
      DBG_PRINTLN("[ACAO MOUSE] PRESSIONADO");
    }
  }
}

#endif

// ---------------------------------------------------------------------

float applyMotionCurve(float delta) {
  float mag = fabs(delta);
  if (mag < deadZoneDeg) return 0.0;

  float adjusted = mag - deadZoneDeg;
  float curved = pow(adjusted, curveExponent);
  float signedResult = (delta < 0) ? -curved : curved;
  return signedResult * speedSensitivity;
}

void sampleBaseline(float &outZ, float &outX, int samples, int delayMs) {
  double sumZ = 0, sumX = 0;
  for (int i = 0; i < samples; i++) {
    mpu.update();
    sumZ += mpu.getGyroZ();
    sumX += mpu.getGyroX();
    ledDelay(delayMs);
  }
  outZ = sumZ / samples;
  outX = sumX / samples;
}

float measureStability(int samples, int delayMs) {
  float mean = 0, values[64];
  int n = min(samples, 64);
  for (int i = 0; i < n; i++) {
    mpu.update();
    values[i] = mpu.getGyroZ();
    mean += values[i];
    ledDelay(delayMs);
  }
  mean /= n;
  float variance = 0;
  for (int i = 0; i < n; i++) {
    variance += (values[i] - mean) * (values[i] - mean);
  }
  return variance / n;
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  delay(1500);
  DBG_BEGIN(115200);

#if DEBUG_SERIAL
  unsigned long startMillis = millis();
  while (!Serial && (millis() - startMillis < 3000)) {
    delay(10);
  }
#endif

  DBG_PRINTLN("");
  DBG_PRINTLN("=================================");
  DBG_PRINTLN("     AIR MOUSE ESP32-C3 (DEBUG)");
  DBG_PRINT("     ENABLE_PINS="); DBG_PRINT(ENABLE_PINS);
  DBG_PRINT("  ENABLE_MPU="); DBG_PRINT(ENABLE_MPU);
  DBG_PRINT("  ENABLE_BLE="); DBG_PRINTLN(ENABLE_BLE);
  DBG_PRINTLN("=================================");

#if ENABLE_PINS
  DBG_PRINTLN("Configurando pinos...");
  pinMode(SENSOR_ESQUERDO_PIN, INPUT_PULLUP);
  pinMode(SENSOR_DIREITO_PIN, INPUT_PULLUP);
  ledInit();
  DBG_PRINTLN("Pinos OK.");
#else
  DBG_PRINTLN("Pinos: PULADO (ENABLE_PINS=0)");
#endif

#if ENABLE_MPU
  DBG_PRINTLN("Inicializando MPU6050...");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  delay(100);

  byte status = mpu.begin();
  if (status != 0) {
    DBG_PRINT("ERRO: MPU6050 nao encontrada! status=");
    DBG_PRINTLN(status);
    mpuPronta = false;
    ledSetMode(MODE_ERROR);
  } else {
    DBG_PRINTLN("MPU6050 encontrada!");
    ledSetMode(MODE_CALIB);
    DBG_PRINTLN("Calibrando... DEIXE O MOUSE PARADO!");
    ledDelay(1000);

    // calcOffsets() bloqueia por ~1-2 s: apaga o LED antes para não ficar aceso parado
    ledSetMode(MODE_OFF);
    mpu.calcOffsets();
    ledSetMode(MODE_CALIB);

    const float stabilityLimit = 4.0;
    for (int tentativa = 0; tentativa < 3; tentativa++) {
      float variance = measureStability(30, 5);
      if (variance <= stabilityLimit) break;
      DBG_PRINTLN("Instabilidade detectada na calibracao, repetindo...");
      ledSetMode(MODE_UNSTABLE);
      ledDelay(500);
      ledSetMode(MODE_OFF);
      mpu.calcOffsets();
      ledSetMode(MODE_CALIB);
    }

    DBG_PRINTLN("Calibracao concluida!");
    mpuPronta = true;

    sampleBaseline(gyroZBaseline, gyroXBaseline, 30, 5);
    gyroZFiltered = gyroZBaseline;
    gyroXFiltered = gyroXBaseline;

    ledSetMode(MODE_READY);
  }
#else
  DBG_PRINTLN("MPU6050: PULADO (ENABLE_MPU=0)");
#endif

#if ENABLE_BLE
  DBG_PRINTLN("Inicializando Bluetooth...");
  bleMouse.begin();
  DBG_PRINTLN("Bluetooth iniciado.");
#else
  DBG_PRINTLN("Bluetooth: PULADO (ENABLE_BLE=0)");
#endif

  DBG_PRINTLN("Setup concluido.");

  lastLoopTime = millis();
}

void loop() {
  ledService();  // mantém as piscadas com temporização precisa

  unsigned long now = millis();
  if (now - lastLoopTime < LOOP_INTERVAL_MS) {
    return;
  }
  lastLoopTime = now;

#if ENABLE_BLE
  if (bleMouse.isConnected()) {
    if (mpuPronta) ledSetMode(MODE_CONNECTED);

#if ENABLE_MPU
    if (mpuPronta) {
      mpu.update();

      float rawZ = mpu.getGyroZ();
      float rawX = mpu.getGyroX();

      gyroZFiltered = gyroZFiltered * (1.0 - motionFilterAlpha) + rawZ * motionFilterAlpha;
      gyroXFiltered = gyroXFiltered * (1.0 - motionFilterAlpha) + rawX * motionFilterAlpha;

      if (fabs(gyroZFiltered - gyroZBaseline) < driftThreshold) {
        gyroZBaseline = gyroZBaseline * (1.0 - baselineAlpha) + gyroZFiltered * baselineAlpha;
      }
      if (fabs(gyroXFiltered - gyroXBaseline) < driftThreshold) {
        gyroXBaseline = gyroXBaseline * (1.0 - baselineAlpha) + gyroXFiltered * baselineAlpha;
      }

      float deltaZ = gyroZFiltered - gyroZBaseline;
      float deltaX = gyroXFiltered - gyroXBaseline;
      float vxFloat = applyMotionCurve(deltaX);
      float vyFloat = -applyMotionCurve(deltaZ);

      accumX += vxFloat;
      accumY += vyFloat;

      int vx = (int)accumX;
      int vy = (int)accumY;
      accumX -= vx;
      accumY -= vy;

      vx = constrain(vx, -maxSpeedPx, maxSpeedPx);
      vy = constrain(vy, -maxSpeedPx, maxSpeedPx);

      if (vx != 0 || vy != 0) {
        bleMouse.move(vx, vy);
      }
    }
#endif

#if ENABLE_PINS
    updateButtons();
#endif

  } else {
    // Desconectado: LED apagado (a menos que a MPU tenha falhado, aí continua o erro)
    if (mpuPronta) ledSetMode(MODE_OFF);
#if ENABLE_PINS
    resetButtons();
#endif
    accumX = 0;
    accumY = 0;
  }
#endif
}
