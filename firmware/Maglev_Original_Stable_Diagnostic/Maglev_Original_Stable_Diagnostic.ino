// نظام التعليق المغناطيسي (Maglev) - Arduino Uno
// الوضع: معايرة 5 نقاط + EEPROM + قراءة ADC متزامنة + حذف القيم الشاذة + coilScale + CFG2 (19 متغير حي)
// التغذية: 24V للملف (50 أوم) | MOSFET: IRLZ44Z على D9 | Sensor: SS49E على A0

#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>

// ===================== إعدادات الحساس والنقطة المستهدفة =====================
#define MAGNET_INCREASES_ADC true   // true إذا زادت قراءة A0 عند تقريب المغناطيس، false إذا قلت

const uint8_t PWM_PIN  = 9;         // OC1A (Timer1) عبر مقاومة 220 أوم إلى Gate
const uint8_t HALL_PIN = A0;        // خرج سينسور SS49E

// القيم الافتراضية المطابقة لآخر معايرة ناجحة (تُستبدل تلقائياً من EEPROM عند التشغيل)
float adcNoMagnet   = 509.0f;       // قراءة A0 دون مغناطيس ودون تشغيل الملف
float adcTarget2cm  = 580.0f;       // قراءة A0 عند 2 cm (مغناطيس فقط: SP = 71.0)
float coilLut[5]    = { 0.0f, 27.7f, 57.6f, 87.9f, 112.1f };
float coilAlphaRise = 0.06f;        // [e] من tauRise = 16 ms المقاس
float coilAlphaFall = 0.08f;        // [w] من tauFall = 12 ms المقاس

// حدود التشغيل والإيقاف مع Hysteresis كاملة (قابلة للتعديل الحي عبر Serial)
float    POS_OFF_LOW         = 8.0f;   // [l] إيقاف إذا سقط المغناطيس أو أُزيل
float    POS_ON_LOW          = 45.0f;  // [n] يبدأ التحكم قرب نقطة الاتزان
float    POS_OFF_HIGH_MARGIN = 45.0f;  // [h] إيقاف عند P > SP + 45 (116.0)
float    POS_ON_HIGH_MARGIN  = 25.0f;  // [u] إعادة التشغيل فقط بعد النزول تحت SP + 25 (96.0)
uint8_t  TRIP_TICKS          = 2;      // [b] دورتان متتاليتان للـ OFF_H أو السقوط الصريح لـ P
uint8_t  TRIP_TICKS_LOW_SAFE = 150;    // [j] 150 ms تأكيد لـ rawPosSafe لمنع الفصل أثناء الإمساك
float    SPIKE_THRESH        = 15.0f;  // [x] عتبة عدّ القفزات الكهربائية (K=) في اللوج

// ===================== ثوابت العتاد والتوقيت (ثابتة) =====================
const float V_SUPPLY     = 24.0f;          // جهد باورسبلاي الملف (فولت)
const float ADC_TO_VOLTS = 5.0f / 1023.0f;
const uint16_t PWM_TOP   = 511;            // 16MHz / (511 + 1) = 31.25 kHz بالضبط

const unsigned long LOOP_PERIOD_US     = 1000; // تردد حلقة التحكم 1 kHz
const unsigned long OFF_LOG_MS         = 200;  // زمن الطباعة أثناء الإيقاف
const unsigned long MIN_STATE_PRINT_MS = 10;   // أقل فاصل عند تغيّر الحالة لمنع إغراق الـ Serial
const float TS = 0.001f;                       // زمن العينة (ثانية)

// ===================== ثوابت المتحكم PID والتشخيص (قابلة للتعديل الحي عبر Serial) =====================
uint16_t ON_LOG_MS = 50;                       // [y] زمن الطباعة أثناء التشغيل (ms)

float Kp             = 35.0f;                  // [p]
float Ki             = 0.0f;                   // [i] يُعاد إلى 1.5–2.0 فقط بعد ثبات التعليق
float Kd             = 3.00f;                  // [d]
float TAU_F          = 1.0f / 60.0f;           // [t] بالمللي ثانية (16.67 ms = 9.55 Hz)
float DERIV_ALPHA    = TS / (TAU_F + TS);      // يُعاد حسابه تلقائياً عند تغيير TAU_F
float INTEGRAL_LIMIT = 4.0f;                   // [m]
float D_OUT_LIMIT    = 9.0f;                   // [g]
float vFeedforward   = 7.5f;                   // [f]
float coilScale      = 0.72f;                  // [k] نسبة تأثير الملف الفعلي قرب 2 cm

// ===================== إعدادات المعايرة السريعة و EEPROM =====================
const uint16_t CAL_DUTIES[5] = { 0, 127, 255, 383, 511 };
const uint8_t  BLOCK_TICKS   = 20;   // 20 ms = دورة كاملة لتردد 50 Hz
const uint8_t  BLOCKS_STD    = 15;   // 300 ms لكل نقطة
const uint8_t  BLOCKS_FAST   = 10;   // 200 ms للنقاط السريعة والتحقق
const uint8_t  STEP_BUF_LEN  = 60;   // نافذة 60 ms لقياس ثابت الزمن tau

const uint32_t CAL_MAGIC = 0x4D4C5631UL;
struct CalData {
  uint32_t magic;
  float    adcNoMagnet;
  float    coilLut[5];
  float    alphaRise;
  float    alphaFall;
  uint32_t checksum;
};

enum CalState : uint8_t {
  CAL_IDLE = 0,
  CAL_ZERO_SETTLE,
  CAL_ZERO_SAMPLE,
  CAL_50_SETTLE,
  CAL_50_SAMPLE,
  CAL_FALL_SETTLE,
  CAL_RESID_SAMPLE,
  CAL_25_SETTLE,
  CAL_25_SAMPLE,
  CAL_75_SETTLE,
  CAL_75_SAMPLE,
  CAL_100_SETTLE,
  CAL_100_SAMPLE,
  CAL_VERIFY_SETTLE,
  CAL_VERIFY_SAMPLE,
  CAL_REZERO_SETTLE,
  CAL_REZERO_SAMPLE
};

enum RunState : uint8_t {
  STATE_ON = 0,
  STATE_OFF_LOW,
  STATE_OFF_HIGH,
  STATE_OFF_MANUAL
};

// متغيرات المعايرة المؤقتة
CalState calState = CAL_IDLE;
uint16_t calTick  = 0;
uint8_t  calBlockIdx = 0;
float    calSum   = 0.0f;
float    calBlocks[BLOCKS_STD];
uint16_t stepBuf[STEP_BUF_LEN];
float    calZeroTmp = 509.0f;
float    calAdc50Tmp = 566.6f;
float    calLutTmp[5];
float    calSpreadMax = 0.0f;
float    calResidCounts = 0.0f;
float    calTauRiseMs = 0.0f;
float    calTauFallMs = 0.0f;
float    calAlphaRiseTmp = 0.06f;
float    calAlphaFallTmp = 0.08f;
uint8_t  verifyIdx = 1;
float    verifyMaxAbsErr = 0.0f;

// متغيرات حالة التحكم ومرشح Median3 وتتبع التبديل
uint16_t lastDuty         = 0;
RunState runState         = STATE_OFF_LOW;
RunState lastLoggedState  = STATE_OFF_LOW;
bool     controllerActive = false;
bool     manualOff        = false;
bool     firstLog         = true;
float    coilFraction     = 0.0f;
uint8_t  lowTripCount     = 0;
uint8_t  safeLowCount     = 0;
uint8_t  highTripCount    = 0;
uint8_t  spikeCount       = 0;

bool  medInit  = false;
float medPrev1 = 0.0f;
float medPrev2 = 0.0f;

float setpointCounts = 0.0f;
float integralTerm   = 0.0f;
float filteredPos    = 0.0f;
float prevFiltPos    = 0.0f;
bool  firstSample    = true;
unsigned long lastLoopUs  = 0;
unsigned long lastPrintMs = 0;

void setupPWM_31kHz() {
  pinMode(PWM_PIN, OUTPUT);
  digitalWrite(PWM_PIN, LOW);
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  ICR1   = PWM_TOP;
  TCCR1A = (1 << WGM11);                               // Mode 14: Fast PWM (TOP = ICR1)
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);  // Prescaler = 1 -> 31.25 kHz
  OCR1A  = 0;
  lastDuty = 0;
}

void setupADC_250kHz() {
  // Prescaler 64 -> 250 kHz ADC clock (~52 us/read, Sample-and-Hold بعد 6-10 us من البدء)
  ADCSRA = (ADCSRA & ~((1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0)))
         | (1 << ADPS2) | (1 << ADPS1);
  (void)analogRead(HALL_PIN); // قراءة أولية لتثبيت المرجع
}

void writePWM(uint16_t duty) {
  if (duty == 0) {
    TCCR1A &= ~(1 << COM1A1);   // فصل الخرج لإعطاء صفر فولت نظيف دون نبضة إبرية
    digitalWrite(PWM_PIN, LOW);
    OCR1A    = 0;
    lastDuty = 0;
  } else {
    if (duty > PWM_TOP) duty = PWM_TOP;
    OCR1A    = duty;
    TCCR1A  |= (1 << COM1A1);   // Non-inverting PWM على D9
    lastDuty = duty;
  }
}

int analogReadSynced() {
  if (lastDuty > 0 && lastDuty < PWM_TOP) {
    uint16_t winLo, winHi;
    if (lastDuty <= (PWM_TOP >> 1)) {
      // النافذة OFF هي [lastDuty, 511] (عرض >= 256 عدة = 16 us)
      winLo = lastDuty + 16;
      winHi = lastDuty + 64;
    } else {
      // النافذة ON هي [0, lastDuty] (عرض >= 256 عدة = 16 us)
      winLo = 16;
      winHi = 64;
    }
    uint16_t tries = 0;
    while (tries < 250) {
      uint16_t t = TCNT1;
      if (t >= winLo && t <= winHi) break;
      tries++;
    }
  }
  return analogRead(HALL_PIN);
}

// يأخذ 4 قراءات متزامنة بعيداً عن حواف PWM، يحذف الأعلى والأدنى، ويعيد مجموع الوسطيين (0..2046)
uint16_t readHallMid2Sum() {
  uint16_t sum = 0;
  uint16_t mn  = 1024;
  uint16_t mx  = 0;
  for (uint8_t i = 0; i < 4; i++) {
    uint16_t x = (uint16_t)analogReadSynced();
    sum += x;
    if (x < mn) mn = x;
    if (x > mx) mx = x;
  }
  return sum - mn - mx;
}

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

float lookupCoilCounts(float frac) {
  if (frac <= 0.0f) return 0.0f;
  if (frac >= 1.0f) return coilLut[4];
  float scaled = frac * 4.0f;
  uint8_t idx = (uint8_t)scaled;
  if (idx >= 4) return coilLut[4];
  float t = scaled - (float)idx;
  return coilLut[idx] + t * (coilLut[idx + 1] - coilLut[idx]);
}

void updateSetpoint() {
  float dir = MAGNET_INCREASES_ADC ? 1.0f : -1.0f;
  setpointCounts = dir * (adcTarget2cm - adcNoMagnet);
  if (setpointCounts < 10.0f) {
    setpointCounts = 71.0f;
  }
}

uint32_t computeChecksum(const CalData& d) {
  const uint8_t* p = (const uint8_t*)&d;
  size_t n = offsetof(CalData, checksum);
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < n; i++) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

void saveCalibrationToEEPROM() {
  CalData d;
  d.magic       = CAL_MAGIC;
  d.adcNoMagnet = adcNoMagnet;
  for (uint8_t i = 0; i < 5; i++) d.coilLut[i] = coilLut[i];
  d.alphaRise   = coilAlphaRise;
  d.alphaFall   = coilAlphaFall;
  d.checksum    = computeChecksum(d);
  EEPROM.put(0, d);
}

bool loadCalibrationFromEEPROM() {
  CalData d;
  EEPROM.get(0, d);
  if (d.magic != CAL_MAGIC || d.checksum != computeChecksum(d)) return false;
  if (!isfinite(d.adcNoMagnet) || d.adcNoMagnet < 200.0f || d.adcNoMagnet > 800.0f) return false;
  if (!isfinite(d.alphaRise) || d.alphaRise < 0.03f || d.alphaRise > 0.50f) return false;
  if (!isfinite(d.alphaFall) || d.alphaFall < 0.03f || d.alphaFall > 0.50f) return false;
  if (d.coilLut[0] != 0.0f || !isfinite(d.coilLut[4]) || d.coilLut[4] < 5.0f) return false;
  for (uint8_t i = 1; i < 5; i++) {
    if (!isfinite(d.coilLut[i]) || d.coilLut[i] <= d.coilLut[i - 1]) return false;
  }

  adcNoMagnet   = d.adcNoMagnet;
  for (uint8_t i = 0; i < 5; i++) coilLut[i] = d.coilLut[i];
  coilAlphaRise = d.alphaRise;
  coilAlphaFall = d.alphaFall;
  return true;
}

float trimmedMean(float* arr, uint8_t n, uint8_t trim, float* outMin, float* outMax) {
  for (uint8_t i = 1; i < n; i++) {
    float key = arr[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
  *outMin = arr[0];
  *outMax = arr[n - 1];
  float sum = 0.0f;
  uint8_t count = n - (uint8_t)(2 * trim);
  for (uint8_t i = trim; i < n - trim; i++) {
    sum += arr[i];
  }
  return sum / (float)count;
}

float computeRiseTauMs(float dir, float zeroAdc, float delta50) {
  float thresh = 0.632f * delta50;
  for (uint8_t k = 0; k < STEP_BUF_LEN - 1; k++) {
    float d0 = dir * ((stepBuf[k] * 0.5f) - zeroAdc);
    float d1 = dir * ((stepBuf[k + 1] * 0.5f) - zeroAdc);
    if (d0 >= thresh && d1 >= thresh) return (float)(k + 1);
  }
  return -1.0f;
}

float computeFallTauMs(float dir, float endAdc, float drop50) {
  float thresh = 0.368f * drop50;
  for (uint8_t k = 0; k < STEP_BUF_LEN - 1; k++) {
    float d0 = dir * ((stepBuf[k] * 0.5f) - endAdc);
    float d1 = dir * ((stepBuf[k + 1] * 0.5f) - endAdc);
    if (d0 <= thresh && d1 <= thresh) return (float)(k + 1);
  }
  return -1.0f;
}

float tauMsToAlpha(float tauMs) {
  if (tauMs < 0.0f) return 0.08f;
  if (tauMs < 2.0f) tauMs = 2.0f;
  if (tauMs > 30.0f) tauMs = 30.0f;
  return 1.0f - expf(-1.0f / tauMs);
}

void finishCalibration(bool setManualOff) {
  writePWM(0);
  calState         = CAL_IDLE;
  coilFraction     = 0.0f;
  controllerActive = false;
  manualOff        = setManualOff;
  integralTerm     = 0.0f;
  firstSample      = true;
  medInit          = false;
  lowTripCount     = 0;
  safeLowCount     = 0;
  highTripCount    = 0;
  spikeCount       = 0;
  lastLoggedState  = setManualOff ? STATE_OFF_MANUAL : STATE_OFF_LOW;
  lastPrintMs      = millis();
}

void printConfigHeader() {
  Serial.print(F("CFG2 SP=")); Serial.print(setpointCounts, 1);
  Serial.print(F(" Kp="));     Serial.print(Kp, 2);
  Serial.print(F(" Ki="));     Serial.print(Ki, 2);
  Serial.print(F(" Kd="));     Serial.print(Kd, 2);
  Serial.print(F(" FF="));     Serial.print(vFeedforward, 1);
  Serial.print(F(" CS="));     Serial.print(coilScale, 2);
  Serial.print(F(" TF="));     Serial.print(TAU_F * 1000.0f, 2);
  Serial.print(F(" DL="));     Serial.print(D_OUT_LIMIT, 1);
  Serial.print(F(" IL="));     Serial.print(INTEGRAL_LIMIT, 1);
  Serial.print(F(" AR="));     Serial.print(coilAlphaRise, 3);
  Serial.print(F(" AF="));     Serial.print(coilAlphaFall, 3);
  Serial.print(F(" PL="));     Serial.print(POS_OFF_LOW, 1);
  Serial.print(F(" NL="));     Serial.print(POS_ON_LOW, 1);
  Serial.print(F(" OH="));     Serial.print(POS_OFF_HIGH_MARGIN, 1);
  Serial.print(F(" NH="));     Serial.print(POS_ON_HIGH_MARGIN, 1);
  Serial.print(F(" TT="));     Serial.print(TRIP_TICKS);
  Serial.print(F(" TS="));     Serial.print(TRIP_TICKS_LOW_SAFE);
  Serial.print(F(" SK="));     Serial.print(SPIKE_THRESH, 1);
  Serial.print(F(" LM="));     Serial.println(ON_LOG_MS);
}

void printStateLog(RunState state, float rawAdc, float posCounts, float rawDelta, float coilEst, float dOut, float uVolts) {
  if (state == STATE_ON)            Serial.print(F("ON "));
  else if (state == STATE_OFF_LOW)  Serial.print(F("OFF_L "));
  else if (state == STATE_OFF_HIGH) Serial.print(F("OFF_H "));
  else                              Serial.print(F("OFF_M "));

  Serial.print(F("P=")); Serial.print(posCounts, 1);
  Serial.print(F(" E=")); Serial.print(setpointCounts - posCounts, 1);
  Serial.print(F(" R=")); Serial.print(rawDelta, 1);
  Serial.print(F(" C=")); Serial.print(coilEst, 1);
  if (state == STATE_ON) {
    Serial.print(F(" I=")); Serial.print(integralTerm, 1);
    Serial.print(F(" D=")); Serial.print(dOut, 1);
    Serial.print(F(" U=")); Serial.print(uVolts, 1);
    Serial.print(F(" K=")); Serial.println(spikeCount);
  } else {
    Serial.print(F(" A=")); Serial.print(rawAdc, 1);
    Serial.print(F(" U=")); Serial.println(uVolts, 1);
  }
}

bool magnetAppearsRemoved() {
  float curAdc = readHallMid2Sum() * 0.5f;
  if (curAdc < 350.0f || curAdc > 670.0f) {
    Serial.print(F("ABORT: Remove magnet >=30cm (A0="));
    Serial.print(curAdc, 1);
    Serial.println(F(")"));
    return false;
  }
  return true;
}

void handleSerialTuning() {
  if (!Serial.available()) return;
  char cmd = Serial.read();

  if (cmd == 'o' || cmd == 'O') {
    while (Serial.available()) Serial.read();
    bool wasCal = (calState != CAL_IDLE);
    finishCalibration(true);
    Serial.println(wasCal ? F("Calibration aborted (Manual OFF).") : F("Manual OFF enabled (send r to resume)."));
    return;
  }

  if (cmd == '\r' || cmd == '\n' || cmd == ' ') return;

  if (calState != CAL_IDLE) {
    while (Serial.available()) Serial.read();
    return;
  }

  if (cmd == 'q' || cmd == 'Q') {
    while (Serial.available()) Serial.read();
    printConfigHeader();
    return;
  }

  if (cmd == 'r' || cmd == 'R') {
    while (Serial.available()) Serial.read();
    manualOff        = false;
    controllerActive = false;
    firstSample      = true;
    medInit          = false;
    lowTripCount     = 0;
    safeLowCount     = 0;
    highTripCount    = 0;
    spikeCount       = 0;
    integralTerm     = 0.0f;
    lastPrintMs      = millis();
    Serial.println(F("Run mode armed (hold magnet at ~2 cm)."));
    return;
  }

  if (cmd == 'c' || cmd == 'C') {
    while (Serial.available()) Serial.read();
    writePWM(0);
    if (!magnetAppearsRemoved()) return;
    controllerActive = false;
    calTick          = 0;
    calBlockIdx      = 0;
    calSum           = 0.0f;
    calSpreadMax     = 0.0f;
    calState         = CAL_ZERO_SETTLE;
    Serial.println(F("Calibrating (~4.2 s): 24V ON, magnet >=30cm..."));
    return;
  }

  if (cmd == 'v' || cmd == 'V') {
    while (Serial.available()) Serial.read();
    writePWM(0);
    if (!magnetAppearsRemoved()) return;
    controllerActive = false;
    verifyIdx        = 1;
    calTick          = 0;
    calBlockIdx      = 0;
    calSum           = 0.0f;
    verifyMaxAbsErr  = 0.0f;
    writePWM(CAL_DUTIES[verifyIdx]);
    calState         = CAL_VERIFY_SETTLE;
    Serial.println(F("Verifying 25/50/75% (~1.8 s)..."));
    return;
  }

  if (cmd == 'z' || cmd == 'Z') {
    while (Serial.available()) Serial.read();
    writePWM(0);
    if (!magnetAppearsRemoved()) return;
    controllerActive = false;
    calTick          = 0;
    calBlockIdx      = 0;
    calSum           = 0.0f;
    calState         = CAL_REZERO_SETTLE;
    Serial.println(F("Quick re-zero (~0.6 s)..."));
    return;
  }

  char buf[20];
  uint8_t len = Serial.readBytesUntil('\n', buf, sizeof(buf) - 1);
  buf[len] = '\0';
  char* endPtr = nullptr;
  float val = (float)strtod(buf, &endPtr);
  if (endPtr == buf || !isfinite(val)) return; // تجاهل القيم غير الصالحة دون تصفير المتغير

  char c = (cmd >= 'A' && cmd <= 'Z') ? (char)(cmd + 32) : cmd;
  float applied = 0.0f;
  switch (c) {
    case 'p': Kp = applied = constrain(val, 0.0f, 300.0f); break;
    case 'i': Ki = applied = constrain(val, 0.0f, 100.0f); break;
    case 'd': Kd = applied = constrain(val, 0.0f, 30.0f);  break;
    case 'f': vFeedforward = applied = constrain(val, 0.0f, V_SUPPLY); break;
    case 'k': coilScale = applied = constrain(val, 0.20f, 1.50f); break;
    case 's': setpointCounts = applied = constrain(setpointCounts + val, 10.0f, 250.0f); break;
    case 'a': setpointCounts = applied = constrain(val, 10.0f, 250.0f); break;
    case 't':
      applied = constrain(val, 1.0f, 100.0f);
      TAU_F = applied * 0.001f;
      DERIV_ALPHA = TS / (TAU_F + TS);
      break;
    case 'g': D_OUT_LIMIT = applied = constrain(val, 0.5f, V_SUPPLY); break;
    case 'm': INTEGRAL_LIMIT = applied = constrain(val, 0.0f, 15.0f); break;
    case 'e': coilAlphaRise = applied = constrain(val, 0.01f, 0.50f); break;
    case 'w': coilAlphaFall = applied = constrain(val, 0.01f, 0.50f); break;
    case 'l': POS_OFF_LOW = applied = constrain(val, 0.0f, 60.0f); break;
    case 'n': POS_ON_LOW = applied = constrain(val, 10.0f, 120.0f); break;
    case 'h': POS_OFF_HIGH_MARGIN = applied = constrain(val, 5.0f, 120.0f); break;
    case 'u': POS_ON_HIGH_MARGIN = applied = constrain(val, 0.0f, 100.0f); break;
    case 'b': TRIP_TICKS = (uint8_t)(constrain(val, 1.0f, 20.0f) + 0.5f); applied = TRIP_TICKS; break;
    case 'j': TRIP_TICKS_LOW_SAFE = (uint8_t)(constrain(val, 10.0f, 250.0f) + 0.5f); applied = TRIP_TICKS_LOW_SAFE; break;
    case 'x': SPIKE_THRESH = applied = constrain(val, 2.0f, 60.0f); break;
    case 'y': ON_LOG_MS = (uint16_t)(constrain(val, 10.0f, 250.0f) + 0.5f); applied = ON_LOG_MS; break;
    default:  return;
  }

  Serial.print(F("SET ")); Serial.print(c); Serial.print('='); Serial.println(applied, 3);
}

void runCalibration(uint16_t rawSum, float rawAdc, float dir) {
  float mn = 0.0f, mx = 0.0f;

  switch (calState) {
    case CAL_ZERO_SETTLE:
      if (++calTick >= 500) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_ZERO_SAMPLE;
      }
      break;

    case CAL_ZERO_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_STD) {
          calZeroTmp   = trimmedMean(calBlocks, BLOCKS_STD, 3, &mn, &mx);
          calLutTmp[0] = 0.0f;
          calSpreadMax = mx - mn;
          writePWM(CAL_DUTIES[2]);
          calTick  = 0;
          calState = CAL_50_SETTLE;
        }
      }
      break;

    case CAL_50_SETTLE:
      if (calTick < STEP_BUF_LEN) stepBuf[calTick] = rawSum;
      if (++calTick >= 500) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_50_SAMPLE;
      }
      break;

    case CAL_50_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_STD) {
          calAdc50Tmp  = trimmedMean(calBlocks, BLOCKS_STD, 3, &mn, &mx);
          if (mx - mn > calSpreadMax) calSpreadMax = mx - mn;
          calLutTmp[2] = dir * (calAdc50Tmp - calZeroTmp);
          if (calLutTmp[2] <= 1.0f) {
            Serial.println(F("ABORT: 50% shift <= 1.0. Check 24V power/polarity/MAGNET_INCREASES_ADC."));
            finishCalibration(false);
            return;
          }
          calTauRiseMs    = computeRiseTauMs(dir, calZeroTmp, calLutTmp[2]);
          calAlphaRiseTmp = tauMsToAlpha(calTauRiseMs);
          writePWM(0);
          calTick  = 0;
          calState = CAL_FALL_SETTLE;
        }
      }
      break;

    case CAL_FALL_SETTLE:
      if (calTick < STEP_BUF_LEN) stepBuf[calTick] = rawSum;
      if (++calTick >= 400) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_RESID_SAMPLE;
      }
      break;

    case CAL_RESID_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_FAST) {
          float adcResid  = trimmedMean(calBlocks, BLOCKS_FAST, 2, &mn, &mx);
          calResidCounts  = dir * (adcResid - calZeroTmp);
          float drop50    = dir * (calAdc50Tmp - adcResid);
          calTauFallMs    = (drop50 > 1.0f) ? computeFallTauMs(dir, adcResid, drop50) : -1.0f;
          calAlphaFallTmp = tauMsToAlpha(calTauFallMs);
          writePWM(CAL_DUTIES[1]);
          calTick  = 0;
          calState = CAL_25_SETTLE;
        }
      }
      break;

    case CAL_25_SETTLE:
      if (++calTick >= 400) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_25_SAMPLE;
      }
      break;

    case CAL_25_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_STD) {
          float adc25  = trimmedMean(calBlocks, BLOCKS_STD, 3, &mn, &mx);
          if (mx - mn > calSpreadMax) calSpreadMax = mx - mn;
          calLutTmp[1] = dir * (adc25 - calZeroTmp);
          writePWM(CAL_DUTIES[3]);
          calTick  = 0;
          calState = CAL_75_SETTLE;
        }
      }
      break;

    case CAL_75_SETTLE:
      if (++calTick >= 400) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_75_SAMPLE;
      }
      break;

    case CAL_75_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_STD) {
          float adc75  = trimmedMean(calBlocks, BLOCKS_STD, 3, &mn, &mx);
          if (mx - mn > calSpreadMax) calSpreadMax = mx - mn;
          calLutTmp[3] = dir * (adc75 - calZeroTmp);
          writePWM(CAL_DUTIES[4]);
          calTick  = 0;
          calState = CAL_100_SETTLE;
        }
      }
      break;

    case CAL_100_SETTLE:
      if (++calTick >= 350) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_100_SAMPLE;
      }
      break;

    case CAL_100_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_FAST) {
          writePWM(0);
          float adc100 = trimmedMean(calBlocks, BLOCKS_FAST, 2, &mn, &mx);
          if (mx - mn > calSpreadMax) calSpreadMax = mx - mn;
          calLutTmp[4] = dir * (adc100 - calZeroTmp);

          bool monotonic = true;
          for (uint8_t i = 1; i < 5; i++) {
            if (calLutTmp[i] <= calLutTmp[i - 1] + 0.5f) monotonic = false;
          }

          if (!monotonic) {
            Serial.println(F("ABORT: Non-monotonic curve (noise/movement). Old cal kept."));
          } else {
            adcNoMagnet   = calZeroTmp;
            for (uint8_t i = 0; i < 5; i++) coilLut[i] = calLutTmp[i];
            coilAlphaRise = calAlphaRiseTmp;
            coilAlphaFall = calAlphaFallTmp;
            updateSetpoint();
            saveCalibrationToEEPROM();

            Serial.println(F("--- Calibration Saved to EEPROM ---"));
            Serial.print(F("NO_MAG=")); Serial.print(adcNoMagnet, 2);
            Serial.print(F("  SP=")); Serial.print(setpointCounts, 1);
            Serial.print(F("  resid=")); Serial.print(calResidCounts, 2);
            Serial.print(F("  spread=")); Serial.println(calSpreadMax, 2);
            Serial.print(F("LUT: 0%=0.0  25%=")); Serial.print(coilLut[1], 1);
            Serial.print(F("  50%=")); Serial.print(coilLut[2], 1);
            Serial.print(F("  75%=")); Serial.print(coilLut[3], 1);
            Serial.print(F("  100%=")); Serial.print(coilLut[4], 1);
            Serial.print(F("  (2x50%=")); Serial.print(coilLut[2] * 2.0f, 1);
            Serial.println(F(")"));
            Serial.print(F("tauRise=")); Serial.print(calTauRiseMs, 0);
            Serial.print(F("ms (A_R=")); Serial.print(coilAlphaRise, 2);
            Serial.print(F(")  tauFall=")); Serial.print(calTauFallMs, 0);
            Serial.print(F("ms (A_F=")); Serial.print(coilAlphaFall, 2);
            Serial.println(F(")"));
            printConfigHeader();
          }
          finishCalibration(false);
        }
      }
      break;

    case CAL_VERIFY_SETTLE:
      if (++calTick >= 400) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        verifyMaxAbsErr = 0.0f;
        calState = CAL_VERIFY_SAMPLE;
      }
      break;

    case CAL_VERIFY_SAMPLE: {
      float instErr = fabsf((dir * (rawAdc - adcNoMagnet)) - coilLut[verifyIdx]);
      if (instErr > verifyMaxAbsErr) verifyMaxAbsErr = instErr;
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_FAST) {
          float avgAdc = trimmedMean(calBlocks, BLOCKS_FAST, 2, &mn, &mx);
          float rawD   = dir * (avgAdc - adcNoMagnet);
          float err    = rawD - coilLut[verifyIdx];
          Serial.print(F("VFY ")); Serial.print(verifyIdx * 25);
          Serial.print(F("% raw=")); Serial.print(rawD, 1);
          Serial.print(F(" est=")); Serial.print(coilLut[verifyIdx], 1);
          Serial.print(F(" err=")); Serial.print(err, 2);
          Serial.print(F(" pk=")); Serial.println(verifyMaxAbsErr, 1);

          verifyIdx++;
          if (verifyIdx <= 3) {
            writePWM(CAL_DUTIES[verifyIdx]);
            calTick  = 0;
            calState = CAL_VERIFY_SETTLE;
          } else {
            Serial.println(F("Verify done."));
            finishCalibration(false);
          }
        }
      }
      break;
    }

    case CAL_REZERO_SETTLE:
      if (++calTick >= 400) {
        calTick = 0; calBlockIdx = 0; calSum = 0.0f;
        calState = CAL_REZERO_SAMPLE;
      }
      break;

    case CAL_REZERO_SAMPLE:
      calSum += rawAdc;
      if (++calTick >= BLOCK_TICKS) {
        calBlocks[calBlockIdx++] = calSum / (float)BLOCK_TICKS;
        calTick = 0; calSum = 0.0f;
        if (calBlockIdx >= BLOCKS_FAST) {
          adcNoMagnet = trimmedMean(calBlocks, BLOCKS_FAST, 2, &mn, &mx);
          updateSetpoint();
          saveCalibrationToEEPROM();
          Serial.print(F("Re-zero saved: NO_MAG=")); Serial.print(adcNoMagnet, 2);
          Serial.print(F(" SP=")); Serial.print(setpointCounts, 1);
          Serial.print(F(" spread=")); Serial.println(mx - mn, 2);
          finishCalibration(false);
        }
      }
      break;

    case CAL_IDLE:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(25);
  setupPWM_31kHz();
  setupADC_250kHz();
  if (loadCalibrationFromEEPROM()) {
    Serial.println(F("Loaded calibration from EEPROM."));
  } else {
    Serial.println(F("Using default calibration (send c to calibrate)."));
  }
  updateSetpoint();
  printConfigHeader();
  Serial.println(F("Cmds: q=CFG2 c=Cal v=Verify z=ReZero o=Off r=Run p/i/d/f/k/a/s/t/g/m/e/w/l/n/h/u/b/j/x/y=Tune"));
  Serial.flush();
  lastLoopUs = micros();
}

void loop() {
  handleSerialTuning();

  unsigned long nowUs = micros();
  if ((unsigned long)(nowUs - lastLoopUs) < LOOP_PERIOD_US) {
    return;
  }
  if ((unsigned long)(nowUs - lastLoopUs) > 5000UL) {
    lastLoopUs  = nowUs;
    firstSample = true;
  } else {
    lastLoopUs += LOOP_PERIOD_US;
  }

  uint16_t rawSum = readHallMid2Sum();
  float rawAdc    = rawSum * 0.5f;
  const float dir = MAGNET_INCREASES_ADC ? 1.0f : -1.0f;

  if (calState != CAL_IDLE) {
    runCalibration(rawSum, rawAdc, dir);
    return;
  }

  float rawDelta    = dir * (rawAdc - adcNoMagnet);
  float coilEstFull = lookupCoilCounts(coilFraction);
  float coilEstCtrl = coilScale * coilEstFull;
  float rawPos      = rawDelta - coilEstCtrl;   // للتحكم (دون طرح زائد يسبب تغذية موجبة)
  float rawPosSafe  = rawDelta - coilEstFull;   // لاكتشاف سقوط المغناطيس بأمان حتى عند 24V

  if (!medInit) {
    medPrev1 = rawPos;
    medPrev2 = rawPos;
    medInit  = true;
  } else if (controllerActive && fabsf(rawPos - medPrev1) > SPIKE_THRESH) {
    if (spikeCount < 99) spikeCount++;
  }
  float posCounts = median3(rawPos, medPrev1, medPrev2);
  medPrev2 = medPrev1;
  medPrev1 = rawPos;

  unsigned long nowMs = millis();

  // منطق التشغيل والإيقاف مع Hysteresis وتثبيت منفصل للـ rawPosSafe
  if (manualOff) {
    controllerActive = false;
    runState         = STATE_OFF_MANUAL;
    lowTripCount     = 0;
    safeLowCount     = 0;
    highTripCount    = 0;
  } else if (controllerActive) {
    if (posCounts < POS_OFF_LOW) {
      safeLowCount  = 0;
      highTripCount = 0;
      if (++lowTripCount >= TRIP_TICKS) {
        controllerActive = false;
        runState         = STATE_OFF_LOW;
        lowTripCount     = 0;
      } else {
        runState = STATE_ON;
      }
    } else if (rawPosSafe < POS_OFF_LOW) {
      lowTripCount  = 0;
      highTripCount = 0;
      if (++safeLowCount >= TRIP_TICKS_LOW_SAFE) {
        controllerActive = false;
        runState         = STATE_OFF_LOW;
        safeLowCount     = 0;
      } else {
        runState = STATE_ON;
      }
    } else if (posCounts > (setpointCounts + POS_OFF_HIGH_MARGIN)) {
      lowTripCount = 0;
      safeLowCount = 0;
      if (++highTripCount >= TRIP_TICKS) {
        controllerActive = false;
        runState         = STATE_OFF_HIGH;
        highTripCount    = 0;
      } else {
        runState = STATE_ON;
      }
    } else {
      lowTripCount  = 0;
      safeLowCount  = 0;
      highTripCount = 0;
      runState      = STATE_ON;
    }
  } else {
    lowTripCount  = 0;
    safeLowCount  = 0;
    highTripCount = 0;
    if (posCounts >= POS_ON_LOW && posCounts <= (setpointCounts + POS_ON_HIGH_MARGIN)) {
      controllerActive = true;
      runState         = STATE_ON;
    } else if (posCounts < POS_ON_LOW) {
      runState = STATE_OFF_LOW;
    } else {
      runState = STATE_OFF_HIGH;
    }
  }

  if (!controllerActive) {
    writePWM(0);
    integralTerm = 0.0f;
    firstSample  = true;
    spikeCount   = 0;

    unsigned long elapsed = nowMs - lastPrintMs;
    bool stateChanged = (runState != lastLoggedState);
    if (firstLog || (stateChanged && elapsed >= MIN_STATE_PRINT_MS) || elapsed >= OFF_LOG_MS) {
      printStateLog(runState, rawAdc, posCounts, rawDelta, coilEstCtrl, 0.0f, 0.0f);
      lastPrintMs     = nowMs;
      lastLoggedState = runState;
      firstLog        = false;
    }

    coilFraction += coilAlphaFall * (0.0f - coilFraction);
    return;
  }

  if (firstSample) {
    filteredPos = posCounts;
    prevFiltPos = posCounts;
    firstSample = false;
  } else {
    filteredPos += DERIV_ALPHA * (posCounts - filteredPos);
  }

  float errorVolts  = (setpointCounts - posCounts) * ADC_TO_VOLTS;
  float dPosVoltsDt = ((filteredPos - prevFiltPos) * ADC_TO_VOLTS) / TS;
  prevFiltPos = filteredPos;

  float pOut = Kp * errorVolts;
  float dOut = constrain(-Kd * dPosVoltsDt, -D_OUT_LIMIT, D_OUT_LIMIT);

  float candidateIntegral = integralTerm + (Ki * errorVolts * TS);
  candidateIntegral = constrain(candidateIntegral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float uVolts = vFeedforward + pOut + candidateIntegral + dOut;
  if (uVolts > 0.0f && uVolts < V_SUPPLY) {
    integralTerm = candidateIntegral;
  }
  uVolts = constrain(uVolts, 0.0f, V_SUPPLY);

  float targetFraction = uVolts / V_SUPPLY;

  unsigned long elapsed = nowMs - lastPrintMs;
  bool stateChanged = (runState != lastLoggedState);
  if (firstLog || (stateChanged && elapsed >= MIN_STATE_PRINT_MS) || elapsed >= ON_LOG_MS) {
    printStateLog(runState, rawAdc, posCounts, rawDelta, coilEstCtrl, dOut, uVolts);
    lastPrintMs     = nowMs;
    lastLoggedState = runState;
    firstLog        = false;
    spikeCount      = 0;
  }

  float alpha = (targetFraction >= coilFraction) ? coilAlphaRise : coilAlphaFall;
  coilFraction += alpha * (targetFraction - coilFraction);

  uint16_t duty = (uint16_t)((targetFraction * PWM_TOP) + 0.5f);
  writePWM(duty);
}