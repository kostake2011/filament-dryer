/*
  iDryer EXT Standalone - Raspberry Pi Pico / Pro Micro RP2040
  Dual PID (воздух -> уставка нагревателя, нагреватель -> PWM)
  SHT31 (воздух) + NTC (нагреватель), защиты
  Экран ST7735 160x128 (буфер кадра): главный экран "кольцо-гейдж",
  меню с подменю (Заслонка / ПИД), контрастная палитра под TN-матрицу
  Пресеты: PLA / PETG / ABS / TPU / PA
  Настройки хранятся во flash (EEPROM-эмуляция)
  GP1 и GP4 не используются (см. config.h).
*/
#include <Arduino.h>
#include <string.h>
#include <Wire.h>
#include <SPI.h>
#include <EEPROM.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_SHT31.h>
#include <Servo.h>
#include "hardware/watchdog.h"
#include "config.h"
#include "gfx.h"

// ====================== Objects ======================
Adafruit_ST7735 tft = Adafruit_ST7735(&SPI, TFT_CS, TFT_DC, TFT_RST);
Adafruit_SHT31 sht31 = Adafruit_SHT31();
Servo flapServo;

// ====================== Types ======================
enum class Mode : uint8_t { Idle, Drying, Autotune, Error };
enum class Screen : uint8_t { Home, Menu, Tune };
enum class BtnEvt : uint8_t { None, Click, Long };

enum ItemId : uint8_t {
  // главное меню
  IT_START, IT_PRESET, IT_TEMP, IT_TIME, IT_M_SERVO, IT_M_PID,
  // подменю "Заслонка"
  IT_SRV_CLOSED, IT_SRV_OPEN, IT_SRV_PERIOD, IT_SRV_OPEN_SEC,
  IT_SRV_TEST_OPEN, IT_SRV_TEST_CLOSE,
  // подменю "ПИД"
  IT_KP, IT_KI, IT_KD, IT_DELTA, IT_PID_TUNE, IT_PID_RESET,
  // назад
  IT_BACK,
  IT_COUNT
};

enum MenuPage : uint8_t { MP_MAIN = 0, MP_SERVO = 1, MP_PID = 2 };

static const uint8_t ITEMS_MAIN[]  = { IT_START, IT_PRESET, IT_TEMP, IT_TIME, IT_M_SERVO, IT_M_PID, IT_BACK };
static const uint8_t ITEMS_SERVO[] = { IT_SRV_CLOSED, IT_SRV_OPEN, IT_SRV_PERIOD, IT_SRV_OPEN_SEC, IT_SRV_TEST_OPEN, IT_SRV_TEST_CLOSE, IT_BACK };
static const uint8_t ITEMS_PID[]   = { IT_KP, IT_KI, IT_KD, IT_DELTA, IT_PID_TUNE, IT_PID_RESET, IT_BACK };

struct MenuPageDef { const char* title; const uint8_t* items; uint8_t count; };
static const MenuPageDef PAGES[3] = {
  { "МЕНЮ",     ITEMS_MAIN,  sizeof(ITEMS_MAIN)  },
  { "ЗАСЛОНКА", ITEMS_SERVO, sizeof(ITEMS_SERVO) },
  { "ПИД",      ITEMS_PID,   sizeof(ITEMS_PID)   },
};

struct Preset { const char* name; uint8_t tempC; uint16_t minutes; };
static const Preset PRESETS[PRESET_COUNT] = {
  { "PLA",  PRESET_PLA_TEMP,  PRESET_PLA_MIN  },
  { "PETG", PRESET_PETG_TEMP, PRESET_PETG_MIN },
  { "ABS",  PRESET_ABS_TEMP,  PRESET_ABS_MIN  },
  { "TPU",  PRESET_TPU_TEMP,  PRESET_TPU_MIN  },
  { "PA",   PRESET_PA_TEMP,   PRESET_PA_MIN   },
};

// ====================== Settings (flash) ======================
struct Settings {
  uint32_t magic;
  uint8_t  version;
  uint8_t  preset;
  uint8_t  tempC;
  uint8_t  servoClosed;
  uint8_t  servoOpen;
  uint8_t  heaterDelta;   // °C: max (heater setpoint - air setpoint), default 40
  uint16_t dryMinutes;
  uint16_t servoPeriodMin;
  uint16_t servoOpenSec;
  float    hKp, hKi, hKd;
};

static const uint32_t SETTINGS_MAGIC = 0x49445259UL;  // 'IDRY'
static const uint8_t  SETTINGS_VER   = 3;             // v3: heaterDelta
static Settings cfg;

static void setDefaults() {
  cfg.magic = SETTINGS_MAGIC;
  cfg.version = SETTINGS_VER;
  cfg.preset = 0;
  cfg.tempC = PRESETS[0].tempC;
  cfg.dryMinutes = PRESETS[0].minutes;
  cfg.servoClosed = SERVO_CLOSED_ANGLE;
  cfg.servoOpen = SERVO_OPEN_ANGLE;
  cfg.heaterDelta = (uint8_t)HEATER_DELTA_C;
  cfg.servoPeriodMin = SERVO_PERIOD_MIN_DEFAULT;
  cfg.servoOpenSec = SERVO_OPEN_SEC_DEFAULT;
  cfg.hKp = PID_HEATER_KP;
  cfg.hKi = PID_HEATER_KI;
  cfg.hKd = PID_HEATER_KD;
}

static void sanitizeSettings() {
  if (cfg.preset > PRESET_CUSTOM) cfg.preset = PRESET_CUSTOM;
  cfg.tempC = constrain((int)cfg.tempC, SET_TEMP_MIN, SET_TEMP_MAX);
  cfg.dryMinutes = constrain((int)cfg.dryMinutes, SET_TIME_MIN_MIN, SET_TIME_MAX_MIN);
  cfg.servoClosed = constrain((int)cfg.servoClosed, 0, 180);
  cfg.servoOpen = constrain((int)cfg.servoOpen, 0, 180);
  if (cfg.servoPeriodMin > 600) cfg.servoPeriodMin = 600;
  cfg.servoOpenSec = constrain((int)cfg.servoOpenSec, 1, 3600);
  if (cfg.heaterDelta < HEATER_DELTA_MIN || cfg.heaterDelta > HEATER_DELTA_MAX)
    cfg.heaterDelta = (uint8_t)HEATER_DELTA_C;
  // выравнивание по шагу
  cfg.heaterDelta = (uint8_t)(HEATER_DELTA_MIN +
      ((cfg.heaterDelta - HEATER_DELTA_MIN) / HEATER_DELTA_STEP) * HEATER_DELTA_STEP);
  bool pidOk = (cfg.hKp > 0.0f && cfg.hKp < 1000.0f) &&
               (cfg.hKi >= 0.0f && cfg.hKi < 1000.0f) &&
               (cfg.hKd >= 0.0f && cfg.hKd < 10000.0f);
  if (!pidOk) {
    cfg.hKp = PID_HEATER_KP;
    cfg.hKi = PID_HEATER_KI;
    cfg.hKd = PID_HEATER_KD;
  }
}

static void loadSettings() {
  EEPROM.begin(sizeof(Settings));
  Settings tmp;
  EEPROM.get(0, tmp);
  if (tmp.magic == SETTINGS_MAGIC && tmp.version >= 1 && tmp.version <= SETTINGS_VER) {
    cfg = tmp;
    // миграция со v1: индекс 3 означал "Свой", теперь это TPU
    if (tmp.version == 1 && cfg.preset == 3) cfg.preset = PRESET_CUSTOM;
    // v1/v2: reserved было 0 → ставим дефолтную дельту
    if (tmp.version < 3 || cfg.heaterDelta < HEATER_DELTA_MIN || cfg.heaterDelta > HEATER_DELTA_MAX)
      cfg.heaterDelta = (uint8_t)HEATER_DELTA_C;
    cfg.version = SETTINGS_VER;
  } else {
    setDefaults();
  }
  sanitizeSettings();
}

static void saveSettings() {
  EEPROM.put(0, cfg);
  EEPROM.commit();
}

// ====================== State ======================
Mode mode = Mode::Idle;
static Screen screen = Screen::Home;
static bool editing = false;
const char* faultMsg = nullptr;

float airTemp = NAN;
float airHum  = NAN;
float heaterTemp = 25.0f;
uint8_t sensorFails = 0;
bool shtHave = false;
uint32_t lastHumMs = 0;

static bool tuneOk = false;
static bool shtOk() { return shtHave && sensorFails < 5; }

uint32_t lastPidMs = 0;
uint32_t dryStartMs = 0;
uint32_t dryTotalMs = 0;
bool fanOn = false;
bool fanForced = false;
bool servoIsOpen = false;
int  servoPreview = -1;

// Dual PID
double airSetpoint = 60, airInput = 0;
double heaterSetpoint = 0, heaterInput = 0, heaterOutput = 0;

#define PID_LIB_SAMPLE_MS (PID_SAMPLE_MS - 5)

// Внешний (воздушный) регулятор: медленный PI со смещением от уставки воздуха.
// Выход = на сколько °C уставка нагревателя выше уставки воздуха.
// Интеграл копится только вблизи уставки (|e| < AIR_I_BAND_C) и зажат -> нет windup.
struct AirCtl {
  float I = 0;
  float refAir = NAN; uint32_t refMs = 0; float rate = 1.0f;  // °C/с, скорость роста воздуха за ~30 с
  void reset() { I = 0; refAir = NAN; rate = 1.0f; }
  float update(float sp, float air, float dt, float maxOff) {
    uint32_t now = millis();
    if (isnan(refAir)) { refAir = air; refMs = now; }
    else if (now - refMs >= 30000) { rate = (air - refAir) / ((now - refMs) * 0.001f); refAir = air; refMs = now; }
    float e = sp - air;
    // Интеграл: всегда вблизи уставки; в широком окне - только если воздух "застрял" (не растёт).
    // Быстрый подход (ПЛА, пустая камера) интеграл не копит -> нет перелёта; тяжёлая катушка, где
    // воздух встал ниже цели, интеграл дожимает.
    bool stalled = rate < (AIR_STALL_C_PER_MIN / 60.0f);
    bool inBand = fabsf(e) < AIR_I_NEAR_C || (e > 0 && e < AIR_I_BAND_C && stalled);
    bool satHi = (PID_AIR_KP * e + I) >= maxOff && e > 0;  // anti-windup у потолка
    if (inBand && !satHi) {
      I += PID_AIR_KI * e * dt;
      if (I < 0) I = 0;
      if (I > maxOff) I = maxOff;
    }
    float off = PID_AIR_KP * e + I;
    if (off > maxOff) off = maxOff;
    if (off < -AIR_OFF_MIN_C) off = -AIR_OFF_MIN_C;
    return sp + off;
  }
};
static AirCtl airCtl;
#ifndef MANUAL
#define MANUAL 0
#endif
#ifndef AUTOMATIC
#define AUTOMATIC 1
#endif

// Внутренний ПИД нагревателя - перенос из iDryerControllerV2 (lib/PID/pid.cpp):
//  * производная по измерению через фильтр 1-го порядка (Tustin, tau = 4*dt) - нет скачков от шума датчика;
//  * условное интегрирование: интеграл не растёт, пока выход упирается в 0/100%;
//  * обратный пересчёт (back-calculation) гасит лишний интеграл после насыщения.
// Единицы коэффициентов те же, что и в прежней библиотеке (Kd в %·с/°C, Ki в %/(°C·с)),
// поэтому сохранённые в EEPROM значения подходят.
struct HeaterPID {
  double *in, *out, *sp;
  float Kp, Ki, Kd;
  float omin = 0, omax = 100;
  bool automatic = false;
  float integral = 0, valuePrev = 0, filterPrev = 0;
  uint32_t lastMs = 0;
  HeaterPID(double* i, double* o, double* s, float kp, float ki, float kd)
    : in(i), out(o), sp(s), Kp(kp), Ki(ki), Kd(kd) {}
  void SetTunings(float kp, float ki, float kd) { Kp = kp; Ki = ki; Kd = kd; }
  void SetOutputLimits(float lo, float hi) { omin = lo; omax = hi; }
  int GetMode() const { return automatic ? AUTOMATIC : MANUAL; }
  void SetMode(int m) {
    bool a = (m == AUTOMATIC);
    if (a && !automatic) {  // MANUAL -> AUTOMATIC: чистый старт без скачка
      integral = 0;
      valuePrev = (float)*in;
      filterPrev = 0;
      lastMs = millis();
    }
    automatic = a;
  }
  bool Compute() {
    if (!automatic) return false;
    uint32_t now = millis();
    float dt = (now - lastMs) * 0.001f;
    if (dt < 0.05f) return false;
    if (dt > 2.0f) {  // был провал по времени - не доверяем производной
      valuePrev = (float)*in; filterPrev = 0; dt = 0.25f;
    }
    lastMs = now;
    float value = (float)*in;
    float err = (float)*sp - value;

    // фильтрованная производная измерения (s/(tau*s+1), Tustin)
    float tau = 4.0f * 0.25f;  // 1 c
    float a = 1.0f + 2.0f * tau / dt, aPrev = 1.0f - 2.0f * tau / dt;
    float b = 2.0f / dt, bPrev = -2.0f / dt;
    float f = (value * b + valuePrev * bPrev - filterPrev * aPrev) / a;
    filterPrev = f;
    valuePrev = value;
    float deriv = -Kd * f;

    float uRaw = Kp * err + integral + deriv;
    float uSat = uRaw < omin ? omin : (uRaw > omax ? omax : uRaw);
    bool satHi = uRaw > omax, satLo = uRaw < omin;
    bool allow = (!satHi && !satLo) || (satHi && err < 0) || (satLo && err > 0);
    if (allow) integral += Ki * err * dt;
    if (Ki > 0.0f) {
      float aw = (uSat - uRaw) / 3.0f;       // back-calculation, tau_aw = 3*dt
      if (aw * integral < 0.0f) integral += aw;  // только уменьшаем |integral|
      if (integral < omin) integral = omin;
      if (integral > omax) integral = omax;
    } else {
      integral = 0;
    }
    float o = Kp * err + integral + deriv;
    *out = o < omin ? omin : (o > omax ? omax : o);
    return true;
  }
};
HeaterPID heaterPID(&heaterInput, &heaterOutput, &heaterSetpoint, PID_HEATER_KP, PID_HEATER_KI, PID_HEATER_KD);

static float respRefTemp = 0;
static uint32_t respRefMs = 0;

// ====================== Thermistor ======================
static double shC1 = 0, shC2 = 0, shC3 = 0;
static uint8_t ntcFault = 0;

static void thermistorInit() {
  const double t1 = THERM_T1 + 273.15, t2 = THERM_T2 + 273.15, t3 = THERM_T3 + 273.15;
  const double it1 = 1.0 / t1, it2 = 1.0 / t2, it3 = 1.0 / t3;
  const double l1 = log(THERM_R1), l2 = log(THERM_R2), l3 = log(THERM_R3);
  const double l1c = l1 * l1 * l1, l2c = l2 * l2 * l2, l3c = l3 * l3 * l3;
  const double it12 = it1 - it2, it13 = it1 - it3;
  const double l12 = l1 - l2, l13 = l1 - l3;
  const double l3_12 = l1c - l2c, l3_13 = l1c - l3c;
  shC3 = (it12 - it13 * l12 / l13) / (l3_12 - l3_13 * l12 / l13);
  shC2 = (it12 - shC3 * l3_12) / l12;
  shC1 = it1 - shC2 * l1 - shC3 * l1c;
}

float readThermistor() {
  uint32_t sum = 0;
  for (int i = 0; i < THERM_OVERSAMPLE; i++) sum += analogRead(PIN_THERMISTOR);
  int raw = (int)(sum / THERM_OVERSAMPLE);
  if (raw <= THERM_RAW_SHORT) { ntcFault = 1; return NAN; }
  if (raw >= THERM_RAW_OPEN)  { ntcFault = 2; return NAN; }
  ntcFault = 0;
  // защита от деления на ноль / насыщения (как в V2 thermistor_calc_temp)
  double v = (double)raw / 4095.0;
  if (v <= 0.0) v = 1e-6;
  if (v >= 1.0) v = 1.0 - 1e-6;
  double r = (double)THERMISTOR_PULLUP * v / (1.0 - v);
  if (r <= 0.0) { ntcFault = 1; return NAN; }
  double lr = log(r);
  double invT = shC1 + shC2 * lr + shC3 * lr * lr * lr;
  float t = (float)(1.0 / invT - 273.15);
  // EMA как ALPHA=0.05 в V2 — сглаживает шум АЦП для PID
  static float filt = 25.0f;
  static bool filtInit = false;
  if (!filtInit || isnan(filt)) { filt = t; filtInit = true; }
  else filt = THERM_EMA_ALPHA * t + (1.0f - THERM_EMA_ALPHA) * filt;
  return filt;
}

// ====================== Actuators ======================
void setHeaterPWM(uint8_t duty) {
  if (duty > HEATER_PWM_RANGE) duty = HEATER_PWM_RANGE;
  analogWrite(PIN_HEATER, duty);
}
void setFan(bool on) { digitalWrite(PIN_FAN, on ? HIGH : LOW); fanOn = on; }
void setServo(uint8_t angle) { flapServo.write(angle); }

// ====================== Toast ======================
static char toastBuf[64];
static uint32_t toastUntil = 0;
static bool uiDirty = true;

static void toast(const char* s) {
  strncpy(toastBuf, s, sizeof(toastBuf) - 1);
  toastBuf[sizeof(toastBuf) - 1] = 0;
  toastUntil = millis() + 2000;
  uiDirty = true;
}

// ====================== Mode control ======================
static void pidsOff() {
  heaterPID.SetMode(MANUAL);
}

// критическая авария: сброс только после остывания нагревателя или ребута
static bool faultCritical = false;
static float faultHeaterTrip = NAN;  // t° нагревателя в момент аварии
static float faultAirTrip = NAN;

static void enterError(const char* msg, bool critical) {
  mode = Mode::Error;
  faultMsg = msg;
  faultCritical = critical;
  faultHeaterTrip = heaterTemp;
  faultAirTrip = airTemp;
  fanForced = true;          // вентилятор всегда при аварии
  pidsOff();
  setHeaterPWM(0);
  // заслонка открыта
  servoPreview = (int)cfg.servoOpen;
  setServo(cfg.servoOpen);
  servoIsOpen = true;
  // UI: всегда экран аварии, даже из меню / автотюна
  screen = Screen::Home;
  editing = false;
  Serial.print(critical ? F("[FAULT:CRIT] ") : F("[FAULT] "));
  Serial.println(msg);
  uiDirty = true;
}

static bool canStartDrying() {
  if (mode == Mode::Error) { toast("Сначала сбросьте ошибку"); return false; }
  if (mode == Mode::Autotune) { toast("Идёт автотюн"); return false; }
  if (mode != Mode::Idle) return false;
  if (!shtOk()) { toast("Нет связи с SHT31"); return false; }
  return true;
}

static void startDrying() {
  if (!canStartDrying()) return;
  dryStartMs = millis();
  dryTotalMs = (uint32_t)cfg.dryMinutes * 60UL * 1000UL;
  airCtl.reset();
  heaterPID.SetMode(MANUAL);
  heaterOutput = 0;
  heaterPID.SetMode(AUTOMATIC);
  respRefTemp = heaterTemp;
  respRefMs = millis();
  mode = Mode::Drying;
  servoPreview = -1;  // забытое превью заслонки из меню не должно влиять
  Serial.println(F("Drying started"));
  uiDirty = true;
}

static void stopDrying() {
  if (mode == Mode::Drying) mode = Mode::Idle;
  pidsOff();
  setHeaterPWM(0);
  servoIsOpen = false;
  Serial.println(F("Stopped"));
  uiDirty = true;
}

static void clearError() {
  if (mode != Mode::Error) return;
  if (faultCritical) {
    if (isnan(heaterTemp) || heaterTemp > ERROR_CLEAR_HEATER_C) {
      char b[48];
      if (isnan(heaterTemp))
        snprintf(b, sizeof(b), "Ждите нагрев < %.0f C", (double)ERROR_CLEAR_HEATER_C);
      else
        snprintf(b, sizeof(b), "Сейчас %.0f, ждать < %.0f",
                 (double)heaterTemp, (double)ERROR_CLEAR_HEATER_C);
      toast(b);
      return;
    }
  }
  if (!sht31.begin(0x44)) Serial.println(F("SHT31 not found!"));
  sensorFails = 0;
  shtHave = false;
  fanForced = false;
  faultCritical = false;
  faultHeaterTrip = NAN;
  faultAirTrip = NAN;
  faultMsg = nullptr;
  servoPreview = -1;
  mode = Mode::Idle;
  uiDirty = true;
}

// ====================== Autotune (relay method) ======================
struct AutoTune {
  bool     heatOn = true;
  uint32_t startMs = 0;
  uint32_t lastOffMs = 0;
  float    minT = 1000, maxT = -1000, peak = 0;
  bool     havePeak = false;
  int      cycles = 0;
  int      n = 0;
  double   sumPeriod = 0;
  double   sumAmp = 0;
};
static AutoTune at;
static char tuneL1[64], tuneL2[64], tuneL3[64];

static void tuneMsg(const char* a, const char* b, const char* c) {
  snprintf(tuneL1, sizeof(tuneL1), "%s", a);
  snprintf(tuneL2, sizeof(tuneL2), "%s", b);
  snprintf(tuneL3, sizeof(tuneL3), "%s", c);
}


static void atStart() {
  if (!shtOk()) { toast("Нет связи с SHT31"); return; }
  if (mode != Mode::Idle) { toast("Только из Idle"); return; }
  at = AutoTune();
  at.startMs = millis();
  at.minT = at.maxT = heaterTemp;
  heaterPID.SetMode(MANUAL);
  mode = Mode::Autotune;
  tuneMsg("", "", "");
  screen = Screen::Tune;
  Serial.println(F("Autotune started"));
  uiDirty = true;
}

static void atEnd(bool ok, const char* l1, const char* l2, const char* l3) {
  mode = Mode::Idle;
  setHeaterPWM(0);
  tuneOk = ok;
  tuneMsg(l1, l2, l3);
  Serial.println(ok ? F("Autotune OK") : F("Autotune stopped"));
  if (screen != Screen::Tune) toast(ok ? "Автотюн завершён" : "Автотюн остановлен");
  uiDirty = true;
}

static void atFinish() {
  double Tu = (at.sumPeriod / at.n) / 1000.0;
  double a  = at.sumAmp / at.n;
  if (a < 0.2 || Tu < 1.0) {
    atEnd(false, "Автотюн не удался", "плохая амплитуда", "");
    return;
  }
  const double d = 50.0;
  double Ku = 4.0 * d / (PI * a);
  // Tyreus-Luyben (как в iDryerControllerV2): мягко, почти без перерегулирования
  double Kp = 0.31 * Ku;
  double Ti = 2.2 * Tu;
  double Td = 0.168 * Tu;
  double Ki = Kp / Ti;
  double Kd = Kp * Td;
  if (!(Kp > 0.1 && Kp < 500.0 && Ki >= 0 && Ki < 500.0 && Kd >= 0 && Kd < 5000.0)) {
    atEnd(false, "Автотюн не удался", "результат вне диапазона", "");
    return;
  }
  cfg.hKp = (float)Kp; cfg.hKi = (float)Ki; cfg.hKd = (float)Kd;
  heaterPID.SetTunings(cfg.hKp, cfg.hKi, cfg.hKd);
  saveSettings();
  char b1[48], b2[48], b3[48];
  snprintf(b1, sizeof(b1), "Kp %.2f", Kp);
  snprintf(b2, sizeof(b2), "Ki %.3f", Ki);
  snprintf(b3, sizeof(b3), "Kd %.1f (сохр.)", Kd);
  atEnd(true, b1, b2, b3);
  Serial.print(F("Tu=")); Serial.print(Tu); Serial.print(F(" a=")); Serial.println(a);
}

static void atStep(uint32_t now) {
  if (heaterTemp > HEATER_MAX_TEMP_C - 15.0f) {
    atEnd(false, "Автотюн прерван", "нагреватель перегрет", "");
    return;
  }
  if (now - at.startMs > AT_TIMEOUT_MS) {
    atEnd(false, "Автотюн прерван", "таймаут", "");
    return;
  }
  if (heaterTemp > at.maxT) at.maxT = heaterTemp;
  if (heaterTemp < at.minT) at.minT = heaterTemp;
  if (at.heatOn && heaterTemp >= AT_TARGET_C + AT_HYST_C) {
    at.heatOn = false;
    if (at.lastOffMs != 0 && at.havePeak) {
      at.cycles++;
      if (at.cycles > AT_SKIP_CYCLES) {
        at.sumPeriod += (double)(now - at.lastOffMs);
        at.sumAmp += (at.peak - at.minT) / 2.0;
        at.n++;
      }
    }
    at.lastOffMs = now;
    at.minT = at.maxT = heaterTemp;
    at.havePeak = false;
  } else if (!at.heatOn && heaterTemp <= AT_TARGET_C - AT_HYST_C) {
    at.heatOn = true;
    at.peak = at.maxT;
    at.havePeak = true;
  }
  setHeaterPWM(at.heatOn ? HEATER_PWM_RANGE : 0);
  if (at.n >= AT_CYCLES) atFinish();
}

// ====================== Safety ======================
static bool ntcIsBad() {
  return ntcFault != 0 || isnan(heaterTemp) || heaterTemp < THERM_MIN_C || heaterTemp > THERM_MAX_C;
}

// Допуск воздуха выше уставки (дальше — авария и стоп нагрева)
#ifndef AIR_OVERSHOOT_C
#define AIR_OVERSHOOT_C 5.0f
#endif
// Мягкий отсечки PWM до аварии
#ifndef AIR_SOFT_CUT_C
#define AIR_SOFT_CUT_C  2.0f
#endif

static const char* safetyFault() {
  if (ntcFault == 1) return "NTC: замыкание";
  if (ntcFault == 2) return "NTC: обрыв";
  if (ntcIsBad()) return "NTC вне диапазона";
  if (heaterTemp > HEATER_MAX_TEMP_C) return "Перегрев нагревателя";
  if (!isnan(airTemp) && airTemp > AIR_MAX_TEMP_C) return "Перегрев воздуха";
  // относительно уставки: 50°C + 5 → стоп при >55
  if (mode == Mode::Drying && !isnan(airTemp) &&
      airTemp > (float)cfg.tempC + AIR_OVERSHOOT_C) {
    return "Воздух выше уставки";
  }
  if (mode == Mode::Drying && !shtOk()) return "Нет связи с SHT31";
  return nullptr;
}

static bool heaterResponds(uint32_t now) {
  // Не проверяем ответ, если не сушим или duty ниже порога «должен греть» (V2 ~70%)
  if (mode != Mode::Drying || heaterOutput < (double)HEATER_ARM_PWM_PCT) {
    respRefTemp = heaterTemp;
    respRefMs = now;
    return true;
  }
  if (heaterTemp >= respRefTemp + HEATER_MIN_RESPONSE_C) {
    respRefTemp = heaterTemp;
    respRefMs = now;
    return true;
  }
  return (now - respRefMs) <= HEATER_RESPONSE_TIMEOUT_MS;
}

// ====================== Servo schedule ======================
static void updateServo(uint32_t now) {
  int angle = cfg.servoClosed;
  bool open = false;
  if (mode == Mode::Error) {
    angle = cfg.servoOpen;
    open = true;
    setServo((uint8_t)angle);
    servoIsOpen = true;
    return;
  }
  if (mode == Mode::Drying && cfg.servoPeriodMin > 0) {
    uint32_t periodMs = (uint32_t)cfg.servoPeriodMin * 60000UL;
    uint32_t openMs = (uint32_t)cfg.servoOpenSec * 1000UL;
    if (openMs >= periodMs) {
      open = true;
    } else {
      // первый период закрыто (прогрев), дальше открываем В НАЧАЛЕ каждого периода:
      // период 5 мин, окно 30 с -> открыто 5:00-5:30, 10:00-10:30, ...
      uint32_t el = now - dryStartMs;
      open = (el >= periodMs) && ((el % periodMs) < openMs);
      // окно, которое начинается в самом конце цикла, не открываем (иначе при длительности,
      // кратной периоду, заслонка дёргается открыться ровно в момент завершения)
      if (dryTotalMs > el && (dryTotalMs - el) <= (uint32_t)openMs + 1000UL) open = false;
      if (el >= dryTotalMs) open = false;
    }
    angle = open ? cfg.servoOpen : cfg.servoClosed;
  } else if (servoPreview >= 0 && mode != Mode::Drying && screen == Screen::Menu) {  // тест/превью только пока открыто меню
    angle = servoPreview;
  }
  servoIsOpen = open;
  setServo((uint8_t)angle);
}

static void updateFan() {
  bool want = fanOn;
  if (mode == Mode::Autotune || fanForced) want = true;
  else if (heaterTemp > FAN_ON_C) want = true;
  else if (heaterTemp < FAN_OFF_C) want = false;
  if (want != fanOn) setFan(want);
}

// ====================== Control tick ======================
static void readSensors(uint32_t now) {
  float t = sht31.readTemperature();
  if (isnan(t)) {
    if (sensorFails < 255) sensorFails++;
    if (sensorFails >= 5) shtHave = false;
  } else {
    airTemp = t + AIR_TEMP_OFFSET_C;  // калибровка по эталонному термистору
    sensorFails = 0;
    shtHave = true;
    if (isnan(airHum) || (now - lastHumMs) >= 1000) {
      float h = sht31.readHumidity();
      if (!isnan(h)) airHum = h;
      lastHumMs = now;
    }
  }
}

static void controlTick(uint32_t now) {
  readSensors(now);
  heaterTemp = readThermistor();

  if (mode != Mode::Error) {
    const char* f = safetyFault();
    bool crit = false;
    if (!f && !heaterResponds(now)) {
      f = "Нагреватель не греет";
      crit = true;
    }
    if (f) {
      // критические: перегревы, NTC, нет ответа нагревателя
      if (!crit) {
        crit = (strstr(f, "Перегрев") != nullptr) ||
               (strstr(f, "NTC") != nullptr) ||
               (strstr(f, "выше уставки") != nullptr);
      }
      // потеря SHT — не критическая (можно поправить датчик и сбросить)
      if (strstr(f, "SHT31") != nullptr) crit = false;
      enterError(f, crit);
    }
  } else {
    // в аварии продолжаем держать безопасное состояние
    setHeaterPWM(0);
    fanForced = true;
  }

  switch (mode) {
    case Mode::Drying: {
      airSetpoint = cfg.tempC;
      airInput = airTemp;
      heaterInput = heaterTemp;
      if (isnan(airTemp)) {
        heaterOutput = 0;
        setHeaterPWM(0);
      } else {
        if (heaterPID.GetMode() != AUTOMATIC) heaterPID.SetMode(AUTOMATIC);
        // Дельта из меню задана для 50 °C. Потери камеры растут с (T - 25 °C),
        // поэтому на горячих профилях потолок уставки нагревателя масштабируем автоматически:
        // 50 °C -> x1.0, 70 °C -> x1.8, 80 °C -> x2.2 (на холодных не меньше x0.6).
        double scale = constrain(((double)cfg.tempC - 25.0) / 25.0, 0.6, 3.0);
        double maxOff = constrain((double)cfg.heaterDelta * scale, 1.0,
                                  (double)HEATER_MAX_TEMP_C - 5.0 - (double)cfg.tempC);
        heaterSetpoint = constrain((double)airCtl.update((float)airSetpoint, airTemp,
                                   PID_SAMPLE_MS / 1000.0f, (float)maxOff),
                                   0.0, (double)HEATER_MAX_TEMP_C - 5.0);
        heaterPID.Compute();
        // страховка: воздух выше уставки+AIR_SOFT_CUT_C -> нагрев выкл (регуляторы не трогаем)
        if (airTemp > (float)cfg.tempC + AIR_SOFT_CUT_C) heaterOutput = 0;
        setHeaterPWM((uint8_t)(constrain(heaterOutput, 0.0, 100.0) * (HEATER_PWM_RANGE / 100.0)));
      }
      if (now - dryStartMs >= dryTotalMs) {
        stopDrying();
        toast("Сушка завершена");
      }
      break;
    }
    case Mode::Autotune:
      atStep(now);
      break;
    default:
      setHeaterPWM(0);
      break;
  }
  updateFan();
  updateServo(now);
}

// ====================== Encoder & button ======================
static volatile int32_t encCount = 0;
static volatile uint8_t encPrev = 0;
static int32_t encLast = 0;
static uint32_t ignoreEncUntil = 0;  // после клика кнопки EC11 часто даёт ложные импульсы
static const int8_t ENC_TABLE[16] = { 0,-1, 1, 0,  1, 0, 0,-1, -1, 0, 0, 1,  0, 1,-1, 0 };

static void encISR() {
  uint8_t cur = (uint8_t)((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
  encPrev = (uint8_t)(((encPrev << 2) | cur) & 0x0F);
  encCount = encCount + ENC_TABLE[encPrev];
}

static BtnEvt pollButton() {
  static bool lastRaw = false, stable = false, longFired = false;
  static uint32_t lastChange = 0, downMs = 0;
  bool raw = (digitalRead(PIN_ENC_BTN) == LOW);
  uint32_t now = millis();
  if (raw != lastRaw) {
    lastRaw = raw; lastChange = now;
    ignoreEncUntil = now + ENC_IGNORE_AFTER_BTN_MS;  // нажатие/отпускание шевелит вал EC11
  }
  if (raw) ignoreEncUntil = now + ENC_IGNORE_AFTER_BTN_MS;  // пока держат - энкодер игнорируем
  if ((now - lastChange) >= BTN_DEBOUNCE_MS && raw != stable) {
    stable = raw;
    if (stable) { downMs = now; longFired = false; }
    else if (!longFired) {
      ignoreEncUntil = now + ENC_IGNORE_AFTER_BTN_MS;
      return BtnEvt::Click;
    }
  }
  if (stable && !longFired && (now - downMs) >= BTN_LONG_MS) {
    longFired = true;
    ignoreEncUntil = now + ENC_IGNORE_AFTER_BTN_MS;
    return BtnEvt::Long;
  }
  return BtnEvt::None;
}

// ====================== Menu model ======================
static MenuPage menuPage = MP_MAIN;
static int  menuSel = 0;
static uint32_t lastMenuInputMs = 0;
#define MENU_IDLE_TIMEOUT_MS 30000UL
static int  menuTop = 0;
static int  savedSel = 0, savedTop = 0;
static int32_t editVal = 0, editOld = 0;

struct EditSpec { int32_t mn, mx, step; };

static bool isEditable(int id) {
  return id == IT_PRESET || id == IT_TEMP || id == IT_TIME ||
         id == IT_SRV_CLOSED || id == IT_SRV_OPEN || id == IT_SRV_PERIOD || id == IT_SRV_OPEN_SEC ||
         id == IT_DELTA;
}

// во время сушки температуру/пресет/дельту менять нельзя (время - можно, пересчитывается на лету)
static bool lockedWhileDrying(int id) {
  return mode == Mode::Drying && (id == IT_PRESET || id == IT_TEMP || id == IT_DELTA);
}

static EditSpec specOf(int id) {
  switch (id) {
    case IT_PRESET:       return { 0, PRESET_COUNT - 1, 1 };
    case IT_TEMP:         return { SET_TEMP_MIN, SET_TEMP_MAX, 1 };
    case IT_TIME:         return { SET_TIME_MIN_MIN, SET_TIME_MAX_MIN, 10 };
    case IT_SRV_CLOSED:   return { 0, 180, 1 };
    case IT_SRV_OPEN:     return { 0, 180, 1 };
    case IT_SRV_PERIOD:   return { 0, 600, 5 };
    case IT_SRV_OPEN_SEC: return { 1, 600, 1 };
    case IT_DELTA:        return { HEATER_DELTA_MIN, HEATER_DELTA_MAX, HEATER_DELTA_STEP };
    default:              return { 0, 0, 1 };
  }
}

static int32_t getValue(int id) {
  switch (id) {
    case IT_PRESET:       return cfg.preset;
    case IT_TEMP:         return cfg.tempC;
    case IT_TIME:         return cfg.dryMinutes;
    case IT_SRV_CLOSED:   return cfg.servoClosed;
    case IT_SRV_OPEN:     return cfg.servoOpen;
    case IT_SRV_PERIOD:   return cfg.servoPeriodMin;
    case IT_SRV_OPEN_SEC: return cfg.servoOpenSec;
    case IT_DELTA:        return cfg.heaterDelta;
    default:              return 0;
  }
}

static void syncPresetFlag() {
  cfg.preset = PRESET_CUSTOM;
  for (int i = 0; i < PRESET_COUNT; i++) {
    if (cfg.tempC == PRESETS[i].tempC && cfg.dryMinutes == PRESETS[i].minutes) cfg.preset = i;
  }
}

static void setValue(int id, int32_t v) {
  if (lockedWhileDrying(id)) return;
  switch (id) {
    case IT_PRESET:
      cfg.preset = (uint8_t)v;
      cfg.tempC = PRESETS[v].tempC;
      cfg.dryMinutes = PRESETS[v].minutes;
      break;
    case IT_TEMP:         cfg.tempC = (uint8_t)v; syncPresetFlag(); break;
    case IT_TIME:         cfg.dryMinutes = (uint16_t)v; syncPresetFlag(); break;
    case IT_SRV_CLOSED:   cfg.servoClosed = (uint8_t)v; break;
    case IT_SRV_OPEN:     cfg.servoOpen = (uint8_t)v; break;
    case IT_SRV_PERIOD:   cfg.servoPeriodMin = (uint16_t)v; break;
    case IT_SRV_OPEN_SEC: cfg.servoOpenSec = (uint16_t)v; break;
    case IT_DELTA:        cfg.heaterDelta = (uint8_t)v; break;
    default: break;
  }
  if (mode == Mode::Drying && id == IT_TIME) {
    dryTotalMs = (uint32_t)cfg.dryMinutes * 60UL * 1000UL;
  }
}

static const char* labelOf(int id) {
  switch (id) {
    case IT_START:          return (mode == Mode::Drying) ? "Остановить" : "Старт сушки";
    case IT_PRESET:         return "Пресет";
    case IT_TEMP:           return "Температура";
    case IT_TIME:           return "Время сушки";
    case IT_M_SERVO:        return "Заслонка";
    case IT_M_PID:          return "ПИД нагревателя";
    case IT_SRV_CLOSED:     return "Угол: закрыта";
    case IT_SRV_OPEN:       return "Угол: открыта";
    case IT_SRV_PERIOD:     return "Продув раз в";
    case IT_SRV_OPEN_SEC:   return "Открыта на";
    case IT_SRV_TEST_OPEN:  return "Тест: открыть";
    case IT_SRV_TEST_CLOSE: return "Тест: закрыть";
    case IT_KP:             return "Kp";
    case IT_KI:             return "Ki";
    case IT_KD:             return "Kd";
    case IT_DELTA:          return "Дельта нагрева";
    case IT_PID_TUNE:       return "Автотюн нагрева";
    case IT_PID_RESET:      return "Сброс PID";
    case IT_BACK:           return "Назад";
    default:                return "";
  }
}

static void valueStr(int id, int32_t v, char* buf, size_t n) {
  buf[0] = 0;
  switch (id) {
    case IT_PRESET:         snprintf(buf, n, "%s", (v >= 0 && v < PRESET_COUNT) ? PRESETS[v].name : "Свой"); break;
    case IT_TEMP:           snprintf(buf, n, "%ld°C", (long)v); break;
    case IT_TIME:           snprintf(buf, n, "%ld:%02ld", (long)(v / 60), (long)(v % 60)); break;
    case IT_M_SERVO:        if (cfg.servoPeriodMin == 0) snprintf(buf, n, "выкл"); else snprintf(buf, n, "%d мин", (int)cfg.servoPeriodMin); break;
    case IT_M_PID:          snprintf(buf, n, "d+%d", (int)cfg.heaterDelta); break;
    case IT_SRV_CLOSED:     snprintf(buf, n, "%ld°", (long)v); break;
    case IT_SRV_OPEN:       snprintf(buf, n, "%ld°", (long)v); break;
    case IT_SRV_PERIOD:     if (v == 0) snprintf(buf, n, "Выкл"); else snprintf(buf, n, "%ld мин", (long)v); break;
    case IT_SRV_OPEN_SEC:   snprintf(buf, n, "%ld с", (long)v); break;
    case IT_SRV_TEST_OPEN:  snprintf(buf, n, "клик"); break;
    case IT_SRV_TEST_CLOSE: snprintf(buf, n, "клик"); break;
    case IT_KP:             snprintf(buf, n, "%.2f", (double)cfg.hKp); break;
    case IT_KI:             snprintf(buf, n, "%.3f", (double)cfg.hKi); break;
    case IT_KD:             snprintf(buf, n, "%.1f", (double)cfg.hKd); break;
    case IT_DELTA:          snprintf(buf, n, "+%ld C", (long)v); break;
    case IT_PID_TUNE:       snprintf(buf, n, "запуск"); break;
    case IT_PID_RESET:      snprintf(buf, n, "удерж."); break;
    default: break;
  }
}

static void enterSub(MenuPage p) {
  savedSel = menuSel;
  savedTop = menuTop;
  menuPage = p;
  menuSel = 0;
  menuTop = 0;
  lastMenuInputMs = millis();
  uiDirty = true;
}

static void menuBack() {
  if (menuPage == MP_MAIN) {
    screen = Screen::Home;
  } else {
    menuPage = MP_MAIN;
    menuSel = savedSel;
    menuTop = savedTop;
  }
  uiDirty = true;
}

// ====================== Input handling ======================
static void toggleStartStop() {
  if (mode == Mode::Drying) stopDrying();
  else startDrying();
}

static void beginEdit(int id) {
  editing = true;
  editOld = getValue(id);
  editVal = editOld;
  if (id == IT_PRESET && editVal >= PRESET_COUNT) editVal = 0;
  if (id == IT_SRV_CLOSED || id == IT_SRV_OPEN) servoPreview = (int)editVal;
}

static void endEdit(bool apply, int id) {
  if (apply) {
    setValue(id, editVal);
    saveSettings();
  }
  editing = false;
  servoPreview = -1;
}

static void activateItem(int id) {
  switch (id) {
    case IT_START:
      toggleStartStop();
      screen = Screen::Home;
      break;
    case IT_M_SERVO:
      enterSub(MP_SERVO);
      break;
    case IT_M_PID:
      enterSub(MP_PID);
      break;
    case IT_PID_TUNE:
      if (mode == Mode::Idle) atStart();
      else if (mode == Mode::Drying) toast("Остановите сушку");
      else toast("Сначала сбросьте ошибку");
      break;
    case IT_PID_RESET:
      toast("Удерживайте для сброса");
      break;
    case IT_KP:
    case IT_KI:
    case IT_KD:
      toast("Меняется автотюном");
      break;
    case IT_SRV_TEST_OPEN:
      if (mode == Mode::Drying) {
        toast("Во время сушки нельзя");
      } else {
        servoPreview = (int)cfg.servoOpen;
        setServo(cfg.servoOpen);
        servoIsOpen = true;
        lastMenuInputMs = millis();
        toast("Заслонка: ОТКРЫТА");
        // остаёмся в меню «Заслонка»
      }
      break;
    case IT_SRV_TEST_CLOSE:
      if (mode == Mode::Drying) {
        toast("Во время сушки нельзя");
      } else {
        servoPreview = (int)cfg.servoClosed;
        setServo(cfg.servoClosed);
        servoIsOpen = false;
        lastMenuInputMs = millis();
        toast("Заслонка: ЗАКРЫТА");
      }
      break;
    case IT_BACK:
      menuBack();
      break;
    default:
      if (lockedWhileDrying(id)) toast("Остановите сушку");
      else if (isEditable(id)) beginEdit(id);
      break;
  }
}

static void handleInput(int detents, BtnEvt ev) {
  switch (screen) {
    case Screen::Home:
      if (ev == BtnEvt::Click) {
        if (mode == Mode::Error) clearError();
        else if (mode == Mode::Autotune) screen = Screen::Tune;
        else {
          screen = Screen::Menu;
          menuPage = MP_MAIN;
          menuSel = 0;
          menuTop = 0;
          editing = false;
          lastMenuInputMs = millis();
        }
      } else if (ev == BtnEvt::Long) {
        toggleStartStop();
      }
      break;

    case Screen::Menu: {
      const MenuPageDef& pg = PAGES[menuPage];
      int id = pg.items[menuSel];
      if (detents != 0 || ev != BtnEvt::None) lastMenuInputMs = millis();
      if (editing) {
        EditSpec sp = specOf(id);
        if (lockedWhileDrying(id)) { editing = false; servoPreview = -1; break; }
        if (detents != 0) {
          editVal = constrain(editVal + (int32_t)detents * sp.step, sp.mn, sp.mx);
          if (id == IT_SRV_CLOSED || id == IT_SRV_OPEN) servoPreview = (int)editVal;
        }
        if (ev == BtnEvt::Click) endEdit(true, id);
        else if (ev == BtnEvt::Long) endEdit(false, id);
      } else {
        if (detents != 0) menuSel = constrain(menuSel + detents, 0, (int)pg.count - 1);
        id = pg.items[menuSel];
        if (ev == BtnEvt::Click) activateItem(id);
        else if (ev == BtnEvt::Long) {
          // Long больше НЕ выходит из меню (из-за этого «само вылетало»).
          // Выход: пункт «Назад» / клик, либо таймаут простоя.
          if (id == IT_PID_RESET) {
            cfg.hKp = PID_HEATER_KP; cfg.hKi = PID_HEATER_KI; cfg.hKd = PID_HEATER_KD;
            heaterPID.SetTunings(cfg.hKp, cfg.hKi, cfg.hKd);
            saveSettings();
            toast("PID нагрева сброшен");
          } else if (id == IT_BACK) {
            menuBack();
          }
          // иначе игнор Long в меню
        }
      }
      break;
    }

    case Screen::Tune:
      if (ev != BtnEvt::None) {
        if (mode == Mode::Autotune) atEnd(false, "Автотюн прерван", "пользователем", "");
        else screen = Screen::Menu;
      }
      break;
  }
}

// ====================== Drawing: контрастная палитра под TN-матрицу ======================
static const uint16_t C_BG     = RGB565c(0, 0, 0);
static const uint16_t C_PANEL  = RGB565c(26, 34, 56);
static const uint16_t C_PANEL2 = RGB565c(48, 62, 96);
static const uint16_t C_EDGE   = RGB565c(96, 116, 160);
static const uint16_t C_TEXT   = RGB565c(255, 255, 255);
static const uint16_t C_SOFT   = RGB565c(205, 215, 235);
static const uint16_t C_DIM    = RGB565c(140, 155, 185);
static const uint16_t C_ACC    = RGB565c(0, 220, 255);
static const uint16_t C_OK     = RGB565c(0, 255, 140);
static const uint16_t C_WARN   = RGB565c(255, 190, 0);
static const uint16_t C_HOT    = RGB565c(255, 90, 0);
static const uint16_t C_ERR    = RGB565c(255, 60, 60);
static const uint16_t C_HDR    = RGB565c(14, 18, 32);
static const uint16_t C_EDITBG = RGB565c(90, 66, 0);
static const uint16_t C_MAG    = RGB565c(255, 64, 160);
static const uint16_t C_WHITE  = RGB565c(255, 255, 255);

static void uiCard(int x, int y, int w, int h, int r) {
  gRRectOutline(x, y, w, h, r, C_EDGE, C_PANEL);
}

static void uiHeader(const char* title) {
  gRect(0, 0, FB_W, 16, C_HDR);
  gGradH(0, 16, FB_W / 2, 1, C_ACC, C_MAG);
  gGradH(FB_W / 2, 16, FB_W - FB_W / 2, 1, C_MAG, C_WARN);
  gText(6, 2, FT_BOLD, C_TEXT, title);
}

static void drawStatus(uint32_t now) {
  const char* mn; uint16_t mc;
  switch (mode) {
    case Mode::Idle:     mn = "ГОТОВ";  mc = C_ACC;  break;
    case Mode::Drying:   mn = "СУШКА";  mc = C_OK;   break;
    case Mode::Autotune: mn = "ТЮНИНГ"; mc = C_WARN; break;
    default:             mn = "ОШИБКА"; mc = C_ERR;  break;
  }
  int tw = gTextW(FT_BOLD, mn);
  gTextR(154, 2, FT_BOLD, mc, mn);
  uint16_t dc = mc;
  if (mode == Mode::Idle) {
    uint8_t pulse = (uint8_t)(140 + 115 * sinf((float)now * 0.005f));
    dc = gMix565(mc, C_WHITE, pulse);
  }
  gCirc(154 - tw - 8, 8, 3, dc);
}

static void drawSplitTemp(int cx, int yB, const char* s, uint16_t c) {
  char bi[8], bf[8];
  const char* d = strchr(s, '.');
  if (d) {
    int n = (int)(d - s);
    if (n > 7) n = 7;
    memcpy(bi, s, n); bi[n] = 0;
    snprintf(bf, sizeof(bf), ".%s", d + 1);
  } else {
    snprintf(bi, sizeof(bi), "%s", s);
    bf[0] = 0;
  }
  int wI = gATextW(AF_BIG, bi);
  int wF = bf[0] ? gATextW(AF_MID, bf) : 0;
  int x0 = cx - (wI + wF) / 2;
  gAText(x0, yB - 30, AF_BIG, c, bi);
  if (wF) gAText(x0 + wI, yB - 15, AF_MID, c, bf);
}

static void drawItemIcon(uint8_t id, int x, int y, uint16_t c, uint16_t bg) {
  switch (id) {
    case IT_START:        gIcon(x, y, (mode == Mode::Drying) ? ICO_STOP : ICO_PLAY, 8, c); break;
    case IT_PRESET:       gIcon(x, y, ICO_BOX, 8, c); break;
    case IT_TEMP:         gIcon(x, y, ICO_THERM, 8, c); break;
    case IT_TIME:         drawClock(x + 4, y + 4, c); break;
    case IT_M_SERVO:      drawGear(x + 4, y + 4, c, bg); break;
    case IT_M_PID:        gIcon(x, y, ICO_SLIDERS, 8, c); break;
    case IT_SRV_CLOSED:   drawVent(x - 1, y - 1, false, c); break;
    case IT_SRV_OPEN:     drawVent(x - 1, y - 1, true, c); break;
    case IT_SRV_PERIOD:   drawClock(x + 4, y + 4, c); break;
    case IT_SRV_OPEN_SEC: gIcon(x, y, ICO_HOURGLASS, 8, c); break;
    case IT_SRV_TEST_OPEN:  drawVent(x - 1, y - 1, true, c); break;
    case IT_SRV_TEST_CLOSE: drawVent(x - 1, y - 1, false, c); break;
    case IT_KP:           gText(x - 1, y, FT_BOLD, c, "Kp"); break;
    case IT_KI:           gText(x - 1, y, FT_BOLD, c, "Ki"); break;
    case IT_KD:           gText(x - 1, y, FT_BOLD, c, "Kd"); break;
    case IT_DELTA:        gText(x - 1, y, FT_BOLD, c, "dT"); break;
    case IT_PID_TUNE:     drawFlame(x, y - 1, c); break;
    case IT_PID_RESET:    drawReset(x + 4, y + 4, c); break;
    case IT_BACK:         gIcon(x, y, ICO_BACK, 8, c); break;
  }
}

// ====================== Home (кольцо-гейдж) ======================
static void drawHome(uint32_t now) {
  gFill(C_BG);
  char b[40];

  uiHeader("iDryer");
  drawStatus(now);

  drawFan(70, 8, 5, fanOn ? (int)((now / 6) % 360) : 20, fanOn ? C_ACC : C_DIM, C_HDR);
  drawVent(82, 3, servoIsOpen, servoIsOpen ? C_WARN : C_DIM);

  const int cx = 50, cy = 57, rO = 37, rI = 32;
  bool ok = shtOk();
  float tgt = (float)cfg.tempC;
  uint16_t tc = C_ACC;
  float frac = 0;
  if (ok) {
    if (airTemp < tgt - 1.5f)       tc = C_ACC;
    else if (airTemp <= tgt + 2.0f) tc = C_OK;
    else if (airTemp <= tgt + 5.0f) tc = C_WARN;
    else                            tc = C_HOT;
    frac = constrain((airTemp - 20.0f) / (tgt - 20.0f), 0.0f, 1.0f);
  }
  gArc(cx, cy, rI, rO, 0, 360, C_PANEL2);
  if (mode == Mode::Idle) {
    float head = (float)((now / 25) % 360);
    const int TAIL = 36;
    for (int i = TAIL; i >= 1; i--) {
      float a1 = head - (i - 1) * 2.0f;
      uint8_t t = (uint8_t)(35 + 215 * (TAIL - i) / TAIL);
      gArc(cx, cy, rI, rO, a1 - 2.4f, a1, gMix565(C_PANEL2, C_ACC, t));
    }
    gArc(cx, cy, rI, rO, head - 2.0f, head + 3.0f, gMix565(C_ACC, C_WHITE, 140));
  } else if (frac > 0.004f) {
    gArc(cx, cy, rI, rO, 0, 360.0f * frac, tc);
  }

  // ---- значения: только FT_BOLD, яркий цвет, без AA-шрифтов ----
  // воздух (внутри кольца)
  gTextC(cx, 28, FT_TINY, C_DIM, "ВОЗДУХ");
  {
    // подложка, чтобы число не терялось на дуге
    gRect(cx - 28, 40, 56, 28, C_BG);
    if (!isnan(airTemp))
      snprintf(b, sizeof(b), "%d", (int)(airTemp + (airTemp >= 0 ? 0.5f : -0.5f)));
    else
      snprintf(b, sizeof(b), "--");
    gTextC(cx, 44, FT_BOLD, C_WHITE, b);          // крупная температура
    gTextC(cx, 58, FT_TINY, C_ACC, "C");
  }
  snprintf(b, sizeof(b), "цель %d C", (int)cfg.tempC);
  gTextC(cx, 74, FT_TINY, C_SOFT, b);

  // влажность
  uiCard(92, 20, 64, 34, 6);
  gText(98, 22, FT_TINY, C_DIM, "ВЛАЖН.");
  drawDrop(141, 21, C_ACC);
  gRect(100, 32, 48, 16, C_PANEL);  // очистка области числа
  if (!isnan(airHum))
    snprintf(b, sizeof(b), "%d %%", (int)(airHum + 0.5f));
  else
    snprintf(b, sizeof(b), "-- %%");
  gTextC(124, 34, FT_BOLD, C_WHITE, b);

  int pwm = 0;
  if (mode == Mode::Drying) pwm = (int)constrain(heaterOutput, 0.0, 100.0);
  else if (mode == Mode::Autotune) pwm = at.heatOn ? 100 : 0;
  uint16_t fc;
  if (mode == Mode::Idle) fc = isnan(heaterTemp) ? C_ERR : C_HOT;
  else fc = (pwm == 0) ? C_DIM : (pwm > 80 ? C_HOT : C_WARN);

  // нагреватель: факт NTC / цель каскада / PWM %
  uiCard(92, 58, 64, 34, 6);
  gText(98, 60, FT_TINY, C_DIM, "НАГРЕВ");
  drawFlame(141, 59, fc);
  // PWM % справа от заголовка
  snprintf(b, sizeof(b), "%d%%", pwm);
  gTextR(150, 60, FT_TINY, fc, b);
  gRect(96, 70, 56, 14, C_PANEL);
  if (!isnan(heaterTemp))
    snprintf(b, sizeof(b), "%d", (int)(heaterTemp + 0.5f));
  else
    snprintf(b, sizeof(b), "--");
  {
    int sp = (mode == Mode::Drying || mode == Mode::Autotune)
               ? (int)(heaterSetpoint + 0.5f) : 0;
    char line[20];
    if (sp > 0)
      snprintf(line, sizeof(line), "%s/%d", b, sp);  // факт/цель
    else
      snprintf(line, sizeof(line), "%s C", b);
    gTextC(124, 71, FT_BOLD, C_WHITE, line);
  }
  gBar(98, 88, 52, 2, pwm / 100.0f, fc, C_PANEL2);

  uiCard(4, 96, 152, 22, 6);
  drawClock(13, 106, mode == Mode::Drying ? C_OK : (mode == Mode::Idle ? C_ACC : C_DIM));
  uint32_t total = (mode == Mode::Drying) ? dryTotalMs / 1000UL : (uint32_t)cfg.dryMinutes * 60UL;
  uint32_t elapsed = (mode == Mode::Drying) ? (now - dryStartMs) / 1000UL : 0;
  uint32_t left = (elapsed >= total) ? 0 : (total - elapsed);
  snprintf(b, sizeof(b), "%lu:%02lu:%02lu", (unsigned long)(left / 3600),
           (unsigned long)((left % 3600) / 60), (unsigned long)(left % 60));
  gText(22, 102, FT_BOLD, mode == Mode::Drying ? C_WHITE : C_SOFT, b);
  snprintf(b, sizeof(b), "%s %d°", cfg.preset < PRESET_COUNT ? PRESETS[cfg.preset].name : "Свой", (int)cfg.tempC);
  gTextR(150, 100, FT_BOLD, C_ACC, b);
  gBar(8, 114, 144, 3, (mode == Mode::Drying && total > 0) ? (float)elapsed / (float)total : 0.0f, C_OK, C_PANEL2);

  const char* hint = (mode == Mode::Drying) ? "клик: меню   удерж.: стоп"
                                            : "клик: меню   удерж.: старт";
  gTextC(80, 120, FT_TINY, C_DIM, hint);
}

// ====================== Error ======================
static void drawError(uint32_t now) {       // <-- принимает now
  gFill(C_BG);
  char b[40];
  uiHeader("АВАРИЯ");
  drawStatus(now);                          // <-- now передаётся

  uiCard(4, 22, 152, 34, 6);
  drawWarn(10, 26, C_ERR, C_PANEL);
  gText(48, 27, FT_BOLD, C_TEXT, "Нагрев выключен");
  gText(48, 43, FT_MED, C_SOFT, fanForced ? "Вентилятор включён" : "Проверьте узел");

  uiCard(4, 60, 152, 18, 6);
  gTextC(80, 62, FT_BOLD, C_WARN, faultMsg ? faultMsg : "неизвестная ошибка");
  {
    char bt[40];
    int ht = isnan(faultHeaterTrip) ? -999 : (int)(faultHeaterTrip + 0.5f);
    int at = isnan(faultAirTrip) ? -999 : (int)(faultAirTrip + 0.5f);
    if (ht > -900 && at > -900)
      snprintf(bt, sizeof(bt), "сраб. возд.%d  нагр.%d", at, ht);
    else if (ht > -900)
      snprintf(bt, sizeof(bt), "сраб. нагрев %d C", ht);
    else
      bt[0] = 0;
    if (bt[0]) gTextC(80, 74, FT_TINY, C_SOFT, bt);
  }

  // Текущие температуры — крупные, белые (как на главном)
  {
    char ba[24], bh[24];
    if (isnan(airTemp)) snprintf(ba, sizeof(ba), "--");
    else snprintf(ba, sizeof(ba), "%d", (int)(airTemp + 0.5f));
    if (isnan(heaterTemp)) snprintf(bh, sizeof(bh), "--");
    else snprintf(bh, sizeof(bh), "%d", (int)(heaterTemp + 0.5f));

    gText(8, 84, FT_TINY, C_DIM, "ВОЗДУХ");
    gText(8, 94, FT_BOLD, C_WHITE, ba);
    gText(8 + gTextW(FT_BOLD, ba) + 2, 96, FT_TINY, C_SOFT, "C");

    gText(84, 84, FT_TINY, C_DIM, "НАГРЕВ");
    gText(84, 94, FT_BOLD, C_WHITE, bh);
    gText(84 + gTextW(FT_BOLD, bh) + 2, 96, FT_TINY, C_SOFT, "C");
  }

  if (faultCritical) {
    if (isnan(heaterTemp) || heaterTemp > ERROR_CLEAR_HEATER_C) {
      snprintf(b, sizeof(b), "сброс: нагрев < %.0f C", (double)ERROR_CLEAR_HEATER_C);
      gTextC(80, 114, FT_TINY, C_WARN, b);
      gTextC(80, 122, FT_TINY, C_DIM, "клик пока рано");
    } else {
      gTextC(80, 118, FT_TINY, C_OK, "клик: сброс (остыло)");
    }
  } else {
    gTextC(80, 118, FT_TINY, C_DIM, "клик: сбросить ошибку");
  }
}

// ====================== Menu ======================
static void drawMenu() {
  gFill(C_BG);
  const MenuPageDef& pg = PAGES[menuPage];
  char b[32];

  if (menuPage == MP_MAIN) snprintf(b, sizeof(b), "%s", pg.title);
  else snprintf(b, sizeof(b), "МЕНЮ > %s", pg.title);
  uiHeader(b);
  snprintf(b, sizeof(b), "%d/%d", menuSel + 1, pg.count);
  gTextR(154, 2, FT_BOLD, C_DIM, b);

  const int rows = 6, rowH = 15, y0 = 20;
  if (menuSel < menuTop) menuTop = menuSel;
  if (menuSel >= menuTop + rows) menuTop = menuSel - rows + 1;

  for (int r = 0; r < rows; r++) {
    int idx = menuTop + r;
    if (idx >= pg.count) break;
    uint8_t id = pg.items[idx];
    int y = y0 + r * rowH;
    bool sel = (idx == menuSel);
    bool isEdit = (sel && editing);

    if (sel) {
      if (isEdit) gRRect(3, y, 149, 14, 4, C_EDITBG);
      else uiCard(3, y, 149, 14, 4);
      gRect(4, y + 3, 2, 8, isEdit ? C_WARN : C_ACC);
    }

    uint16_t ic = sel ? (isEdit ? C_WARN : C_ACC) : C_DIM;
    drawItemIcon(id, 9, y + 3, ic, C_PANEL);
    gText(24, y + 1, FT_MED, sel ? C_TEXT : C_SOFT, labelOf(id));

    char v[24];
    valueStr(id, isEdit ? editVal : getValue(id), v, sizeof(v));
    uint16_t vc = sel ? C_ACC : C_DIM;
    if (isEdit) {
      vc = C_WARN;
      int vtw = gTextW(FT_MED, v);
      int xr = 138;
      gText(xr - vtw, y + 1, FT_MED, vc, v);
      int lx = xr - vtw - 6;
      gTri(lx, y + 7, lx + 3, y + 4, lx + 3, y + 10, vc);
      gTri(xr + 5, y + 7, xr + 2, y + 4, xr + 2, y + 10, vc);
    } else if (v[0]) {
      gTextR(146, y + 1, FT_MED, vc, v);
    }

    if (id == IT_M_SERVO || id == IT_M_PID) {
      gLine(149, y + 4, 152, y + 7, C_DIM);
      gLine(149, y + 10, 152, y + 7, C_DIM);
    }
  }

  if (pg.count > rows) {
    int trackH = rows * rowH;
    gRect(156, y0, 2, trackH, C_PANEL2);
    int thumbH = trackH * rows / pg.count;
    if (thumbH < 8) thumbH = 8;
    int thumbY = y0 + (trackH - thumbH) * menuTop / (pg.count - rows);
    gRect(156, thumbY, 2, thumbH, C_ACC);
  }

  gTextC(80, 120, FT_TINY, C_DIM,
         editing ? "клик: ОК   удерж.: отмена"
                 : "клик: выбор   удерж.: назад");
}

// ====================== Tune ======================
static void drawTune(uint32_t now) {
  gFill(C_BG);
  char b[40];
  uiHeader("АВТОТЮН");
  drawStatus(now);                          // <-- now передаётся

  if (mode == Mode::Autotune) {
    uiCard(4, 20, 152, 54, 6);
    gText(10, 24, FT_TINY, C_DIM, "НАГРЕВАТЕЛЬ");
    snprintf(b, sizeof(b), "цель %.0f°", (double)AT_TARGET_C);
    gTextR(150, 24, FT_TINY, C_SOFT, b);
    uint16_t tc = at.heatOn ? C_WARN : C_ACC;
    if (isnan(heaterTemp)) snprintf(b, sizeof(b), "--");
    else snprintf(b, sizeof(b), "%.1f", (double)heaterTemp);
    drawSplitTemp(60, 66, b, tc);
    drawFlame(136, 32, at.heatOn ? C_HOT : C_DIM);
    gBar(10, 68, 120, 3, (heaterTemp - 25.0f) / (AT_TARGET_C - 25.0f), tc, C_PANEL2);

    snprintf(b, sizeof(b), "Циклы: %d из %d", at.n, AT_CYCLES);
    gText(6, 80, FT_MED, C_TEXT, b);
    gBar(6, 94, 148, 4, (float)at.n / (float)AT_CYCLES, C_OK, C_PANEL2);
    uint32_t el = (now - at.startMs) / 1000UL;
    snprintf(b, sizeof(b), "Время: %lu:%02lu", (unsigned long)(el / 60), (unsigned long)(el % 60));
    gText(6, 103, FT_MED, C_SOFT, b);
    gTextC(80, 120, FT_TINY, C_DIM, "клик: прервать");
  } else {
    uiCard(4, 22, 152, 74, 6);
    if (tuneOk) {
      gIcon(12, 29, ICO_CHECK, 8, C_OK);
      gText(28, 27, FT_BOLD, C_OK, "Готово");
    } else {
      gLine(12, 29, 20, 37, C_ERR); gLine(13, 29, 21, 37, C_ERR);
      gLine(20, 29, 12, 37, C_ERR); gLine(21, 29, 13, 37, C_ERR);
      gText(28, 27, FT_BOLD, C_ERR, tuneL1);
    }
    gText(12, 47, FT_BOLD, C_TEXT, tuneOk ? tuneL1 : tuneL2);
    gText(12, 62, FT_BOLD, C_TEXT, tuneOk ? tuneL2 : "");
    gText(12, 77, FT_BOLD, C_TEXT, tuneOk ? tuneL3 : "");
    gTextC(80, 120, FT_TINY, C_DIM, "клик: назад");
  }
}

static void drawFrame(uint32_t now) {
  if (mode == Mode::Error) {
    drawError(now);
  } else {
    switch (screen) {
      case Screen::Home: drawHome(now); break;
      case Screen::Menu: drawMenu(); break;
      case Screen::Tune: drawTune(now); break;
    }
  }
  if (now < toastUntil) {
    int w = gTextW(FT_BOLD, toastBuf) + 20;
    if (w > 156) w = 156;
    int x = (FB_W - w) / 2;
    gRRectOutline(x, 98, w, 18, 7, C_EDGE, C_PANEL2);
    gTextC(80, 100, FT_BOLD, C_TEXT, toastBuf);
  }
  tft.drawRGBBitmap(0, 0, fb, FB_W, FB_H);
}

// ====================== Serial ======================
static void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd == "start") {
    startDrying();
  } else if (cmd == "stop") {
    if (mode == Mode::Drying) stopDrying();
  } else if (cmd.startsWith("temp ")) {
    int t = cmd.substring(5).toInt();
    if (mode == Mode::Drying) { Serial.println(F("Stop drying first")); return; }
    cfg.tempC = constrain(t, SET_TEMP_MIN, SET_TEMP_MAX);
    syncPresetFlag();
    Serial.print(F("Target set to "));
    Serial.println((int)cfg.tempC);
  }
}

// ====================== Двойной reset -> BOOTSEL ======================
#if ENABLE_DOUBLE_RESET_BOOT
#define DBL_RESET_MAGIC 0xB007CAFEUL
static uint32_t dblResetFlag __attribute__((section(".uninitialized_data.dblResetFlag")));

static void doubleResetCheck() {
  if (dblResetFlag == DBL_RESET_MAGIC) {
    dblResetFlag = 0;
    rp2040.rebootToBootloader();
  }
  dblResetFlag = DBL_RESET_MAGIC;
  delay(DOUBLE_RESET_WINDOW_MS);
  dblResetFlag = 0;
}
#endif

// ====================== Setup ======================
void setup() {
  pinMode(PIN_HEATER, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  // Частота и диапазон PWM как у V2 SoftPWM (низкая частота для нагревателя)
  analogWriteFreq(HEATER_PWM_FREQ_HZ);
  analogWriteRange(HEATER_PWM_RANGE);
  analogWrite(PIN_HEATER, 0);
  digitalWrite(PIN_FAN, LOW);

#if ENABLE_DOUBLE_RESET_BOOT
  doubleResetCheck();
#endif

  Serial.begin(115200);
  delay(500);
  Serial.println(F("\n=== iDryer EXT Pico ==="));

  analogReadResolution(12);  // обязательно: расчёт NTC на 0..4095
  loadSettings();
  thermistorInit();

  flapServo.attach(PIN_SERVO, 544, 2400);
  setServo(cfg.servoClosed);

  SPI.setSCK(TFT_SCLK);
  SPI.setTX(TFT_MOSI);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_BTN, INPUT_PULLUP);
  encPrev = (uint8_t)((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  Wire.setSDA(PIN_I2C_SDA);
  Wire.setSCL(PIN_I2C_SCL);
  Wire.begin();
  if (!sht31.begin(0x44)) {
    Serial.println(F("SHT31 not found (use Debug mode in menu for bench tests)"));
  } else {
    Serial.println(F("SHT31 OK"));
  }

  heaterPID.SetOutputLimits(0, 100);
  heaterPID.SetTunings(cfg.hKp, cfg.hKi, cfg.hKd);
  pidsOff();

  heaterTemp = readThermistor();

  if (watchdog_caused_reboot()) {
    Serial.println(F("WDT: reboot after hang (watchdog timeout)"));
  }

  Serial.println(F("Setup done. Encoder menu or Serial: start / stop / temp N"));

#if WATCHDOG_ENABLE
  // Как в V2: 4 с, pause_on_debug=false — в поле ресетит даже под отладчиком
  watchdog_enable(WATCHDOG_TIMEOUT_MS, false);
  Serial.print(F("Watchdog ON, timeout="));
  Serial.print(WATCHDOG_TIMEOUT_MS);
  Serial.println(F(" ms"));
#endif
}

// ====================== Loop ======================
void loop() {
#if WATCHDOG_ENABLE
  watchdog_update();  // кормим WDT каждый проход loop (как в V2)
#endif

  uint32_t now = millis();

  // --- ввод ---
  int32_t c;
  noInterrupts();
  c = encCount;
  interrupts();
  int32_t d = (c - encLast) / ENC_STEPS_PER_DETENT;
  encLast += d * ENC_STEPS_PER_DETENT;
#if ENC_REVERSE
  d = -d;
#endif
  // не больше одного щелчка за кадр — отсекает пачку дребезга
  if (d > 1) d = 1;
  if (d < -1) d = -1;
  if ((int32_t)(now - ignoreEncUntil) < 0) { d = 0; encLast = c; }  // импульсы дребезга выбрасываем целиком

  BtnEvt ev = pollButton();
  // клик и поворот в одном кадре: шум EC11 сдвигает пункт до activateItem
  // (Пресет → Старт = выход/старт сушки). Кнопка приоритетнее.
  if (ev != BtnEvt::None) d = 0;

  if (d != 0 || ev != BtnEvt::None) {
    handleInput((int)d, ev);
    uiDirty = true;
  }

  // handleInput мог обновить lastMenuInputMs/dryStartMs позже, чем взят now в начале loop:
  // без этого (now - X) уходит в 0xFFFFFFFF -> мгновенный выход из меню / «сушка завершена»
  now = millis();

  // --- управление ---
  if (now - lastPidMs >= PID_SAMPLE_MS) {
    lastPidMs = now;
    controlTick(now);
  }

  // Автовыход из меню при простое 30 с (как просили)
  if (screen == Screen::Menu && (int32_t)(now - lastMenuInputMs) >= (int32_t)MENU_IDLE_TIMEOUT_MS) {
    if (editing) {
      // отмена правки без сохранения
      editing = false;
      servoPreview = -1;
    }
    screen = Screen::Home;
    menuPage = MP_MAIN;
    uiDirty = true;
  }

  handleSerial();

  // --- экран ---
  static uint32_t lastDraw = 0;
  // одно объявление drawEvery: ускоряем отрисовку на Home, если крутится вент или "дышит" комета
  uint32_t drawEvery = (screen == Screen::Home && (fanOn || mode == Mode::Idle)) ? 120 : 250;
  if (uiDirty || (now - lastDraw) >= drawEvery) {
    lastDraw = now;
    uiDirty = false;
    drawFrame(now);
  }

  // --- отладка ---
  static uint32_t lastPrint = 0;
  if (now - lastPrint > 2000) {
    lastPrint = now;
    Serial.print(F("Air="));  Serial.print(airTemp, 1);
    Serial.print(F("C "));    Serial.print(airHum, 0);
    Serial.print(F("%  Htr=")); Serial.print(heaterTemp, 1);
    Serial.print(F("C  PWM=")); Serial.print((int)heaterOutput);
    Serial.print(F("  Mode=")); Serial.println((int)mode);
  }
}