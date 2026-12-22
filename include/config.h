#pragma once
// ====================== Hardware pins for Pro Micro RP2040 ======================
// GP1 и GP4 специально НЕ используются
// --- Силовая часть EXT ---
#define PIN_HEATER      0   // GP0  -> H0 (MOSFET)
#define PIN_FAN         3   // GP3  -> FAN0   (было GP1)
#define PIN_SERVO       2   // GP2  -> SRV0
// --- Терморезистор (ADC) ---
#define PIN_THERMISTOR  26  // GP26 = ADC0
// --- I2C SHT31 ---
#define PIN_I2C_SDA     12  // GP12 (I2C0 SDA; GP17 занят светодиодом платы)
#define PIN_I2C_SCL     13  // GP13 (I2C0 SCL)
// --- Экран 1.8" ST7735 128x160 SPI ---
#define TFT_CS          21  // GP21
#define TFT_DC          20  // GP20
#define TFT_RST         9   // GP9
#define TFT_MOSI        23  // GP23 (COPI)
#define TFT_SCLK        22  // GP22 (SCK)
// --- Энкодер EC11 ---
#define PIN_ENC_A       6   // GP6
#define PIN_ENC_B       7   // GP7
#define PIN_ENC_BTN     8   // GP8
// ====================== Safety limits (как в iDryerControllerV2) ======================
#define HEATER_MAX_TEMP_C     130.0f
#define ERROR_CLEAR_HEATER_C   55.0f   // сброс критической аварии только ниже этой t° нагревателя

#define AIR_MAX_TEMP_C         90.0f   // абсолютный потолок
#define AIR_OVERSHOOT_C         5.0f   // авария, если воздух > уставка+5
#define AIR_TEMP_OFFSET_C       2.0f   // поправка к SHT31 по эталону (°C, прибавляется к показаниям)
#define AIR_SOFT_CUT_C          2.0f   // PWM=0, если воздух > уставка+2
#define HEATER_MIN_RESPONSE_C   2.0f   // V2 = 0.1, у нас строже (меньше ложных срабатываний на шуме)
#define HEATER_RESPONSE_TIMEOUT_MS  (30UL * 60UL * 1000UL)
// Порог duty (%), ниже которого не считаем «должен греть» (V2 ~70%)
#define HEATER_ARM_PWM_PCT     70.0f
// ====================== PID defaults from iDryerControllerV2 ======================
#define PID_HEATER_KP   9.81f
#define PID_HEATER_KI   0.084f
#define PID_HEATER_KD   87.825f
// Внешний регулятор воздуха: медленный PI (Ti = Kp/Ki ~ 250 с). Старые 5.87/0.18/50 (Ti~33 с) были
// слишком быстрыми для воздуха в коробе -> автоколебания, упор в AIR_SOFT_CUT_C.
#define PID_AIR_KP      3.0f    // °C уставки нагревателя на 1 °C ошибки воздуха
#define PID_AIR_KI      0.012f  // °C/(°C*с)
#define AIR_I_NEAR_C    3.0f    // вблизи уставки (±3 °C) интеграл работает всегда
#define AIR_I_BAND_C    8.0f    // шире (до 8 °C ниже цели) - только если воздух застрял
#define AIR_STALL_C_PER_MIN 0.4f // "застрял" = растёт медленнее 0.4 °C/мин
#define AIR_OFF_MIN_C   10.0f   // насколько уставка нагревателя может уйти НИЖЕ уставки воздуха
#define PID_SAMPLE_MS   250
// ====================== Thermistor (V2: Generic 3950, Steinhart–Hart 3 точки) ======================
#define THERMISTOR_PULLUP     4700.0f   // подтяжка к 3V3, термистор на землю
#define THERM_T1   25.0
#define THERM_R1   100000.0
#define THERM_T2   150.0
#define THERM_R2   1770.0
#define THERM_T3   250.0
#define THERM_R3   230.0
#define THERM_MIN_C  -40.0f
#define THERM_MAX_C  160.0f
#define THERM_RAW_SHORT  40             // АЦП 12 бит: <= КЗ
#define THERM_RAW_OPEN   4040           // АЦП 12 бит: >= обрыв
#define THERM_OVERSAMPLE 16             // усреднение сырого АЦП
#define THERM_EMA_ALPHA  0.05f          // как ALPHA в V2: сглаживание °C после расчёта
// ====================== PWM нагревателя (hardware, близко к SoftPWM V2 ~5 Гц) ======================
// Низкая частота лучше для MOSFET + нагревателя с большой тепловой массой
#define HEATER_PWM_FREQ_HZ   20         // Гц (V2 SoftPWM часто 5; 10–50 — разумный диапазон)
#define HEATER_PWM_RANGE     255        // 0..255 duty
// ====================== Каскад PID ======================
#define HEATER_DELTA_C        40.0f   // default: макс. превышение уставки нагревателя над воздухом
#define HEATER_DELTA_MIN      10      // в меню
#define HEATER_DELTA_MAX      60
#define HEATER_DELTA_STEP     5
// ====================== Servo defaults ======================
#define SERVO_CLOSED_ANGLE    20
#define SERVO_OPEN_ANGLE      50
// ====================== Servo schedule defaults ======================
#define SERVO_PERIOD_MIN_DEFAULT  30   // раз в N минут открывать заслонку (0 = не открывать)
#define SERVO_OPEN_SEC_DEFAULT    20   // сколько секунд держать открытой
// ====================== Вентилятор (по температуре нагревателя) ======================
// V2: ON 55 / hyst 5 → OFF 50. У нас раньше ON — безопаснее для корпуса/мотора.
#define FAN_ON_C    40.0f
#define FAN_OFF_C   35.0f
// ====================== Энкодер / кнопка ======================
#define ENC_STEPS_PER_DETENT  4    // 4 для большинства EC11, 2 для некоторых
#define ENC_REVERSE           0
#define BTN_LONG_MS           1200  // было 700 — меньше ложных Long
#define ENC_IGNORE_AFTER_BTN_MS 500 // глушить A/B после клика (дребезг EC11)
#define BTN_DEBOUNCE_MS       60    // антидребезг кнопки
// ====================== Пределы настроек в меню ======================
#define SET_TEMP_MIN      30
#define SET_TEMP_MAX      90       // <= AIR_MAX_TEMP_C
#define SET_TIME_MIN_MIN  10
#define SET_TIME_MAX_MIN  1440
// ====================== Пресеты (температура воздуха, время в минутах) ======================
#define PRESET_COUNT      5
#define PRESET_CUSTOM     5
#define PRESET_PLA_TEMP   50
#define PRESET_PLA_MIN    240
#define PRESET_PETG_TEMP  60
#define PRESET_PETG_MIN   300
#define PRESET_ABS_TEMP   65
#define PRESET_ABS_MIN    240
#define PRESET_TPU_TEMP   60
#define PRESET_TPU_MIN    360
#define PRESET_PA_TEMP    75
#define PRESET_PA_MIN     360
// ====================== Автотюн PID нагревателя (relay method) ======================
#define AT_TARGET_C       80.0f
#define AT_HYST_C         1.0f
#define AT_SKIP_CYCLES    2
#define AT_CYCLES         5
#define AT_TIMEOUT_MS     (40UL * 60UL * 1000UL)
// ====================== Прочее ======================
#define ENABLE_DOUBLE_RESET_BOOT 1
#define DOUBLE_RESET_WINDOW_MS   400
// ====================== Watchdog (как в iDryerControllerV2) ======================
#define WATCHDOG_TIMEOUT_MS   4000   // ресет, если loop не кормит WDT дольше этого
#define WATCHDOG_ENABLE       1      // 0 — отключить (удобно при долгих паузах в отладке)
