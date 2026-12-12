#include <Arduino.h>
#include "ModestIoT.h"       // Framework que proporciona Device, Sensor, Actuator, Schedulers, etc.
#include "RTClib.h"          // Driver para el RTC DS1307

// ============================================================================
// CONFIGURACIÓN DE TIEMPOS (TIMING)
// ============================================================================
static const int           ASYNC_ENGINE_QUEUE_DEPTH          = 16;    // Tamaño de la cola de eventos del motor asíncrono
static const unsigned long SAMPLING_INTERVAL_IN_MILLISECONDS = 2000;  // Cada cuánto tiempo los sensores envían datos (2 seg)
static const int           TIMER_GROUP_INDEX                 = 0;     // Grupo de hardware timers del ESP32
static const unsigned long MAIN_LOOP_DELAY_IN_MILLISECONDS   = 60000; // loop() casi vacío (duerme 60 seg)
static const unsigned long BOOT_DELAY_IN_MILLISECONDS        = 1000;  // Espera 1 segundo al arrancar

// ============================================================================
// PARÁMETROS DEL BUZZER EN ESTADO CRÍTICO (DAMAGE)
// ============================================================================
static const int           DAMAGE_BUZZER_FREQUENCY_IN_HERTZ            = 2500; // Tono agudo de 2500 Hz
static const unsigned long DAMAGE_BUZZER_BEEP_DURATION_IN_MILLISECONDS = 250;  // Duración base del pitido

// ============================================================================
// IDs DE TIMERS INTERNOS (Deben ser únicos)
// ============================================================================
static const int           DAMAGE_BLINK_TIMER_EVENT_IDENTIFIER   = 1000; // ID para el parpadeo del LCD/LED en DAMAGE
static const unsigned long DAMAGE_BLINK_INTERVAL_IN_MILLISECONDS = 500;  // Parpadea cada 500 ms
static const int           WARNING_BLINK_TIMER_EVENT_IDENTIFIER  = 1001; // ID para el parpadeo del LED en WARNING
static const unsigned long WARNING_BLINK_INTERVAL_IN_MILLISECONDS= 1000; // Parpadea cada 1 segundo

// ============================================================================
// MENSAJES DEL LCD (Máximo 16 caracteres por línea)
// ============================================================================
static const char* const LCD_SECURE_MESSAGE  = "AEROPOD: SECURE";  // Estado Normal
static const char* const LCD_WARNING_MESSAGE = "COLD CHAIN WARN"; // Estado Warning
static const char* const LCD_DAMAGE_LINE_1   = "CRITICAL:";       // Estado Damage (Línea 1)
static const char* const LCD_DAMAGE_LINE_2   = "DAMAGE!";         // Estado Damage (Línea 2)

// ============================================================================
// OTROS PARÁMETROS
// ============================================================================
static const char* const FIRMWARE_VERSION = "SSD-808 FW 1.0.0";

// ============================================================================
// MAPEO DE PINES FÍSICOS
// ============================================================================
static const int HUMIDITY_AND_TEMPERATURE_SENSOR_PIN = 27; // DHT22
static const int GAS_ANALOG_PIN                      = 34; // Sensor de gas (Salida analógica)
static const int BUZZER_PIN                          = 25; // Buzzer
static const int LED_RED_PIN                         = 14; // LED Rojo de alerta
static const int LCD_I2C_ADDRESS                     = 0x27; // Dirección I2C del LCD

// ============================================================================
// UMBRALES DE OPERACIÓN (Valores que disparan las alertas)
// ============================================================================
static const float WARNING_TEMPERATURE_IN_CELSIUS = 6.0f;   // >= 6°C  -> WARNING
static const float DAMAGE_TEMPERATURE_IN_CELSIUS  = 12.0f;  // >= 12°C -> DAMAGE
static const float DAMAGE_GAS_IN_PPM              = 200.0f; // > 200 ppm -> DAMAGE

// Curva de calibración para el gas (LPG)
static const float GAS_CURVE_SLOPE     = -0.45f;
static const float GAS_CURVE_INTERCEPT = 0.90f;

// Configuración del bus I2C (SDA=21, SCL=22, 100 kHz) para el LCD
static const I2cBusConfiguration SMART_SENSE_I2C_CONFIGURATION{21, 22, 100000};

// ============================================================================
// ENUMERACIÓN DE ESTADOS DEL SISTEMA
// ============================================================================
enum class OperationState {Normal, WARNING, DAMAGE};

// ============================================================================
// CLASE PRINCIPAL DEL DISPOSITIVO
// Hereda de Device (ModestIoT) para recibir eventos en el método on()
// ============================================================================
class AeroPodDevice : public Device {
  private:
    // --- Periféricos ---
    ArduinoI2cBus         i2cBus;            // Bus I2C
    DhtSensor             humidityAndTemperatureSensor; // Sensor de Temp/Humedad
    GasSensor             gasSensor;         // Sensor de Gas
    CharacterLcdDisplay   statusDisplay;     // Pantalla LCD
    Buzzer                alarmBuzzer;       // Buzzer
    Led                   statusLedRed;      // LED Rojo
    RTC_DS1307            rtc;               // Reloj RTC

    // --- Variables de Estado ---
    float lastPpm = -1.0f;                   // Última lectura de gas
    OperationState currentState = OperationState::Normal; // Estado actual
    bool isRtcAvailable  = false;            // ¿Se encontró el RTC?
    bool hasCurrentMeasure = false;          // ¿Ya tenemos primera lectura del DHT22?
    bool damageDisplayVisible = true;        // Flag para parpadear el LCD en DAMAGE

    // ------------------------------------------------------------------------
    // Actualiza la primera línea del LCD con Temperatura y Humedad
    // ------------------------------------------------------------------------
    void updateCurrentMeasureDisplay() {
      char currentMeasureBuffer[17];
      if (hasCurrentMeasure) {
        snprintf(currentMeasureBuffer, sizeof(currentMeasureBuffer), "T: %.1fC H: %.0f%%",
                 _getTemperatureInCelsius(), _getRelativeHumidityInPercentage());
      } else {
        snprintf(currentMeasureBuffer, sizeof(currentMeasureBuffer), "Waiting DHT22");
      }
      statusDisplay.setLineBuffer(0, currentMeasureBuffer);
      statusDisplay.handle(CharacterLcdDisplay::UPDATE_TEXT_COMMAND);
    }

    // ------------------------------------------------------------------------
    // Controla el Buzzer según el estado actual
    // ------------------------------------------------------------------------
    void updateAlarmBuzzer() {
      if (currentState == OperationState::DAMAGE) {
        // Suena fijo e ininterrumpidamente (se reinicia con el timer)
        alarmBuzzer.setTone(DAMAGE_BUZZER_FREQUENCY_IN_HERTZ, DAMAGE_BUZZER_BEEP_DURATION_IN_MILLISECONDS);
        alarmBuzzer.handle(Buzzer::PLAY_TONE_COMMAND);
      } else if (currentState == OperationState::WARNING) {
        // Pitido corto de advertencia (solo al entrar al estado)
        alarmBuzzer.setTone(1000, 300);
        alarmBuzzer.handle(Buzzer::PLAY_TONE_COMMAND);
      } else {
        // Apagado en estado Normal
        alarmBuzzer.handle(Buzzer::TURN_OFF_COMMAND);
      }
    }

    // ------------------------------------------------------------------------
    // Controla el LED Rojo según el estado actual
    // ------------------------------------------------------------------------
    void updateStatusLed() {
      switch (currentState) {
        case OperationState::Normal:
          statusLedRed.handle(Led::TURN_OFF_COMMAND);
          break;
        case OperationState::WARNING:
          statusLedRed.handle(Led::TURN_ON_COMMAND);   // Se encenderá y apagará por el timer
          break;
        case OperationState::DAMAGE:
          statusLedRed.handle(Led::TURN_ON_COMMAND);   // Fijo
          break;
      }
    }

    // ------------------------------------------------------------------------
    // Actualiza la segunda línea del LCD con el mensaje de estado
    // ------------------------------------------------------------------------
    void updateStatusMessageDisplay() {
      const char* statusMessage = "";
      switch (currentState) {
        case OperationState::Normal:  statusMessage = LCD_SECURE_MESSAGE;  break;
        case OperationState::WARNING: statusMessage = LCD_WARNING_MESSAGE; break;
        case OperationState::DAMAGE:  statusMessage = damageDisplayVisible ? LCD_DAMAGE_LINE_2 : ""; break;
      }
      statusDisplay.setLineBuffer(1, statusMessage);
      statusDisplay.handle(CharacterLcdDisplay::UPDATE_TEXT_COMMAND);
    }

    // ------------------------------------------------------------------------
    // Lógica central: Evalúa sensores y decide si cambia de estado
    // ------------------------------------------------------------------------
    void evaluateOperationState() {
      // Si ya estamos en DAMAGE, nos quedamos ahí para siempre (seguridad)
      if (currentState == OperationState::DAMAGE) return;

      const float temperature = _getTemperatureInCelsius();
      const bool gasIsCritical         = lastPpm > DAMAGE_GAS_IN_PPM;
      const bool temperatureIsCritical = hasCurrentMeasure && temperature >= DAMAGE_TEMPERATURE_IN_CELSIUS;
      const bool temperatureIsWarning  = hasCurrentMeasure && temperature >= WARNING_TEMPERATURE_IN_CELSIUS;

      OperationState nextState = OperationState::Normal;

      // Prioridad: DAMAGE > WARNING > Normal
      if (gasIsCritical || temperatureIsCritical) {
        nextState = OperationState::DAMAGE;
      } else if (temperatureIsWarning) {
        nextState = OperationState::WARNING;
      }

      // Si el estado cambió, actualizamos todo el hardware
      if (nextState != currentState) {
        Serial.printf("[State] %s -> %s\n", stateName(currentState), stateName(nextState));
        currentState = nextState;
        updateCurrentMeasureDisplay();
        updateStatusMessageDisplay();
        updateStatusLed();
        updateAlarmBuzzer();
      }
    }

    // Devuelve el nombre del estado como string (útil para logs)
    static const char* stateName(OperationState state) {
      switch (state) {
        case OperationState::Normal:  return "NORMAL";
        case OperationState::WARNING: return "WARNING";
        case OperationState::DAMAGE:  return "DAMAGE";
      }
      return "?";
    }

    // Imprime en consola los valores crudos del sensor de gas
    void printGasReading() const {
      Serial.printf("[Gas] raw=%d  Rs=%.2f kOhm  Rs/R0=%.2f  ppm=%.0f\n",
                    gasSensor.getRawAnalogValue(),
                    gasSensor.getSensorResistanceInKiloOhm(),
                    gasSensor.getRsR0Ratio(),
                    gasSensor.getGasConcentrationInPpm());
    }

    // Getters de los sensores
    float _getTemperatureInCelsius() { return humidityAndTemperatureSensor.getTemperatureInCelsius(); }
    float _getRelativeHumidityInPercentage() { return humidityAndTemperatureSensor.getRelativeHumidityInPercentage(); }
    float _getGasConcentrationInPpm() { return gasSensor.getGasConcentrationInPpm(); }

  public:
    // ========================================================================
    // CONSTRUCTOR: Inicializa periféricos y pasa "this" para recibir eventos
    // ========================================================================
    AeroPodDevice(int gasAnalogPin, int dhtPin, int buzzerPin, int ledRed, uint8_t lcdAddr)
      : Device(SAMPLING_INTERVAL_IN_MILLISECONDS, TIMER_GROUP_INDEX),
      i2cBus(),
      humidityAndTemperatureSensor(dhtPin, DhtSensor::SENSOR_MODEL_DHT22, this),
      gasSensor(gasAnalogPin, -1, this, GasSensor::OperatingMode::RawMode),
      alarmBuzzer(buzzerPin, this),
      statusLedRed(ledRed, false, this),
      statusDisplay(i2cBus, lcdAddr, 16, 2, true, this)
    {}

    // ========================================================================
    // INICIALIZACIÓN (Equivalente al setup del dispositivo)
    // ========================================================================
    bool start() {
      // 1. Iniciar I2C y LCD
      if (i2cBus.start(SMART_SENSE_I2C_CONFIGURATION) != I2cStatus::Ok) {
        Serial.println("[SmartSense] I2C bus startup failed.");
        return false;
      }
      if (!statusDisplay.start()) {
        Serial.println("[SmartSense] LCD startup failed.");
      } else {
        statusDisplay.handle(CharacterLcdDisplay::TURN_BACKLIGHT_ON_COMMAND);
      }

      // 2. Iniciar RTC
      isRtcAvailable = rtc.begin();
      if (!isRtcAvailable) {
        Serial.println("[SmartSense] RTC not found.");
      } else if (!rtc.isrunning()) {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__))); // Ajustar a hora de compilación
      }

      // 3. Configurar DHT22 (tolerancia a fallos)
      humidityAndTemperatureSensor.setFaultThreshold(1);

      // 4. Configurar Sensor de Gas (calibración LPG)
      gasSensor.setGasCalibrationParameters(GasSensor::GasType::LPG, GAS_CURVE_SLOPE, GAS_CURVE_INTERCEPT);
      gasSensor.setTargetGas(GasSensor::GasType::LPG);
      gasSensor.startCalibration();   // Mide R0 durante 30 s en aire limpio
      Serial.println("[Gas] Calibrando 30 s: deja el sensor en aire limpio...");

      // 5. Registrar sensores en el planificador de eventos
      if (!appendSensorToScheduler(&gasSensor, Sensor::MEASURE_DATA_REQUESTED_EVENT_IDENTIFIER)) {
          Serial.println("[AirQualityMonitor] Failed to register the gas sensor.");
          return false;
      }
      if (!appendSensorToScheduler(&humidityAndTemperatureSensor, Sensor::MEASURE_DATA_REQUESTED_EVENT_IDENTIFIER)) {
          Serial.println("[AC Device] DHT22 scheduler registration failed.");
          return false;
      }

      // 6. Registrar timers internos (parpadeos)
      if (!appendSensorToScheduler(this, WARNING_BLINK_TIMER_EVENT_IDENTIFIER, WARNING_BLINK_INTERVAL_IN_MILLISECONDS, 0)) {
        Serial.println("[AeroPod] Failed to register the warning blink timer.");
        return false;
      }
      if (!appendSensorToScheduler(this, DAMAGE_BLINK_TIMER_EVENT_IDENTIFIER, DAMAGE_BLINK_INTERVAL_IN_MILLISECONDS, 0)) {
        Serial.println("[AeroPod] Failed to register the blink timer.");
        return false;
      }

      // 7. Actualizar hardware al estado inicial
      updateCurrentMeasureDisplay();
      updateStatusMessageDisplay();
      updateStatusLed();
      updateAlarmBuzzer();

      // 8. Arrancar el motor asíncrono
      return initializeAsynchronousEngine(ASYNC_ENGINE_QUEUE_DEPTH);
    }

    // ========================================================================
    // MANEJADOR DE EVENTOS (Callback principal)
    // ========================================================================
    void on (Event event) override {
      // --- A) Nuevos datos de sensores ---
      if (event.identifier == Sensor::DATA_READ_EVENT_IDENTIFIER) {
        if (event.sourceId == HUMIDITY_AND_TEMPERATURE_SENSOR_PIN) {
          hasCurrentMeasure = true;
          updateCurrentMeasureDisplay();
        } else {
          lastPpm = _getGasConcentrationInPpm();
          printGasReading();
        }
        evaluateOperationState(); // Verificar si cambia de estado

      // --- B) Timer de parpadeo en DAMAGE (LCD) ---
      } else if (event.identifier == DAMAGE_BLINK_TIMER_EVENT_IDENTIFIER) {
        if (currentState == OperationState::DAMAGE) {
          damageDisplayVisible = !damageDisplayVisible; // Alterna true/false
          updateCurrentMeasureDisplay();
          updateStatusMessageDisplay();
          updateAlarmBuzzer(); // Refresca el tono del buzzer
        }
        return;

      // --- C) Timer de parpadeo en WARNING (LED) ---
      } else if (event.identifier == WARNING_BLINK_TIMER_EVENT_IDENTIFIER) {
        if (currentState == OperationState::WARNING) {
          statusLedRed.handle(Led::TOGGLE_LED_COMMAND); // Cambia de estado el LED
        }
        return;
      }
    }
};

// Instancia global del dispositivo
static AeroPodDevice* aeroPodApplication = nullptr;

// ============================================================================
// SETUP (Arranque del ESP32)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(BOOT_DELAY_IN_MILLISECONDS);
  Device::setFirmwareVersion(FIRMWARE_VERSION);

  // Crear el dispositivo con los pines definidos
  aeroPodApplication = new AeroPodDevice(GAS_ANALOG_PIN,
    HUMIDITY_AND_TEMPERATURE_SENSOR_PIN, BUZZER_PIN, LED_RED_PIN, LCD_I2C_ADDRESS
  );

  if (aeroPodApplication->start()) {
    Serial.println("[System Boot] AeroPodDevice active.");
  } else {
    Serial.println("[SmartSense] Startup failed.");
  }
}

// ============================================================================
// LOOP (No tiene lógica, todo se maneja por eventos)
// ============================================================================
void loop() {
  vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_IN_MILLISECONDS));
}