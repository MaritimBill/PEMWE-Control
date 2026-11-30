/*
 * Arduino GIGA R1 WiFi lower controller / HIL interface.
 * -------------------------------------------------------------------
 * Plant bridge: USB CDC Serial request/response to MATLAB (1-s virtual plant step).
 * In compressed bench mode, one lower-MPC sample is executed per virtual second
 * without a one-second wall-clock delay; upper supervisory updates gate every 300 steps.
 * Supervisory and telemetry path: MQTT between GIGA and Python/web dashboard.
 * Operator display: Nextion on Serial3; DS3231 over I2C.
 * USB CDC Serial is exclusively the framed newline-delimited MATLAB plant link.
 *
 * IMPORTANT: the PEM process is simulated in MATLAB/Simulink during HIL.
 * This firmware does not constitute a certified physical-stack protection
 * system. Do not connect a real stack without independently validated
 * hardwired safety circuits, contactors and gas-analysis instrumentation.
 *
 * Compressed-HIL communication correction:
 *   - Plant telemetry is queued after each completed batch.
 *   - Failed MQTT client publications are retried while the board reconnects.
 *   - The upper supervisory watchdog starts only after PubSubClient reports
 *     that the telemetry packet was accepted for transmission.
 *   - An accepted publish is NOT a broker/application acknowledgement. For
 *     end-to-end delivery assurance, Python should acknowledge the telemetry
 *     sequence explicitly (future protocol enhancement).
 */
#include <Wire.h>
#include "RTClib.h"
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <math.h>
#include <stdarg.h>
#if defined(__has_include)
  #if __has_include(<mbed_stats.h>)
    #include <mbed_stats.h>
    #define HAS_MBED_STATS 1
  #endif
#endif
#ifndef HAS_MBED_STATS
  #define HAS_MBED_STATS 0
#endif

#if __has_include("secrets.h")
  #include "secrets.h"
#else
  // Create secrets.h beside this sketch and define your private credentials.
  #define WIFI_SSID "YourSSID_here"
  #define WIFI_PASS "YourPass_here"
#endif
#ifndef MQTT_HOST
  #define MQTT_HOST "broker.hivemq.com"
#endif
#ifndef MQTT_PORT
  #define MQTT_PORT 1883
#endif

// =====================================================================
// BENCH / HIL MODE SWITCHES
// =====================================================================
#define BENCH_MODE 0
#define BYPASS_SAFETY_PINS 1   // HIL bench only; not valid for physical-stack operation.
#define LOCAL_SIM_FALLBACK 0
// Batched time-compressed HIL: GIGA evaluates 300 consecutive 1-s virtual
// lower-MPC samples, sends their command sequence once to MATLAB, and receives
// the synchronised plant state after MATLAB integrates all 300 plant steps.
// This is an accelerated offline/bench experiment, NOT a hard real-time mode.
#define TIME_COMPRESSED_HIL 1
#define COMPRESSED_TELEMETRY_STRIDE_STEPS 300UL
#define COMPRESSED_BATCH_STEPS 300UL
static_assert(COMPRESSED_BATCH_STEPS == COMPRESSED_TELEMETRY_STRIDE_STEPS,
              "Batch size must equal the telemetry/supervisory interval in 1-s virtual steps");
// The supervisory computation/network response is allowed more wall time than
// a real-time control loop. Plant-link timeout remains independently bounded.
#define COMPRESSED_UPPER_WAIT_TIMEOUT_MS 120000UL
#define COMPRESSED_PLANT_LINK_TIMEOUT_MS 30000UL
#define COMPRESSED_COMMAND_TIMEOUT_SIM_S 600.0f
#define COMPRESSED_TELEMETRY_RETRY_MS 2000UL
#define COMPRESSED_TELEMETRY_DELIVERY_TIMEOUT_MS 180000UL
#ifndef ENABLE_GSM_FALLBACK
  #define ENABLE_GSM_FALLBACK 0
#endif
#if ENABLE_GSM_FALLBACK
  #define TINY_GSM_MODEM_SIM800
  #include <TinyGsmClient.h>
#endif

// ---------------- Network / MQTT settings ----------------
const char* WIFI_SSID = WIFI_SSID;
const char* WIFI_PASS = WIFI_PASS;
const char* MQTT_HOST = MQTT_HOST;
const uint16_t MQTT_PORT = MQTT_PORT;
const char* MQTT_CLIENT_ID = "m2-pem-giga";
const char* MQTT_GSM_CLIENT_ID = "m2-pem-giga-gsm";
const char* GSM_APN = "REPLACE_WITH_SIM_PROVIDER_APN";
const char* GSM_USER = "";
const char* GSM_PASS = "";

const char* TOPIC_COMMAND = "m2/knh_pem_hil_2026/upper/setpoint";
const char* TOPIC_TELEMETRY = "m2/knh_pem_hil_2026/arduino/telemetry";
const char* TOPIC_LEGACY_COMMAND = "dashboard/command";
const char* TOPIC_LEGACY_SIMULINK = "arduino/simulink";
const char* TOPIC_LEGACY_EMERGENCY = "arduino/emergency";
const char* TOPIC_LOG = "m2/knh_pem_hil_2026/arduino/log";
const char* TOPIC_RUN_ACK = "arduino/run_ack";

#define NEXTION_POWER_BUTTON_ID 15
#define NEXTION_START_BUTTON_ID 16
#define NEXTION_STOP_BUTTON_ID 13

// ---------------- Hard design defaults (MATLAB schedule overrides) ----------
const float I_MIN_A = 100.0f;
const float I_MAX_A = 1400.0f;
const float CELL_VOLTAGE_MAX_V = 2.5f;
const float TEMPERATURE_MAX_C = 80.0f;
const float PURITY_MIN_MODEL_PCT = 99.5f;
const float H2_IN_O2_LIMIT_PPM = 20000.0f;
const float PRESSURE_MAX_BAR = 30.0f;
const float FARADAY_EFF = 0.95f;

float matlabDesignAreaCm2 = 641.0f;
int matlabDesignCells = 80;
float matlabDesignJ_Apm2 = 0.0f;
float matlabDesignTemperatureC = 65.0f;
float matlabDesignPressurePa = 15.0e5f;
float matlabDesignIminA = I_MIN_A;
float matlabDesignImaxA = I_MAX_A;
float matlabHospitalDemandLpm = 48.0f;
bool matlabDesignLocked = false;
String activeRunId = "";
float h2PriceKESkg = 0.0f;
float effectiveIminA = I_MIN_A;
float effectiveImaxA = I_MAX_A;

// Supervisory disturbances are cached here and forwarded with every plant step.
float upperPVAvailableW = 0.0f;
float upperO2DemandLpm = 48.0f;
float upperTambC = 25.0f;
float upperTariffKESkWh = 18.0f;
float upperH2DrawKgS = 0.0f;
float upperH2LeakPpmInject = 0.0f;
bool upperSensorFaultInject = false;
bool upperPurityAlarmInject = false;
float upperHour = 12.0f;
String upperScenario = "clear_sky";
String upperFaultState = "nominal";

float iSensorA = 0.0f, vCellSensorV = 0.0f, tSensorC = 0.0f;
float h2LeakPpm = 0.0f;
float o2FlowTrueLpmFull = 0.0f;

// ---------------- Timing / MPC settings ----------------
const uint32_t LOWER_PERIOD_MS = 1000;
const uint32_t PLANT_LINK_TIMEOUT_MS = 3000UL;
const uint32_t PLANT_LINK_STARTUP_TIMEOUT_MS = 10000UL;
const uint32_t COMMAND_TIMEOUT_MS = 600000;
const int MPC_HORIZON = 5;
constexpr uint32_t MPC_DT_MS = 1000UL;
constexpr float MPC_DT_S = static_cast<float>(MPC_DT_MS) / 1000.0f;
constexpr float MPC_TAU_S = 5.0f;
#if TIME_COMPRESSED_HIL
  static_assert(MPC_DT_MS == 1000UL, "Compressed HIL requires a 1-s virtual controller sample");
#endif
const float MPC_Q = 10.0f;
const float MPC_R = 0.08f;
const float MPC_TERMINAL = 40.0f;
const float MPC_MOVE_A = 50.0f;
const float MPC_GRID_A = 5.0f;

// ---------------- Safety inputs (active LOW) ----------------
const int PIN_ESTOP_OK = 22;
const int PIN_H2_SENSOR_OK = 23;
const int PIN_OVERPRESSURE_OK = 24;
const int PIN_WATER_OK = 25;
const int PIN_MQ8_ANALOG = A4;
const int MQ8_TRIP_ADC = 0;
uint16_t mq8Raw = 0;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
void mqttCallback(char* topic, byte* payload, unsigned int length);
void processPlantReplyLine(const char* line);
void readSerialPlantBridge();
PubSubClient& activeMqtt();
bool activeMqttConnected();
void checkSafety();
float runLowerMPC(float referenceA);
bool publishTelemetry();
void executeLowerControlBatch(uint32_t now);
void executeLowerControlTick(uint32_t now);

HardwareSerial &nexSerial = Serial3;
RTC_DS3231 rtc;
const uint32_t NEXTION_BAUD = 9600;
uint32_t lastHmiUpdateMs = 0;
uint32_t lastNextionPageQueryMs = 0;
uint8_t activeNextionPageId = 0;
bool nextionPageKnown = true;
bool nextionHmiRefreshPending = false;

#if ENABLE_GSM_FALLBACK
TinyGsm modem(Serial2);
TinyGsmClient gsmClient(modem);
PubSubClient mqttGsm(gsmClient);
#endif
bool usingGsm = false;
bool gsmInitialised = false;
bool forcePrimaryDown = false;
bool forceBothDown = false;

String controllerMode = "PROPOSED";
float upperCurrentRefA = I_MIN_A;
uint32_t upperCommandAtMs = 0;
uint32_t upperCommandSeq = 0;
uint32_t seq = 0;
uint32_t lastTickMs = 0;
uint32_t lastPlantReplyMs = 0;
float appliedCurrentA = I_MIN_A;
bool plantReplyReady = false;
bool requestPending = false;
bool plantLinkPrimed = false;
bool havePlantReply = false;
String resetStatus = "not_requested";
bool latchedTrip = false;
String tripReason = "";
bool awaitingPlantResetAck = false;

float plantCurrentA = I_MIN_A;
float cellVoltageV = 1.8f;
float stackTemperatureC = 60.0f;
float stackPowerW = 0.0f;
float efficiencyPct = 0.0f;
float degradationHealthPct = 100.0f;
float oxygenFlowLpm = 0.0f;
float oxygenFlowTrueLpm = 0.0f;
float bopPowerW = 0.0f;
float systemPowerW = 0.0f;
float systemEfficiencyPct = 0.0f;
float o2ProductWaterPpm = 0.0f;
float h2ProductWaterPpm = 0.0f;
float waterRemovedKgS = 0.0f;
float hydrogenKgS = 0.0f;
float oxygenProducedLpm = 0.0f;
float hydrogenExportKgS = 0.0f;
float hydrogenVentedKgS = 0.0f;
float oxygenVentedLStep = 0.0f;
float h2InO2Ppm = 0.0f;
float oxygenDemandLpm = 48.0f;
float oxygenPressureBar = 1.0f;
float oxygenTankPressureBar = 1.3f;
float hydrogenPressureBar = 1.0f;
float oxygenBufferNm3 = 0.0f;
float hydrogenBufferNm3 = 0.0f;
float modelledPurityPct = 100.0f;
float pvUsedW = 0.0f;
float pvAvailableW = 0.0f;
float pvFilteredW = 0.0f;
float gridUsedW = 0.0f;
float tariffKESkWh = 0.0f;
float stressIndex = 0.0f;

float stateVec[6] = {65.0f, 30.0f * 1.01325e5f / (8.314462618f * 273.15f), 0.0f, I_MIN_A, 0.0f, 0.0f};
float plantStepMs = 0.0f;
float plantCycleMs = 0.0f;
float lowerLoopMs = 0.0f;
float lowerSolveMs = 0.0f;
float lowerTickIntervalMs = 0.0f;
float lowerBatchWallMs = 0.0f;
float plantBatchWallMs = 0.0f;
float plantBatchAvgStepMs = 0.0f;
float controllerEstimatorErrorA = 0.0f;
uint32_t batchStepsCompleted = 0;
uint32_t batchRequestSeqEnd = 0;
float predictedCurrentEndA = 0.0f;
uint32_t lastControlTickAtMs = 0;
uint32_t lastRequestAtMs = 0;
uint32_t missedDeadlineCount = 0;
float plantTimeS = 0.0f;
float simTimeS = 0.0f;
float upperCommandAtSimTimeS = 0.0f;
bool timeCompressedAwaitingUpperCommand = false;
uint32_t upperWaitStartedMs = 0;
bool compressedWaitTimerStarted = false;
bool compressedTelemetryPending = false;
uint32_t compressedTelemetryQueuedAtMs = 0;
uint32_t lastCompressedTelemetryAttemptMs = 0;
bool lastTelemetryTripState = false;
String hilTimeMode = TIME_COMPRESSED_HIL ? "TIME_COMPRESSED_BATCH" : "REAL_TIME";
String plantEngine = TIME_COMPRESSED_HIL ? "MATLAB_FUNCTION_BATCH" : "SIMULINK";
float o2UnmetLStep = 0.0f;
String scenarioName = "unknown";
String scenarioFault = "none";
String plantBridgeError = "";
bool missedPlantDeadline = false;
uint32_t lastBoardHeartbeatMs = 0;

// ---------------- Utility helpers ----------------
void m2Log(const char* level, const char* fmt, ...) {
  char msg[220];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);
  if (activeMqttConnected()) {
    StaticJsonDocument<384> d;
    d["type"] = "log"; d["time_ms"] = millis(); d["level"] = level; d["message"] = msg;
    char payload[384];
    size_t n = serializeJson(d, payload, sizeof(payload));
    if (n > 0) activeMqtt().publish(TOPIC_LOG, (const uint8_t*)payload, n, false);
  }
}

float clipf(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }

PubSubClient& activeMqtt() {
#if ENABLE_GSM_FALLBACK
  if (usingGsm) return mqttGsm;
#endif
  return mqtt;
}

bool activeMqttConnected() { return activeMqtt().connected(); }

void clearCompressedTelemetryState() {
  compressedTelemetryPending = false;
  compressedWaitTimerStarted = false;
  compressedTelemetryQueuedAtMs = 0;
  lastCompressedTelemetryAttemptMs = 0;
  upperWaitStartedMs = 0;
  timeCompressedAwaitingUpperCommand = false;
}

void subscribePlantTopics(PubSubClient &client) {
  client.setCallback(mqttCallback);
  client.setBufferSize(6144);
  client.setSocketTimeout(1);
  client.subscribe(TOPIC_COMMAND, 1);
  client.subscribe(TOPIC_LEGACY_COMMAND, 1);
  client.subscribe(TOPIC_LEGACY_EMERGENCY, 1);
  client.subscribe("pem/emergency", 1);
  client.subscribe("arduino/schedule", 1);
}

void publishRunAck(const char* type, const char* status, const char* reason = "") {
  if (!activeMqttConnected()) return;
  StaticJsonDocument<256> d;
  d["type"] = type;
  d["status"] = status;
  d["run_id"] = activeRunId;
  if (reason && reason[0]) d["reason"] = reason;
  d["design_locked"] = matlabDesignLocked;
  d["controller"] = controllerMode;
  d["timestamp_ms"] = millis();
  char payload[256];
  const size_t n = serializeJson(d, payload, sizeof(payload));
  if (n > 0) activeMqtt().publish(TOPIC_RUN_ACK, (const uint8_t*)payload, n, false);
}

void updateEffectiveCurrentLimits() {
  if (matlabDesignIminA > 0.0f && matlabDesignImaxA > matlabDesignIminA) {
    effectiveIminA = matlabDesignIminA;
    effectiveImaxA = matlabDesignImaxA;
  } else {
    float area_m2 = (matlabDesignAreaCm2 > 0.0f ? matlabDesignAreaCm2 : 641.0f) / 10000.0f;
    if (matlabDesignJ_Apm2 > 0.0f && area_m2 > 0.0f) {
      effectiveImaxA = matlabDesignJ_Apm2 * area_m2;
      effectiveIminA = 1000.0f * area_m2;
    } else {
      effectiveIminA = I_MIN_A;
      effectiveImaxA = I_MAX_A;
    }
  }
  effectiveIminA = clipf(effectiveIminA, I_MIN_A, I_MAX_A);
  effectiveImaxA = clipf(effectiveImaxA, effectiveIminA + 1.0f, I_MAX_A);
  m2Log("DESIGN", "Locked current range %.2f..%.2f A | N=%d | area=%.2f cm2.",
        effectiveIminA, effectiveImaxA, matlabDesignCells, matlabDesignAreaCm2);
}

void trip(const char* why) {
  if (!latchedTrip) m2Log("SAFETY", "INTERLOCK LATCHED: %s", why);
  latchedTrip = true;
  tripReason = why;
  appliedCurrentA = 0.0f;
}

// ==================== PLANT BRIDGE (USB SERIAL) ====================
void sendPlantResetRequest(const char* runId) {
  StaticJsonDocument<256> d;
  d["type"] = "reset";
  d["run_id"] = runId ? runId : "";
  char payload[256];
  size_t n = serializeJson(d, payload, sizeof(payload));
  if (n == 0) { trip("plant_reset_json_error"); return; }
  activeRunId = runId ? String(runId) : String("");
  Serial.println(payload);
  Serial.flush();
  awaitingPlantResetAck = true;
  m2Log("HIL", "Plant reset request sent to MATLAB over USB Serial (run_id=%s).", activeRunId.c_str());
}

void sendPlantStepRequest() {
  if (awaitingPlantResetAck || requestPending) return;
  StaticJsonDocument<768> d;
  ++seq;
  d["type"] = "step";
  d["run_id"] = activeRunId;
  d["seq"] = seq;
  d["controller"] = "PROPOSED";
  d["I_cmd_A"] = (latchedTrip || controllerMode == "STOP") ? 0.0f : appliedCurrentA;
  d["dt_s"] = MPC_DT_S;
  d["PV_available_W"] = upperPVAvailableW;
  d["O2_demand_Lpm"] = upperO2DemandLpm;
  d["Tamb_C"] = upperTambC;
  d["tariff_KES_kWh"] = upperTariffKESkWh;
  d["H2_draw_kg_s"] = upperH2DrawKgS;
  d["H2_leak_ppm_inject"] = upperH2LeakPpmInject;
  d["sensor_fault_inject"] = upperSensorFaultInject;
  d["purity_alarm_inject"] = upperPurityAlarmInject;
  d["hour"] = upperHour;
  d["scenario"] = upperScenario;
  d["fault_state"] = upperFaultState;
  JsonArray sx = d.createNestedArray("state");
  for (int i = 0; i < 6; ++i) sx.add(stateVec[i]);
  char payload[768];
  size_t n = serializeJson(d, payload, sizeof(payload));
  if (n == 0) { missedPlantDeadline = true; ++missedDeadlineCount; return; }
  Serial.println(payload);
  Serial.flush();
  lastRequestAtMs = millis();
  requestPending = true;
  if (seq == 1) m2Log("HIL", "First 1 s plant-step request sent to MATLAB over USB Serial.");
}

// Execute the real lower-MPC law on the GIGA for each of the 300 one-second
// virtual samples. MATLAB then integrates the canonical plant over this command
// vector and returns the measured/modelled plant state for observer synchronisation.
void executeLowerControlBatch(uint32_t now) {
  if (controllerMode == "STOP" || latchedTrip || awaitingPlantResetAck ||
      requestPending || timeCompressedAwaitingUpperCommand || compressedTelemetryPending) return;
  uint32_t batchStartUs = micros();
  checkSafety();
  if (latchedTrip) return;

  StaticJsonDocument<8192> d;
  const uint32_t seqStart = seq + 1UL;
  const uint32_t steps = COMPRESSED_BATCH_STEPS;
  const uint32_t seqEnd = seqStart + steps - 1UL;
  d["type"] = "batch_step";
  d["run_id"] = activeRunId;
  d["seq"] = seqEnd;
  d["seq_start"] = seqStart;
  d["batch_steps"] = steps;
  d["dt_s"] = MPC_DT_S;
  d["tau_I_s"] = MPC_TAU_S;
  d["PV_available_W"] = upperPVAvailableW;
  d["O2_demand_Lpm"] = upperO2DemandLpm;
  d["Tamb_C"] = upperTambC;
  d["tariff_KES_kWh"] = upperTariffKESkWh;
  d["H2_draw_kg_s"] = upperH2DrawKgS;
  d["H2_leak_ppm_inject"] = upperH2LeakPpmInject;
  d["sensor_fault_inject"] = upperSensorFaultInject;
  d["purity_alarm_inject"] = upperPurityAlarmInject;
  d["hour"] = upperHour;
  d["scenario"] = upperScenario;
  d["fault_state"] = upperFaultState;
  JsonArray sx = d.createNestedArray("state");
  for (int i = 0; i < 6; ++i) sx.add(stateVec[i]);
  JsonArray commands = d.createNestedArray("I_cmd_A");

  const float aI = expf(-MPC_DT_S / fmaxf(MPC_TAU_S, 1.0e-4f));
  float currentEstimate = plantCurrentA;
  float previousCommand = appliedCurrentA;
  uint32_t solveTotalUs = 0;
  for (uint32_t k = 0; k < steps; ++k) {
    const float commandAgeSimS = fmaxf(0.0f, (plantTimeS + (float)k * MPC_DT_S) - upperCommandAtSimTimeS);
    const bool upperFresh = commandAgeSimS <= COMPRESSED_COMMAND_TIMEOUT_SIM_S;
    float commandA = 0.0f;
    if (!latchedTrip && controllerMode != "STOP" && upperFresh) {
      plantCurrentA = currentEstimate;
      appliedCurrentA = previousCommand;
      uint32_t solveStartUs = micros();
      commandA = runLowerMPC(upperCurrentRefA);
      solveTotalUs += (uint32_t)(micros() - solveStartUs);
    }
    commands.add(commandA);
    previousCommand = commandA;
    if (commandA <= 0.0f) currentEstimate = 0.0f;
    else currentEstimate = aI * currentEstimate + (1.0f - aI) * clipf(commandA, effectiveIminA, effectiveImaxA);
  }

  predictedCurrentEndA = currentEstimate;
  plantCurrentA = currentEstimate;
  appliedCurrentA = previousCommand;
  seq = seqEnd;
  batchRequestSeqEnd = seqEnd;
  batchStepsCompleted = steps;
  lowerBatchWallMs = (float)(micros() - batchStartUs) / 1000.0f;
  lowerLoopMs = lowerBatchWallMs / (float)steps;
  lowerSolveMs = (float)solveTotalUs / 1000.0f / (float)steps;
  lowerTickIntervalMs = 0.0f;

  char payload[8192];
  size_t n = serializeJson(d, payload, sizeof(payload));
  if (n == 0) {
    missedPlantDeadline = true; ++missedDeadlineCount;
    trip("plant_batch_json_overflow");
    return;
  }
  Serial.println(payload);
  Serial.flush();
  lastRequestAtMs = millis();
  requestPending = true;
  plantReplyReady = false;
  m2Log("HIL", "Compressed batch request sent to MATLAB: seq=%lu..%lu (%lu virtual 1-s steps; %u bytes JSON); awaiting response.",
        (unsigned long)seqStart, (unsigned long)seqEnd, (unsigned long)steps, (unsigned)n);
  (void)now;
}

// MATLAB owns the host COM port and returns one JSON response per request line.
// This parser is non-blocking; Serial is not used for diagnostic text.
void readSerialPlantBridge() {
  static char line[4096];
  static size_t used = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[used] = '\0';
      if (used > 0) {
        StaticJsonDocument<128> probe;
        if (!deserializeJson(probe, line)) {
          const char* rxType = probe["type"] | "unknown";
          m2Log("SERIAL_RX", "MATLAB response frame received: type=%s bytes=%u.", rxType, (unsigned)used);
        } else {
          m2Log("SERIAL_RX", "Malformed MATLAB response frame (%u bytes).", (unsigned)used);
        }
        processPlantReplyLine(line);
      }
      used = 0;
    } else if (used < sizeof(line) - 1) {
      line[used++] = c;
    } else {
      m2Log("ERROR", "MATLAB serial response exceeded GIGA frame buffer (%u bytes); discarding until LF.", (unsigned)sizeof(line));
      used = 0;
      missedPlantDeadline = true;
      ++missedDeadlineCount;
    }
  }
}

// ==================== MQTT CALLBACK ====================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String topicName(topic);
  StaticJsonDocument<1024> doc;
  DeserializationError err = deserializeJson(doc, payload, length);
  if (err) {
    m2Log("WARN", "MQTT JSON parse failed on %s: %s", topic, err.c_str());
    return;
  }

  if (topicName == TOPIC_LEGACY_SIMULINK) return;
  if (topicName == TOPIC_LEGACY_EMERGENCY || topicName == "pem/emergency") {
    const char* reason = doc["reason"] | "legacy_emergency_command";
    trip(reason);
    if (activeMqttConnected()) activeMqtt().publish("arduino/emergency/ack", "{\"type\":\"emergency_ack\"}");
    return;
  }

  if (topicName == TOPIC_LEGACY_COMMAND || topicName == "arduino/schedule") {
    const char* legacyType = doc["type"] | "";
    if (String(legacyType) == "he_nmpc_schedule") {
      JsonObjectConst design = doc["design"].as<JsonObjectConst>();
      const float area = design["areaCm2"] | 0.0f;
      const int cells = design["nCells"] | 0;
      const float density = design["J"] | 0.0f;
      const float temperature = design["temperatureC"] | 0.0f;
      const float pressure = design["pressurePa"] | 0.0f;
      const float iMin = design["I_min_A"] | 0.0f;
      const float iMax = design["I_max_A"] | 0.0f;
      const float demand = doc["hospitalDemand"] | 0.0f;
      const bool locked = doc["design_locked"] | false;
      if (locked && area > 0.0f && cells > 0 && density > 0.0f &&
          temperature > 0.0f && pressure > 0.0f && demand > 0.0f &&
          iMin > 0.0f && iMax > iMin) {
        matlabDesignAreaCm2 = area; matlabDesignCells = cells;
        matlabDesignJ_Apm2 = density; matlabDesignTemperatureC = temperature;
        matlabDesignPressurePa = pressure; matlabDesignIminA = iMin;
        matlabDesignImaxA = iMax; matlabHospitalDemandLpm = demand;
        matlabDesignLocked = true;
        updateEffectiveCurrentLimits();
        m2Log("MQTT", "Design schedule accepted | A=%.2f N=%d J=%.1f T=%.2f P=%.0f O2=%.1f.",
              area, cells, density, temperature, pressure, demand);
        StaticJsonDocument<256> ack;
        ack["type"] = "he_nmpc_schedule_ack"; ack["status"] = "accepted";
        ack["design_locked"] = matlabDesignLocked; ack["areaCm2"] = matlabDesignAreaCm2;
        ack["nCells"] = matlabDesignCells; ack["J"] = matlabDesignJ_Apm2;
        ack["I_min_A"] = effectiveIminA; ack["I_max_A"] = effectiveImaxA;
        ack["hospitalDemand"] = matlabHospitalDemandLpm; ack["timestamp_ms"] = millis();
        char ackPayload[256]; size_t ackLen = serializeJson(ack, ackPayload, sizeof(ackPayload));
        if (ackLen > 0 && activeMqttConnected())
          activeMqtt().publish("arduino/design_ack", (const uint8_t*)ackPayload, ackLen, false);
      } else {
        m2Log("WARN", "Rejected MATLAB schedule: incomplete or invalid design data.");
      }
    }
    return;
  }

  if (topicName != TOPIC_COMMAND) return;
  uint32_t cmdSeq = doc["seq"] | 0;
  if (cmdSeq > 0 && cmdSeq <= upperCommandSeq) return;
  if (cmdSeq > 0) upperCommandSeq = cmdSeq;
  const char* type = doc["type"] | "";

  // Forward supervisory disturbance values to the MATLAB plant.
  if (doc.containsKey("PV_available_W")) upperPVAvailableW = fmaxf(0.0f, doc["PV_available_W"].as<float>());
  if (doc.containsKey("O2_demand_Lpm")) upperO2DemandLpm = fmaxf(0.0f, doc["O2_demand_Lpm"].as<float>());
  if (doc.containsKey("Tamb_C")) upperTambC = doc["Tamb_C"].as<float>();
  if (doc.containsKey("tariff_KES_kWh")) upperTariffKESkWh = fmaxf(0.0f, doc["tariff_KES_kWh"].as<float>());
  if (doc.containsKey("H2_draw_kg_s")) upperH2DrawKgS = fmaxf(0.0f, doc["H2_draw_kg_s"].as<float>());
  if (doc.containsKey("H2_leak_ppm_inject")) upperH2LeakPpmInject = fmaxf(0.0f, doc["H2_leak_ppm_inject"].as<float>());
  if (doc.containsKey("sensor_fault_inject")) upperSensorFaultInject = doc["sensor_fault_inject"].as<bool>();
  if (doc.containsKey("purity_alarm_inject")) upperPurityAlarmInject = doc["purity_alarm_inject"].as<bool>();
  if (doc.containsKey("hour")) upperHour = clipf(doc["hour"].as<float>(), 0.0f, 24.0f);
  if (doc.containsKey("scenario")) upperScenario = String((const char*)(doc["scenario"] | "clear_sky"));
  if (doc.containsKey("fault_state")) upperFaultState = String((const char*)(doc["fault_state"] | "nominal"));

  if (doc.containsKey("H2_price_KES_kg")) {
    const float price = doc["H2_price_KES_kg"].as<float>();
    if (isfinite(price) && price >= 0.0f) h2PriceKESkg = price;
  }

  if (String(type) == "acknowledge_fault_reset") {
    mq8Raw = (uint16_t)analogRead(PIN_MQ8_ANALOG);
    bool mq8Healthy = (MQ8_TRIP_ADC <= 0) || (mq8Raw < MQ8_TRIP_ADC);
    bool physicalHealthy = matlabDesignLocked && effectiveImaxA > effectiveIminA;
#if !BENCH_MODE && !BYPASS_SAFETY_PINS
    physicalHealthy = physicalHealthy &&
      digitalRead(PIN_ESTOP_OK) == LOW && digitalRead(PIN_H2_SENSOR_OK) == LOW &&
      digitalRead(PIN_OVERPRESSURE_OK) == LOW && digitalRead(PIN_WATER_OK) == LOW && mq8Healthy;
#endif
    bool processHealthy = !upperSensorFaultInject && !upperPurityAlarmInject &&
                          upperH2LeakPpmInject <= 500.0f && h2LeakPpm <= 500.0f &&
                          h2InO2Ppm <= H2_IN_O2_LIMIT_PPM &&
                          stackTemperatureC < TEMPERATURE_MAX_C &&
                          cellVoltageV < CELL_VOLTAGE_MAX_V &&
                          fmaxf(oxygenTankPressureBar, hydrogenPressureBar) <= PRESSURE_MAX_BAR &&
                          modelledPurityPct >= PURITY_MIN_MODEL_PCT;
    if (physicalHealthy && processHealthy) {
      latchedTrip = false;
      tripReason = "";
      resetStatus = "fault_reset_acknowledged_state_preserved";
      appliedCurrentA = effectiveIminA;
      upperCommandAtMs = millis();
      requestPending = false;
      clearCompressedTelemetryState();
      m2Log("SAFETY", "Fault latch acknowledged; Simulink state/inventories/time preserved.");
    } else {
      resetStatus = "fault_reset_rejected_process_not_clear";
      m2Log("SAFETY", "Fault reset rejected: process/interlock condition remains active.");
    }
    return;
  }

  if (String(type) == "reset_run") {
    mq8Raw = (uint16_t)analogRead(PIN_MQ8_ANALOG);
    bool mq8Healthy = (MQ8_TRIP_ADC <= 0) || (mq8Raw < MQ8_TRIP_ADC);
    bool physicalHealthy = matlabDesignLocked && effectiveImaxA > effectiveIminA;
#if !BENCH_MODE && !BYPASS_SAFETY_PINS
    physicalHealthy = physicalHealthy &&
      digitalRead(PIN_ESTOP_OK) == LOW && digitalRead(PIN_H2_SENSOR_OK) == LOW &&
      digitalRead(PIN_OVERPRESSURE_OK) == LOW && digitalRead(PIN_WATER_OK) == LOW && mq8Healthy;
#endif
    if (physicalHealthy && upperH2LeakPpmInject <= 500.0f) {
      latchedTrip = false; tripReason = ""; resetStatus = "plant_reset_pending";
      requestPending = false; plantReplyReady = false; havePlantReply = false;
      plantLinkPrimed = false;
      plantTimeS = 0.0f; simTimeS = 0.0f; seq = 0; missedDeadlineCount = 0;
      lowerBatchWallMs = 0.0f; plantBatchWallMs = 0.0f; plantBatchAvgStepMs = 0.0f;
      controllerEstimatorErrorA = 0.0f; batchStepsCompleted = 0; batchRequestSeqEnd = 0;
      predictedCurrentEndA = 0.0f; plantBridgeError = "";
      upperCommandAtSimTimeS = 0.0f;
      clearCompressedTelemetryState();
      lastTelemetryTripState = false;
      appliedCurrentA = effectiveIminA; upperCurrentRefA = effectiveIminA;
      upperCommandAtMs = millis(); upperCommandSeq = 0;
      plantCurrentA = effectiveIminA; cellVoltageV = 1.8f;
      stackTemperatureC = matlabDesignTemperatureC;
      oxygenFlowLpm = 0.0f; oxygenFlowTrueLpm = 0.0f; hydrogenKgS = 0.0f;
      oxygenProducedLpm = 0.0f; hydrogenExportKgS = 0.0f; hydrogenVentedKgS = 0.0f;
      oxygenVentedLStep = 0.0f; h2InO2Ppm = 0.0f;
      oxygenPressureBar = 1.0f; oxygenTankPressureBar = 1.3f; hydrogenPressureBar = 1.0f;
      for (int i = 0; i < 6; ++i) stateVec[i] = 0.0f;
      stateVec[0] = matlabDesignTemperatureC; stateVec[3] = effectiveIminA;
      oxygenBufferNm3 = 0.0f; hydrogenBufferNm3 = 0.0f;
      pvFilteredW = 0.0f; stressIndex = 0.0f;
      modelledPurityPct = 100.0f; scenarioName = "unknown"; scenarioFault = "none";
      missedPlantDeadline = false; forcePrimaryDown = false; forceBothDown = false;
      upperH2LeakPpmInject = 0.0f;
      lastPlantReplyMs = millis(); lastRequestAtMs = 0;
      m2Log("RUN", "Reset accepted; requesting fresh Simulink initial state.");
      sendPlantResetRequest(doc["run_id"] | "");
      publishRunAck("reset_run_ack", "accepted_plant_reset_pending", "");
    } else {
      awaitingPlantResetAck = false;
      resetStatus = "rejected_physical_interlock";
      m2Log("SAFETY", "reset_run rejected (MQ8 ADC=%u, injected leak=%.1f ppm).", mq8Raw, upperH2LeakPpmInject);
      publishRunAck("reset_run_ack", "rejected", "physical_interlock_or_design_not_locked");
    }
    return;
  }

  if (String(type) == "continue_hil") {
    // Supervisory outage deliberately suppressed a new reference. Preserve the
    // previous reference and its virtual-time TTL, but release the batch gate.
    clearCompressedTelemetryState();
    m2Log("CONTROL", "Compressed HIL resumed without a new upper reference (fault=%s).",
          upperFaultState.c_str());
    return;
  }

  if (String(type) == "stop_run") {
    controllerMode = "STOP"; upperCommandAtMs = 0; upperCurrentRefA = 0.0f;
    appliedCurrentA = 0.0f; resetStatus = "stopped";
    clearCompressedTelemetryState();
    m2Log("RUN", "stop_run received; no further virtual batches will be started.");
    return;
  }

  if (String(type) == "controller_mode") {
    const char* mode = doc["controller"] | "PROPOSED";
    String m(mode); m.toUpperCase();
    if (m == "PROPOSED" || m == "STOP") {
      controllerMode = m;
      if (controllerMode == "STOP") clearCompressedTelemetryState();
      m2Log("CONTROL", "Arduino mode -> %s.", controllerMode.c_str());
    }
    return;
  }

  if (String(type) == "upper_hierarchical" && doc.containsKey("I_ref_A")) {
    upperCurrentRefA = clipf(doc["I_ref_A"].as<float>(), effectiveIminA, effectiveImaxA);
    upperCommandAtMs = millis();
    upperCommandAtSimTimeS = plantTimeS;
    clearCompressedTelemetryState();
    m2Log("CONTROL", "Upper reference accepted: %.2f A; PV=%.0f W, O2 demand=%.1f L/min.",
          upperCurrentRefA, upperPVAvailableW, upperO2DemandLpm);
    return;
  }

  if (doc.containsKey("I_ref_A")) {
    upperCurrentRefA = clipf(doc["I_ref_A"].as<float>(), effectiveIminA, effectiveImaxA);
    upperCommandAtMs = millis();
  }
  if (doc.containsKey("valid_for_s")) {
    float requestedTtl = doc["valid_for_s"].as<float>();
    if (!isfinite(requestedTtl) || requestedTtl <= 0.0f || requestedTtl > COMMAND_TIMEOUT_MS / 1000.0f)
      upperCommandAtMs = 0;
  }
}

// ==================== NETWORK / OPTIONAL GSM FAILOVER ====================
void connectNetwork() {
  static bool networkServiceStarted = false;
  static uint32_t lastNetworkServiceMs = 0;
  static uint32_t lastWifiBeginMs = 0;
  static uint32_t lastWifiWarnMs = 0;
  static uint32_t lastMqttWarnMs = 0;
  const uint32_t now = millis();

  if (networkServiceStarted && (uint32_t)(now - lastNetworkServiceMs) < 2000UL) return;
  networkServiceStarted = true;
  lastNetworkServiceMs = now;

  if (!forceBothDown && WiFi.status() != WL_CONNECTED && strlen(WIFI_SSID) > 0 &&
      (lastWifiBeginMs == 0 || (uint32_t)(now - lastWifiBeginMs) >= 10000UL)) {
    lastWifiBeginMs = now;
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }

  if (WiFi.status() == WL_CONNECTED && !mqtt.connected() && !forcePrimaryDown && !forceBothDown) {
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(mqttCallback);
    mqtt.setSocketTimeout(1);
    mqtt.setBufferSize(6144);
    if (mqtt.connect(MQTT_CLIENT_ID)) {
      subscribePlantTopics(mqtt);
      usingGsm = false;
      lastBoardHeartbeatMs = 0;
      m2Log("NET", "Wi-Fi MQTT connected: RSSI=%ld dBm, IP=%s", (long)WiFi.RSSI(), WiFi.localIP().toString().c_str());
    } else if (now - lastMqttWarnMs >= 15000UL) {
      lastMqttWarnMs = now;
      m2Log("WARN", "Wi-Fi up but MQTT failed (state=%d).", mqtt.state());
    }
  }
#if ENABLE_GSM_FALLBACK
  if (!forceBothDown && !usingGsm && !mqtt.connected() && !forcePrimaryDown) {
    if (!gsmInitialised) {
      Serial2.begin(115200);
      modem.restart();
      gsmInitialised = true;
      m2Log("GSM", "SIM800L modem initialised.");
    }
    if (!modem.isNetworkConnected()) modem.waitForNetwork(30000L);
    if (modem.isNetworkConnected() && !modem.isGprsConnected())
      modem.gprsConnect(GSM_APN, GSM_USER, GSM_PASS);
    if (modem.isGprsConnected() && !mqttGsm.connected()) {
      mqttGsm.setServer(MQTT_HOST, MQTT_PORT);
      mqttGsm.setCallback(mqttCallback);
      mqttGsm.setSocketTimeout(1);
      mqttGsm.setBufferSize(6144);
      if (mqttGsm.connect(MQTT_GSM_CLIENT_ID)) {
        subscribePlantTopics(mqttGsm);
        usingGsm = true;
        lastBoardHeartbeatMs = 0;
        m2Log("NET", "GSM MQTT fallback connected.");
      }
    }
  }
#endif
  if (!activeMqttConnected() && now - lastWifiWarnMs >= 15000UL) {
    lastWifiWarnMs = now;
    // Warning is sent when MQTT reconnects; USB Serial is reserved for MATLAB.
  }
}

// ==================== PLANT RESPONSE HANDLING ====================
void processPlantReplyLine(const char* line) {
  StaticJsonDocument<4096> doc;
  if (deserializeJson(doc, line)) return;
  const char* messageType = doc["type"] | "";
  if (String(messageType) == "reset_ack") {
    if (!(doc["ok"] | false) || !doc["state"].is<JsonArray>()) {
      trip("invalid_simulink_reset_ack");
      awaitingPlantResetAck = false;
      resetStatus = "rejected_plant_reset";
      publishRunAck("reset_run_ack", "rejected_matlab_reset", "MATLAB_reset_response_invalid");
      return;
    }
    JsonArray x0 = doc["state"].as<JsonArray>();
    if (x0.size() != 6) { trip("invalid_initial_state"); return; }
    for (int i = 0; i < 6; ++i) stateVec[i] = x0[i].as<float>();
    stackTemperatureC = stateVec[0]; plantCurrentA = stateVec[3];
    appliedCurrentA = effectiveIminA; upperCurrentRefA = effectiveIminA;
    pvFilteredW = stateVec[4]; stressIndex = stateVec[5];
    oxygenBufferNm3 = stateVec[1] * 8.314462618f * 273.15f / 1.01325e5f;
    hydrogenBufferNm3 = stateVec[2] * 8.314462618f * 273.15f / 1.01325e5f;
    plantTimeS = 0.0f; simTimeS = 0.0f; seq = 0; requestPending = false;
    lowerBatchWallMs = 0.0f; plantBatchWallMs = 0.0f; plantBatchAvgStepMs = 0.0f;
    controllerEstimatorErrorA = 0.0f; batchStepsCompleted = 0; batchRequestSeqEnd = 0;
    predictedCurrentEndA = 0.0f; plantBridgeError = "";
    upperCommandAtSimTimeS = 0.0f;
    clearCompressedTelemetryState();
    lastTelemetryTripState = false;
    awaitingPlantResetAck = false; resetStatus = "accepted"; plantReplyReady = false;
    m2Log("HIL", "MATLAB reset ACK loaded six initial plant states; awaiting first completed step.");
    publishRunAck("reset_run_ack", "plant_reset_accepted", "");
    return;
  }

  const bool batchResponse = String(messageType) == "slx_plant_batch_response";
  if (String(messageType) != "slx_plant_response" && !batchResponse) return;
  if (!(doc["ok"] | false)) {
    requestPending = false;
    plantBridgeError = String((const char*)(doc["error"] | "unknown MATLAB plant bridge error"));
    trip(batchResponse ? "matlab_plant_batch_error" : "matlab_plant_step_error");
    plantReplyReady = true;
    havePlantReply = true;
    m2Log("ERROR", "MATLAB plant bridge failed: %s", plantBridgeError.c_str());
    return;
  }
  if (!requestPending) return;
  if (doc.containsKey("seq") && (uint32_t)(doc["seq"] | 0) != seq) return;
  if (batchResponse) {
    batchStepsCompleted = doc["steps_completed"] | COMPRESSED_BATCH_STEPS;
    const uint32_t completedSeq = doc["completed_seq"] | seq;
    seq = completedSeq;
    plantBatchWallMs = doc["plant_batch_wall_ms"] | 0.0f;
    plantBatchAvgStepMs = doc["plant_batch_avg_step_ms"] | 0.0f;
    plantStepMs = plantBatchAvgStepMs;
  }

  plantTimeS = doc["time_s"] | plantTimeS;
  scenarioName = String((const char*)(doc["scenario"] | upperScenario.c_str()));
  scenarioFault = String((const char*)(doc["fault"] | upperFaultState.c_str()));
  oxygenFlowLpm = doc["O2_sensor_Lpm"] | oxygenFlowLpm;
  oxygenFlowTrueLpm = doc["O2_flow_Lpm"] | oxygenFlowTrueLpm;
  bopPowerW = doc["P_BoP_W"] | bopPowerW;
  systemPowerW = doc["P_system_W"] | systemPowerW;
  systemEfficiencyPct = doc["system_efficiency_pct"] | systemEfficiencyPct;
  hydrogenKgS = doc["H2_kg_s"] | hydrogenKgS;
  oxygenProducedLpm = doc["O2_prod_Lpm"] | oxygenProducedLpm;
  hydrogenExportKgS = doc["H2_export_kg_s"] | hydrogenExportKgS;
  hydrogenVentedKgS = doc["H2_vent_kg_s"] | hydrogenVentedKgS;
  oxygenVentedLStep = doc["O2_vented_L_step"] | oxygenVentedLStep;
  h2InO2Ppm = doc["H2_in_O2_ppm"] | h2InO2Ppm;
  efficiencyPct = doc["Efficiency_pct"] | efficiencyPct;
  stackPowerW = doc["P_stack_W"] | stackPowerW;
  plantCurrentA = doc["I_stack_A"] | plantCurrentA;
  cellVoltageV = doc["V_cell_V"] | cellVoltageV;
  stackTemperatureC = doc["T_stack_C"] | stackTemperatureC;
  oxygenDemandLpm = doc["O2_demand_Lpm"] | upperO2DemandLpm;
  oxygenPressureBar = doc["P_O2_bar"] | oxygenPressureBar;
  oxygenTankPressureBar = doc["P_O2_tank_bar"] | oxygenTankPressureBar;
  hydrogenPressureBar = doc["P_H2_bar"] | hydrogenPressureBar;
  oxygenBufferNm3 = doc["O2_buffer_Nm3"] | oxygenBufferNm3;
  hydrogenBufferNm3 = doc["H2_buffer_Nm3"] | hydrogenBufferNm3;
  modelledPurityPct = doc["purity_model_pct"] | modelledPurityPct;
  h2LeakPpm = doc["H2_leak_ppm"] | 0.0f;
  iSensorA = plantCurrentA;
  vCellSensorV = cellVoltageV;
  tSensorC = stackTemperatureC;
  if (upperSensorFaultInject) {
    iSensorA = effectiveImaxA + 500.0f;
    trip("injected_out_of_range_current_sensor");
  }
  if (upperPurityAlarmInject) trip("injected_modelled_purity_alarm");
  pvUsedW = doc["P_PV_W"] | pvUsedW;
  pvAvailableW = doc["PV_available_W"] | upperPVAvailableW;
  pvFilteredW = doc["PV_filtered_W"] | pvFilteredW;
  gridUsedW = doc["P_grid_W"] | gridUsedW;
  tariffKESkWh = doc["tariff_KES_kWh"] | upperTariffKESkWh;
  stressIndex = doc["stress_idx"] | stressIndex;
  plantStepMs = doc["plant_step_ms"] | plantStepMs;
  hilTimeMode = String((const char*)(doc["hil_time_mode"] | (TIME_COMPRESSED_HIL ? "TIME_COMPRESSED_BATCH" : "REAL_TIME")));
  plantEngine = String((const char*)(doc["plant_engine"] | (TIME_COMPRESSED_HIL ? "MATLAB_FUNCTION_BATCH" : "SIMULINK")));
  missedPlantDeadline = doc["missed_deadline"] | false;
  o2UnmetLStep = doc["O2_unmet_L_step"] | 0.0f;

  if (doc.containsKey("xnext") && doc["xnext"].is<JsonArray>()) {
    JsonArray xn = doc["xnext"].as<JsonArray>();
    if (xn.size() == 6) {
      if (batchResponse) controllerEstimatorErrorA = predictedCurrentEndA - xn[3].as<float>();
      for (int i = 0; i < 6; ++i) stateVec[i] = xn[i].as<float>();
      stackTemperatureC = stateVec[0]; plantCurrentA = stateVec[3];
      pvFilteredW = stateVec[4]; stressIndex = stateVec[5];
      oxygenBufferNm3 = stateVec[1] * 8.314462618f * 273.15f / 1.01325e5f;
      hydrogenBufferNm3 = stateVec[2] * 8.314462618f * 273.15f / 1.01325e5f;
    }
  }

  if (batchResponse && (doc["batch_interlock"] | false)) {
    const char* batchReason = doc["batch_trip_reason"] | "modelled_batch_process_interlock";
    trip(batchReason);
  }
  if (h2LeakPpm > 500.0f) trip("modelled_external_h2_leak_alarm");
  if (h2InO2Ppm > H2_IN_O2_LIMIT_PPM) trip("modelled_h2_in_o2_safety_limit");
  if (stackTemperatureC >= TEMPERATURE_MAX_C) trip("stack_temperature_limit");
  if (cellVoltageV >= CELL_VOLTAGE_MAX_V) trip("cell_voltage_limit");
  if (fmaxf(oxygenTankPressureBar, hydrogenPressureBar) > PRESSURE_MAX_BAR) trip("pressure_limit");
  if (modelledPurityPct < PURITY_MIN_MODEL_PCT) trip("modelled_oxygen_product_quality_limit");

  lastPlantReplyMs = millis();
  plantCycleMs = (float)(lastPlantReplyMs - lastRequestAtMs);
  if (!TIME_COMPRESSED_HIL && plantCycleMs > LOWER_PERIOD_MS) {
    missedPlantDeadline = true; ++missedDeadlineCount;
  }
  requestPending = false; plantReplyReady = true; havePlantReply = true;
  plantLinkPrimed = true;
  if (batchResponse || seq == 1 || (seq % 1000UL) == 0)
    m2Log("HIL", "MATLAB plant response accepted: seq=%lu t=%.1fs batch_steps=%lu plant_ms=%.1f.",
          (unsigned long)seq, plantTimeS, (unsigned long)batchStepsCompleted, plantBatchWallMs);
  if (seq == 1 || (seq % 1000UL) == 0)
    m2Log("HIL", "seq=%lu t=%.1f s I=%.2f A O2=%.2f/%.2f T=%.2f | step=%.2f ms cycle=%.2f ms",
          (unsigned long)seq, plantTimeS, plantCurrentA, oxygenFlowLpm, oxygenDemandLpm,
          stackTemperatureC, plantStepMs, plantCycleMs);
}

// ==================== LOWER MPC ====================
float runLowerMPC(float referenceA) {
  if (referenceA <= 0.0f) return 0.0f;
  const float a = expf(-MPC_DT_S / fmaxf(MPC_TAU_S, 1.0e-4f));
  float bestU = appliedCurrentA;
  float bestCost = 1.0e30f;
  float lo = fmaxf(effectiveIminA, appliedCurrentA - MPC_MOVE_A);
  float hi = fminf(effectiveImaxA, appliedCurrentA + MPC_MOVE_A);
  for (float u = lo; u <= hi + 0.001f; u += MPC_GRID_A) {
    float x = plantCurrentA;
    float cost = 0.0f;
    for (int k = 0; k < MPC_HORIZON; ++k) {
      x = a * x + (1.0f - a) * u;
      float e = x - referenceA;
      float du = u - appliedCurrentA;
      cost += MPC_Q * e * e + MPC_R * du * du;
    }
    float terminal = x - referenceA;
    cost += MPC_TERMINAL * terminal * terminal;
    if (cost < bestCost) { bestCost = cost; bestU = u; }
  }
  return clipf(bestU, effectiveIminA, effectiveImaxA);
}

// ==================== SAFETY ====================
void checkSafety() {
#if !BENCH_MODE && !BYPASS_SAFETY_PINS
  if (digitalRead(PIN_ESTOP_OK) == HIGH) trip("external_estop_or_open_loop");
  if (digitalRead(PIN_H2_SENSOR_OK) == HIGH) trip("h2_leak_or_open_sensor_loop");
  if (digitalRead(PIN_OVERPRESSURE_OK) == HIGH) trip("overpressure_or_open_loop");
  if (digitalRead(PIN_WATER_OK) == HIGH) trip("low_water_or_open_loop");
#endif
  mq8Raw = (uint16_t)analogRead(PIN_MQ8_ANALOG);
  if (MQ8_TRIP_ADC > 0 && mq8Raw >= MQ8_TRIP_ADC) trip("mq8_analog_h2_trip");
  if (havePlantReply) {
    if (stackTemperatureC >= TEMPERATURE_MAX_C) trip("stack_temperature_limit");
    if (cellVoltageV >= CELL_VOLTAGE_MAX_V) trip("cell_voltage_limit");
    if (fmaxf(oxygenTankPressureBar, hydrogenPressureBar) > PRESSURE_MAX_BAR) trip("pressure_limit");
    if (modelledPurityPct < PURITY_MIN_MODEL_PCT) trip("modelled_oxygen_product_quality_limit");
    if (h2InO2Ppm > H2_IN_O2_LIMIT_PPM) trip("modelled_h2_in_o2_safety_limit");
  }
  const uint32_t linkTimeoutMs = TIME_COMPRESSED_HIL
      ? COMPRESSED_PLANT_LINK_TIMEOUT_MS
      : (plantLinkPrimed ? PLANT_LINK_TIMEOUT_MS : PLANT_LINK_STARTUP_TIMEOUT_MS);
  if (requestPending && (millis() - lastRequestAtMs > linkTimeoutMs))
    trip("plant_link_timeout");
}

// ==================== NEXTION HMI ====================
void nextionCommand(const char* command) {
  nexSerial.print(command); nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
}
void nextionText(const char* component, const char* value) {
  char command[180];
  snprintf(command, sizeof(command), "%s.txt=\"%s\"", component, value);
  nextionCommand(command);
}
void publishNextionControl(bool start) {
  if (start && latchedTrip) return;
  if (!activeMqttConnected()) return;
  const char* payload = start
    ? "{\"type\":\"upper_hierarchical\",\"upper_prodRateSet\":0,\"controller_variant\":\"PROPOSED\"}"
    : "{\"type\":\"stop\"}";
  activeMqtt().publish(TOPIC_LEGACY_COMMAND, payload);
}
void handleNextionInput() {
  static uint8_t state = 0, pageId = 0, componentId = 0, event = 0, terminators = 0;
  while (nexSerial.available()) {
    const uint8_t value = (uint8_t)nexSerial.read();
    if (state == 0) {
      if (value == 0x65) state = 1;
      else if (value == 0x66) state = 5;
    } else if (state == 1) { pageId = value; state = 2; }
    else if (state == 2) { componentId = value; state = 3; }
    else if (state == 3) { event = value; terminators = 0; state = 4; }
    else if (value == 0xFF) {
      if (++terminators == 3) {
        if (pageId == 0 && event == 1) {
          if (componentId == NEXTION_START_BUTTON_ID || componentId == NEXTION_POWER_BUTTON_ID)
            publishNextionControl(true);
          else if (componentId == NEXTION_STOP_BUTTON_ID)
            publishNextionControl(false);
        }
        nextionPageKnown = false;
        lastNextionPageQueryMs = millis();
        nextionCommand("sendme");
        state = 0;
      }
    } else if (state == 5) {
      activeNextionPageId = value; state = 6; terminators = 0;
    } else if (state == 6 && value == 0xFF) {
      if (++terminators == 3) { nextionPageKnown = true; state = 0; }
    } else {
      state = 0;
    }
  }
  if (millis() - lastNextionPageQueryMs >= 1000UL) {
    lastNextionPageQueryMs = millis();
    nextionPageKnown = false;
    nextionCommand("sendme");
  }
}
void updateNextionHMI() {
  if (!nextionPageKnown || activeNextionPageId != 0) return;
  char buf[64];
  snprintf(buf, sizeof(buf), "%.1f C", stackTemperatureC); nextionText("t4", buf);
  snprintf(buf, sizeof(buf), "O2 %.1f L/min", oxygenFlowLpm); nextionText("t5", buf);
  snprintf(buf, sizeof(buf), "%s | %s | %s", latchedTrip ? "TRIPPED" : "RUN",
           controllerMode.c_str(), activeMqttConnected() ? (usingGsm ? "GSM" : "WIFI") : "OFFLINE");
  nextionText("t7", buf);
}
void initializeHMIAndRTC() {
  nexSerial.begin(NEXTION_BAUD);
  if (!rtc.begin()) m2Log("WARN", "DS3231 not detected.");
  nextionCommand("bkcmd=0"); nextionCommand("sleep=0"); nextionCommand("dim=100");
  nextionCommand("page 0");
  nextionCommand("sendme");
}

// ==================== TELEMETRY / STARTUP HEARTBEAT ====================
// A seq=0 heartbeat is a connection/readiness indicator, never a plant sample.
void publishBoardHeartbeat() {
  if (!activeMqttConnected() || forcePrimaryDown) return;
  const uint32_t now = millis();
  if (lastBoardHeartbeatMs != 0 && (uint32_t)(now - lastBoardHeartbeatMs) < 2000UL) return;
  lastBoardHeartbeatMs = now;
  StaticJsonDocument<768> d;
  d["type"] = "telemetry";
  d["board_status"] = "mqtt_ready";
  d["heartbeat"] = true;
  d["seq"] = 0;
  d["plant_seq"] = seq;
  d["plant_time_s"] = plantTimeS;
  d["plant_request_age_ms"] = requestPending ? (uint32_t)(now - lastRequestAtMs) : 0UL;
  d["trip_latched"] = latchedTrip;
  d["trip_reason"] = tripReason;
  d["plant_bridge_error"] = plantBridgeError;
  d["time_s"] = 0.0f;
  d["run_id"] = activeRunId;
  d["wifi_connected"] = (WiFi.status() == WL_CONNECTED);
  d["mqtt_connected"] = activeMqttConnected();
  d["mqtt_transport"] = usingGsm ? "GSM_MQTT" : "WiFi_MQTT";
  d["design_locked"] = matlabDesignLocked;
  d["controller"] = controllerMode;
  d["reset_status"] = resetStatus;
  d["plant_reset_pending"] = awaitingPlantResetAck;
  d["plant_request_pending"] = requestPending;
  d["hil_time_mode"] = hilTimeMode;
  d["plant_engine"] = plantEngine;
  char payload[768];
  const size_t n = serializeJson(d, payload, sizeof(payload));
  if (n > 0) activeMqtt().publish(TOPIC_TELEMETRY, (const uint8_t*)payload, n, false);
}

// Returns true only when PubSubClient accepts the packet for transmission.
// PubSubClient's QoS-0 publish does not prove broker or Python receipt.
bool publishTelemetry() {
  if (!activeMqttConnected() || forcePrimaryDown) return false;
  StaticJsonDocument<4096> d;
  d["type"] = "telemetry";
  d["board_status"] = activeMqttConnected() ? "mqtt_ready" : "offline";
  d["wifi_connected"] = (WiFi.status() == WL_CONNECTED);
  d["mqtt_connected"] = activeMqttConnected();
  d["design_locked"] = matlabDesignLocked;
  d["plant_reset_pending"] = awaitingPlantResetAck;
  d["plant_request_pending"] = requestPending;
  d["run_id"] = activeRunId;
  d["seq"] = seq;
  d["time_s"] = simTimeS > 0 ? simTimeS : plantTimeS;
  d["hil_time_mode"] = hilTimeMode;
  d["plant_engine"] = plantEngine;
  d["hil_dt_s"] = MPC_DT_S;
  d["controller_sample_period_sim_s"] = MPC_DT_S;
  d["telemetry_stride_sim_s"] = TIME_COMPRESSED_HIL ?
      (COMPRESSED_TELEMETRY_STRIDE_STEPS * MPC_DT_S) : MPC_DT_S;
  d["controller_batch_steps"] = TIME_COMPRESSED_HIL ? COMPRESSED_BATCH_STEPS : 1;
  d["batch_steps_completed"] = batchStepsCompleted;
  d["lower_batch_wall_ms"] = lowerBatchWallMs;
  d["plant_batch_wall_ms"] = plantBatchWallMs;
  d["plant_batch_avg_step_ms"] = plantBatchAvgStepMs;
  d["controller_estimator_error_A"] = controllerEstimatorErrorA;
  d["real_time_deadline_applicable"] = !TIME_COMPRESSED_HIL;
  d["scenario"] = scenarioName;
  d["reset_status"] = resetStatus;
  d["controller"] = controllerMode;
  d["I_ref_A"] = upperCurrentRefA;
  d["I_command_A"] = appliedCurrentA;
  d["I_stack_A"] = plantCurrentA;
  d["V_cell_V"] = cellVoltageV;
  d["P_stack_W"] = stackPowerW;
  d["P_BoP_W"] = bopPowerW;
  d["P_system_W"] = systemPowerW;
  d["T_stack_C"] = stackTemperatureC;
  d["Efficiency_pct"] = efficiencyPct;
  d["P_O2_bar"] = oxygenPressureBar;
  d["P_O2_tank_bar"] = oxygenTankPressureBar;
  d["P_H2_bar"] = hydrogenPressureBar;
  d["O2_flow_Lpm"] = oxygenFlowTrueLpm;
  d["O2_sensor_Lpm"] = oxygenFlowLpm;
  d["H2_kg_s"] = hydrogenKgS;
  d["O2_prod_Lpm"] = oxygenProducedLpm;
  d["H2_export_kg_s"] = hydrogenExportKgS;
  d["H2_vent_kg_s"] = hydrogenVentedKgS;
  d["O2_vented_L_step"] = oxygenVentedLStep;
  d["H2_in_O2_ppm"] = h2InO2Ppm;
  d["H2_in_O2_limit_ppm"] = H2_IN_O2_LIMIT_PPM;
  d["O2_demand_Lpm"] = upperO2DemandLpm;
  d["O2_unmet_L_step"] = o2UnmetLStep;
  d["O2_buffer_Nm3"] = oxygenBufferNm3;
  d["H2_buffer_Nm3"] = hydrogenBufferNm3;
  d["P_PV_W"] = pvUsedW;
  d["PV_available_W"] = pvAvailableW;
  d["PV_filtered_W"] = pvFilteredW;
  d["P_grid_W"] = gridUsedW;
  d["tariff_KES_kWh"] = tariffKESkWh;
  d["H2_price_KES_kg"] = h2PriceKESkg;
  d["purity_model_pct"] = modelledPurityPct;
  d["stress_idx"] = stressIndex;
  d["lower_loop_ms"] = lowerLoopMs;
  d["lower_solve_ms"] = lowerSolveMs;
  d["lower_tick_interval_ms"] = lowerTickIntervalMs;
  d["plant_step_ms"] = plantStepMs;
  d["cycle_latency_ms"] = plantCycleMs;
  d["missed_deadline_count"] = missedDeadlineCount;
  d["missed_deadline"] = missedPlantDeadline;
  d["interlock"] = latchedTrip;
  d["trip_reason"] = tripReason;
  d["plant_bridge_error"] = plantBridgeError;
  d["mqtt_rssi"] = usingGsm ? 0 : WiFi.RSSI();
  d["communication_path"] = usingGsm ? "GSM_MQTT" : (mqtt.connected() ? "WiFi_MQTT" : "offline_hold");
  d["I_sensor_A"] = iSensorA;
  d["V_cell_sensor_V"] = vCellSensorV;
  d["T_sensor_C"] = tSensorC;
  d["H2_leak_ppm"] = h2LeakPpm;
  char payload[4096];
  size_t n = serializeJson(d, payload, sizeof(payload));
  if (n == 0 || n >= sizeof(payload)) return false;
  return activeMqtt().publish(TOPIC_TELEMETRY, (const uint8_t*)payload, n, false);
}

// ==================== LOWER CONTROL TICK ====================
void executeLowerControlTick(uint32_t now) {
  uint32_t loopStart = micros();
  if (lastControlTickAtMs != 0)
    lowerTickIntervalMs = (float)(now - lastControlTickAtMs);
  lastControlTickAtMs = now;
  checkSafety();

  uint32_t solveStart = micros();
  bool upperFresh = false;
  if (TIME_COMPRESSED_HIL) {
    const float commandAgeSimS = fmaxf(0.0f, plantTimeS - upperCommandAtSimTimeS);
    upperFresh = (commandAgeSimS <= COMPRESSED_COMMAND_TIMEOUT_SIM_S);
  } else {
    upperFresh = (upperCommandAtMs != 0) && ((now - upperCommandAtMs) <= COMMAND_TIMEOUT_MS);
  }

  if (!latchedTrip) {
    if (controllerMode == "STOP") appliedCurrentA = 0.0f;
    else if (controllerMode == "PROPOSED" && !upperFresh) appliedCurrentA = 0.0f;
    else if (controllerMode == "PROPOSED") appliedCurrentA = runLowerMPC(upperCurrentRefA);
    else appliedCurrentA = 0.0f;
  } else {
    appliedCurrentA = 0.0f;
  }
  lowerSolveMs = (micros() - solveStart) / 1000.0f;

  if (!requestPending && !awaitingPlantResetAck) sendPlantStepRequest();
  lowerLoopMs = (micros() - loopStart) / 1000.0f;
  if (!TIME_COMPRESSED_HIL && lowerLoopMs > LOWER_PERIOD_MS) {
    missedPlantDeadline = true; ++missedDeadlineCount;
  }
}

// Queue each completed compressed-HIL sample and retry MQTT publication.
// The upper supervisory timeout begins only after a successful local publish.
void serviceCompressedTelemetry(uint32_t now) {
  if (!TIME_COMPRESSED_HIL || !compressedTelemetryPending) return;

  const bool retryDue = (lastCompressedTelemetryAttemptMs == 0) ||
      ((uint32_t)(now - lastCompressedTelemetryAttemptMs) >= COMPRESSED_TELEMETRY_RETRY_MS);

  if (activeMqttConnected() && !forcePrimaryDown && retryDue) {
    lastCompressedTelemetryAttemptMs = now;
    const bool published = publishTelemetry();
    if (published) {
      compressedTelemetryPending = false;
      if (timeCompressedAwaitingUpperCommand && !compressedWaitTimerStarted) {
        upperWaitStartedMs = millis();
        compressedWaitTimerStarted = true;
        m2Log("HIL", "Plant telemetry accepted by MQTT client: seq=%lu. Upper watchdog started.",
              (unsigned long)seq);
      } else {
        m2Log("HIL", "Plant telemetry accepted by MQTT client: seq=%lu.", (unsigned long)seq);
      }
    } else {
      m2Log("WARN", "Plant telemetry publish failed; will retry: seq=%lu.", (unsigned long)seq);
    }
  }

  if ((uint32_t)(now - compressedTelemetryQueuedAtMs) >
      COMPRESSED_TELEMETRY_DELIVERY_TIMEOUT_MS) {
    m2Log("ERROR", "Plant telemetry could not be published within %lu ms: seq=%lu.",
          (unsigned long)COMPRESSED_TELEMETRY_DELIVERY_TIMEOUT_MS, (unsigned long)seq);
    if (timeCompressedAwaitingUpperCommand && !latchedTrip)
      trip("upper_telemetry_publish_timeout");
    clearCompressedTelemetryState();
  }
}

// ==================== SETUP / LOOP ====================
void setup() {
  pinMode(PIN_ESTOP_OK, INPUT_PULLUP);
  pinMode(PIN_H2_SENSOR_OK, INPUT_PULLUP);
  pinMode(PIN_OVERPRESSURE_OK, INPUT_PULLUP);
  pinMode(PIN_WATER_OK, INPUT_PULLUP);
  analogReadResolution(12);
  Serial.begin(115200);
  delay(200);
  m2Log("BOOT", "M2 GIGA — USB Serial plant bridge + MQTT telemetry; nominal HIL dt=1 s.");
  initializeHMIAndRTC();
  connectNetwork();
  lastTickMs = millis();
  lastPlantReplyMs = millis();
  upperCommandAtMs = millis();
  m2Log("READY", "GIGA ready. Waiting for MQTT design schedule + reset_run; MATLAB must own the USB COM port.");
}

void loop() {
  connectNetwork();
  if (activeMqttConnected()) {
    activeMqtt().loop();
    publishBoardHeartbeat();
  }
  readSerialPlantBridge();
  handleNextionInput();
  if (nextionHmiRefreshPending) { nextionHmiRefreshPending = false; updateNextionHMI(); }

  uint32_t now = millis();
  // Enforce the MATLAB USB-serial request/response watchdog independently.
  if (requestPending && lastRequestAtMs > 0 &&
      (uint32_t)(now - lastRequestAtMs) > COMPRESSED_PLANT_LINK_TIMEOUT_MS) {
    uint32_t ageMs = (uint32_t)(now - lastRequestAtMs);
    m2Log("ERROR", "MATLAB plant response timeout: seq=%lu age=%lu ms; check MATLAB SERIAL RX BYTES/frame diagnostics.",
          (unsigned long)seq, (unsigned long)ageMs);
    plantBridgeError = "MATLAB serial response timeout";
    requestPending = false;
    trip("plant_link_timeout");
  }

  if (plantReplyReady) {
    const bool tripChanged = (latchedTrip != lastTelemetryTripState);
    const bool telemetryDue = !TIME_COMPRESSED_HIL ||
        (seq > 0 && (seq % COMPRESSED_TELEMETRY_STRIDE_STEPS) == 0) || tripChanged;

    if (telemetryDue) {
      lastTelemetryTripState = latchedTrip;
      if (TIME_COMPRESSED_HIL) {
        // Do not start the upper watchdog here. First queue and publish the
        // plant sample; the retry service starts the watchdog after publish().
        compressedTelemetryPending = true;
        compressedTelemetryQueuedAtMs = millis();
        lastCompressedTelemetryAttemptMs = 0;
        timeCompressedAwaitingUpperCommand = (!latchedTrip && controllerMode != "STOP");
        compressedWaitTimerStarted = false;
        upperWaitStartedMs = 0;
      } else {
        (void)publishTelemetry();
      }
    }
    plantReplyReady = false;
    resetStatus = "not_requested";
  }

  serviceCompressedTelemetry(millis());

  if (TIME_COMPRESSED_HIL) {
    if (timeCompressedAwaitingUpperCommand && compressedWaitTimerStarted &&
        (uint32_t)(millis() - upperWaitStartedMs) > COMPRESSED_UPPER_WAIT_TIMEOUT_MS) {
      trip("upper_supervisory_timeout");
      clearCompressedTelemetryState();
    }

    // No new batch may start while telemetry is queued or an upper reference
    // is outstanding. This keeps the plant sample associated with its response.
    if (controllerMode != "STOP" && !latchedTrip && !requestPending &&
        !awaitingPlantResetAck && !compressedTelemetryPending &&
        !timeCompressedAwaitingUpperCommand && (seq == 0 || havePlantReply)) {
      executeLowerControlBatch(now);
    }
  } else if (now - lastTickMs >= LOWER_PERIOD_MS) {
    lastTickMs += LOWER_PERIOD_MS;
    if (now - lastTickMs > 3 * LOWER_PERIOD_MS) lastTickMs = now;
    executeLowerControlTick(now);
  }

  if (now - lastHmiUpdateMs >= 1000UL) {
    lastHmiUpdateMs = now;
    updateNextionHMI();
  }
}
