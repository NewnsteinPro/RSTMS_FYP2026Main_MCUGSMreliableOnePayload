/***************************************************************************
 * MBC REMOTE SATELLITE TRANSMISSION SITE MANAGEMENT SYSTEM (RSTMS)
 * Main Controller Firmware
 *
 ***************************************************************************/

#include <Wire.h>
#include <DHT.h>
#include <SI470X.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "mbedtls/base64.h"   // built into ESP32 Arduino core
#include <math.h>

// =============================================================================
// PIN DEFINITIONS
// =============================================================================

#define MODEM_RX          26
#define MODEM_TX          25
#define MODEM_RST         27  // Open-drain control of SIM800L active-LOW RST
#define DATA_SENT_LED     14

#define DHT_PIN           4
#define DHT_TYPE          DHT22

#define TRIG_PIN          18
#define ECHO_PIN          19

#define MAINS_SENSOR_PIN  34
#define GEN_SENSOR_PIN    35

#define RADIO_RESET_PIN   2
#define I2C_SDA           21
#define I2C_SCL           22

// SCT-013-000 current sensor calibration (33 ohm burden) – from v2.5 field
const float CAL_MAINS            = 60.6f;
const float CAL_GENERATOR        = 60.6f;
const float PRESENCE_THRESHOLD   = 1.0f;   // Amps

const int CURRENT_SAMPLES              = 1000;
const int CURRENT_SAMPLE_INTERVAL_US   = 200;

// =============================================================================
// CONFIGURATION – EDIT THESE
// =============================================================================

// Relay endpoints (plain HTTP – SIM800L has no reliable TLS)
const char* UPLOAD_URL   = "http://gbc.mw/iot/upload";
const char* PAYLOAD_URL  = "http://gbc.mw/iot/payload";
const char* DEVICE_KEY   = "de3e06e2d0ffa2af07cede0239d9ba9e6b3d5510fa6ca5ce";

const char* APN = "web.tnm";

String TECHNICIAN_1 = "+265885428731";
String TECHNICIAN_2 = "+265985442594";

const uint16_t TEST_FREQUENCY = 8760;   // 95.40 MHz

// RSSI thresholds
#define RSSI_GOOD      15
#define RSSI_WARNING   10
#define RSSI_OFFAIR     5

// Fuel – HC-SR04 site calibration (from v2.5 field measurements)
const float D_EMPTY            = 21.80f;
const float D_FULL             =  2.00f;
const float MIN_VALID_DISTANCE =  2.0f;
const float MAX_VALID_DISTANCE = 30.0f;
const unsigned long PULSE_TIMEOUT_US = 30000UL;

// Alarm thresholds
#define LOW_FUEL_PERCENT   20.0f
#define HIGH_TEMP          40.0f
#define HIGH_HUMIDITY      85.0f

// Timing
#define SENSOR_INTERVAL       10000UL
#define UPLOAD_INTERVAL       60000UL
#define OFF_AIR_DELAY         60000UL
#define POWER_FAIL_DELAY      30000UL
#define HEARTBEAT_PERIOD      86400000UL
#define DAILY_REBOOT_PERIOD   86400000UL
#define CAMERA_TIMEOUT        25000UL

// After SMS or voice call the modem needs time before GPRS commands
#define MODEM_RECOVERY_MS     15000UL

// Minimum GSM signal quality (AT+CSQ) before attempting image upload
#define MIN_CSQ_FOR_IMAGE     12

// Max image size we will accept into RAM for base64 upload (bytes)
// QVGA ~8-15 KB. Adjust if you change CAM resolution.
#define MAX_IMAGE_BYTES       45000

#define TELEMETRY_BUFFER_SIZE 8

#define SITE_ID    "NSANJE_01"
#define SITE_NAME  "Nsanje FM Site"

// =============================================================================
// ESP-NOW PROTOCOL (must match CAM side exactly)
// =============================================================================

#define ESPNOW_MAGIC         0xA5
#define ESPNOW_DATA_MAX      200
// Channel 6 – often quieter than 1; MUST match CAM firmware
#define ESPNOW_CHANNEL       6

// Special seq values for control ACKs (must match CAM)
#define ACK_SEQ_HEADER       0xFFFE
#define ACK_SEQ_END          0xFFFD

enum {
  PKT_HEADER = 1,   // image transfer header
  PKT_DATA   = 2,   // image data chunk
  PKT_END    = 3,   // image transfer end
  PKT_CMD    = 10,  // MCU → CAM command string
  PKT_RSP    = 11,  // CAM → MCU response string
  PKT_ACK    = 12,  // MCU → CAM acknowledgement
  PKT_NACK   = 13   // MCU → CAM negative ack (request retransmit)
};

typedef struct __attribute__((packed)) {
  uint8_t  magic;
  uint8_t  type;
  uint16_t seq;
  uint16_t total_chunks;
  uint32_t total_size;
  uint16_t data_len;
  uint8_t  data[ESPNOW_DATA_MAX];
} EspNowPacket;

// ***** SET THIS TO THE MAC ADDRESS OF THE ESP32-CAM *****
// After first boot of the CAM, copy the MAC printed on its Serial monitor.
uint8_t CAM_MAC[6] = {0xB4, 0xBF, 0xE9, 0x34, 0x80, 0xB4};  // <-- CHANGE ME

// =============================================================================
// GLOBAL OBJECTS
// =============================================================================

HardwareSerial sim800(2);

DHT dht(DHT_PIN, DHT_TYPE);
SI470X radio;

// =============================================================================
// SYSTEM STATE
// =============================================================================

float temperature      = 0.0f;
float humidity         = 0.0f;
float fuelLevelPercent = 0.0f;
float mainsCurrent     = 0.0f;
float generatorCurrent = 0.0f;

int currentRSSI  = 0;
int previousRSSI = 0;

String powerSource   = "UNKNOWN";
String stationStatus = "UNKNOWN";
bool   stationOffAir = false;

bool gsmReady    = false;
bool gprsReady   = false;
bool cameraReady = false;

// Image state
bool   imageCapturePending = false;   // request capture from CAM
bool   pendingImageUpload  = false;   // image is on CAM, waiting for good signal
String lastImageFilename   = "";
unsigned long imageEventMillis = 0;

// Alarm flags
bool offAirAlertSent   = false;
bool fuelAlertSent     = false;
bool powerAlertSent    = false;
bool tempAlertSent     = false;
bool humidityAlertSent = false;

// Timers
unsigned long lastSensorRead     = 0;
unsigned long lastUploadTime     = 0;
unsigned long lastHeartbeat      = 0;
unsigned long rebootTimer        = 0;
unsigned long offAirStartTime    = 0;
unsigned long powerFailStartTime = 0;
bool offAirTimerRunning          = false;
bool powerFailTimerRunning       = false;

String previousPowerSource = "UNKNOWN";

// Telemetry ring buffer (stores JSON of failed uploads) – real retry from v2.5
String telemetryBuffer[TELEMETRY_BUFFER_SIZE];
uint8_t telemetryHead  = 0;   // next write position
uint8_t telemetryCount = 0;

// Temporary image buffer (allocated only when needed)
uint8_t* imageBuffer = nullptr;
size_t   imageLength = 0;

// ESP-NOW state
bool              espnowReady        = false;

// Image RX state (filled by callback)
volatile bool     espnowRxActive     = false;
volatile bool     espnowRxComplete   = false;
volatile bool     espnowRxError      = false;
volatile uint32_t espnowExpectedSize = 0;
volatile uint16_t espnowExpectedChunks = 0;
volatile uint16_t espnowReceivedChunks = 0;
volatile uint16_t espnowNextSeq      = 0;
volatile size_t   espnowBytesWritten = 0;

// Text response from CAM (PKT_RSP)
volatile bool     rspReady           = false;
char              rspBuffer[ESPNOW_DATA_MAX + 1];

// =============================================================================
// FUNCTION PROTOTYPES
// =============================================================================

void initializeHardware();
void initializeRadio();
void initializeSIM800();
void initializeCamera();
void initializeEspNow();
void onEspNowRecv(const esp_now_recv_info_t* recvInfo, const uint8_t* data, int len);
bool sendCamCommand(const char* cmd);
bool sendAck(uint16_t seq);
bool sendNack(uint16_t seq);
bool waitForResponse(String& out, uint32_t timeoutMs = 3000);
bool waitForResponsePrefix(const char* prefix, String& out, uint32_t timeoutMs = 5000);

void sensorTask();
void alarmTask();
void uploadTask();
void cameraTask();
void imageUploadTask();
void cameraWatchdog();
void checkCommunications();
void heartbeatTask();

float readTemperature();
float readHumidity();
float measureDistanceCm();
float readFuelDistance();
float readFuelLevel();
float readCurrentSensor(int pin, float calibration);
float readMainsCurrent();
float readGeneratorCurrent();
void  determinePowerSource();
int   readRSSI();
void  updateStationStatus();

void  sendAlertSMS(const String& message);
void  makeAlertCall();
bool  uploadTelemetry();
String buildJSON();
String buildImageEventJSON(const String& filename, const String& timestamp, const String& imageUrl);
void  pushTelemetryBuffer(const String& json);
void  flushTelemetryBuffer();

bool   requestImageCapture();
bool   receiveImageFromCam(const String& filename);
String uploadImageAndGetUrl(const String& filename, const String& timestamp);
String attemptImageUpload(const String& json);
bool   sendPayload(const String& json);
String getNetworkTime();
void   blinkDataSentLED();
bool  modemRecover();
void  resetSIM800();
bool  modemAlive();
void  modemBatteryDiagnostics();

String sendAT(const String& command, uint32_t timeout = 3000);
bool   checkSIM800();
bool   checkSIMCard();
bool   checkNetwork();
int    getSignalQuality();
bool   sendSMS(const String& number, const String& message);
bool   makeCall(const String& number);
bool   connectGPRS();
void   closeGPRS();

void   saveLog(const String& message);
void   checkMemory();

// =============================================================================
// SETUP
// =============================================================================

void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("  MBC RSTMS - Main Controller v3.2"));
  Serial.println(F("  Site: " SITE_NAME));
  Serial.println(F("  Networking: relay (/upload + /payload)"));
  Serial.println(F("  CAM link: ESP-NOW + ACK (ch6, CAPTURE=no-stream)"));
  Serial.println(F("  Sensors/Modem: v2.5 field-proven logic"));
  Serial.println(F("========================================"));

  initializeHardware();
  initializeRadio();
  initializeSIM800();
  initializeEspNow();
  initializeCamera();

  rebootTimer   = millis();
  lastHeartbeat = millis();

  Serial.println(F("SYSTEM READY"));
  saveLog("SYSTEM BOOT v3.2");
}

// =============================================================================
// MAIN LOOP
// =============================================================================

void loop() {
  sensorTask();
  alarmTask();
  uploadTask();
  cameraTask();
  imageUploadTask();
  cameraWatchdog();
  checkCommunications();
  checkMemory();

  if (millis() - rebootTimer > DAILY_REBOOT_PERIOD) {
    saveLog("DAILY REBOOT");
    delay(1000);
    ESP.restart();
  }

  delay(200);
}

// =============================================================================
// INITIALIZATION
// =============================================================================

void initializeHardware() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(DATA_SENT_LED, OUTPUT);
  digitalWrite(DATA_SENT_LED, LOW);

  // Open-drain avoids driving 3.3V into the modem reset input.
  // RST must have a pull-up to the modem logic rail (often provided by the module).
  pinMode(MODEM_RST, OUTPUT_OPEN_DRAIN);
  digitalWrite(MODEM_RST, HIGH);  // release reset

  analogReadResolution(12);
  analogSetPinAttenuation(MAINS_SENSOR_PIN, ADC_11db);
  analogSetPinAttenuation(GEN_SENSOR_PIN,   ADC_11db);

  dht.begin();
  Wire.begin(I2C_SDA, I2C_SCL);
}

void initializeRadio() {
  Serial.println(F("Initializing SI4703..."));
  radio.setup(RADIO_RESET_PIN, I2C_SDA);
  delay(800);
  radio.setFrequency(TEST_FREQUENCY);
  radio.setVolume(15);          // maximum volume (0-15) – from v2.5
  delay(500);
  Serial.println(F("SI4703 Ready – volume set to MAX"));
}

void initializeSIM800() {
  Serial.println(F("Initializing SIM800L..."));
  gsmReady = false;
  gprsReady = false;
  sim800.begin(9600, SERIAL_8N1, MODEM_RX, MODEM_TX);
  delay(4000);

  if (!checkSIM800())  { Serial.println(F("SIM800 not responding")); return; }
  if (!checkSIMCard()) { Serial.println(F("SIM card error")); return; }

  sendAT("ATE0");                 // echo off
  sendAT("AT+CMEE=2");            // verbose errors
  sendAT("AT+CGATT=1", 10000);    // attach to GPRS service

  Serial.println(F("Waiting for network..."));
  for (int i = 0; i < 40; i++) {
    if (checkNetwork()) {
      gsmReady = true;
      Serial.println(F("Network registered"));
      break;
    }
    delay(1500);
  }
  if (!gsmReady) Serial.println(F("Network registration failed"));
}

void initializeEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print(F("MCU MAC: "));
  Serial.println(WiFi.macAddress());
  Serial.printf("ESP-NOW peer (CAM) MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                CAM_MAC[0], CAM_MAC[1], CAM_MAC[2],
                CAM_MAC[3], CAM_MAC[4], CAM_MAC[5]);

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("ESP-NOW init failed"));
    espnowReady = false;
    return;
  }

  esp_now_register_recv_cb(onEspNowRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, CAM_MAC, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println(F("Failed to add CAM peer"));
    espnowReady = false;
    return;
  }

  espnowReady = true;
  Serial.printf("ESP-NOW ready (full CAM link, channel %d)\n", ESPNOW_CHANNEL);
}

bool sendAck(uint16_t seq) {
  EspNowPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ESPNOW_MAGIC;
  pkt.type  = PKT_ACK;
  pkt.seq   = seq;
  size_t len = sizeof(EspNowPacket) - ESPNOW_DATA_MAX;
  return esp_now_send(CAM_MAC, (uint8_t*)&pkt, len) == ESP_OK;
}

bool sendNack(uint16_t seq) {
  EspNowPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ESPNOW_MAGIC;
  pkt.type  = PKT_NACK;
  pkt.seq   = seq;
  size_t len = sizeof(EspNowPacket) - ESPNOW_DATA_MAX;
  return esp_now_send(CAM_MAC, (uint8_t*)&pkt, len) == ESP_OK;
}

// Called from ESP-NOW stack – keep short; ACK immediately
void onEspNowRecv(const esp_now_recv_info_t* recvInfo, const uint8_t* data, int len) {
  if (len < (int)(sizeof(EspNowPacket) - ESPNOW_DATA_MAX)) return;
  const EspNowPacket* pkt = (const EspNowPacket*)data;
  if (pkt->magic != ESPNOW_MAGIC) return;

  // Text responses (always accepted)
  if (pkt->type == PKT_RSP && pkt->data_len > 0 && pkt->data_len <= ESPNOW_DATA_MAX) {
    if (!rspReady) {
      memcpy((void*)rspBuffer, pkt->data, pkt->data_len);
      rspBuffer[pkt->data_len] = '\0';
      rspReady = true;
    }
    return;
  }

  // Image packets only when actively receiving
  if (!espnowRxActive) return;

  switch (pkt->type) {
    case PKT_HEADER:
      if (pkt->total_size == 0 || pkt->total_size > MAX_IMAGE_BYTES) {
        espnowRxError = true;
        sendNack(ACK_SEQ_HEADER);
        return;
      }
      if (imageBuffer) {
        free(imageBuffer);
        imageBuffer = nullptr;
      }
      imageBuffer = (uint8_t*)malloc(pkt->total_size);
      if (!imageBuffer) {
        espnowRxError = true;
        sendNack(ACK_SEQ_HEADER);
        return;
      }
      espnowExpectedSize   = pkt->total_size;
      espnowExpectedChunks = pkt->total_chunks;
      espnowReceivedChunks = 0;
      espnowNextSeq        = 0;
      espnowBytesWritten   = 0;
      imageLength          = 0;
      sendAck(ACK_SEQ_HEADER);
      break;

    case PKT_DATA:
      if (!imageBuffer || espnowRxError) {
        sendNack(espnowNextSeq);
        return;
      }
      if (pkt->seq != espnowNextSeq) {
        // Ask CAM to resend the expected sequence
        sendNack(espnowNextSeq);
        return;
      }
      if (espnowBytesWritten + pkt->data_len > espnowExpectedSize) {
        espnowRxError = true;
        sendNack(pkt->seq);
        return;
      }
      memcpy(imageBuffer + espnowBytesWritten, pkt->data, pkt->data_len);
      espnowBytesWritten += pkt->data_len;
      espnowReceivedChunks++;
      espnowNextSeq++;
      sendAck(pkt->seq);
      break;

    case PKT_END:
      if (!espnowRxError &&
          imageBuffer &&
          espnowBytesWritten == espnowExpectedSize &&
          espnowReceivedChunks == espnowExpectedChunks) {
        imageLength = espnowBytesWritten;
        espnowRxComplete = true;
        sendAck(ACK_SEQ_END);
      } else {
        espnowRxError = true;
        sendNack(ACK_SEQ_END);
      }
      break;

    default:
      break;
  }
}

bool sendCamCommand(const char* cmd) {
  if (!espnowReady) return false;

  EspNowPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ESPNOW_MAGIC;
  pkt.type  = PKT_CMD;
  size_t n  = strlen(cmd);
  if (n > ESPNOW_DATA_MAX) n = ESPNOW_DATA_MAX;
  pkt.data_len = n;
  memcpy(pkt.data, cmd, n);

  size_t packetLen = sizeof(EspNowPacket) - ESPNOW_DATA_MAX + n;
  for (int attempt = 0; attempt < 5; attempt++) {
    if (esp_now_send(CAM_MAC, (uint8_t*)&pkt, packetLen) == ESP_OK) {
      return true;
    }
    delay(5);
  }
  return false;
}

bool waitForResponse(String& out, uint32_t timeoutMs) {
  rspReady = false;
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (rspReady) {
      out = String(rspBuffer);
      rspReady = false;
      return true;
    }
    delay(1);
  }
  return false;
}

bool waitForResponsePrefix(const char* prefix, String& out, uint32_t timeoutMs) {
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    String r;
    if (waitForResponse(r, 200)) {
      if (r.startsWith(prefix) ||
          r.startsWith("ERROR") ||
          r.startsWith("NOTFOUND") ||
          r.startsWith("NOT_READY") ||
          r == "END") {
        out = r;
        return true;
      }
      // ignore unexpected intermediate responses
    }
  }
  return false;
}

void initializeCamera() {
  Serial.println(F("Probing ESP32-CAM over ESP-NOW..."));
  if (!espnowReady) {
    cameraReady = false;
    Serial.println(F("ESP32-CAM not detected (ESP-NOW down)"));
    return;
  }

  // Give CAM a moment after power-up
  delay(500);

  bool ok = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    rspReady = false;
    if (!sendCamCommand("STATUS")) {
      delay(300);
      continue;
    }
    String resp;
    if (waitForResponse(resp, 2000) && resp.indexOf("READY") >= 0) {
      ok = true;
      break;
    }
    delay(300);
  }

  cameraReady = ok;
  Serial.println(cameraReady ? F("ESP32-CAM Ready (ESP-NOW)") : F("ESP32-CAM not detected"));
}

// =============================================================================
// SENSOR TASK  (v2.5 field logic)
// =============================================================================

void sensorTask() {
  if (millis() - lastSensorRead < SENSOR_INTERVAL) return;
  lastSensorRead = millis();

  temperature      = readTemperature();
  humidity         = readHumidity();
  fuelLevelPercent = readFuelLevel();
  determinePowerSource();
  updateStationStatus();

  Serial.println(F("---------- SENSOR ----------"));
  Serial.printf("Temp: %.1f C | Hum: %.1f %%\n", temperature, humidity);
  Serial.printf("Fuel: %.1f %% | RSSI: %d\n", fuelLevelPercent, currentRSSI);
  Serial.printf("Power: %s | Station: %s\n", powerSource.c_str(), stationStatus.c_str());
  Serial.printf("Mains: %.2f A | Gen: %.2f A\n", mainsCurrent, generatorCurrent);
  Serial.println(F("----------------------------"));
}

float readTemperature() {
  float t = dht.readTemperature();
  return isnan(t) ? temperature : t;
}

float readHumidity() {
  float h = dht.readHumidity();
  return isnan(h) ? humidity : h;
}

// Single ultrasonic ping. Returns distance in cm, or -1.0 on timeout / out-of-range.
float measureDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, PULSE_TIMEOUT_US);
  if (duration == 0) return -1.0f;

  float distance = (duration * 0.0343f) / 2.0f;

  if (distance < MIN_VALID_DISTANCE || distance > MAX_VALID_DISTANCE) {
    return -1.0f;
  }
  return distance;
}

// Average several pings for stability; keep last good reading on total failure.
float readFuelDistance() {
  static float lastValidDistance = D_EMPTY;

  const int PINGS = 5;
  float sum = 0.0f;
  int   good = 0;

  for (int i = 0; i < PINGS; i++) {
    float d = measureDistanceCm();
    if (d > 0.0f) {
      sum += d;
      good++;
    }
    delay(30);
  }

  if (good == 0) {
    return lastValidDistance;
  }

  float avg = sum / good;
  lastValidDistance = avg;
  return avg;
}

float readFuelLevel() {
  float distance = readFuelDistance();

  float range = D_EMPTY - D_FULL;
  if (range < 0.1f) return 0.0f;

  float percent = ((D_EMPTY - distance) / range) * 100.0f;
  return constrain(percent, 0.0f, 100.0f);
}

// True-RMS current measurement using SCT-013-000 + 33 Ω burden (v2.5)
float readCurrentSensor(int pin, float calibration) {
  static float samples[CURRENT_SAMPLES];

  double sum = 0.0;
  for (int i = 0; i < CURRENT_SAMPLES; i++) {
    samples[i] = analogReadMilliVolts(pin);
    sum += samples[i];
    delayMicroseconds(CURRENT_SAMPLE_INTERVAL_US);
  }

  float bias = sum / CURRENT_SAMPLES;

  double sumSq = 0.0;
  for (int i = 0; i < CURRENT_SAMPLES; i++) {
    float voltage = (samples[i] - bias) / 1000.0f;
    sumSq += voltage * voltage;
  }

  float vrms = sqrt(sumSq / CURRENT_SAMPLES);
  return vrms * calibration;
}

float readMainsCurrent() {
  return readCurrentSensor(MAINS_SENSOR_PIN, CAL_MAINS);
}

float readGeneratorCurrent() {
  return readCurrentSensor(GEN_SENSOR_PIN, CAL_GENERATOR);
}

void determinePowerSource() {
  mainsCurrent     = readMainsCurrent();
  generatorCurrent = readGeneratorCurrent();

  if      (mainsCurrent     > PRESENCE_THRESHOLD) powerSource = "ESCOM";
  else if (generatorCurrent > PRESENCE_THRESHOLD) powerSource = "GENERATOR";
  else                                           powerSource = "NO POWER";
}

int readRSSI() {
  long total = 0;
  for (int i = 0; i < 8; i++) {
    total += radio.getRssi();
    delay(40);
  }
  return total / 8;
}

void updateStationStatus() {
  previousRSSI = currentRSSI;
  currentRSSI  = readRSSI();

  if (currentRSSI >= RSSI_GOOD) {
    stationStatus = "ON AIR";
    stationOffAir = false;
  } else if (currentRSSI <= RSSI_OFFAIR) {
    stationStatus = "OFF AIR";
    stationOffAir = true;
  } else {
    stationStatus = "WEAK SIGNAL";
    stationOffAir = false;
  }
}

// =============================================================================
// ALARM ENGINE  (image capture only on confirmed OFF-AIR + modemRecover)
// =============================================================================

void alarmTask() {
  // ----- OFF-AIR (only place that triggers a picture) -----
  if (stationOffAir) {
    if (!offAirTimerRunning) {
      offAirStartTime    = millis();
      offAirTimerRunning = true;
      saveLog("OFF AIR TIMER STARTED");
    }
    if (millis() - offAirStartTime > OFF_AIR_DELAY && !offAirAlertSent) {
      // 1. SMS + Call first
      sendAlertSMS("MBC ALERT: Station OFF AIR - " + String(SITE_NAME));
      makeAlertCall();

      // 2. Request picture from CAM
      imageCapturePending = true;
      offAirAlertSent     = true;
      saveLog("OFF AIR ALARM SENT + IMAGE REQUESTED");
    }
  } else {
    offAirTimerRunning = false;
    offAirAlertSent    = false;
  }

  // Low fuel
  if (fuelLevelPercent < LOW_FUEL_PERCENT) {
    if (!fuelAlertSent) {
      sendAlertSMS("MBC ALERT: Fuel below 20% - " + String(SITE_NAME));
      fuelAlertSent = true;
      saveLog("LOW FUEL ALARM");
    }
  } else fuelAlertSent = false;

  // Power failure
  if (powerSource == "NO POWER") {
    if (!powerFailTimerRunning) {
      powerFailStartTime    = millis();
      powerFailTimerRunning = true;
      saveLog("POWER FAIL TIMER START");
    }
    if (millis() - powerFailStartTime > POWER_FAIL_DELAY && !powerAlertSent) {
      sendAlertSMS("MBC ALERT: Power Failure - " + String(SITE_NAME));
      makeAlertCall();
      powerAlertSent = true;
      saveLog("POWER FAILURE ALARM");
    }
  } else {
    powerFailTimerRunning = false;
    powerAlertSent        = false;
  }

  // Generator start
  if (previousPowerSource == "NO POWER" && powerSource == "GENERATOR") {
    sendAlertSMS("MBC INFO: Generator started - " + String(SITE_NAME));
    saveLog("GENERATOR STARTED");
  }
  previousPowerSource = powerSource;

  // Temperature / Humidity
  if (temperature > HIGH_TEMP) {
    if (!tempAlertSent) {
      sendAlertSMS("MBC ALERT: High shelter temperature - " + String(SITE_NAME));
      tempAlertSent = true;
      saveLog("HIGH TEMPERATURE");
    }
  } else tempAlertSent = false;

  if (humidity > HIGH_HUMIDITY) {
    if (!humidityAlertSent) {
      sendAlertSMS("MBC ALERT: High humidity - " + String(SITE_NAME));
      humidityAlertSent = true;
      saveLog("HIGH HUMIDITY");
    }
  } else humidityAlertSent = false;

  heartbeatTask();
}

void heartbeatTask() {
  if (millis() - lastHeartbeat > HEARTBEAT_PERIOD) {
    lastHeartbeat = millis();
    sendAlertSMS("MBC Site Alive - " + String(SITE_NAME));
    saveLog("HEARTBEAT SENT");
  }
}

// =============================================================================
// TELEMETRY  (routine sensors -> relay /payload -> Firebase /telemetry)
// =============================================================================

String buildJSON() {
  String json = "{";
  json += "\"site\":\"" + String(SITE_ID) + "\",";
  json += "\"temperature\":" + String(temperature, 1) + ",";
  json += "\"humidity\":" + String(humidity, 1) + ",";
  json += "\"fuel\":" + String(fuelLevelPercent, 1) + ",";
  json += "\"rssi\":" + String(currentRSSI) + ",";
  json += "\"station\":\"" + stationStatus + "\",";
  json += "\"power\":\"" + powerSource + "\",";
  json += "\"gsm\":" + String(getSignalQuality());
  json += "}";
  return json;
}

void uploadTask() {
  if (millis() - lastUploadTime < UPLOAD_INTERVAL) return;
  lastUploadTime = millis();

  String payload = buildJSON();
  bool success = sendPayload(payload);

  if (success) {
    Serial.println(F("Telemetry upload OK"));
    blinkDataSentLED();
    // Now try to clear any previously failed payloads
    flushTelemetryBuffer();
  } else {
    Serial.println(F("Telemetry upload FAILED – buffering"));
    pushTelemetryBuffer(payload);
  }
}

bool uploadTelemetry() {
  return sendPayload(buildJSON());
}

// Builds ONE combined OFF-AIR event record for /payload -> database.
// The image bytes are uploaded separately to /upload; the returned imageUrl
// and the matching telemetry snapshot are then stored together in this record.
String buildImageEventJSON(const String& filename, const String& timestamp, const String& imageUrl) {
  String json = "{";
  json += "\"site\":\"" + String(SITE_ID) + "\",";
  json += "\"event\":\"OFF_AIR_IMAGE\",";
  json += "\"temperature\":" + String(temperature, 1) + ",";
  json += "\"humidity\":" + String(humidity, 1) + ",";
  json += "\"fuel\":" + String(fuelLevelPercent, 1) + ",";
  json += "\"rssi\":" + String(currentRSSI) + ",";
  json += "\"station\":\"" + stationStatus + "\",";
  json += "\"power\":\"" + powerSource + "\",";
  json += "\"gsm\":" + String(getSignalQuality()) + ",";
  json += "\"filename\":\"" + filename + "\",";
  json += "\"timestamp\":\"" + timestamp + "\",";
  json += "\"imageUrl\":\"" + imageUrl + "\"";
  json += "}";
  return json;
}

void pushTelemetryBuffer(const String& json) {
  telemetryBuffer[telemetryHead] = json;
  telemetryHead = (telemetryHead + 1) % TELEMETRY_BUFFER_SIZE;
  if (telemetryCount < TELEMETRY_BUFFER_SIZE) telemetryCount++;
  Serial.printf("Buffered telemetry (%u/%u)\n", telemetryCount, TELEMETRY_BUFFER_SIZE);
}

// Actually re-send buffered items (oldest first). Stops on first failure
// so we do not hammer a still-broken network. (from v2.5)
void flushTelemetryBuffer() {
  if (telemetryCount == 0) return;

  Serial.printf("Flushing %u buffered payload(s)...\n", telemetryCount);

  // Oldest item is at (head - count) mod size
  uint8_t start = (telemetryHead + TELEMETRY_BUFFER_SIZE - telemetryCount) % TELEMETRY_BUFFER_SIZE;

  for (uint8_t i = 0; i < telemetryCount; i++) {
    uint8_t idx = (start + i) % TELEMETRY_BUFFER_SIZE;
    String& item = telemetryBuffer[idx];
    if (item.length() == 0) continue;

    Serial.printf("  Retrying buffered item %u...\n", i + 1);
    if (sendPayload(item)) {
      item = "";          // mark as sent
      Serial.println(F("  Buffered item sent OK"));
    } else {
      // Keep the rest for later; stop for this cycle
      break;
    }
  }

  // Rebuild count by scanning for non-empty slots
  uint8_t newCount = 0;
  for (uint8_t i = 0; i < TELEMETRY_BUFFER_SIZE; i++) {
    if (telemetryBuffer[i].length() > 0) newCount++;
  }
  telemetryCount = newCount;
  Serial.printf("Buffer now holds %u item(s)\n", telemetryCount);
}

// =============================================================================
// CAMERA – capture only (storage stays on CAM)
// =============================================================================

void cameraTask() {
  if (!imageCapturePending) return;
  imageCapturePending = false;

  if (!cameraReady) {
    saveLog("IMAGE CAPTURE SKIPPED – camera not ready");
    return;
  }

  Serial.println(F("Requesting OFF-AIR evidence image from ESP32-CAM..."));
  if (requestImageCapture()) {
    pendingImageUpload = true;
    imageEventMillis   = millis();
    saveLog("IMAGE CAPTURED ON CAM – queued for upload");
  } else {
    saveLog("IMAGE CAPTURE FAILED");
  }
}

bool requestImageCapture() {
  // CAPTURE no longer streams the JPEG (v3.1). Only SAVED:filename is returned.
  // Image is pulled later via SEND: when GSM is good.
  if (!espnowReady) return false;

  rspReady = false;
  if (!sendCamCommand("CAPTURE")) {
    return false;
  }

  String resp;
  if (!waitForResponsePrefix("SAVED:", resp, 10000)) {
    return false;
  }

  if (resp.startsWith("ERROR") || resp.startsWith("NOT_READY")) {
    return false;
  }
  if (!resp.startsWith("SAVED:")) {
    return false;
  }

  lastImageFilename = resp.substring(6);
  lastImageFilename.trim();
  Serial.printf("CAPTURE OK – file on CAM: %s (stream deferred)\n",
                lastImageFilename.c_str());
  return lastImageFilename.length() > 0;
}

// =============================================================================
// IMAGE UPLOAD TASK  (runs only when GSM signal is good)
// =============================================================================

void imageUploadTask() {
  if (!pendingImageUpload) return;
  if (lastImageFilename.length() == 0) {
    Serial.println(F("imageUploadTask: pendingImageUpload is true but lastImageFilename is empty -- inconsistent state"));
    return;
  }

  // Only attempt when signal is strong enough for data
  int csq = getSignalQuality();
  if (csq < MIN_CSQ_FOR_IMAGE) {
    static unsigned long lastMsg = 0;
    if (millis() - lastMsg > 60000) {
      Serial.printf("imageUploadTask: waiting for signal -- CSQ=%d (need >= %d)\n", csq, MIN_CSQ_FOR_IMAGE);
      lastMsg = millis();
    }
    return;
  }

  // Give normal telemetry / SMS a chance to finish first
  unsigned long sinceEvent = millis() - imageEventMillis;
  if (sinceEvent < 30000) {
    static unsigned long lastWaitMsg = 0;
    if (millis() - lastWaitMsg > 10000) {
      Serial.printf("imageUploadTask: waiting out the 30s post-event delay (%lums elapsed)\n", sinceEvent);
      lastWaitMsg = millis();
    }
    return;
  }

  Serial.println(F("imageUploadTask: conditions met, proceeding with upload"));
  Serial.println(F("=== Starting OFF-AIR image upload ==="));
  saveLog("IMAGE UPLOAD STARTED – CSQ=" + String(csq));

  String timestamp = getNetworkTime();

  // 1. Pull the image from CAM into RAM
  if (!receiveImageFromCam(lastImageFilename)) {
    saveLog("Failed to receive image from CAM for upload");
    // keep pendingImageUpload true so we retry later
    return;
  }

  // 2. Upload to the relay's /upload endpoint, get the Cloudinary URL back
  String imageUrl = uploadImageAndGetUrl(lastImageFilename, timestamp);
  bool uploadOk = imageUrl.length() > 0;

  // 3. Send the image-event record (with imageUrl) to /payload -> Firebase
  bool payloadOk = false;
  if (uploadOk) {
    String eventJson = buildImageEventJSON(lastImageFilename, timestamp, imageUrl);
    payloadOk = sendPayload(eventJson);
  }

  if (uploadOk && payloadOk) {
    saveLog("IMAGE UPLOAD + PAYLOAD SUCCESS: " + imageUrl);
    pendingImageUpload = false;
    lastImageFilename  = "";
  } else if (!uploadOk) {
    saveLog("IMAGE UPLOAD FAILED – will retry");
  } else {
    saveLog("IMAGE PAYLOAD FAILED – will retry");
  }

  // free the buffer
  if (imageBuffer) {
    free(imageBuffer);
    imageBuffer = nullptr;
    imageLength = 0;
  }
}

bool receiveImageFromCam(const String& filename) {
  if (!espnowReady) {
    Serial.println(F("ESP-NOW not ready – cannot receive image"));
    return false;
  }

  if (imageBuffer) {
    free(imageBuffer);
    imageBuffer = nullptr;
  }
  imageLength          = 0;
  espnowRxActive       = true;
  espnowRxComplete     = false;
  espnowRxError        = false;
  espnowExpectedSize   = 0;
  espnowExpectedChunks = 0;
  espnowReceivedChunks = 0;
  espnowNextSeq        = 0;
  espnowBytesWritten   = 0;
  rspReady             = false;

  String cmd = "SEND:" + filename;
  if (!sendCamCommand(cmd.c_str())) {
    espnowRxActive = false;
    return false;
  }

  unsigned long start = millis();

  while (millis() - start < 45000UL) {
    // Text responses (SIZE / END / ERROR / NOTFOUND)
    if (rspReady) {
      String r = String(rspBuffer);
      rspReady = false;

      if (r.startsWith("SIZE:")) {
        uint32_t total = r.substring(5).toInt();
        if (total == 0 || total > MAX_IMAGE_BYTES) {
          Serial.printf("Image too large or empty: %u bytes\n", total);
          espnowRxActive = false;
          if (imageBuffer) { free(imageBuffer); imageBuffer = nullptr; }
          return false;
        }
      } else if (r.startsWith("ERROR") || r.startsWith("NOTFOUND")) {
        espnowRxActive = false;
        if (imageBuffer) { free(imageBuffer); imageBuffer = nullptr; }
        return false;
      }
      // "END" text is informational; real completion is via PKT_END + ACK
    }

    if (espnowRxComplete) {
      espnowRxActive = false;
      Serial.printf("Received image via ESP-NOW: %u / %u bytes (%u chunks)\n",
                    (unsigned)imageLength, (unsigned)espnowExpectedSize,
                    (unsigned)espnowReceivedChunks);
      return (imageLength == espnowExpectedSize && imageLength > 0);
    }

    if (espnowRxError) {
      Serial.println(F("ESP-NOW receive error (missing/out-of-order packet)"));
      espnowRxActive = false;
      if (imageBuffer) { free(imageBuffer); imageBuffer = nullptr; }
      imageLength = 0;
      return false;
    }

    delay(1);
  }

  Serial.println(F("Timeout waiting for ESP-NOW image transfer"));
  espnowRxActive = false;
  if (imageBuffer) { free(imageBuffer); imageBuffer = nullptr; }
  imageLength = 0;
  return false;
}

// =============================================================================
// RELAY NETWORKING
// =============================================================================

String uploadImageAndGetUrl(const String& filename, const String& timestamp) {
  Serial.printf("Free heap before upload: %u bytes\n", (unsigned)ESP.getFreeHeap());
  if (!imageBuffer || imageLength == 0) {
    Serial.println(F("ABORT: no image in buffer"));
    Serial.printf("Free heap after upload: %u bytes\n", (unsigned)ESP.getFreeHeap());
    return "";
  }
  Serial.printf("Image in buffer: %u bytes\n", imageLength);

  // Base64 encode once – reused across retry attempts
  size_t b64Len = 0;
  mbedtls_base64_encode(nullptr, 0, &b64Len, imageBuffer, imageLength);
  char* b64 = (char*)malloc(b64Len + 1);
  if (!b64) {
    Serial.println(F("ABORT: out of memory for base64 buffer"));
    Serial.printf("Free heap after upload: %u bytes\n", (unsigned)ESP.getFreeHeap());
    return "";
  }
  size_t outLen = 0;
  mbedtls_base64_encode((unsigned char*)b64, b64Len, &outLen, imageBuffer, imageLength);
  b64[outLen] = '\0';

  Serial.printf("Base64 encoded length: %u chars\n", (unsigned int)outLen);

  String json = "{";
  json += "\"site\":\"" + String(SITE_ID) + "\",";
  json += "\"event\":\"OFF_AIR\",";
  json += "\"filename\":\"" + filename + "\",";
  json += "\"timestamp\":\"" + timestamp + "\",";
  json += "\"rssi\":" + String(currentRSSI) + ",";
  json += "\"image\":\"" + String(b64) + "\"";
  json += "}";

  free(b64);

  Serial.printf("Full JSON payload size: %d bytes\n", json.length());

  const int MAX_UPLOAD_ATTEMPTS = 3;

  for (int attempt = 1; attempt <= MAX_UPLOAD_ATTEMPTS; attempt++) {
    Serial.printf("=== uploadImageAndGetUrl() attempt %d/%d ===\n", attempt, MAX_UPLOAD_ATTEMPTS);

    String imageUrl = attemptImageUpload(json);

    if (imageUrl.length() > 0) {
      Serial.printf("Free heap after upload: %u bytes\n", (unsigned)ESP.getFreeHeap());
      return imageUrl;
    }

    if (attempt < MAX_UPLOAD_ATTEMPTS) {
      Serial.printf("Retrying in 3 seconds...\n");
      delay(3000);
    }
  }

  Serial.println(F("All upload attempts exhausted"));
  Serial.printf("Free heap after upload: %u bytes\n", (unsigned)ESP.getFreeHeap());
  return "";
}

String attemptImageUpload(const String& json) {
  if (!connectGPRS()) {
    Serial.println(F("ABORT: GPRS connection failed, cannot upload"));
    return "";
  }

  Serial.print(F("Target URL: "));
  Serial.println(UPLOAD_URL);

  sendAT("AT+HTTPTERM", 3000);
  delay(300);
  String initResp = sendAT("AT+HTTPINIT", 5000);
  if (initResp.indexOf("OK") < 0) {
    Serial.println(F("WARNING: HTTPINIT did not return OK – continuing"));
  }
  sendAT("AT+HTTPPARA=\"CID\",1");
  sendAT("AT+HTTPPARA=\"URL\",\"" + String(UPLOAD_URL) + "\"");
  sendAT("AT+HTTPPARA=\"CONTENT\",\"application/json\"");
  sendAT("AT+HTTPPARA=\"USERDATA\",\"X-Device-Key: " + String(DEVICE_KEY) + "\"");

  String dataCmd = "AT+HTTPDATA=" + String(json.length()) + ",30000";
  String dataResp = sendAT(dataCmd, 10000);
  if (dataResp.indexOf("DOWNLOAD") < 0 && dataResp.indexOf("OK") < 0) {
    Serial.println(F("WARNING: modem did not signal ready for HTTPDATA body"));
  }
  delay(500);

  Serial.println(F("Sending JSON body in chunks..."));
  const size_t CHUNK = 512;
  for (size_t i = 0; i < json.length(); i += CHUNK) {
    size_t len = min(CHUNK, json.length() - i);
    sim800.write((const uint8_t*)json.c_str() + i, len);
    delay(20);
  }
  delay(2000);
  Serial.println(F("Body sent, now firing HTTPACTION..."));

  // HTTPACTION can take a long time on 2G
  String actionResponse = sendAT("AT+HTTPACTION=1", 65000);
  bool httpOk = (actionResponse.indexOf(",200,") >= 0) || (actionResponse.indexOf(",201,") >= 0);

  Serial.print(F("HTTP action result: "));
  Serial.println(httpOk ? F("2xx OK") : F("NOT 2xx – see raw response above"));

  String imageUrl = "";

  if (httpOk) {
    String body = sendAT("AT+HTTPREAD", 10000);

    const char* key = "\"imageUrl\":\"";
    int keyPos = body.indexOf(key);
    if (keyPos >= 0) {
      int start = keyPos + strlen(key);
      int end = body.indexOf("\"", start);
      if (end > start) {
        imageUrl = body.substring(start, end);
      }
    }

    if (imageUrl.length() == 0) {
      Serial.println(F("PROBLEM: HTTP 2xx but no imageUrl found in body"));
    } else {
      Serial.print(F("SUCCESS: extracted imageUrl = "));
      Serial.println(imageUrl);
    }
  } else {
    Serial.println(F("PROBLEM: upload did not return 200/201"));
  }

  sendAT("AT+HTTPTERM", 3000);
  // Leave bearer open for subsequent payload / telemetry (v2.5 strategy)

  return imageUrl;
}

// Sends any JSON payload (telemetry or image event) to /payload.
// Retries up to MAX_SEND_ATTEMPTS. Uses robust GPRS from v2.5.
bool sendPayload(const String& json) {
  const int MAX_SEND_ATTEMPTS = 3;

  for (int attempt = 1; attempt <= MAX_SEND_ATTEMPTS; attempt++) {
    Serial.println(F("========================================"));
    Serial.printf("=== sendPayload() START (attempt %d/%d) ===\n", attempt, MAX_SEND_ATTEMPTS);
    Serial.print(F("Payload JSON: "));
    Serial.println(json);
    Serial.print(F("Target URL: "));
    Serial.println(PAYLOAD_URL);

    if (!connectGPRS()) {
      Serial.println(F("ABORT: GPRS connection failed, cannot send payload"));
    } else {
      sendAT("AT+HTTPTERM", 3000);
      delay(300);

      String initResp = sendAT("AT+HTTPINIT", 5000);
      if (initResp.indexOf("OK") < 0) {
        Serial.println(F("WARNING: HTTPINIT did not return OK – continuing"));
      }

      sendAT("AT+HTTPPARA=\"CID\",1");
      sendAT("AT+HTTPPARA=\"URL\",\"" + String(PAYLOAD_URL) + "\"");
      sendAT("AT+HTTPPARA=\"CONTENT\",\"application/json\"");
      sendAT("AT+HTTPPARA=\"USERDATA\",\"X-Device-Key: " + String(DEVICE_KEY) + "\"");

      String dataCmd = "AT+HTTPDATA=" + String(json.length()) + ",15000";
      String dataResp = sendAT(dataCmd, 10000);

      if (dataResp.indexOf("DOWNLOAD") >= 0 || dataResp.indexOf("OK") >= 0) {
        delay(250);
        sim800.print(json);
        delay(1000);
      } else {
        Serial.println(F("WARNING: modem did not signal ready for HTTPDATA body"));
        delay(250);
        sim800.print(json);
        delay(1000);
      }

      Serial.println(F("Body sent, now firing HTTPACTION..."));
      String response = sendAT("AT+HTTPACTION=1", 65000);

      sendAT("AT+HTTPTERM", 3000);
      // Do NOT close the bearer – leave it open for the next upload (v2.5)

      bool ok = (response.indexOf(",200,") >= 0) || (response.indexOf(",201,") >= 0);
      if (ok) {
        Serial.println(F("SUCCESS: payload sent, server returned 2xx"));
        Serial.println(F("=== sendPayload() END ==="));
        return true;
      }

      Serial.println(F("PROBLEM: payload send did not return 200/201"));
      Serial.print(F("  Raw HTTPACTION response: "));
      Serial.println(response);
    }

    Serial.println(F("=== sendPayload() END (attempt failed) ==="));

    if (attempt < MAX_SEND_ATTEMPTS) {
      Serial.printf("Retrying in 5 seconds (attempt %d/%d)...\n", attempt + 1, MAX_SEND_ATTEMPTS);
      delay(5000);
    }
  }

  Serial.println(F("All send attempts exhausted – giving up for this cycle"));
  return false;
}

// =============================================================================
// MODEM HELPERS  (v2.5 field-proven)
// =============================================================================

String sendAT(const String& command, uint32_t timeout) {
  // Drain any leftover data
  while (sim800.available()) sim800.read();

  Serial.print(F(">> AT: "));
  Serial.println(command);

  sim800.println(command);
  String response = "";
  unsigned long start = millis();

  while (millis() - start < timeout) {
    while (sim800.available()) {
      char c = (char)sim800.read();
      response += c;
    }

    // Early exit for short commands once we have a definitive answer
    if (timeout <= 8000) {
      if (response.indexOf("OK") >= 0 ||
          response.indexOf("ERROR") >= 0 ||
          response.indexOf("+CME ERROR") >= 0 ||
          response.indexOf("+CMS ERROR") >= 0 ||
          response.indexOf("DOWNLOAD") >= 0) {
        delay(40);   // drain trailing characters
        while (sim800.available()) response += (char)sim800.read();
        break;
      }
    }
  }

  Serial.print(F("<< Response: "));
  if (response.length() == 0) {
    Serial.println(F("(empty – no reply from modem within timeout)"));
  } else {
    response.trim();
    Serial.println(response);
  }

  return response;
}

bool checkSIM800()  { return sendAT("AT", 2000).indexOf("OK") >= 0; }
bool checkSIMCard() { return sendAT("AT+CPIN?", 3000).indexOf("READY") >= 0; }

bool checkNetwork() {
  String r = sendAT("AT+CREG?", 3000);
  return (r.indexOf(",1") >= 0 || r.indexOf(",5") >= 0);
}

int getSignalQuality() {
  String r = sendAT("AT+CSQ", 3000);
  int pos = r.indexOf("+CSQ:");
  if (pos < 0) return 0;
  return r.substring(pos + 6).toInt();
}

String getNetworkTime() {
  String r = sendAT("AT+CCLK?", 3000);
  int start = r.indexOf("\"");
  int end   = r.indexOf("\"", start + 1);
  if (start >= 0 && end > start) {
    return r.substring(start + 1, end);
  }
  return String(millis());
}

bool sendSMS(const String& number, const String& message) {
  sendAT("AT+CMGF=1", 2000);
  sim800.print("AT+CMGS=\"");
  sim800.print(number);
  sim800.println("\"");
  delay(1500);
  sim800.print(message);
  delay(300);
  sim800.write(26);   // Ctrl+Z

  String response = "";
  unsigned long start = millis();
  while (millis() - start < 15000) {
    while (sim800.available()) response += (char)sim800.read();
    if (response.indexOf("OK") >= 0 || response.indexOf("ERROR") >= 0) break;
  }
  return response.indexOf("OK") >= 0;
}

bool makeCall(const String& number) {
  sim800.print("ATD");
  sim800.print(number);
  sim800.println(";");
  delay(20000);

  String hangup = sendAT("ATH", 8000);
  Serial.print(F("Hangup response: "));
  Serial.println(hangup);
  delay(3000);
  return hangup.indexOf("OK") >= 0 || hangup.indexOf("NO CARRIER") >= 0;
}

void modemBatteryDiagnostics() {
  String battery = sendAT("AT+CBC", 3000);
  Serial.print(F("Battery status: "));
  Serial.println(battery);
}

void sendAlertSMS(const String& message) {
  bool first = sendSMS(TECHNICIAN_1, message);
  delay(2500);
  bool second = sendSMS(TECHNICIAN_2, message);
  Serial.printf("SMS results: technician 1=%s, technician 2=%s\n",
                first ? "OK" : "FAILED", second ? "OK" : "FAILED");

  if (!modemRecover()) {
    Serial.println(F("WARNING: modem recovery after SMS failed; trying full SIM800 initialization"));
    initializeSIM800();
  }
  if (modemAlive()) modemBatteryDiagnostics();
  else Serial.println(F("CBC skipped: modem is still offline"));
}

void makeAlertCall() {
  bool first = makeCall(TECHNICIAN_1);
  delay(4000);
  bool second = makeCall(TECHNICIAN_2);
  Serial.printf("Call results: technician 1=%s, technician 2=%s\n",
                first ? "HANGUP CONFIRMED" : "HANGUP UNCERTAIN",
                second ? "HANGUP CONFIRMED" : "HANGUP UNCERTAIN");

  if (!modemRecover()) {
    Serial.println(F("WARNING: modem recovery after calls failed; trying full SIM800 initialization"));
    initializeSIM800();
  }
  if (modemAlive()) modemBatteryDiagnostics();
  else Serial.println(F("CBC skipped: modem is still offline"));
}

// -----------------------------------------------------------------------------
// Modem recovery with hardware reset and UART reinitialization fallback.
// GPIO27 must be connected to SIM800L RST; open-drain HIGH releases, LOW asserts reset.
// -----------------------------------------------------------------------------
void resetSIM800() {
  Serial.println(F("Resetting SIM800"));
  digitalWrite(MODEM_RST, LOW);
  delay(1500);
  digitalWrite(MODEM_RST, HIGH);
  delay(10000);
  while (sim800.available()) sim800.read();
  Serial.println(F("SIM800 reset complete"));
}

bool modemAlive() {
  String r = sendAT("AT", 2000);
  return r.indexOf("OK") >= 0;
}

bool modemRecover() {
  Serial.println(F("Modem recovery started"));
  delay(MODEM_RECOVERY_MS);

  for (int i = 0; i < 5; i++) {
    if (modemAlive()) {
      Serial.println(F("Modem recovered"));
      return true;
    }
    delay(2000);
  }

  Serial.println(F("Modem not responding - performing hardware reset"));
  resetSIM800();

  // Reinitialize the UART as well, in case the serial driver got stuck.
  sim800.end();
  delay(1000);
  sim800.begin(9600, SERIAL_8N1, MODEM_RX, MODEM_TX);
  delay(5000);
  while (sim800.available()) sim800.read();

  if (checkSIM800()) {
    sendAT("ATE0", 3000);
    sendAT("AT+CMEE=2", 3000);
    gsmReady = checkSIMCard();
    Serial.println(F("Modem restored after hardware reset"));
    return true;
  }

  gsmReady = false;
  gprsReady = false;
  Serial.println(F("Recovery failed - modem remains unresponsive"));
  return false;
}

// -----------------------------------------------------------------------------
// Robust GPRS bearer management (v2.5 field strategy)
// Strategy:
//   1. Query current bearer status first.
//   2. If already open with a real IP → reuse it (most common case after SMS).
//   3. Only tear down + rebuild when necessary.
// -----------------------------------------------------------------------------
bool connectGPRS() {
  Serial.println(F("----- connectGPRS() -----"));

  // Never issue bearer commands to an unresponsive modem.
  if (!modemAlive()) {
    Serial.println(F("MODEM DEAD - attempting recovery before GPRS"));
    if (!modemRecover()) {
      Serial.println(F("MODEM UNRECOVERABLE - aborting GPRS"));
      gprsReady = false;
      return false;
    }
  }

  // Confirm circuit-switched network registration before packet data setup.
  String creg = sendAT("AT+CREG?", 3000);
  if (creg.indexOf(",1") < 0 && creg.indexOf(",5") < 0) {
    Serial.println(F("Not registered on network - aborting GPRS"));
    gprsReady = false;
    return false;
  }

  int csq = getSignalQuality();
  if (csq <= 5) {
    Serial.printf("Signal too weak or unavailable (CSQ=%d) - aborting GPRS\n", csq);
    gprsReady = false;
    return false;
  }
  if (csq == 99) {
    Serial.println(F("Signal quality unknown (CSQ=99); proceeding based on registration"));
  }

  // ----- Step 1: Is a usable bearer already present? -----
  String status = sendAT("AT+SAPBR=2,1", 6000);
  if (status.indexOf("1,1") >= 0 && status.indexOf("0.0.0.0") < 0) {
    Serial.println(F("GPRS: existing bearer with valid IP – reusing"));
    gprsReady = true;
    // Try to set public DNS (ignore failure – many firmwares reject it)
    sendAT("AT+CDNSCFG=\"8.8.8.8\",\"8.8.4.4\"", 3000);
    return true;
  }

  // ----- Step 2: Clean previous state -----
  sendAT("AT+HTTPTERM", 3000);
  delay(200);
  sendAT("AT+SAPBR=0,1", 5000);   // close if open (ERROR is OK)
  delay(800);

  // ----- Step 3: Ensure packet domain attachment -----
  String att = sendAT("AT+CGATT?", 4000);
  if (att.indexOf(": 1") < 0) {
    Serial.println(F("GPRS not attached – forcing AT+CGATT=1"));
    sendAT("AT+CGATT=1", 12000);
    delay(1500);
  }

  // ----- Step 4: Configure bearer parameters -----
  sendAT("AT+SAPBR=3,1,\"Contype\",\"GPRS\"");
  sendAT("AT+SAPBR=3,1,\"APN\",\"" + String(APN) + "\"");
  sendAT("AT+SAPBR=3,1,\"USER\",\"\"");
  sendAT("AT+SAPBR=3,1,\"PWD\",\"\"");

  // ----- Step 5: Open bearer -----
  String openResp = sendAT("AT+SAPBR=1,1", 20000);
  delay(2500);   // allow network to assign IP

  // ----- Step 6: Verify IP -----
  String r = sendAT("AT+SAPBR=2,1", 6000);
  if (r.indexOf("1,1") >= 0 && r.indexOf("0.0.0.0") < 0) {
    gprsReady = true;
    Serial.println(F("GPRS: CONNECTED (new bearer)"));
    sendAT("AT+CDNSCFG=\"8.8.8.8\",\"8.8.4.4\"", 3000);
    return true;
  }

  // One more recovery attempt: force close + reopen
  Serial.println(F("First open failed – one recovery cycle..."));
  sendAT("AT+SAPBR=0,1", 5000);
  delay(1500);
  sendAT("AT+CGATT=1", 10000);
  delay(1000);
  sendAT("AT+SAPBR=3,1,\"APN\",\"" + String(APN) + "\"");
  sendAT("AT+SAPBR=1,1", 20000);
  delay(3000);

  r = sendAT("AT+SAPBR=2,1", 6000);
  if (r.indexOf("1,1") >= 0 && r.indexOf("0.0.0.0") < 0) {
    gprsReady = true;
    Serial.println(F("GPRS: CONNECTED after recovery"));
    return true;
  }

  gprsReady = false;
  Serial.println(F("GPRS: FAILED TO CONNECT"));
  Serial.println(F("  Check: APN, SIM data bundle, signal, antenna, power supply"));
  return false;
}

void closeGPRS() {
  sendAT("AT+HTTPTERM", 3000);
  sendAT("AT+SAPBR=0,1", 5000);
  gprsReady = false;
}

void checkCommunications() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < 120000) return;
  lastCheck = millis();

  if (!modemAlive()) {
    Serial.println(F("MODEM OFFLINE"));
    if (!modemRecover()) {
      Serial.println(F("Modem recovery failed; communications check stopped"));
      gsmReady = false;
      gprsReady = false;
      return;
    }
  }

  if (!checkNetwork()) {
    Serial.println(F("Network lost - reinitializing SIM800"));
    gsmReady = false;
    gprsReady = false;
    initializeSIM800();
  }
}

void cameraWatchdog() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < 300000) return;
  lastCheck = millis();

  if (!espnowReady) {
    cameraReady = false;
    return;
  }

  rspReady = false;
  if (!sendCamCommand("STATUS")) {
    cameraReady = false;
    saveLog("CAMERA STATUS SEND FAILED");
    return;
  }

  String response;
  if (waitForResponse(response, 2000) && response.indexOf("READY") >= 0) {
    cameraReady = true;
  } else {
    cameraReady = false;
    initializeCamera();
    saveLog("CAMERA RESTART");
  }
}

// =============================================================================
// DATA-SENT LED (pin 14) – from v2.5
// =============================================================================

void blinkDataSentLED() {
  digitalWrite(DATA_SENT_LED, HIGH);
  delay(150);
  digitalWrite(DATA_SENT_LED, LOW);
}

// =============================================================================
// LOGGING & HEALTH
// =============================================================================

void saveLog(const String& message) {
  Serial.print(millis());
  Serial.print(F(" | "));
  Serial.println(message);
}

void checkMemory() {
  static unsigned long last = 0;
  if (millis() - last < 60000) return;
  last = millis();
  uint32_t freeHeap = ESP.getFreeHeap();
  Serial.printf("Free heap: %u bytes\n", freeHeap);
  if (freeHeap < 40000) saveLog("LOW MEMORY WARNING");
}
