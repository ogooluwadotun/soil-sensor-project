#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>

// === CONFIGURATION ===
uint8_t remoteMAC[] = {0x28, 0x05, 0xA5, 0x2F, 0x4C, 0x34}; // Replace with Remote MAC
const char* HOTSPOT_SSID = "TECNO SPARK 10 5G";                // Same Wi-Fi the Remote connects to

#define RX_PIN 16
#define TX_PIN 17
#define DE_RE_PIN 4
#define SENSOR_BAUD 9600   // Try 4800 if you get 0 bytes

typedef struct __attribute__((packed)) {
  float moisture;
  float temperature;
  uint16_t ec;
  float ph;
  uint16_t nitrogen;
  uint16_t phosphorus;
  uint16_t potassium;
  bool valid;
} SoilPacket;

typedef struct __attribute__((packed)) {
  uint8_t command;
} CommandPacket;

SoilPacket soilData;
volatile bool scanRequested = false;
unsigned long lastAutoPoll = 0;

int32_t getWiFiChannel(const char *ssid) {
  int32_t n = WiFi.scanNetworks();
  for (uint8_t i = 0; i < n; i++) {
    if (!strcmp(ssid, WiFi.SSID(i).c_str())) {
      return WiFi.channel(i);
    }
  }
  return 1; // Fallback to Channel 1 if hotspot isn't found
}

uint16_t calcCRC16(uint8_t *buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (int i = 8; i != 0; i--) {
      if ((crc & 0x0001) != 0) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
#else
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
#endif
  if (len == sizeof(CommandPacket)) {
    CommandPacket cmd;
    memcpy(&cmd, incomingData, sizeof(cmd));
    if (cmd.command == 1) scanRequested = true;
  }
}

bool read7in1Sensor() {
  uint8_t req[8] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00};
  uint16_t crc = calcCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  while (Serial2.available()) Serial2.read();

  digitalWrite(DE_RE_PIN, HIGH);
  delay(2);
  Serial2.write(req, 8);
  Serial2.flush();
  delay(2);
  digitalWrite(DE_RE_PIN, LOW);

  uint8_t resp[19];
  uint8_t idx = 0;
  unsigned long start = millis();

  while (millis() - start < 500 && idx < 19) {
    if (Serial2.available()) resp[idx++] = Serial2.read();
  }

  // Print raw bytes for debugging
  Serial.printf("\n--- Probe Poll (RX %d bytes) ---\n", idx);
  if (idx > 0) {
    Serial.print("HEX: ");
    for (int i = 0; i < idx; i++) Serial.printf("%02X ", resp[i]);
    Serial.println();
  }

  if (idx < 19 || resp[0] != 0x01 || resp[1] != 0x03 || resp[2] != 14) {
    Serial.println("STATUS: Modbus Read Failed (Check A/B wires, 12V power, or Baud 4800/9600)");
    soilData.valid = false;
    return false;
  }

  uint16_t respCRC = resp[17] | (resp[18] << 8);
  if (calcCRC16(resp, 17) != respCRC) {
    Serial.println("STATUS: CRC Mismatch (Noise on RS485 line)");
    soilData.valid = false;
    return false;
  }

  soilData.moisture    = ((resp[3] << 8) | resp[4]) / 10.0;
  int16_t rawTemp      = (int16_t)((resp[5] << 8) | resp[6]);
  soilData.temperature = rawTemp / 10.0;
  soilData.ec          = (resp[7] << 8) | resp[8];
  soilData.ph          = ((resp[9] << 8) | resp[10]) / 10.0;
  soilData.nitrogen    = (resp[11] << 8) | resp[12];
  soilData.phosphorus  = (resp[13] << 8) | resp[14];
  soilData.potassium   = (resp[15] << 8) | resp[16];
  soilData.valid       = true;

  Serial.printf("N: %d mg/kg | P: %d mg/kg | K: %d mg/kg\n", soilData.nitrogen, soilData.phosphorus, soilData.potassium);
  Serial.printf("pH: %.1f | EC: %d uS/cm | Moist: %.1f%% | Temp: %.1f C\n", soilData.ph, soilData.ec, soilData.moisture, soilData.temperature);
  return true;
}

void sendReading() {
  read7in1Sensor();
  esp_err_t result = esp_now_send(remoteMAC, (uint8_t *)&soilData, sizeof(soilData));
  Serial.println(result == ESP_OK ? "ESP-NOW: Sent to Remote" : "ESP-NOW: Send Failed");
}

void setup() {
  Serial.begin(115200);
  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);
  Serial2.begin(SENSOR_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);

  WiFi.mode(WIFI_STA);
  int32_t channel = getWiFiChannel(HOTSPOT_SSID);
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  Serial.printf("Locked ESP-NOW to Wi-Fi Channel %d\n", channel);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Init Failed");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, remoteMAC, 6);
  peerInfo.channel = channel;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);

  sendReading();
}

void loop() {
  if (scanRequested) {
    scanRequested = false;
    Serial.println(">> Instant Scan Triggered by Remote!");
    sendReading();
    lastAutoPoll = millis();
  }

  if (millis() - lastAutoPoll >= 15000) {
    lastAutoPoll = millis();
    sendReading();
  }
}