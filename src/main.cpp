#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>

// === CONFIGURATION ===
uint8_t remoteMAC[] = {0x28, 0x05, 0xA5, 0x2F, 0x4C, 0x34};
const char* HOTSPOT_SSID = "TECNO SPARK 10 5G";

#define RX_PIN    16
#define TX_PIN    17
#define DE_RE_PIN 4
#define LED_CONN  2   // Built-in blue LED on ESP32 DevKit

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
  return 0; // 0 means hotspot not found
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

// Delivery confirmation callback — drives the connection LED
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
#else
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
#endif
  bool ok = (status == ESP_NOW_SEND_SUCCESS);
  digitalWrite(LED_CONN, ok ? HIGH : LOW);
  Serial.println(ok ? "ESP-NOW Delivery: SUCCESS (Remote ACK)" : "ESP-NOW Delivery: FAILED (Check Channel/MAC)");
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
  uint8_t req[8] = {0x02, 0x03, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00};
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
    if (Serial2.available()) {
      uint8_t b = Serial2.read();
      // Skip leading 0x00 phantom byte from DE/RE switching
      if (idx == 0 && b != 0x02) continue;
      resp[idx++] = b;
    }
  }

  if (idx == 19 && resp[0] == 0x02 && resp[1] == 0x03 && resp[2] == 14) {
    uint16_t respCRC = resp[17] | (resp[18] << 8);
    if (calcCRC16(resp, 17) == respCRC) {
      soilData.moisture    = ((resp[3] << 8) | resp[4]) / 10.0;
      soilData.temperature = (int16_t)((resp[5] << 8) | resp[6]) / 10.0;
      soilData.ec          = (resp[7] << 8) | resp[8];
      soilData.ph          = ((resp[9] << 8) | resp[10]) / 10.0;
      soilData.nitrogen    = (resp[11] << 8) | resp[12];
      soilData.phosphorus  = (resp[13] << 8) | resp[14];
      soilData.potassium   = (resp[15] << 8) | resp[16];
      soilData.valid       = true;

      Serial.printf("\n--- Probe Poll OK (9600 baud, ID 2) ---\n");
      Serial.printf("N:%d P:%d K:%d | pH:%.1f EC:%d Moist:%.1f%% Temp:%.1fC\n",
                    soilData.nitrogen, soilData.phosphorus, soilData.potassium,
                    soilData.ph, soilData.ec, soilData.moisture, soilData.temperature);
      return true;
    }
  }

  Serial.println("\n--- Probe Poll Failed ---");
  soilData.valid = false;
  return false;
}

void sendReading() {
  read7in1Sensor();
  esp_now_send(remoteMAC, (uint8_t *)&soilData, sizeof(soilData));
}

void setup() {
  Serial.begin(115200);
  pinMode(DE_RE_PIN, OUTPUT);
  pinMode(LED_CONN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);
  digitalWrite(LED_CONN, LOW);

  Serial2.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.disconnect();

  int32_t channel = getWiFiChannel(HOTSPOT_SSID);
  if (channel == 0) {
    Serial.println("WARNING: Hotspot not found! Falling back to Channel 1.");
    channel = 1;
  }

  // Force the radio onto the exact hotspot channel
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  Serial.printf("Locked ESP-NOW to Wi-Fi Channel %d\n", channel);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Init Failed");
    return;
  }
  esp_now_register_send_cb(OnDataSent);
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