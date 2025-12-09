/*
  ESP32-S3 WROOM - Data Hub / Wi-Fi Bridge
  - Receives commands from Flask PC via HTTP.
  - Forwards commands to Uno via Serial.
  - Receives sensor data (D:|A:) from Uno via Serial.
  - Adds internal sensor data (T:|W:) and sends ALL data to Flask via HTTP.
*/
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>

// --- Communication Pins ---
#define UNO_RX_PIN 16
#define UNO_TX_PIN 17
HardwareSerial UnoSerial(2);

// --- Flask Server Connection ---
const char* FLASK_SERVER_IP = "192.168.95.97";
const int FLASK_SERVER_PORT = 5000;

// --- Wi-Fi Config ---
const char* ssid = "PLDTHOMEDSLY7YD0";
const char* password = "PLDTWIFITRKAP";

// --- WebServer for Receiving Commands from Flask ---
WebServer server(80);

// --- Data Buffers ---
String robotStatus = "D:0|A:Init";
String internalStatus = "T:0.0C|W:-0dBm";

// --- STATE MANAGEMENT FOR RETRY (NEW) ---
bool stopEndPending = false;
int stationToExit = 0;

// --- Internal Sensor Reading ---
void getInternalSensors() {
  long rssi = WiFi.RSSI();
    float temp_c = temperatureRead();
  internalStatus = "W:" + String(rssi) + "dBm" + "|T:" + String(temp_c, 1) + "C";
}

// --- Data Communication to Flask ---
// Renamed the original function to handle regular status updates
void sendRegularStatusToFlask() {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;

      String combinedData = robotStatus + "|" + internalStatus;

    String serverPath = "http://" + String(FLASK_SERVER_IP) + ":" + String(FLASK_SERVER_PORT) + "/update?data=" + combinedData;

    http.begin(serverPath);
    http.GET();
    http.end();
  }
}

int sendStopEndSignal() {
  if (!stopEndPending || WiFi.status() != WL_CONNECTED) {
    return 0;  // Not needed or not connected
  }

  HTTPClient http;
  String stopEndData = "STOP_END:" + String(stationToExit);
  String serverPath = "http://" + String(FLASK_SERVER_IP) + ":" + String(FLASK_SERVER_PORT) + "/update?data=" + stopEndData;

  http.begin(serverPath);
  int httpCode = http.GET();
  http.end();

  if (httpCode > 0 && httpCode == HTTP_CODE_OK) {  // HTTP_CODE_OK is 200
    Serial.print("STOP_END signal SUCCESS for station: ");
    Serial.println(stationToExit);
    stopEndPending = false;}  // SUCCESS! Stop retrying.
    else {
      Serial.print("STOP_END signal FAILED (HTTP Code: ");
      Serial.print(httpCode);
      Serial.println("). Retrying...");
    }
    return httpCode;
  }


  // --- WebServer Command Handler ---
  void handleCommand() {
    String command = server.arg("c");
    if (command.length() > 0) {
        UnoSerial.print("CMD:" + command + "\n");
      server.send(200, "text/plain", "Command received: " + command);
    } else {
      server.send(400, "text/plain", "No command provided.");
    }
  }

  void setup() {
    Serial.begin(115200);
    UnoSerial.begin(9600, SERIAL_8N1, UNO_RX_PIN, UNO_TX_PIN);

      WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      Serial.print(".");
    }
    Serial.println("\nWiFi connected. IP: ");
    Serial.println(WiFi.localIP());
    server.on("/command", HTTP_GET, handleCommand);
    server.begin();
  }

  void loop() {
      server.handleClient();

      if (UnoSerial.available()) {
      String incoming = UnoSerial.readStringUntil('\n');
      incoming.trim();
      Serial.print("Uno RX: ");
      Serial.println(incoming);

        if (incoming.startsWith("STOP_END:")) {
          stopEndPending = true;
          stationToExit = incoming.substring(9).toInt();
      }
        else {
        robotStatus = incoming;
      }
    }

      sendStopEndSignal();
      getInternalSensors();
      sendRegularStatusToFlask();

    delay(100);
  }