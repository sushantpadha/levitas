// Based of off WifiClient example from Rpi pico w examples

// L289D takes 12V VCC (+ve) and GND (-ve)
// rpi takes power from 5V VOUT of L289D (+ve) and GND (-ve)

// GPIO connections:
// GPIO 8 (11 from top) - ENA (enables motor A)
// GPIO 9 (12 from top) - ENB (enables motor B)
// GPIO 10-14 - IN1-4

// OUT 1-2 - motors of one side
// OUT 3-4 - motors of another side

#include <WiFi.h>

#ifndef STASSID
#define STASSID "echo"
#define STAPSK "qwertyui"
#endif

const char* ssid = STASSID;
const char* password = STAPSK;
const char* hostname = "LevitasPicoW2";
const short port = 4242;
const char* localIp;
const short dataReadingTimeout = 50;
const short dataPollingTimeout = 10;

typedef enum {
  ENA = 8,
  ENB = 9,
  IN1 = 10,
  IN2 = 11,
  IN3 = 12,
  IN4 = 13
} PINS;

typedef struct {
  int x;
} Instr;

Instr processResponse(String response) {
  Serial.println(response);
  Instr instr = {0};
  return instr;
}

int sendInstructions(Instr instr) {
  return 0;
}

WiFiServer server(port);
WiFiClient client;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  // setup wifi
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(hostname);
  Serial.printf("Connecting to WiFi: ssid=%s, password=%s\n", ssid, password);
  // start wifi connection
  WiFi.begin(ssid, password);
  // wait for establishing connection
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  // print interface IP address
  Serial.printf("Connected!\n");
  localIp = WiFi.localIP().toString().c_str();
  Serial.printf("Exposed @ %s:%d\n", localIp, port);

  // open server
  server.begin();
}

void loop() {
  // static int i; // loop counter

  // open tcp connection to smartphone
  client = server.accept();
  if (!client) { return; }

  // read bytes till non-zero bytes are received
  while (!client.available()) {
    delay(dataPollingTimeout);
  }

  // ***************************************************************************
  // Client is the smartphone that provides response as JSON msg (like a server)
  // rpi Pico is the server that reads the response (like a client)
  // but due to library conventions we are using the opposite terminology
  // ***************************************************************************

  // read client response
  String response = client.readStringUntil('\n');

  // process response
  Instr instr = processResponse(response);

  // send instructions to motor
  int status = sendInstructions(instr);

  // delay
  delay(dataReadingTimeout);
}
