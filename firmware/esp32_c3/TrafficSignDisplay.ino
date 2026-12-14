#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// ===========================
// Wi-Fi credentials (same as ESP32-CAM)
// ===========================
const char *ssid     = "YOUR_WIFI_SSID";
const char *password = "YOUR_WIFI_PASSWORD";

// ===========================
// ESP32-C3 SuperMini -> KMR1441_SPI V2 pins
// ===========================
#define TFT_SCLK 4
#define TFT_MOSI 6
#define TFT_CS   7
#define TFT_DC   2
#define TFT_RST  3

// ===========================
// ESP32-C3 SuperMini -> L298N Motor Driver pins (ENA/ENB jumpers ON)
// ===========================
#define PIN_IN1 5
#define PIN_IN2 8
#define PIN_IN3 10
#define PIN_IN4 20

void driveMotors(bool a1, bool a2, bool b1, bool b2) {
  digitalWrite(PIN_IN1, a1 ? HIGH : LOW);
  digitalWrite(PIN_IN2, a2 ? HIGH : LOW);
  digitalWrite(PIN_IN3, b1 ? HIGH : LOW);
  digitalWrite(PIN_IN4, b2 ? HIGH : LOW);
}

void motorStop()     { driveMotors(false, false, false, false); }
void motorForward()  { driveMotors(true,  false, true,  false); }
void motorBackward() { driveMotors(false, true,  false, true);  }
void motorLeft()     { driveMotors(false, true,  true,  false); }
void motorRight()    { driveMotors(true,  false, false, true);  }

// Subclass to set exact 128x128 offset for KMR1441_SPI V2 (pins at bottom, RGB colors)
class KMR1441_TFT : public Adafruit_ST7735 {
public:
  using Adafruit_ST7735::Adafruit_ST7735;
  void initKMR1441() {
    initR(INITR_BLACKTAB);
    setColRowStart(2, 1);    // Zero 32px shift when flipped 180 deg
    setRotation(2);          // Flipped 180 deg right-side-up
    uint8_t madctl = ST7735_MADCTL_BGR; // True RED/BLUE (BGR panel, 180 deg)
    sendCommand(ST77XX_MADCTL, &madctl, 1);
    _width  = 128;
    _height = 128;
  }
};

KMR1441_TFT tft = KMR1441_TFT(&SPI, TFT_CS, TFT_DC, TFT_RST);
WebServer server(80);
String currentSign = "";

// ===========================
// Vector Traffic Sign Drawers (128x128)
// ===========================
void fillOctagon(int cx, int cy, int r, uint16_t color) {
  int s = (r * 414) / 1000;
  tft.fillRect(cx - r, cy - s, 2 * r, 2 * s, color);
  tft.fillRect(cx - s, cy - r, 2 * s, 2 * r, color);
  tft.fillTriangle(cx - r, cy - s, cx - s, cy - r, cx - s, cy - s, color);
  tft.fillTriangle(cx + r, cy - s, cx + s, cy - r, cx + s, cy - s, color);
  tft.fillTriangle(cx - r, cy + s, cx - s, cy + r, cx - s, cy + s, color);
  tft.fillTriangle(cx + r, cy + s, cx + s, cy + r, cx + s, cy + s, color);
}

void drawStopSign() {
  tft.fillScreen(ST77XX_BLACK);
  fillOctagon(64, 64, 56, ST77XX_WHITE);
  fillOctagon(64, 64, 51, ST77XX_RED);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setCursor(29, 53);
  tft.print("STOP");
}

void drawSpeedLimit(const char *limit) {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(64, 64, 56, ST77XX_RED);
  tft.fillCircle(64, 64, 43, ST77XX_WHITE);
  tft.setTextColor(ST77XX_BLACK);
  int len = strlen(limit);
  if (len <= 2) {
    tft.setTextSize(4);
    tft.setCursor(41, 50);
  } else {
    tft.setTextSize(3);
    tft.setCursor(37, 53);
  }
  tft.print(limit);
}

void drawNoEntry() {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(64, 64, 56, ST77XX_RED);
  tft.fillRect(24, 54, 80, 20, ST77XX_WHITE);
}

void drawTurnRight() {
  // Real GTSRB "Turn right ahead" L-shaped arrow (stem up, bends right)
  tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(64, 64, 58, ST77XX_WHITE);
  tft.fillCircle(64, 64, 54, ST77XX_BLUE);
  tft.fillRect(42, 46, 14, 52, ST77XX_WHITE);
  tft.fillRect(42, 46, 36, 14, ST77XX_WHITE);
  tft.fillTriangle(76, 32, 76, 74, 102, 53, ST77XX_WHITE);
}

void drawTurnLeft() {
  // Real GTSRB "Turn left ahead" L-shaped arrow (stem up, bends left)
  tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(64, 64, 58, ST77XX_WHITE);
  tft.fillCircle(64, 64, 54, ST77XX_BLUE);
  tft.fillRect(72, 46, 14, 52, ST77XX_WHITE);
  tft.fillRect(50, 46, 36, 14, ST77XX_WHITE);
  tft.fillTriangle(52, 32, 52, 74, 26, 53, ST77XX_WHITE);
}

void drawGoStraight() {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillCircle(64, 64, 56, ST77XX_BLUE);
  tft.fillRect(56, 54, 16, 48, ST77XX_WHITE);
  tft.fillTriangle(36, 56, 92, 56, 64, 24, ST77XX_WHITE);
}

void drawWarning() {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillTriangle(64, 12, 10, 112, 118, 112, ST77XX_RED);
  tft.fillTriangle(64, 28, 24, 102, 104, 102, ST77XX_YELLOW);
  tft.fillRect(60, 48, 8, 30, ST77XX_BLACK);
  tft.fillCircle(64, 90, 5, ST77XX_BLACK);
}

void drawYield() {
  tft.fillScreen(ST77XX_BLACK);
  tft.fillTriangle(10, 16, 118, 16, 64, 116, ST77XX_RED);
  tft.fillTriangle(26, 26, 102, 26, 64, 98, ST77XX_WHITE);
}

void drawIdleScreen() {
  tft.fillScreen(ST77XX_BLACK);
  tft.drawRect(0, 0, 128, 128, ST77XX_CYAN);
  tft.setTextColor(ST77XX_GREEN);
  tft.setTextSize(2);
  tft.setCursor(16, 20);
  tft.println("AI READY");
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.setCursor(12, 54);
  tft.println("Waiting for sign...");
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(12, 82);
  tft.print("IP: ");
  tft.println(WiFi.localIP().toString());
}

void showSign(String name) {
  name.toLowerCase();
  name.trim();
  if (name == currentSign) return; // avoid flicker on repeated requests
  currentSign = name;

  // DISPLAY ONLY: acts as digital traffic-sign simulator in front of the ESP32-CAM
  if (name == "stop") {
    drawStopSign();
  } else if (name.startsWith("speed")) {
    String num = name.substring(5);
    if (num.length() == 0) num = "50";
    drawSpeedLimit(num.c_str());
  } else if (name == "no_entry") {
    drawNoEntry();
  } else if (name == "right") {
    drawTurnRight();
  } else if (name == "left") {
    drawTurnLeft();
  } else if (name == "straight") {
    drawGoStraight();
  } else if (name == "warning") {
    drawWarning();
  } else if (name == "yield") {
    drawYield();
  } else {
    drawIdleScreen();
  }
}

void handleMotor() {
  if (!server.hasArg("move")) {
    server.send(400, "text/plain", "Missing ?move= parameter");
    return;
  }
  String mv = server.arg("move");
  mv.toLowerCase();
  mv.trim();

  if (mv == "forward") {
    motorForward();
  } else if (mv == "left") {
    motorLeft();
  } else if (mv == "right") {
    motorRight();
  } else if (mv == "backward") {
    motorBackward();
  } else {
    motorStop();
    mv = "stop";
  }
  Serial.println("ROS 2 Motor Command: " + mv);
  server.send(200, "text/plain", "MOTOR:" + mv);
}

// ===========================
// HTTP Endpoints
// ===========================
void handleRoot() {
  String html = "<html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<style>body{font-family:sans-serif;background:#111;color:#eee;text-align:center;padding:16px}"
                "a{display:inline-block;margin:6px;padding:12px 18px;background:#2563eb;color:#fff;"
                "text-decoration:none;border-radius:8px;font-weight:bold}</style></head><body>"
                "<h2>ESP32-C3 Traffic Sign Display</h2>"
                "<a href='/sign?name=stop'>STOP</a>"
                "<a href='/sign?name=speed50'>SPEED 50</a>"
                "<a href='/sign?name=speed80'>SPEED 80</a>"
                "<a href='/sign?name=no_entry'>NO ENTRY</a>"
                "<a href='/sign?name=left'>LEFT</a>"
                "<a href='/sign?name=right'>RIGHT</a>"
                "<a href='/sign?name=straight'>STRAIGHT</a>"
                "<a href='/sign?name=warning'>WARNING</a>"
                "<a href='/sign?name=yield'>YIELD</a>"
                "<a href='/sign?name=clear'>CLEAR</a>"
                "</body></html>";
  server.send(200, "text/html", html);
}

void handleSign() {
  if (!server.hasArg("name")) {
    server.send(400, "text/plain", "Missing ?name= parameter");
    return;
  }
  String name = server.arg("name");
  showSign(name);
  Serial.println("Displayed sign: " + name);
  server.send(200, "text/plain", "OK:" + name);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // Initialize L298N motor pins (motors OFF at boot)
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  motorStop();

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.initKMR1441();

  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.setCursor(10, 50);
  tft.println("Connecting WiFi...");
  tft.setCursor(10, 68);
  tft.println(ssid);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.disconnect(true);
  delay(200);

  // Try 8.5 dBm first (best for C3 SuperMini antenna), then step up if needed
  wifi_power_t powers[] = { WIFI_POWER_8_5dBm, WIFI_POWER_11dBm, WIFI_POWER_15dBm };
  int pIdx = 0;
  WiFi.setTxPower(powers[pIdx]);
  WiFi.begin(ssid, password);

  int dots = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
    dots++;
    if (dots % 20 == 0) {
      pIdx = (pIdx + 1) % 3;
      Serial.printf("\nRetrying WiFi (status=%d, txPower idx=%d)...\n", WiFi.status(), pIdx);
      WiFi.disconnect();
      delay(200);
      WiFi.setTxPower(powers[pIdx]);
      WiFi.begin(ssid, password);
    }
  }

  Serial.println("\nWiFi connected!");
  Serial.print("Display Server IP: http://");
  Serial.println(WiFi.localIP());

  server.on("/", handleRoot);
  server.on("/sign", handleSign);
  server.on("/motor", handleMotor);
  server.begin();

  drawIdleScreen();
}

void loop() {
  server.handleClient();
}
