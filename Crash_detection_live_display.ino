
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =====================================================
// BRIDGEGUARD - STAGE 1
// Wi-Fi + OLED + Ultrasonic + Buzzer + 4WD Motors
// =====================================================



// ---------------- WIFI ----------------
const char* WIFI_SSID = "ESP32_CAR";
const char* WIFI_PASSWORD = "12345678";

WebServer server(80);


// ---------------- OLED ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(
  SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET
);

// ---------------- EXISTING SENSOR PINS ----------------
#define TRIG_PIN 18
#define ECHO_PIN 19
#define BUZZER_PIN 16

// ---------------- L298N MOTOR PINS ----------------
#define ENA 27
#define ENB 23

#define IN1 26
#define IN2 25
#define IN3 33
#define IN4 32

// ---------------- DISTANCE SETTINGS ----------------
const float FRONT_WARNING_DISTANCE = 25.0;
const float FRONT_CRITICAL_DISTANCE = 10.0;

const float FRONT_MOTOR_STOP_DISTANCE = 6.0;
const float FRONT_MOTOR_CLEAR_DISTANCE = 10.0;

const unsigned long SENSOR_INTERVAL_MS = 200;
const unsigned long COMMAND_TIMEOUT_MS = 900;

const uint8_t CLEAR_READINGS_REQUIRED = 3;
const uint8_t NO_ECHO_CLEAR_REQUIRED = 5;

// ---------------- SENSOR STATE ----------------
float latestDistance = -1.0;
unsigned long lastSensorUpdate = 0;

// ---------------- BUZZER STATE ----------------
bool buzzerState = false;
unsigned long lastBuzzerToggle = 0;

// ---------------- SAFETY LOCK ----------------
bool frontObstacleLatched = false;

uint8_t frontClearReadings = 0;
uint8_t frontNoEchoReadings = 0;

// ---------------- MOTOR STATE ----------------
enum Motion {
  MOVE_STOPPED,
  MOVE_FORWARD,
  MOVE_BACKWARD,
  MOVE_LEFT,
  MOVE_RIGHT
};

Motion currentMotion = MOVE_STOPPED;

unsigned long lastCommandTime = 0;

// =====================================================
// MOTOR CONTROL - CORRECTED DIRECTIONS
// =====================================================

void stopMotors() {
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  currentMotion = MOVE_STOPPED;
  lastCommandTime = 0;
}

// Corrected forward: both sides physically forward
void forward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
}

// Corrected backward: both sides physically backward
void backward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
}

// Corrected left: left side backward, right side forward
void left() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
}

// Corrected right: left side forward, right side backward
void right() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
}

void applyMotion(Motion requested) {
  switch (requested) {
    case MOVE_FORWARD:
      forward();
      break;

    case MOVE_BACKWARD:
      backward();
      break;

    case MOVE_LEFT:
      left();
      break;

    case MOVE_RIGHT:
      right();
      break;

    default:
      stopMotors();
      return;
  }

  currentMotion = requested;
  lastCommandTime = millis();
}

// =====================================================
// EXISTING ULTRASONIC MEASUREMENT
// =====================================================

float readFrontDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (duration == 0) {
    return -1.0;
  }

  return duration * 0.0343 / 2.0;
}

// =====================================================
// FRONT OBSTACLE SAFETY LOCK
// =====================================================

void updateFrontSafety(float distance) {

  if (distance < 0) {
    frontClearReadings = 0;

    if (frontObstacleLatched) {
      frontNoEchoReadings++;

      if (frontNoEchoReadings >= NO_ECHO_CLEAR_REQUIRED) {
        frontObstacleLatched = false;
        frontNoEchoReadings = 0;

        Serial.println("FRONT PATH CLEAR - UNLOCKED");
      }
    }

    return;
  }

  frontNoEchoReadings = 0;

  if (distance <= FRONT_MOTOR_STOP_DISTANCE) {

    frontClearReadings = 0;

    if (!frontObstacleLatched) {
      frontObstacleLatched = true;

      Serial.println("CRITICAL FRONT OBSTACLE");
      Serial.println("FORWARD MOVEMENT LOCKED");
    }

    if (currentMotion == MOVE_FORWARD) {
      stopMotors();
      Serial.println("MOTORS STOPPED");
    }
  }

  else if (distance >= FRONT_MOTOR_CLEAR_DISTANCE) {

    if (frontObstacleLatched) {
      frontClearReadings++;

      if (frontClearReadings >= CLEAR_READINGS_REQUIRED) {
        frontObstacleLatched = false;
        frontClearReadings = 0;

        Serial.println("FRONT PATH CLEAR - FORWARD UNLOCKED");
      }
    }
  }

  else {
    frontClearReadings = 0;
  }
}

// =====================================================
// EXISTING BUZZER LOGIC
// =====================================================

void updateBuzzer(float distance) {

  if (distance > FRONT_WARNING_DISTANCE) {
    buzzerState = false;
    digitalWrite(BUZZER_PIN, LOW);

    lastBuzzerToggle = millis();
    return;
  }

  if (distance <= FRONT_CRITICAL_DISTANCE) {
    buzzerState = true;
    digitalWrite(BUZZER_PIN, HIGH);
    return;
  }

  unsigned long interval;

  if (distance > 20) {
    interval = 500;
  }
  else if (distance > 15) {
    interval = 300;
  }
  else {
    interval = 150;
  }

  if (millis() - lastBuzzerToggle >= interval) {
    buzzerState = !buzzerState;

    digitalWrite(
      BUZZER_PIN,
      buzzerState ? HIGH : LOW
    );

    lastBuzzerToggle = millis();
  }
}

// =====================================================
// OLED DISPLAY AND SENSOR UPDATE
// =====================================================

void processSensorReading(float distance) {

  latestDistance = distance;

  updateFrontSafety(distance);

  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);

  display.println("BridgeGuard");

  if (distance < 0) {

    display.println("No reading");
    Serial.println("No reading");

    buzzerState = false;
    digitalWrite(BUZZER_PIN, LOW);

    lastBuzzerToggle = millis();
  }

  else {

    display.setTextSize(2);
    display.setCursor(0, 20);

    display.print(distance, 1);
    display.println(" cm");

    display.setTextSize(1);
    display.setCursor(0, 50);

    if (distance <= FRONT_WARNING_DISTANCE) {
      display.println("OBSTACLE DETECTED");
    }
    else {
      display.println("PATH CLEAR");
    }

    Serial.print("Distance: ");
    Serial.print(distance);
    Serial.println(" cm");

    updateBuzzer(distance);
  }

  display.display();
}

void takeSensorReading() {
  float distance = readFrontDistanceCm();

  processSensorReading(distance);

  lastSensorUpdate = millis();
}

// =====================================================
// MOVEMENT REQUESTS AND SAFETY CHECK
// =====================================================

bool requestMotion(Motion requested) {

  if (requested == MOVE_FORWARD) {

    // Fresh sensor reading before every forward request
    takeSensorReading();

    if (frontObstacleLatched) {
      stopMotors();

      Serial.println("FORWARD REJECTED: FRONT LOCK ACTIVE");

      return false;
    }
  }

  applyMotion(requested);

  return true;
}

// =====================================================
// WIFI CONTROL WEBSITE
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">

<title>BridgeGuard RC Car</title>

<style>
* {
  box-sizing: border-box;
}

body {
  margin: 0;
  padding: 25px 12px;
  background: #101827;
  color: white;
  font-family: Arial, sans-serif;
  text-align: center;
  touch-action: manipulation;
}

h2 {
  margin-bottom: 8px;
}

.status {
  margin: 20px auto;
  padding: 12px;
  max-width: 330px;
  background: #1b2a40;
  border-radius: 12px;
  color: #8df0bd;
  font-weight: bold;
}

.controls {
  display: grid;
  grid-template-columns: repeat(3, 95px);
  gap: 12px;
  justify-content: center;
  margin-top: 30px;
}

button {
  height: 75px;
  border: none;
  border-radius: 14px;
  background: #1876d2;
  color: white;
  font-size: 17px;
  font-weight: bold;
  touch-action: none;
  user-select: none;
  -webkit-user-select: none;
}

button:active {
  background: #07539a;
}

.stop {
  background: #d93636;
}

.empty {
  visibility: hidden;
}

.info {
  margin: 25px auto;
  max-width: 330px;
  color: #abb8c9;
  font-size: 13px;
  line-height: 1.6;
}
</style>
</head>

<body>

<h2>BRIDGEGUARD RC CAR</h2>

<div id="status" class="status">
Connecting...
</div>

<div class="controls">

<div class="empty"></div>
<button data-dir="F">FORWARD</button>
<div class="empty"></div>

<button data-dir="L">LEFT</button>
<button class="stop" id="stop">STOP</button>
<button data-dir="R">RIGHT</button>

<div class="empty"></div>
<button data-dir="B">BACKWARD</button>
<div class="empty"></div>

</div>

<div class="info">
Press and hold a direction to move.<br>
Release your finger to stop.<br><br>
Front obstacle protection locks forward
movement at 6 cm or less.
</div>

<script>

let activeDirection = null;
let heartbeatTimer = null;

const statusBox = document.getElementById("status");

function sendCommand(direction) {

  fetch("/move?d=" + direction, {
    cache: "no-store"
  })
  .then(response => response.text())
  .then(text => {
    statusBox.textContent = text;
  })
  .catch(() => {
    statusBox.textContent = "Connection lost";
  });
}

function startMove(direction) {

  if (activeDirection === direction) return;

  stopMove(false);

  activeDirection = direction;

  sendCommand(direction);

  heartbeatTimer = setInterval(() => {
    if (activeDirection === direction) {
      sendCommand(direction);
    }
  }, 250);
}

function stopMove(sendStop = true) {

  activeDirection = null;

  clearInterval(heartbeatTimer);
  heartbeatTimer = null;

  if (sendStop) {
    fetch("/stop", { cache: "no-store" })
      .catch(() => {});
  }
}

document.querySelectorAll("button[data-dir]").forEach(button => {

  const direction = button.dataset.dir;

  button.addEventListener("pointerdown", event => {
    event.preventDefault();

    button.setPointerCapture(event.pointerId);

    startMove(direction);
  });

  button.addEventListener("pointerup", () => {
    stopMove();
  });

  button.addEventListener("pointercancel", () => {
    stopMove();
  });

  button.addEventListener("lostpointercapture", () => {
    stopMove();
  });
});

document.getElementById("stop").addEventListener("click", () => {
  stopMove();
});

window.addEventListener("blur", () => {
  stopMove();
});

document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopMove();
});

setInterval(() => {

  fetch("/status", { cache: "no-store" })
    .then(response => response.text())
    .then(text => {
      statusBox.textContent = text;
    })
    .catch(() => {
      statusBox.textContent = "Connection lost";
    });

}, 1000);

</script>

</body>
</html>
)rawliteral";

// =====================================================
// WEB SERVER HANDLERS
// =====================================================

void handleRoot() {
  server.send_P(200, "text/html", webpage);
}

void handleMove() {

  if (!server.hasArg("d")) {
    server.send(400, "text/plain", "Missing direction");
    return;
  }

  String direction = server.arg("d");
  direction.toUpperCase();

  bool accepted = false;

  if (direction == "F") {
    accepted = requestMotion(MOVE_FORWARD);
  }
  else if (direction == "B") {
    accepted = requestMotion(MOVE_BACKWARD);
  }
  else if (direction == "L") {
    accepted = requestMotion(MOVE_LEFT);
  }
  else if (direction == "R") {
    accepted = requestMotion(MOVE_RIGHT);
  }
  else {
    server.send(400, "text/plain", "Invalid direction");
    return;
  }

  if (!accepted) {
    server.send(
      200,
      "text/plain",
      "BLOCKED: FRONT OBSTACLE - FORWARD LOCKED"
    );
    return;
  }

  if (direction == "F") {
    server.send(200, "text/plain", "FORWARD");
  }
  else if (direction == "B") {
    server.send(200, "text/plain", "BACKWARD");
  }
  else if (direction == "L") {
    server.send(200, "text/plain", "LEFT");
  }
  else {
    server.send(200, "text/plain", "RIGHT");
  }
}

void handleStop() {

  stopMotors();

  // STOP does not clear the obstacle safety lock.
  server.send(200, "text/plain", "STOPPED");
}

void handleStatus() {

  String message;

  if (frontObstacleLatched) {
    message = "FRONT OBSTACLE - FORWARD LOCKED";
  }
  else if (latestDistance >= 0) {
    message = "READY - Distance: " +
              String(latestDistance, 1) + " cm";
  }
  else {
    message = "READY - SENSOR NO READING";
  }

  server.send(200, "text/plain", message);
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  // Existing OLED setup
  Wire.begin(21, 22);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {

    Serial.println("OLED not found");

    while (true) {
      delay(1000);
    }
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);

  display.println("BridgeGuard");
  display.println("Starting System...");

  display.display();

  // Wi-Fi access point
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  if (!WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {

    Serial.println("Wi-Fi failed");

    while (true) {
      stopMotors();
      delay(1000);
    }
  }

  Serial.println();
  Serial.println("BRIDGEGUARD READY");
  Serial.print("Wi-Fi Name: ");
  Serial.println(WIFI_SSID);

  Serial.print("Control Page: ");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/move", HTTP_GET, handleMove);
  server.on("/stop", HTTP_GET, handleStop);
  server.on("/status", HTTP_GET, handleStatus);

  server.begin();

  Serial.println("Web server started");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  server.handleClient();

  if (millis() - lastSensorUpdate >= SENSOR_INTERVAL_MS) {
    takeSensorReading();
  }

  // Stop if no movement command arrives
  if (currentMotion != MOVE_STOPPED &&
      millis() - lastCommandTime > COMMAND_TIMEOUT_MS) {

    stopMotors();

    Serial.println("COMMAND TIMEOUT - MOTORS STOPPED");
  }

  delay(2);
}
