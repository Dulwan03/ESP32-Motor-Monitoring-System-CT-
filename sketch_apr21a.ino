#include <WiFi.h>
#include <WebServer.h>

// ======================= WIFI =======================
const char* ssid = "Galaxy M02s96e7";
const char* password = "sony1234";

WebServer server(80);

// ======================= PINS =======================
const int WIFI_LED = 2;

const int ENA_PIN = 25;
const int IN1_PIN = 26;
const int IN2_PIN = 27;

const int ENC_A = 34;
const int ENC_B = 35;

// ======================= PWM =======================
const int PWM_FREQ = 5000;
const int PWM_RESOLUTION = 8;

// ======================= ENCODER =======================
const int PULSES_PER_REV = 330;

// ======================= PID DEFAULTS =======================
float Kp = 0.25;
float Ki = 0.002;
float Kc = 0.001;

float requestedRPM = 15 0.0;
float targetRPM = 150.0;

// ======================= CONTROL SETTINGS =======================
const int MIN_PWM = 35;
const int MAX_PWM = 255;
const float PID_SCALE = 4.0;

const float RPM_FILTER = 0.25;
const float MAX_RPM_JUMP = 800.0;

const unsigned long sampleTimeMs = 100;

const float RPM_RAMP_STEP = 8.0;

const float PWM_RAMP_UP = 12.0;
const float PWM_RAMP_DOWN = 8.0;

const float DEAD_BAND_RPM = 3.0;

// ======================= VARIABLES =======================
volatile long encoderCount = 0;

float rawRPM = 0.0;
float currentRPM = 0.0;

float error = 0.0;
float previousError = 0.0;
float integral = 0.0;
float derivative = 0.0;
float output = 0.0;

float pwmCommand = 0.0;
int pwmOutput = 0;

unsigned long lastControlTime = 0;
unsigned long lastLedTime = 0;
bool ledState = false;

// ======================= CORS =======================
void addCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

// ======================= ENCODER ISR =======================
void IRAM_ATTR updateEncoder() {
  if (digitalRead(ENC_A) == digitalRead(ENC_B)) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

// ======================= MOTOR CONTROL =======================
void setMotor(int pwmValue) {
  pwmValue = constrain(pwmValue, 0, MAX_PWM);

  if (pwmValue > 0) {
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
    ledcWrite(ENA_PIN, pwmValue);
  } else {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    ledcWrite(ENA_PIN, 0);
  }
}

// ======================= WIFI =======================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  Serial.print("Connecting to WiFi");

  while (WiFi.status() != WL_CONNECTED) {
    digitalWrite(WIFI_LED, HIGH);
    delay(150);
    digitalWrite(WIFI_LED, LOW);
    delay(150);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi connected");
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());

  digitalWrite(WIFI_LED, HIGH);
}

// ======================= HTTP HANDLERS =======================
void handleRoot() {
  addCorsHeaders();
  server.send(200, "text/plain", "ESP32 motor controller is running");
}

void handleData() {
  String json = "{";
  json += "\"rpm\":" + String(currentRPM, 2) + ",";
  json += "\"target\":" + String(targetRPM, 2) + ",";
  json += "\"requested\":" + String(requestedRPM, 2) + ",";
  json += "\"pwm\":" + String(pwmOutput) + ",";
  json += "\"error\":" + String(error, 2) + ",";
  json += "\"kp\":" + String(Kp, 3) + ",";
  json += "\"kc\":" + String(Kc, 3) + ",";
  json += "\"ki\":" + String(Ki, 3);
  json += "}";

  addCorsHeaders();
  server.send(200, "application/json", json);
}

void handleOptions() {
  addCorsHeaders();
  server.send(204);
}

float extractJsonValue(String body, String key, float currentValue) {
  String token = "\"" + key + "\":";
  int start = body.indexOf(token);
  if (start < 0) return currentValue;

  start += token.length();
  int end = body.indexOf(",", start);
  if (end < 0) end = body.indexOf("}", start);
  if (end < 0) return currentValue;

  String valueStr = body.substring(start, end);
  valueStr.trim();
  return valueStr.toFloat();
}

void handleSetPID() {
  if (!server.hasArg("plain")) {
    addCorsHeaders();
    server.send(400, "text/plain", "Missing request body");
    return;
  }

  String body = server.arg("plain");

  Kp = extractJsonValue(body, "kp", Kp);
  Kc = extractJsonValue(body, "kc", Kc);
  Ki = extractJsonValue(body, "ki", Ki);
  requestedRPM = extractJsonValue(body, "target", requestedRPM);

  Kp = constrain(Kp, 0.0, 3.0);
  Ki = constrain(Ki, 0.0, 0.08);
  Kc = constrain(Kc, 0.0, 0.03);
  requestedRPM = constrain(requestedRPM, 0.0, 1500.0);

  integral = 0;
  previousError = targetRPM - currentRPM;

  String response = "{";
  response += "\"message\":\"PID updated\",";
  response += "\"kp\":" + String(Kp, 3) + ",";
  response += "\"kc\":" + String(Kc, 3) + ",";
  response += "\"ki\":" + String(Ki, 3) + ",";
  response += "\"target\":" + String(targetRPM, 2) + ",";
  response += "\"requested\":" + String(requestedRPM, 2);
  response += "}";

  addCorsHeaders();
  server.send(200, "application/json", response);
}

void handleNotFound() {
  addCorsHeaders();
  server.send(404, "text/plain", "Not found");
}

// ======================= SETUP =======================
void setup() {
  Serial.begin(115200);

  pinMode(WIFI_LED, OUTPUT);
  digitalWrite(WIFI_LED, LOW);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  ledcAttach(ENA_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcWrite(ENA_PIN, 0);

  attachInterrupt(digitalPinToInterrupt(ENC_A), updateEncoder, CHANGE);

  connectWiFi();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/data", HTTP_OPTIONS, handleOptions);
  server.on("/setPID", HTTP_POST, handleSetPID);
  server.on("/setPID", HTTP_OPTIONS, handleOptions);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("HTTP server started");

  lastControlTime = millis();
}

// ======================= LOOP =======================
void loop() {
  server.handleClient();

  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastLedTime >= 1000) {
      lastLedTime = millis();
      ledState = !ledState;
      digitalWrite(WIFI_LED, ledState);
    }
  } else {
    digitalWrite(WIFI_LED, HIGH);
  }

  unsigned long now = millis();

  if (now - lastControlTime >= sampleTimeMs) {
    noInterrupts();
    long count = encoderCount;
    encoderCount = 0;
    interrupts();

    float dt = (now - lastControlTime) / 1000.0;
    lastControlTime = now;

    rawRPM = (abs(count) * 60.0) / (PULSES_PER_REV * dt);

    if (currentRPM == 0) {
      currentRPM = rawRPM;
    } else if (abs(rawRPM - currentRPM) < MAX_RPM_JUMP) {
      currentRPM = (1.0 - RPM_FILTER) * currentRPM + RPM_FILTER * rawRPM;
    }

    if (targetRPM < requestedRPM) {
      targetRPM += RPM_RAMP_STEP;
      if (targetRPM > requestedRPM) targetRPM = requestedRPM;
    } else if (targetRPM > requestedRPM) {
      targetRPM -= RPM_RAMP_STEP;
      if (targetRPM < requestedRPM) targetRPM = requestedRPM;
    }

    error = targetRPM - currentRPM;

    integral += error * dt;
    integral = constrain(integral, -300, 300);

    derivative = (error - previousError) / dt;

    output = ((Kp * error) + (Ki * integral) + (Kc * derivative)) * PID_SCALE;

    if (targetRPM <= 0) {
      output = 0;
      integral = 0;
    } 
    else if (error > DEAD_BAND_RPM && output < MIN_PWM) {
      output = MIN_PWM;
    } 
    else if (error <= -DEAD_BAND_RPM) {
      output = 0;
    }

    float desiredPWM = constrain(output, 0.0, (float)MAX_PWM);

    if (targetRPM <= 0) {
      desiredPWM = 0;
      integral = 0;
      pwmCommand = 0;
    }

    if (pwmCommand < desiredPWM) {
      pwmCommand += PWM_RAMP_UP;
      if (pwmCommand > desiredPWM) pwmCommand = desiredPWM;
    } else if (pwmCommand > desiredPWM) {
      pwmCommand -= PWM_RAMP_DOWN;
      if (pwmCommand < desiredPWM) pwmCommand = desiredPWM;
    }

    if (targetRPM > 0 && error > DEAD_BAND_RPM && pwmCommand > 1 && pwmCommand < MIN_PWM) {
      pwmOutput = MIN_PWM;
    } else {
      pwmOutput = (int)(pwmCommand + 0.5);
    }

    pwmOutput = constrain(pwmOutput, 0, MAX_PWM);

    setMotor(pwmOutput);

    previousError = error;

    Serial.print("RawRPM=");
    Serial.print(rawRPM);
    Serial.print(" RPM=");
    Serial.print(currentRPM);
    Serial.print(" Target=");
    Serial.print(targetRPM);
    Serial.print(" Requested=");
    Serial.print(requestedRPM);
    Serial.print(" PWM=");
    Serial.println(pwmOutput);
  }
}
