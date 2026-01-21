#include <WiFi.h>
#include <WebServer.h>
#include <PID_v1.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// Wi-Fi AP Credentials
const char* ssid = "espwrover";
const char* password = "123456";

// Motor Pins
const int in1 = 26;
const int in2 = 27;
const int in3 = 14;
const int in4 = 12;
const int enA = 25;
const int enB = 23;

// PID Variables
double setpoint = 0.0;
double input, output;
double Kp = 45, Ki = 150, Kd = 1.5;
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// BNO055
Adafruit_BNO055 bno = Adafruit_BNO055(55);

// Web Server
WebServer server(80);

// Movement Timer
unsigned long moveTimer = 0;
bool overrideSetpoint = false;
double tempSetpoint = 0;

// Web Routes
void handleRoot() {
  String html = "<h1>Self-Balancing Robot</h1>";
  html += "<button onclick=\"location.href='/forward'\">Forward</button><br>";
  html += "<button onclick=\"location.href='/backward'\">Backward</button><br>";
  html += "<button onclick=\"location.href='/stop'\">Stop</button>";
  server.send(200, "text/html", html);
}

void handleForward() {
  tempSetpoint = 3.0;               // Lean forward
  overrideSetpoint = true;
  moveTimer = millis();
  server.send(200, "text/plain", "Moving Forward");
}

void handleBackward() {
  tempSetpoint = -3.0;              // Lean backward
  overrideSetpoint = true;
  moveTimer = millis();
  server.send(200, "text/plain", "Moving Backward");
}

void handleStop() {
  overrideSetpoint = false;
  setpoint = 0.0;                   // Return to upright
  server.send(200, "text/plain", "Stopping");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);
  pinMode(enA, OUTPUT); pinMode(enB, OUTPUT);

  if (!bno.begin()) {
    Serial.println("BNO055 not detected");
    while (1);
  }
  bno.setExtCrystalUse(true);

  // PID config
  pid.SetMode(AUTOMATIC);
  pid.SetSampleTime(10);
  pid.SetOutputLimits(-255, 255);

  // Start Wi-Fi AP
  WiFi.softAP(ssid, password);
  Serial.println("Access Point Started");
  Serial.print("ESP32 IP address: ");
  Serial.println(WiFi.softAPIP());

  // Web Server Routes
  server.on("/", handleRoot);
  server.on("/forward", handleForward);
  server.on("/backward", handleBackward);
  server.on("/stop", handleStop);
  server.begin();
}

void moveMotors(int speed) {
  speed = constrain(speed, -255, 255);

  // Motor A
  digitalWrite(in1, speed > 0 ? LOW : HIGH);
  digitalWrite(in2, speed > 0 ? HIGH : LOW);
  analogWrite(enA, abs(speed));

  // Motor B
  digitalWrite(in3, speed > 0 ? LOW : HIGH);
  digitalWrite(in4, speed > 0 ? HIGH : LOW);
  analogWrite(enB, abs(speed));
}

void loop() {
  server.handleClient();

  // Read IMU pitch angle
  sensors_event_t event;
  bno.getEvent(&event, Adafruit_BNO055::VECTOR_EULER);
  input = event.orientation.y;

  // Setpoint override logic
  if (overrideSetpoint) {
    if (millis() - moveTimer < 800) {
      setpoint = tempSetpoint;
    } else {
      setpoint = 0.0;
      overrideSetpoint = false;
    }
  }

  pid.Compute();
  moveMotors(output);

  // Debugging
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    Serial.print("Pitch: "); Serial.print(input, 1);
    Serial.print(" | Setpoint: "); Serial.print(setpoint);
    Serial.print(" | Output: "); Serial.println(output);
    lastPrint = millis();
  }
}
