// ===== Smart-turning ESP32 robot with updated Blynk/DHT setup =====
// Combines obstacle avoidance + DHT + MQ135 + HC-SR04 + Servo + L298N
// WiFi/Blynk/DHT setup from Tech Trends Shameer example

#include <Arduino.h>

#define BLYNK_TEMPLATE_ID "TMPL32dtg199s"
#define BLYNK_TEMPLATE_NAME "Check1"
#define BLYNK_AUTH_TOKEN "niF1BQXHH98aUfeuzx3-l1jQUGRxvhOG"

#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <DHT.h>
#include <ESP32Servo.h>

// ----- WiFi / Blynk -----
char auth[] = BLYNK_AUTH_TOKEN;
char ssid[] = "Galaxy F41B711";   // Your WiFi name
char pass[] = "fccj7683";         // Your WiFi password

// ----- Pins -----
#define DHTPIN      27      
#define DHTTYPE     DHT11
#define MQ135_PIN   34      // ADC1 pin for analog reading

#define TRIG_PIN    23      // Changed from 12 -> safer
#define ECHO_PIN    14
#define SERVO_PIN   13

// Motors (L298N style)
#define ENA 25              // Changed from 5 -> PWM pin
#define IN1 18
#define IN2 19
#define ENB 26              // Changed from 16 -> PWM pin
#define IN3 17
#define IN4 21

// ----- PWM Channels (ESP32) -----
#define PWM_FREQ 1000
#define PWM_RES 8   // 0-255
#define ENA_CHANNEL 0
#define ENB_CHANNEL 1

// ----- Objects -----
DHT dht(DHTPIN, DHTTYPE);
Servo myservo;
BlynkTimer timer;

// ----- Globals -----
unsigned long duration_us;
int distance_cm;
int leftDistance_cm = 999;
int rightDistance_cm = 999;
uint8_t motorSpeed = 200;

// Maximum reliable distance for the HC-SR04 sensor
const int MAX_DISTANCE_CM = 400;
const unsigned long PULSE_TIMEOUT_US = 30000UL;

// ----- State machine -----
enum ObstacleState {
  MOVE_FORWARD,
  STOP_AND_SCAN_LEFT,
  WAIT_SCAN_LEFT,
  SCAN_RIGHT,
  WAIT_SCAN_RIGHT,
  CENTER_SERVO,
  WAIT_CENTER,
  DECIDE_AND_MANEUVER,
  MOVE_BACKWARD,
  WAIT_BACKWARD,
  TURN,
  WAIT_TURN,
  RESUME_FORWARD
};

ObstacleState currentState = MOVE_FORWARD;
unsigned long stateStart = 0;

// durations (ms)
const unsigned long servoDelayMs = 800UL;  // Increased delay for servo movement
const unsigned long backDelayMs  = 450UL;
const unsigned long turnDelayMs  = 450UL;

enum TurnDir { TURN_LEFT_DIR, TURN_RIGHT_DIR, TURN_UNKNOWN };
TurnDir chosenTurn = TURN_UNKNOWN;

// ------------------------------------------------------------------
// Send sensor readings to Blynk
void sendSensorData() {
  // Read DHT sensor with error handling
  float temp = dht.readTemperature();
  float hum  = dht.readHumidity();
  
  // Read MQ135 sensor (analog value 0-4095 on ESP32)
  int mqRaw = analogRead(MQ135_PIN);
  
  // Check for DHT sensor errors
  if (isnan(temp) || isnan(hum)) {
    Serial.println("Failed to read from DHT sensor!");
    Serial.println("Check DHT connections: VCC->3.3V, GND->GND, Data->Pin 27");
    // Send error values to Blynk
    Blynk.virtualWrite(V0, -999);  // Error indicator
    Blynk.virtualWrite(V1, -999);  // Error indicator
  } else {
    Blynk.virtualWrite(V0, temp);
    Blynk.virtualWrite(V1, hum);
    Serial.print("Temp: "); Serial.print(temp);
    Serial.print(" °C   Hum: "); Serial.print(hum); Serial.print(" %   ");
  }
  
  // Send MQ135 data
  Blynk.virtualWrite(V2, mqRaw);
  Serial.print("MQ135: "); Serial.print(mqRaw);
  
  // Send distance data
  Blynk.virtualWrite(V3, distance_cm);
  Serial.print("   Distance: "); Serial.print(distance_cm); Serial.println(" cm");
}

// ------------------------------------------------------------------
// Fixed HC-SR04 distance measurement with better error handling
void measureDistance() {
  // Ensure trigger pin is low
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(5);  // Settling time
  
  // Send 10μs pulse
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  
  // Measure echo pulse duration
  duration_us = pulseIn(ECHO_PIN, HIGH, PULSE_TIMEOUT_US);
  
  if (duration_us == 0) {
    // No echo received - obstacle too far or sensor issue
    distance_cm = MAX_DISTANCE_CM;
  } else {
    // Calculate distance: distance = (duration * speed_of_sound) / 2
    // Speed of sound ≈ 343 m/s = 0.0343 cm/μs
    // distance_cm = (duration_us * 0.0343) / 2 = duration_us / 58.24
    distance_cm = duration_us / 58;  // Simplified calculation
    
    // Clamp to reasonable range
    if (distance_cm > MAX_DISTANCE_CM) {
      distance_cm = MAX_DISTANCE_CM;
    } else if (distance_cm < 2) {  // HC-SR04 minimum range
      distance_cm = 2;
    }
  }
}

// ------------------------------------------------------------------
// Fixed motor control functions with proper PWM channels
void setMotorSpeed(uint8_t speedA, uint8_t speedB) {
  ledcWrite(ENA_CHANNEL, speedA);
  ledcWrite(ENB_CHANNEL, speedB);
}

void moveForward() {
  Serial.println("Moving Forward");
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setMotorSpeed(motorSpeed, motorSpeed);
}

void moveBackward() {
  Serial.println("Moving Backward");
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  setMotorSpeed(motorSpeed, motorSpeed);
}

void turnLeft() {
  Serial.println("Turning Left");
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setMotorSpeed(motorSpeed, motorSpeed);
}

void turnRight() {
  Serial.println("Turning Right");
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  setMotorSpeed(motorSpeed, motorSpeed);
}

void stopMotors() {
  Serial.println("Stopping Motors");
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  setMotorSpeed(0, 0);
}

// ------------------------------------------------------------------
void obstacleAvoidance() {
  measureDistance();
  unsigned long now = millis();

  switch (currentState) {
    case MOVE_FORWARD:
      if (distance_cm > 20 || distance_cm == MAX_DISTANCE_CM) {
        // Only move servo if it's not already centered
        if (myservo.read() != 90) {
          myservo.write(90);
          delay(100); // Small delay for servo positioning
        }
        moveForward();
      } else if (distance_cm <= 20 && distance_cm > 0) {
        Serial.println("Obstacle detected! Starting avoidance sequence.");
        stopMotors();
        currentState = STOP_AND_SCAN_LEFT;
        stateStart = now;
      }
      break;

    case STOP_AND_SCAN_LEFT:
      Serial.println("Scanning left...");
      myservo.write(20);
      currentState = WAIT_SCAN_LEFT;
      stateStart = now;
      break;

    case WAIT_SCAN_LEFT:
      if (now - stateStart >= servoDelayMs) {
        measureDistance();
        leftDistance_cm = distance_cm;
        Serial.print("Left distance: "); Serial.println(leftDistance_cm);
        currentState = SCAN_RIGHT;
        stateStart = now;
      }
      break;

    case SCAN_RIGHT:
      Serial.println("Scanning right...");
      myservo.write(160);
      currentState = WAIT_SCAN_RIGHT;
      stateStart = now;
      break;

    case WAIT_SCAN_RIGHT:
      if (now - stateStart >= servoDelayMs) {
        measureDistance();
        rightDistance_cm = distance_cm;
        Serial.print("Right distance: "); Serial.println(rightDistance_cm);
        currentState = CENTER_SERVO;
        stateStart = now;
      }
      break;

    case CENTER_SERVO:
      Serial.println("Centering servo...");
      myservo.write(90);
      currentState = WAIT_CENTER;
      stateStart = now;
      break;

    case WAIT_CENTER:
      if (now - stateStart >= servoDelayMs) {
        currentState = DECIDE_AND_MANEUVER;
      }
      break;

    case DECIDE_AND_MANEUVER: {
        Serial.print("Decision - Left: "); Serial.print(leftDistance_cm);
        Serial.print(" cm, Right: "); Serial.print(rightDistance_cm); Serial.println(" cm");
        
        // Decision logic with hysteresis to prevent oscillation
        int margin = 15; // Increased margin for better decision making
        if (leftDistance_cm >= MAX_DISTANCE_CM && rightDistance_cm >= MAX_DISTANCE_CM) {
          chosenTurn = TURN_RIGHT_DIR; 
          Serial.println("Both sides open, turning right");
        } else if ((leftDistance_cm - rightDistance_cm) > margin) {
          chosenTurn = TURN_LEFT_DIR;
          Serial.println("Left side more open, turning left");
        } else if ((rightDistance_cm - leftDistance_cm) > margin) {
          chosenTurn = TURN_RIGHT_DIR;
          Serial.println("Right side more open, turning right");
        } else if (leftDistance_cm >= rightDistance_cm) {
          chosenTurn = TURN_LEFT_DIR;
          Serial.println("Similar distances, defaulting to left");
        } else {
          chosenTurn = TURN_RIGHT_DIR;
          Serial.println("Similar distances, defaulting to right");
        }
        
        currentState = MOVE_BACKWARD;
        stateStart = now;
      }
      break;

    case MOVE_BACKWARD:
      moveBackward();
      currentState = WAIT_BACKWARD;
      stateStart = now;
      break;

    case WAIT_BACKWARD:
      if (now - stateStart >= backDelayMs) {
        stopMotors();
        currentState = TURN;
        stateStart = now;
      }
      break;

    case TURN:
      if (chosenTurn == TURN_LEFT_DIR) {
        turnLeft();
      } else {
        turnRight();
      }
      currentState = WAIT_TURN;
      stateStart = now;
      break;

    case WAIT_TURN:
      if (now - stateStart >= turnDelayMs) {
        stopMotors();
        currentState = RESUME_FORWARD;
      }
      break;

    case RESUME_FORWARD:
      Serial.println("Resuming forward movement");
      leftDistance_cm = MAX_DISTANCE_CM;
      rightDistance_cm = MAX_DISTANCE_CM;
      chosenTurn = TURN_UNKNOWN;
      currentState = MOVE_FORWARD;
      break;

    default:
      Serial.println("Unknown state, resetting to MOVE_FORWARD");
      currentState = MOVE_FORWARD;
      break;
  }
}

// ------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);  // Give serial monitor time to connect
  
  Serial.println("Starting ESP32 Robot...");
  
  // Initialize WiFi and Blynk with connection timeout
  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, pass);
  
  int wifi_attempts = 0;
  while (WiFi.status() != WL_CONNECTED && wifi_attempts < 20) {
    delay(500);
    Serial.print(".");
    wifi_attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected!");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    
    // Initialize Blynk
    Blynk.config(auth);
    if (Blynk.connect()) {
      Serial.println("Connected to Blynk!");
    } else {
      Serial.println("Failed to connect to Blynk, continuing without it...");
    }
  } else {
    Serial.println("\nFailed to connect to WiFi, continuing in offline mode...");
  }

  // Initialize sensors
  Serial.println("Initializing DHT sensor...");
  dht.begin();
  delay(2000);  // DHT needs time to initialize
  
  Serial.println("Initializing servo...");
  myservo.attach(SERVO_PIN);
  myservo.write(90);
  delay(1000);  // Give servo time to move to position

  // Set up HC-SR04 pins
  Serial.println("Setting up HC-SR04...");
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Set up motor pins
  Serial.println("Setting up motors...");
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  // Initialize all motor pins to LOW
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  // Setup PWM for motor speed control (ESP32 v3.0+ style)
  ledcAttach(ENA_CHANNEL, PWM_FREQ, PWM_RES);
  ledcAttach(ENB_CHANNEL, PWM_FREQ, PWM_RES);

  ledcAttachPin(ENA, ENA_CHANNEL);
  ledcAttachPin(ENB, ENB_CHANNEL);
  
  // Set initial motor speed to 0
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);

  // Setup MQ135 (analog pin, no special initialization needed)
  Serial.println("MQ135 ready on pin 34");

  // Set up timers only if Blynk is connected
  if (Blynk.connected()) {
    timer.setInterval(3000L, sendSensorData);    // Slower interval for sensor data
  }
  timer.setInterval(100L, obstacleAvoidance);   // Slower for more stable robot movement

  Serial.println("Setup complete! Robot is ready.");
  
  // Test all sensors once
  Serial.println("\n=== Initial Sensor Test ===");
  measureDistance();
  Serial.print("Initial distance: "); Serial.print(distance_cm); Serial.println(" cm");
  
  float testTemp = dht.readTemperature();
  float testHum = dht.readHumidity();
  if (!isnan(testTemp) && !isnan(testHum)) {
    Serial.print("DHT OK - Temp: "); Serial.print(testTemp);
    Serial.print("°C, Humidity: "); Serial.print(testHum); Serial.println("%");
  } else {
    Serial.println("DHT Error - Check wiring!");
  }
  
  int testMQ = analogRead(MQ135_PIN);
  Serial.print("MQ135 Raw Value: "); Serial.println(testMQ);
  Serial.println("===============================\n");
}

// ------------------------------------------------------------------
void loop() {
  // Only run Blynk if connected
  if (WiFi.status() == WL_CONNECTED && Blynk.connected()) {
    Blynk.run();
  }
  timer.run();
}