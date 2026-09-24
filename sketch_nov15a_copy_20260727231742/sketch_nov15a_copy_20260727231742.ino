#include <WiFi.h>
#include <WiFiUdp.h>

// ============================================================
//  WIFI CONFIGURATION
// ============================================================
const char* ssid = "DAVISH-LAP";
const char* password = "1234567#";
const unsigned int localPort = 4210;

WiFiUDP udp;
char packetBuffer[255];

// ============================================================
//  MOTOR PINS (L298N)
// ============================================================
#define ENA 14
#define ENB 32
#define IN1 27
#define IN2 26
#define IN3 25
#define IN4 33

// ============================================================
//  ALARM & LED PINS
// ============================================================
#define HEADLIGHT_PIN  4
#define RIGHT_IND_PIN  18
#define LEFT_IND_PIN   19
#define BRAKELIGHT_PIN 23
#define BUZZER_PIN     21

// ============================================================
//  TIMING & STATE VARIABLES
// ============================================================
unsigned long lastCmdTime  = 0;
const int TIMEOUT_MS       = 600;  // Safety stop if no command for 600ms

char currentCmd            = 'P';
unsigned long lastBlinkTime = 0;
bool blinkState            = false;
const int BLINK_INTERVAL   = 300;  // Blink every 300ms

// ============================================================
//  PWM CALIBRATION for 25cm lanes, 1.2m road
//  Car: 20cm L x 15cm W, Wheelbase: 15cm
//  
//  Motor PWM is 0-255. Values tuned for gentle maneuvers
//  on a miniature road. Left/Right slight imbalance 
//  compensates for motor manufacturing differences.
// ============================================================

// Normal forward speeds (left, right)
#define SPEED_NORMAL_L     90
#define SPEED_NORMAL_R     85

// Layer 1: Audio Warning - ~80% of normal
#define SPEED_WARN_L       75
#define SPEED_WARN_R       70

// Layer 2: Hazard Warning - ~65% of normal
#define SPEED_HAZARD_L     60
#define SPEED_HAZARD_R     55

// Layer 3: Lane shift turn - differential steering
// Refined to create a gentler arc: push both wheels, but outer wheel faster
#define SPEED_TURN_FAST    130
#define SPEED_TURN_SLOW    70

// Straighten counter-steer - gentler than the initial turn
#define SPEED_STRAIGHT_FAST  115
#define SPEED_STRAIGHT_SLOW  70

// Coast to parking position - very slow crawl
#define SPEED_COAST_L      55
#define SPEED_COAST_R      50


void setup() {
  Serial.begin(115200);

  // Initialize Motor Pins
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  // Initialize Alarm/LED Pins
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(HEADLIGHT_PIN, OUTPUT);
  pinMode(RIGHT_IND_PIN, OUTPUT);
  pinMode(LEFT_IND_PIN, OUTPUT);
  pinMode(BRAKELIGHT_PIN, OUTPUT);
  resetAlarms();

  // Initialize Wi-Fi
  Serial.print("[SYSTEM] Connecting to Wi-Fi...");
  WiFi.begin(ssid, password);
  
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  
  Serial.println("\n[SYSTEM] Wi-Fi Connected!");
  Serial.print("[SYSTEM] ESP32 IP Address: ");
  Serial.println(WiFi.localIP());
  
  udp.begin(localPort);
  Serial.printf("[SYSTEM] Listening on UDP Port %d\n", localPort);
  Serial.println("[SYSTEM] Car: 20cm x 15cm, Wheelbase: 15cm");
  Serial.println("[SYSTEM] Road: 56cm wide, 120cm long, 25cm lanes");
}


void loop() {
  // ── Check for incoming UDP commands ──
  int packetSize = udp.parsePacket();
  if (packetSize) {
    int len = udp.read(packetBuffer, 255);
    if (len > 0) {
      packetBuffer[len] = 0;
    }
    
    char cmd = packetBuffer[0];
    lastCmdTime = millis();
    
    if (cmd != currentCmd) {
      blinkState = true;
      lastBlinkTime = millis();
      currentCmd = cmd;
      executeCommand(cmd);
      Serial.printf("[CMD] Received: '%c'\n", cmd);
    }
  }

  // ── BLINK LOGIC for indicators and buzzer ──
  // Applies to: W (buzzer pulse), H (hazard), < (left), > (right), S, Z
  if (currentCmd == 'W' || currentCmd == '<' || currentCmd == '>' || 
      currentCmd == 'H' || currentCmd == 'S' || currentCmd == 'Z') {
    
    if (millis() - lastBlinkTime >= BLINK_INTERVAL) {
      blinkState = !blinkState;
      lastBlinkTime = millis();
    }
    
    // Buzzer pulsing: applies to W (warning beep) and during turns
    if (currentCmd == 'W') {
      // Layer 1: Buzzer pulse only (no indicators)
      digitalWrite(BUZZER_PIN, blinkState ? HIGH : LOW);
    }
    else if (currentCmd == 'H') {
      // Layer 2: Hazard = both indicators blink + buzzer
      digitalWrite(LEFT_IND_PIN, blinkState ? HIGH : LOW);
      digitalWrite(RIGHT_IND_PIN, blinkState ? HIGH : LOW);
      digitalWrite(BUZZER_PIN, blinkState ? HIGH : LOW);
    }
    else if (currentCmd == '<' || currentCmd == 'S') {
      // Pulling/straightening LEFT: left indicator blinks + buzzer
      digitalWrite(LEFT_IND_PIN, blinkState ? HIGH : LOW);
      digitalWrite(RIGHT_IND_PIN, LOW);
      digitalWrite(BUZZER_PIN, blinkState ? HIGH : LOW);
    }
    else if (currentCmd == '>' || currentCmd == 'Z') {
      // Pulling/straightening RIGHT: right indicator blinks + buzzer
      digitalWrite(RIGHT_IND_PIN, blinkState ? HIGH : LOW);
      digitalWrite(LEFT_IND_PIN, LOW);
      digitalWrite(BUZZER_PIN, blinkState ? HIGH : LOW);
    }
  }

  // ── Safety Watchdog ──
  if (millis() - lastCmdTime > TIMEOUT_MS) {
    if (currentCmd != 'P') {
      Serial.println("[SAFETY] Command timeout - stopping motors");
      currentCmd = 'P';
      stopMotors();
      resetAlarms();
    }
  }
}


// ============================================================
//  ALARM CONTROL
// ============================================================
void resetAlarms() {
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(HEADLIGHT_PIN, LOW);
  digitalWrite(RIGHT_IND_PIN, LOW);
  digitalWrite(LEFT_IND_PIN, LOW);
  digitalWrite(BRAKELIGHT_PIN, LOW);
}


// ============================================================
//  FSM COMMAND EXECUTION
//  Each command sets up motor speeds and initial LED states.
//  Blinking/pulsing is handled continuously in loop().
// ============================================================
void executeCommand(char cmd) {
  resetAlarms();  // Clear previous state

  switch (cmd) {
    
    // ─── NORMAL RUNNING ───
    case 'R':
      moveForward(SPEED_NORMAL_L, SPEED_NORMAL_R);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      break;
    
    // ─── LAYER 1: AUDIO WARNING ───
    // Buzzer pulses (handled in loop), speed slightly reduced
    case 'W':
      moveForward(SPEED_WARN_L, SPEED_WARN_R);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      // Buzzer pulsing handled by blink logic in loop()
      break;
    
    // ─── LAYER 2: HAZARD WARNING ───
    // Both indicators blink + buzzer (handled in loop), speed further reduced
    case 'H':
      moveForward(SPEED_HAZARD_L, SPEED_HAZARD_R);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      // Hazard blink handled by blink logic in loop()
      break;
    
    // ─── LAYER 3a: PULL LEFT (S-curve part 1) ───
    // Left indicator blinks, differential turn: left wheel slow, right wheel fast
    case '<':
      differentialTurn(SPEED_TURN_SLOW, SPEED_TURN_FAST);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      // Left indicator + buzzer handled in loop()
      break;
    
    // ─── LAYER 3a: PULL RIGHT (S-curve part 1) ───
    case '>':
      differentialTurn(SPEED_TURN_FAST, SPEED_TURN_SLOW);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      // Right indicator + buzzer handled in loop()
      break;
    
    // ─── LAYER 3b: STRAIGHTEN FROM LEFT ───
    // Counter-steer: left faster, right slower to straighten after left turn
    // Keeps left indicator on during straighten phase
    case 'S':
      differentialTurn(SPEED_STRAIGHT_FAST, SPEED_STRAIGHT_SLOW);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      // Left indicator stays blinking in loop()
      break;
    
    // ─── LAYER 3b: STRAIGHTEN FROM RIGHT ───
    case 'Z':
      differentialTurn(SPEED_STRAIGHT_SLOW, SPEED_STRAIGHT_FAST);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      // Right indicator stays blinking in loop()
      break;
    
    // ─── LAYER 3c: COAST TO PARK ───
    // Very slow forward crawl, brake lights on as visual warning
    case 'C':
      moveForward(SPEED_COAST_L, SPEED_COAST_R);
      digitalWrite(HEADLIGHT_PIN, HIGH);
      digitalWrite(BRAKELIGHT_PIN, HIGH);
      break;
    
    // ─── PARKED / AEB BRAKE ───
    case 'P':
    case 'B':
      stopMotors();
      digitalWrite(BRAKELIGHT_PIN, HIGH);
      if (cmd == 'B') {
        // AEB: flash brake lights rapidly
        digitalWrite(BUZZER_PIN, HIGH);
      }
      break;
  }
}


// ============================================================
//  HARDWARE MOTOR CONTROL
// ============================================================

// Both motors forward at specified speeds
void moveForward(int speedLeft, int speedRight) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);   // Left motor forward
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);   // Right motor forward
  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}

// Differential turn: both motors forward but at different speeds
// The speed difference creates a turning arc
// For a 15cm wheelbase and 25cm lane:
//   Turn radius ≈ wheelbase × (fast+slow) / (2 × (fast-slow))
//   With 95/50: radius ≈ 15 × 145 / (2 × 45) ≈ 24cm → fits within lane width
void differentialTurn(int speedLeft, int speedRight) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}

// Full stop: all motor pins LOW
void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}