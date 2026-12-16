/*
 * Smart Tunnel Explorer Bot - RADAR MAPPING EDITION
 * 
 * FEATURES:
 * ✅ Full 180° Radar Sweep on Auto Mode Start
 * ✅ Obstacle Detection with Radar Re-scan
 * ✅ Intelligent Path Selection (chooses safest angle)
 * ✅ Real-time Blynk Chart Plotting (Angle vs Distance)
 * ✅ Visual Terminal Output with Progress Bars
 * ✅ Smart Navigation (turns to best angle found)
 * ✅ Manual Mode with Single-Click Buttons
 * ✅ 4-Speed Selector (Low/Med/High/F&F)
 * ✅ Gas Detection with Alerts
 */

// WiFi and Blynk credentials live in secrets.h (copy secrets.example.h)
#include "secrets.h"
#define BLYNK_PRINT Serial

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <Servo.h>

// ------------------- BLYNK & WIFI ------------------
char ssid[] = WIFI_SSID;
char pass[] = WIFI_PASSWORD;

WidgetLCD lcd(V8);
WidgetTerminal terminal(V13);

#define GAS_VPIN     V9
#define DIST_VPIN    V11
#define ANGLE_VPIN   V12
#define TERMINAL_VPIN V13

// ------------------- MOTOR PINS ------------------
#define in1 D0
#define in2 D1
#define in3 D5
#define in4 D7
#define ENA D3
#define ENB D6

// ------------------- ULTRASONIC SENSOR ------------------
#define trigPin D4
#define echoPin D8

// ------------------- SERVO ------------------
#define servoPin D2
Servo scanServo;

// ------------------- VARIABLES ------------------
int speedValue = 150;
int tspeed = 110;
int backupSpeed = 120; // Slower speed for backing up in auto mode
bool autoMode = false;
bool isMoving = false;
bool initialSweepDone = false; // Track if initial sweep is complete
String currentDirection = "STOP";
String currentLine2 = "";
unsigned long lastMove = 0;
unsigned long lastGasCheck = 0;
const int GAS_THRESHOLD = 320;

// ------------------- TUNING CONSTANTS ------------------
const int OBSTACLE_THRESHOLD_CM      = 25;   // When to treat front as "blocked"
const int SERVO_SETTLE_FRONT_MS      = 100;  // After moving servo to 90°
const int SERVO_SETTLE_SWEEP_MS      = 250;  // During full radar sweep (was 350)
const int BACKUP_TIME_MS             = 400;  // Normal obstacle backup
const int EMERGENCY_BACKUP_TIME_MS   = 800;  // "Trapped" backup
const int MIN_TURN_TIME_MS           = 450;  // Turn time at small angle
const int MAX_TURN_TIME_MS           = 650;  // Turn time at large angle

// ------------------- BLYNK RECONNECT TUNING ------------------
unsigned long lastBlynkAttempt = 0;
const unsigned long BLYNK_RECONNECT_INTERVAL_MS = 30000;  // try every 30s

// Radar scan results (best direction)
int bestAngle = 90;
int bestDistance = 0;


void setup() {
  Serial.begin(9600);
  
  // Motor pins setup
  pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  
  // Ultrasonic pins
  pinMode(trigPin, OUTPUT); 
  pinMode(echoPin, INPUT);
  
  // Servo setup and TEST
  scanServo.attach(servoPin);
  
  // SERVO TEST SEQUENCE - Watch if servo moves!
  Serial.println("=== TESTING SERVO ===");
  lcd.print(0, 0, "Testing Servo");
  lcd.print(0, 1, "Watch it move!");
  
  Serial.println("Moving to 0 degrees...");
  scanServo.write(0);
  delay(1000);
  
  Serial.println("Moving to 90 degrees...");
  scanServo.write(90);
  delay(1000);
  
  Serial.println("Moving to 180 degrees...");
  scanServo.write(180);
  delay(1000);
  
  Serial.println("Moving to 90 degrees (center)...");
  scanServo.write(90); // Center position
  delay(500);
  
  Serial.println("=== SERVO TEST COMPLETE ===");
  Serial.println("If servo didn't move, check wiring or servo is dead!");
  
  // Initialize motors off
  stopBot();
  
  // Connect to WiFi first
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);
  Serial.print("Connecting to WiFi: "); 
  Serial.println(ssid);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi Connected! IP: "); 
    Serial.println(WiFi.localIP());
    
    // Connect to Blynk
    Blynk.config(BLYNK_AUTH_TOKEN);
    if (Blynk.connect()) {
      Serial.println("Blynk Connected Successfully!");
    } else {
      Serial.println("Blynk Connection Failed!");
    }
  } else {
    Serial.println("WiFi Connection Failed!");
  }
  
  delay(1000);
  
  // Initialize display
  if (Blynk.connected()) {
    terminal.clear();
    terminal.println("=== BOOT SEQUENCE ===");
    terminal.println("System Starting...");
    terminal.flush();
    
    lcd.clear();
    lcd.print(0, 0, "Booting Up...");
    lcd.print(0, 1, "Please Wait");
    delay(1000);
    
    lcd.clear();
    lcd.print(0, 0, "MANUAL MODE");
    lcd.print(0, 1, "Ready!");
    
    terminal.println("Boot Complete!");
    terminal.println("Mode: MANUAL");
    terminal.println("==================");
    terminal.flush();
  }
  
  Serial.println("Boot Complete - Manual Mode Active");
}

// ------------------- BLYNK CONTROLS ------------------

// V5 = Auto Mode Toggle Switch (0 = Manual, 1 = Auto)
BLYNK_WRITE(V5) { 
  int toggleValue = param.asInt(); // 0 or 1
  
  if (toggleValue == 1) {
    // AUTO MODE ENABLED
    autoMode = true;
    initialSweepDone = false; // Reset sweep flag
    stopBot();
    scanServo.write(90); // Center servo
    displayMsg("AUTO MODE ON", "Starting...");
    terminal.println(">>> AUTO MODE ACTIVATED <<<");
    terminal.println("Performing initial radar sweep...");
    Serial.println(">>> AUTO MODE ACTIVATED <<<");
  } else {
    // MANUAL MODE ENABLED
    autoMode = false;
    initialSweepDone = false;
    stopBot();
    scanServo.write(90); // Reset servo to center
    displayMsg("MANUAL MODE", "Use buttons");
    terminal.println(">>> MANUAL MODE ACTIVATED <<<");
    Serial.println(">>> MANUAL MODE ACTIVATED <<<");
  }
}

// V6 = Speed Selector (1=Low, 2=Medium, 3=High, 4=F&F)
BLYNK_WRITE(V6) {
  if (!autoMode) {
    int speedLevel = param.asInt();
    
    switch(speedLevel) {
      case 1:
        speedValue = 100;
        displayMsg("MANUAL MODE", "Speed: LOW");
        terminal.println("Speed: LOW (100)");
        Serial.println("Speed Set: LOW (100)");
        break;
      case 2:
        speedValue = 150;
        displayMsg("MANUAL MODE", "Speed: MEDIUM");
        terminal.println("Speed: MEDIUM (150)");
        Serial.println("Speed Set: MEDIUM (150)");
        break;
      case 3:
        speedValue = 200;
        displayMsg("MANUAL MODE", "Speed: HIGH");
        terminal.println("Speed: HIGH (200)");
        Serial.println("Speed Set: HIGH (200)");
        break;
      case 4:
        speedValue = 255;
        displayMsg("MANUAL MODE", "Speed: F&F!");
        terminal.println("Speed: F&F MODE (255) - FULL THROTTLE!");
        Serial.println("Speed Set: F&F MODE (255)");
        break;
      default:
        speedValue = 150; // Default to medium
        terminal.println("Speed: MEDIUM (default)");
        break;
    }
    
    // CRITICAL FIX: If bot is moving, update speed immediately!
    if (isMoving) {
      analogWrite(ENA, speedValue);
      analogWrite(ENB, speedValue);
      Serial.println("Speed updated while moving!");
    }
  } else {
    Serial.println("Speed change ignored - Auto Mode active");
  }
}

// Manual Control Buttons (only work when Auto Mode is OFF)
BLYNK_WRITE(V0) { 
  if (!autoMode) {
    int buttonState = param.asInt();
    if (buttonState == 1) {
      isMoving = true;
      currentDirection = "FORWARD";
      forward(); 
      displayMsg("MANUAL MODE", "Moving Forward");
      Serial.println("Manual: Forward - Continuous");
    }
  }
}

BLYNK_WRITE(V1) { 
  if (!autoMode) {
    int buttonState = param.asInt();
    if (buttonState == 1) {
      isMoving = true;
      currentDirection = "BACKWARD";
      backward(); 
      displayMsg("MANUAL MODE", "Reversing");
      Serial.println("Manual: Backward - Continuous");
    }
  }
}

BLYNK_WRITE(V2) { 
  if (!autoMode) {
    int buttonState = param.asInt();
    if (buttonState == 1) {
      isMoving = true;
      currentDirection = "LEFT";
      turnLeft(); 
      displayMsg("MANUAL MODE", "Turning Left");
      Serial.println("Manual: Turn Left - Continuous");
    }
  }
}

BLYNK_WRITE(V3) { 
  if (!autoMode) {
    int buttonState = param.asInt();
    if (buttonState == 1) {
      isMoving = true;
      currentDirection = "RIGHT";
      turnRight(); 
      displayMsg("MANUAL MODE", "Turning Right");
      Serial.println("Manual: Turn Right - Continuous");
    }
  }
}

BLYNK_WRITE(V4) { 
  if (!autoMode) {
    isMoving = false;
    currentDirection = "STOP";
    stopBot(); 
    displayMsg("MANUAL MODE", "Stopped");
    Serial.println("Manual: Stop");
    
    // Turn off all direction buttons in Blynk
    Blynk.virtualWrite(V0, 0);
    Blynk.virtualWrite(V1, 0);
    Blynk.virtualWrite(V2, 0);
    Blynk.virtualWrite(V3, 0);
  }
}

void loop() {
  unsigned long now = millis();

  // --- Blynk connection management ---
  if (!Blynk.connected()) {
    // Try to reconnect every BLYNK_RECONNECT_INTERVAL_MS
    if (now - lastBlynkAttempt > BLYNK_RECONNECT_INTERVAL_MS) {
      lastBlynkAttempt = now;
      Serial.println("Attempting Blynk reconnection...");
      Blynk.connect(3000);  // 3 second timeout
    }
  }

  Blynk.run();  // Always let Blynk process events (if connected)

  // ============ AUTO MODE LOGIC (TRUE RADAR MODE) ============
  if (autoMode) {
    // 1) FIRST TIME: do a full 180° sweep + navigation
    if (!initialSweepDone) {
      displayMsg("AUTO MODE", "Radar sweep...");
      Serial.println("AUTO: Initial full radar sweep...");
      
      stopBot();
      performRadarSweep();       // Fills bestAngle + bestDistance
      makeNavigationDecision();  // Uses bestAngle/bestDistance to turn / escape
      
      initialSweepDone = true;
      lastMove = now;
    }
    // 2) NORMAL AUTO LOOP: check forward distance every 200ms
    else if (now - lastMove > 200) {
      // Look straight
      scanServo.write(90);
      delay(SERVO_SETTLE_FRONT_MS);
      
      int front = getDistance();
      Serial.print("Auto: Front Distance = ");
      Serial.println(front);
      
      if (Blynk.connected()) {
        Blynk.virtualWrite(DIST_VPIN, front);
        Blynk.virtualWrite(ANGLE_VPIN, 90);
      }

      // Treat 0 as "no reading" → recheck once
      if (front == 0) {
        delay(50);
        front = getDistance();
        Serial.print("Auto: Recheck Front Distance = ");
        Serial.println(front);
      }


      if (front > 0 && front < OBSTACLE_THRESHOLD_CM) {
        // -------- OBSTACLE DETECTED --------
        stopBot();
        displayMsg("Obstacle Ahead", "Radar scan...");
        Serial.println("AUTO: Obstacle detected - running full radar sweep...");
        delay(150);

        // BACK UP USING backupSpeed (softer reverse)
        displayMsg("Backing up", "Creating space");

        analogWrite(ENA, backupSpeed);
        analogWrite(ENB, backupSpeed);
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);

        digitalWrite(in3, HIGH);
        digitalWrite(in4, LOW);
        delay(BACKUP_TIME_MS);
        stopBot();
        delay(150);

        // FULL 180° RADAR SWEEP + SMART TURN
        performRadarSweep();       // sets bestAngle + bestDistance
        makeNavigationDecision();  // uses them to decide where to face

        // After decision, we don't start moving immediately here.
        // Next loop iteration will check front distance again and move forward if clear.
      } 
      else {
        // -------- PATH IS CLEAR OR NO VALID READING --------
        if (front > 0) {
          displayMsg("Path Clear", String(front) + " cm");
        } else {
          displayMsg("Path Clear", "No echo");
        }
        forward();
      }

      lastMove = now;
    }


  }

  // ============ MANUAL MODE CONTINUOUS MOVEMENT ============
  // Keep motors running at current speed while button is held
  if (!autoMode && isMoving) {
    // Continuously update motor speed to maintain movement
    if (currentDirection == "FORWARD") {
      analogWrite(ENA, speedValue);
      analogWrite(ENB, speedValue);
    } else if (currentDirection == "BACKWARD") {
      analogWrite(ENA, speedValue);
      analogWrite(ENB, speedValue);
    } else if (currentDirection == "LEFT") {
      analogWrite(ENA, tspeed);
      analogWrite(ENB, tspeed);
    } else if (currentDirection == "RIGHT") {
      analogWrite(ENA, tspeed);
      analogWrite(ENB, tspeed);
    }
  }

  // ============ GAS MONITORING (Stable & Reliable) ============
  if (now - lastGasCheck > 800) {  // check every 0.8 seconds
    int gasVal = analogRead(A0);

    // Send to Blynk (gauge)
    if (Blynk.connected()) {
      Blynk.virtualWrite(GAS_VPIN, gasVal);
    }

    // Update LCD
    updateGasLCD(gasVal);

    // High Gas Condition
    if (gasVal >= GAS_THRESHOLD) {

      // STOP everything
      stopBot();
      Serial.print("!!! GAS ALERT: ");
      Serial.println(gasVal);

      // Disable Auto Mode if active
      if (autoMode) {
        autoMode = false;
        initialSweepDone = false;

        // Turn OFF Auto switch in Blynk
        if (Blynk.connected()) {
          Blynk.virtualWrite(V5, 0);
        }

        displayMsg("GAS ALERT!", "Auto Mode OFF");
        terminal.println("!!! GAS ALERT - AUTO MODE DISABLED !!!");
        terminal.flush();
      } 
      else {
        // Manual mode alert
        displayMsg("GAS ALERT!", "Check area!");
      }
    }

    lastGasCheck = now;
  }


  // ============ MANUAL MODE OBSTACLE WARNING ============
  if (!autoMode) {
    static unsigned long lastWarning = 0;
    if (now - lastWarning > 2000) { // Check every 2 seconds
      int front = getDistance();
      if (front < 15 && front > 0) {
        displayMsg("MANUAL MODE", "Obstacle Close!");
      }
      lastWarning = now;
    }
  }
}

// ------------------- MOVEMENT FUNCTIONS (FINAL) ------------------
void forward() {
  analogWrite(ENA, speedValue);
  analogWrite(ENB, speedValue);

  // Reverse current direction because wiring was swapped
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);

  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void backward() {
  analogWrite(ENA, speedValue);
  analogWrite(ENB, speedValue);

  // Reverse current direction because wiring was swapped
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);

  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void turnLeft() {
  // Turn on the spot: left wheel backward, right wheel forward
  analogWrite(ENA, tspeed);
  analogWrite(ENB, tspeed);

  // Left motor backward
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);

  // Right motor forward
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void turnRight() {
  // Turn on the spot: left wheel forward, right wheel backward
  analogWrite(ENA, tspeed);
  analogWrite(ENB, tspeed);

  // Left motor forward
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);

  // Right motor backward
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void stopBot() {
  // Kill PWM + stop all coils
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}


// ------------------- RADAR SWEEP FUNCTION ------------------
void performRadarSweep() {
  displayMsg("RADAR SWEEP", "Mapping area...");
  Serial.println("╔════════════════════════════════════╗");
  Serial.println("║    FULL 180° RADAR SWEEP START    ║");
  Serial.println("╚════════════════════════════════════╝");
  
  terminal.println("=== RADAR SWEEP INITIATED ===");
  
  bestAngle = 90;
  bestDistance = 0;
  
  // Sweep from 0° to 180° in 10° increments
  for (int angle = 0; angle <= 180; angle += 10) {
    scanServo.write(angle);
    delay(SERVO_SETTLE_SWEEP_MS); // Give servo time to stabilize
    
    int dist = getDistance();
    
    // Console output with visual indicator
    Serial.print("│ Angle: ");
    if (angle < 100) Serial.print(" ");
    if (angle < 10) Serial.print(" ");
    Serial.print(angle);
    Serial.print("° │ Distance: ");
    if (dist < 100) Serial.print(" ");
    if (dist < 10) Serial.print(" ");
    Serial.print(dist);
    Serial.print(" cm │ ");
    
    // Visual bar representation
    int bars = map(dist, 0, 100, 0, 20);
    bars = constrain(bars, 0, 20);
    for (int i = 0; i < bars; i++) {
      Serial.print("█");
    }
    Serial.println();
    
    // Send to Blynk chart for live plotting
    if (Blynk.connected()) {
      Blynk.virtualWrite(ANGLE_VPIN, angle);
      Blynk.virtualWrite(DIST_VPIN, dist);
    }
    
    // Terminal output
    terminal.print("Angle ");
    terminal.print(angle);
    terminal.print("° = ");
    terminal.print(dist);
    terminal.println(" cm");
    
    // Find best (safest) direction - ignore 0 (no echo)
    if (dist > 0 && dist > bestDistance) {
      bestDistance = dist;
      bestAngle = angle;
    }
    
    delay(50); // Small pause for chart update
  }
  
  Serial.println("╔════════════════════════════════════╗");
  Serial.println("║     RADAR SWEEP COMPLETE!         ║");
  Serial.print("║  Best Angle: ");
  if (bestAngle < 100) Serial.print(" ");
  if (bestAngle < 10) Serial.print(" ");
  Serial.print(bestAngle);
  Serial.println("°                  ║");
  Serial.print("║  Max Distance: ");
  if (bestDistance < 100) Serial.print(" ");
  if (bestDistance < 10) Serial.print(" ");
  Serial.print(bestDistance);
  Serial.println(" cm              ║");
  Serial.println("╚════════════════════════════════════╝");
  
  terminal.println("=========================");
  terminal.print("SAFEST PATH: ");
  terminal.print(bestAngle);
  terminal.print("° with ");
  terminal.print(bestDistance);
  terminal.println(" cm clearance");
  terminal.println("=========================");
  terminal.flush();
  
  // Return to center
  scanServo.write(90);
  delay(300);
}

// ------------------- NAVIGATION DECISION (TRUE RADAR MODE) ------------------
void makeNavigationDecision() {
  Serial.println("\n>>> MAKING NAVIGATION DECISION <<<");

  // 1) Check if everything is basically blocked
  if (bestDistance < 20) {
    // All directions blocked - emergency maneuver
    displayMsg("TRAPPED!", "Emergency backup");
    terminal.println("⚠ ALL PATHS BLOCKED - Emergency maneuver!");
    
    Serial.println("Action: Backing up and turning around");

    // BACK UP using backupSpeed (safer)
    analogWrite(ENA, backupSpeed);
    analogWrite(ENB, backupSpeed);

    
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);

    digitalWrite(in3, HIGH);
    digitalWrite(in4, LOW);

    delay(EMERGENCY_BACKUP_TIME_MS);   // Longer backup
    stopBot();
    delay(200);
    
    // Turn ~180 degrees (full U-turn)
    displayMsg("Turning Around", "180 degree turn");
    terminal.println("Doing ~180° turn to escape");
    
    turnRight();      // Use our fixed turnRight()
    delay(1400);      // tune this in real world if needed
    stopBot();
  }

  // 2) Best path is basically straight (within ±5° of center)
  else if (bestAngle >= 85 && bestAngle <= 95) {
    displayMsg("Straight Ahead", String(bestDistance) + " cm clear");
    terminal.print("✓ Best path STRAIGHT, clearance: ");
    terminal.print(bestDistance);
    terminal.println(" cm");

    Serial.print("Decision: Go STRAIGHT (");
    Serial.print(bestDistance);
    Serial.println(" cm clear)");

    // IMPORTANT: we do NOT start moving here.
    // The main auto loop will check front distance again
    // and call forward() if still clear.
  }

  // 3) Best path is somewhere to the RIGHT (0°–89°)
  else if (bestAngle < 90) {
    int degreesFromCenter = 90 - bestAngle;          // e.g. 90 - 30 = 60°
    int turnTime = map(degreesFromCenter, 5, 90, MIN_TURN_TIME_MS, MAX_TURN_TIME_MS);
    if (turnTime < 200) turnTime = 200;              // clamp just in case

    displayMsg("Turn RIGHT", String(bestAngle) + "° | " + String(bestDistance) + " cm");
    terminal.print("➡ Turning RIGHT towards ");
    terminal.print(bestAngle);
    terminal.print("° with ");
    terminal.print(bestDistance);
    terminal.println(" cm clearance");

    Serial.print("Decision: Turn RIGHT by ~");
    Serial.print(degreesFromCenter);
    Serial.print("° (turn time ~");
    Serial.print(turnTime);
    Serial.println(" ms)");

    turnRight();
    delay(turnTime);
    stopBot();
  }

  // 4) Best path is somewhere to the LEFT (91°–180°)
  else {
    int degreesFromCenter = bestAngle - 90;          // e.g. 120 - 90 = 30°
    int turnTime = map(degreesFromCenter, 5, 90, MIN_TURN_TIME_MS, MAX_TURN_TIME_MS);
    if (turnTime < 200) turnTime = 200;

    displayMsg("Turn LEFT", String(bestAngle) + "° | " + String(bestDistance) + " cm");
    terminal.print("⬅ Turning LEFT towards ");
    terminal.print(bestAngle);
    terminal.print("° with ");
    terminal.print(bestDistance);
    terminal.println(" cm clearance");

    Serial.print("Decision: Turn LEFT by ~");
    Serial.print(degreesFromCenter);
    Serial.print("° (turn time ~");
    Serial.print(turnTime);
    Serial.println(" ms)");

    turnLeft();
    delay(turnTime);
    stopBot();
  }

  Serial.println(">>> NAVIGATION DECISION EXECUTED <<<\n");
  delay(300);
}


// ------------------- ULTRASONIC ------------------
int getDistance() {
  digitalWrite(trigPin, LOW); 
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); 
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return 0; // No echo received
  
  int distance = duration * 0.034 / 2;
  return constrain(distance, 0, 400);
}

int scanSide(int angle) {
  scanServo.write(angle);
  delay(400); // REDUCED: Wait for servo (was 500ms, now 400ms)
  int dist = getDistance();
  return dist;
}

// ------------------- LCD & TERMINAL FUNCTIONS ------------------
void displayMsg(String line1, String line2) {
  // Always log to Serial (debug)
  if (line2.length() > 0) {
    Serial.println("MSG: " + line1 + " | " + line2);
  } else {
    Serial.println("MSG: " + line1);
  }

  if (!Blynk.connected()) {
    return;  // No LCD or Terminal if not connected
  }

  // Update Terminal ONLY (no LCD)
  String terminalMsg = line1;
  if (line2.length() > 0) {
    terminalMsg += " | " + line2;
  }
  terminal.println(terminalMsg);
  terminal.flush();
}

String lastGasLCD = "";   // put this as a GLOBAL near your other strings

void updateGasLCD(int gasVal) {
  if (!Blynk.connected()) return;

  // Line with gas value
  String line = "Gas: " + String(gasVal);

  // Ensure exactly 16 chars to overwrite old content
  if (line.length() > 16) {
    line = line.substring(0, 16);
  }
  while (line.length() < 16) {
    line += " ";
  }

  // Avoid unnecessary redraws
  if (line == lastGasLCD) return;
  lastGasLCD = line;

  // Write ONLY to row 0
  lcd.print(0, 0, line);
}
