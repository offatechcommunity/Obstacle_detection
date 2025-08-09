/*
 * Project 15: Smart Obstacle Avoidance
 * Level: MEDIUM
 * 
 * Components: Ultrasonic module, Smart car avoid obstacle sensor, Gyro module,
 * RGB LED, Active buzzer
 * Skills: Robotics basics, distance measurement
 * 
 * Description: Create an obstacle detection system that warns of nearby objects
 * and measures distances.
 * Learning Goals: Robotics, distance sensing, spatial awareness
 * 
 * Connections:
 * Ultrasonic Trig -> Pin 17
 * Ultrasonic Echo -> Pin 18
 * Obstacle Sensor -> Pin 14
 * Gyro X -> Pin A9
 * Gyro Y -> Pin A10
 * Gyro Z -> Pin A11
 * RGB LED R -> Pin 3 (PWM)
 * RGB LED G -> Pin 5 (PWM)
 * RGB LED B -> Pin 6 (PWM)
 * Active Buzzer -> Pin 9
 * All VCC -> 5V, All GND -> GND
 */

// Pin definitions
#define ULTRASONIC_TRIG 17
#define ULTRASONIC_ECHO 18
#define OBSTACLE_SENSOR 14
#define GYRO_X A9
#define GYRO_Y A10
#define GYRO_Z A11
#define RGB_LED_R 3
#define RGB_LED_G 5
#define RGB_LED_B 6
#define ACTIVE_BUZZER 9

// Distance measurement variables
float currentDistance = 0.0;
float lastDistance = 0.0;
bool obstacleDetectedDigital = false;
bool obstacleInRange = false;

// Distance zones (in cm)
#define SAFE_DISTANCE 50.0
#define WARNING_DISTANCE 30.0
#define DANGER_DISTANCE 15.0
#define CRITICAL_DISTANCE 5.0

// Gyroscope variables for orientation tracking
int gyroX = 0, gyroY = 0, gyroZ = 0;
int baselineX = 512, baselineY = 512, baselineZ = 512;
float orientationX = 0.0, orientationY = 0.0;
bool movementDetected = false;

// Navigation and mapping
struct ObstacleMap {
  float distance;
  unsigned long timestamp;
  bool active;
};

ObstacleMap obstacleHistory[8];  // Store obstacles in 8 directions (N, NE, E, SE, S, SW, W, NW)
int currentDirection = 0;        // 0=N, 1=NE, 2=E, 3=SE, 4=S, 5=SW, 6=W, 7=NW
String directionNames[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

// System states
enum AvoidanceState {
  EXPLORING,
  OBSTACLE_DETECTED,
  WARNING,
  DANGER,
  EMERGENCY_STOP
};

AvoidanceState currentState = EXPLORING;
String stateNames[] = {"EXPLORING", "OBSTACLE_DETECTED", "WARNING", "DANGER", "EMERGENCY_STOP"};

// Statistics and monitoring
int totalObstacleDetections = 0;
int warningEvents = 0;
int dangerEvents = 0;
int emergencyStops = 0;
float closestObstacle = 999.0;
float averageDistance = 0.0;
long distanceSum = 0;
int distanceReadings = 0;

// Alert timing
unsigned long lastAlertTime = 0;
unsigned long alertInterval = 1000;

void setup() {
  Serial.begin(9600);
  Serial.println("=== Smart Obstacle Avoidance System ===");
  
  // Initialize pins
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);
  pinMode(OBSTACLE_SENSOR, INPUT);
  pinMode(ACTIVE_BUZZER, OUTPUT);
  pinMode(RGB_LED_R, OUTPUT);
  pinMode(RGB_LED_G, OUTPUT);
  pinMode(RGB_LED_B, OUTPUT);
  
  // Initialize outputs
  digitalWrite(ULTRASONIC_TRIG, LOW);
  digitalWrite(ACTIVE_BUZZER, LOW);
  setStatusColor(0, 0, 0);
  
  // Initialize obstacle map
  for(int i = 0; i < 8; i++) {
    obstacleHistory[i] = {999.0, 0, false};
  }
  
  Serial.println("Smart Obstacle Avoidance System Initializing...");
  Serial.println("DISTANCE ZONES:");
  Serial.print("- Safe: > ");
  Serial.print(SAFE_DISTANCE);
  Serial.println(" cm");
  Serial.print("- Warning: ");
  Serial.print(WARNING_DISTANCE);
  Serial.print(" - ");
  Serial.print(SAFE_DISTANCE);
  Serial.println(" cm");
  Serial.print("- Danger: ");
  Serial.print(DANGER_DISTANCE);
  Serial.print(" - ");
  Serial.print(WARNING_DISTANCE);
  Serial.println(" cm");
  Serial.print("- Critical: < ");
  Serial.print(CRITICAL_DISTANCE);
  Serial.println(" cm");
  Serial.println();
  
  // Calibrate gyroscope
  calibrateGyroscope();
  
  Serial.println("=== OBSTACLE AVOIDANCE ACTIVE ===");
  Serial.println("Dist | Obstacle | Direction | State       | Closest | Detections | Navigation");
  Serial.println("-----|----------|-----------|-------------|---------|------------|------------");
}

void loop() {
  // Read all sensors
  readSensors();
  
  // Update orientation tracking
  updateOrientation();
  
  // Analyze obstacle conditions
  analyzeObstacles();
  
  // Update system state
  updateAvoidanceState();
  
  // Control warning systems
  controlAlerts();
  
  // Update obstacle mapping
  updateObstacleMap();
  
  // Display system status
  displayAvoidanceData();
  
  delay(200);  // Update at 5Hz for responsive obstacle detection
}

// Function to calibrate gyroscope baseline
void calibrateGyroscope() {
  Serial.println("Calibrating gyroscope for orientation tracking...");
  Serial.println("Keep sensor stationary for 3 seconds...");
  
  setStatusColor(0, 0, 255);  // Blue during calibration
  
  long sumX = 0, sumY = 0, sumZ = 0;
  int readings = 0;
  
  for(int i = 0; i < 30; i++) {
    gyroX = analogRead(GYRO_X);
    gyroY = analogRead(GYRO_Y);
    gyroZ = analogRead(GYRO_Z);
    
    sumX += gyroX;
    sumY += gyroY;
    sumZ += gyroZ;
    readings++;
    
    delay(100);
  }
  
  baselineX = sumX / readings;
  baselineY = sumY / readings;
  baselineZ = sumZ / readings;
  
  setStatusColor(0, 0, 0);
  
  Serial.print("Gyroscope calibrated - X: ");
  Serial.print(baselineX);
  Serial.print(", Y: ");
  Serial.print(baselineY);
  Serial.print(", Z: ");
  Serial.println(baselineZ);
  Serial.println("Ready for obstacle detection!");
  Serial.println();
}

// Function to read all sensors
void readSensors() {
  // Read ultrasonic distance
  currentDistance = measureUltrasonicDistance();
  
  // Read digital obstacle sensor
  obstacleDetectedDigital = !digitalRead(OBSTACLE_SENSOR);  // Assuming active LOW
  
  // Read gyroscope
  gyroX = analogRead(GYRO_X);
  gyroY = analogRead(GYRO_Y);
  gyroZ = analogRead(GYRO_Z);
  
  // Update statistics
  if (currentDistance > 0 && currentDistance < 400) {  // Valid reading
    distanceSum += currentDistance;
    distanceReadings++;
    averageDistance = distanceSum / distanceReadings;
    
    if (currentDistance < closestObstacle) {
      closestObstacle = currentDistance;
    }
  }
}

// Function to measure distance using ultrasonic sensor
float measureUltrasonicDistance() {
  digitalWrite(ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG, LOW);
  
  long duration = pulseIn(ULTRASONIC_ECHO, HIGH, 30000);
  
  if (duration > 0) {
    return duration * 0.0343 / 2;  // Convert to cm
  } else {
    return 999.0;  // No echo received
  }
}

// Function to update orientation tracking
void updateOrientation() {
  // Simple orientation tracking using gyroscope deviations
  int deltaX = gyroX - baselineX;
  int deltaY = gyroY - baselineY;
  
  // Detect significant movement
  movementDetected = (abs(deltaX) > 30 || abs(deltaY) > 30);
  
  // Update orientation estimates (simplified)
  orientationX += deltaX * 0.01;  // Scale factor for orientation
  orientationY += deltaY * 0.01;
  
  // Determine current facing direction (simplified 8-direction compass)
  if (abs(orientationX) > abs(orientationY)) {
    currentDirection = (orientationX > 0) ? 2 : 6;  // E or W
  } else {
    currentDirection = (orientationY > 0) ? 0 : 4;  // N or S
  }
  
  // Add some variation for more realistic direction changes
  if (movementDetected && millis() % 5000 < 200) {
    currentDirection = (currentDirection + random(-1, 2) + 8) % 8;
  }
}

// Function to analyze obstacle conditions
void analyzeObstacles() {
  // Determine if obstacle is in range
  obstacleInRange = (currentDistance <= SAFE_DISTANCE) || obstacleDetectedDigital;
  
  // Check for approaching obstacles
  static float lastValidDistance = currentDistance;
  if (currentDistance > 0 && currentDistance < 400) {
    if (lastValidDistance > 0) {
      float approachRate = lastValidDistance - currentDistance;  // Positive = approaching
      
      if (approachRate > 5.0) {  // Rapidly approaching
        Serial.println(">>> RAPIDLY APPROACHING OBSTACLE! <<<");
      }
    }
    lastValidDistance = currentDistance;
  }
}

// Function to update system state
void updateAvoidanceState() {
  AvoidanceState newState = EXPLORING;
  
  // Determine state based on distance and sensors
  if (currentDistance <= CRITICAL_DISTANCE || 
      (obstacleDetectedDigital && currentDistance <= DANGER_DISTANCE)) {
    newState = EMERGENCY_STOP;
  } else if (currentDistance <= DANGER_DISTANCE) {
    newState = DANGER;
  } else if (currentDistance <= WARNING_DISTANCE || obstacleDetectedDigital) {
    newState = WARNING;
  } else if (obstacleInRange) {
    newState = OBSTACLE_DETECTED;
  }
  
  // Handle state changes
  if (newState != currentState) {
    AvoidanceState oldState = currentState;
    currentState = newState;
    
    Serial.print(">>> STATE CHANGE: ");
    Serial.print(stateNames[oldState]);
    Serial.print(" -> ");
    Serial.print(stateNames[newState]);
    Serial.println(" <<<");
    
    // Update statistics
    switch(newState) {
      case OBSTACLE_DETECTED:
        totalObstacleDetections++;
        break;
      case WARNING:
        warningEvents++;
        break;
      case DANGER:
        dangerEvents++;
        break;
      case EMERGENCY_STOP:
        emergencyStops++;
        Serial.println("!!! EMERGENCY STOP ACTIVATED !!!");
        break;
    }
  }
}

// Function to control alerts and warnings
void controlAlerts() {
  // Update alert interval based on state
  switch(currentState) {
    case EXPLORING:
      alertInterval = 5000;
      break;
    case OBSTACLE_DETECTED:
      alertInterval = 2000;
      break;
    case WARNING:
      alertInterval = 1000;
      break;
    case DANGER:
      alertInterval = 500;
      break;
    case EMERGENCY_STOP:
      alertInterval = 200;
      break;
  }
  
  // Trigger alerts
  if (currentState != EXPLORING && (millis() - lastAlertTime >= alertInterval)) {
    triggerObstacleAlert();
    lastAlertTime = millis();
  }
  
  // Update visual indicators
  updateStatusLED();
}

// Function to trigger obstacle alert
void triggerObstacleAlert() {
  switch(currentState) {
    case OBSTACLE_DETECTED:
      // Single beep
      digitalWrite(ACTIVE_BUZZER, HIGH);
      delay(100);
      digitalWrite(ACTIVE_BUZZER, LOW);
      break;
      
    case WARNING:
      // Double beep
      for(int i = 0; i < 2; i++) {
        digitalWrite(ACTIVE_BUZZER, HIGH);
        delay(150);
        digitalWrite(ACTIVE_BUZZER, LOW);
        delay(100);
      }
      break;
      
    case DANGER:
      // Triple beep
      for(int i = 0; i < 3; i++) {
        digitalWrite(ACTIVE_BUZZER, HIGH);
        delay(200);
        digitalWrite(ACTIVE_BUZZER, LOW);
        delay(100);
      }
      break;
      
    case EMERGENCY_STOP:
      // Continuous urgent beeping
      for(int i = 0; i < 5; i++) {
        digitalWrite(ACTIVE_BUZZER, HIGH);
        delay(100);
        digitalWrite(ACTIVE_BUZZER, LOW);
        delay(50);
      }
      break;
  }
}

// Function to update status LED
void updateStatusLED() {
  static unsigned long lastLEDUpdate = 0;
  static bool ledState = false;
  
  switch(currentState) {
    case EXPLORING:
      setStatusColor(0, 255, 0);  // Green - safe to move
      break;
      
    case OBSTACLE_DETECTED:
      setStatusColor(0, 255, 255);  // Cyan - obstacle detected
      break;
      
    case WARNING:
      // Blinking yellow
      if (millis() - lastLEDUpdate > 500) {
        ledState = !ledState;
        setStatusColor(ledState ? 255 : 0, ledState ? 255 : 0, 0);
        lastLEDUpdate = millis();
      }
      break;
      
    case DANGER:
      setStatusColor(255, 165, 0);  // Orange - danger zone
      break;
      
    case EMERGENCY_STOP:
      // Fast blinking red
      if (millis() - lastLEDUpdate > 200) {
        ledState = !ledState;
        setStatusColor(ledState ? 255 : 0, 0, 0);
        lastLEDUpdate = millis();
      }
      break;
  }
}

// Function to set status LED color
void setStatusColor(int red, int green, int blue) {
  analogWrite(RGB_LED_R, red);
  analogWrite(RGB_LED_G, green);
  analogWrite(RGB_LED_B, blue);
}

// Function to update obstacle map
void updateObstacleMap() {
  if (obstacleInRange && currentDistance < 100) {  // Only map close obstacles
    obstacleHistory[currentDirection].distance = currentDistance;
    obstacleHistory[currentDirection].timestamp = millis();
    obstacleHistory[currentDirection].active = true;
  }
  
  // Age out old obstacle data (older than 30 seconds)
  for(int i = 0; i < 8; i++) {
    if (obstacleHistory[i].active && 
        (millis() - obstacleHistory[i].timestamp > 30000)) {
      obstacleHistory[i].active = false;
    }
  }
}

// Function to display avoidance system data
void displayAvoidanceData() {
  static unsigned long lastDisplay = 0;
  
  if (millis() - lastDisplay >= 2000) {  // Update every 2 seconds
    
    // Distance
    if (currentDistance >= 100) {
      Serial.print("99+");
    } else {
      if (currentDistance < 10) Serial.print(" ");
      Serial.print((int)currentDistance);
    }
    Serial.print(" | ");
    
    // Obstacle sensors
    Serial.print(obstacleDetectedDigital ? "DETECTED " : "CLEAR    ");
    Serial.print(" | ");
    
    // Current direction
    Serial.print("    ");
    Serial.print(directionNames[currentDirection]);
    if (directionNames[currentDirection].length() == 1) Serial.print(" ");
    Serial.print("    | ");
    
    // Current state
    Serial.print(stateNames[currentState]);
    for(int i = stateNames[currentState].length(); i < 11; i++) {
      Serial.print(" ");
    }
    Serial.print(" | ");
    
    // Closest obstacle
    if (closestObstacle >= 100) {
      Serial.print("  99+ ");
    } else {
      Serial.print("  ");
      if (closestObstacle < 10) Serial.print(" ");
      Serial.print((int)closestObstacle);
      Serial.print(" ");
    }
    Serial.print(" | ");
    
    // Total detections
    Serial.print("     ");
    if (totalObstacleDetections < 100) Serial.print(" ");
    if (totalObstacleDetections < 10) Serial.print(" ");
    Serial.print(totalObstacleDetections);
    Serial.print("   | ");
    
    // Navigation recommendation
    if (currentState == EMERGENCY_STOP) {
      Serial.println("STOP!");
    } else if (currentState >= DANGER) {
      Serial.println("REVERSE");
    } else if (currentState == WARNING) {
      Serial.println("SLOW");
    } else {
      Serial.println("PROCEED");
    }
    
    lastDisplay = millis();
  }
  
  // Detailed obstacle map every 50 detections
  static int lastMapDisplay = 0;
  if (totalObstacleDetections > 0 && totalObstacleDetections % 25 == 0 && 
      totalObstacleDetections != lastMapDisplay) {
    displayObstacleMap();
    lastMapDisplay = totalObstacleDetections;
  }
}

// Function to display obstacle map
void displayObstacleMap() {
  Serial.println();
  Serial.println("=== OBSTACLE MAP (8 DIRECTIONS) ===");
  for(int i = 0; i < 8; i++) {
    Serial.print(directionNames[i]);
    Serial.print(": ");
    if (obstacleHistory[i].active) {
      Serial.print(obstacleHistory[i].distance, 1);
      Serial.print("cm (");
      Serial.print((millis() - obstacleHistory[i].timestamp) / 1000);
      Serial.println("s ago)");
    } else {
      Serial.println("Clear");
    }
  }
  Serial.println("===================================");
  Serial.println();
}