// ============================================================
// LINE FOLLOWER + PARKING MODE + PARKING IR + REVERSE PARKING
// IR Logic main line sensors: BLACK = HIGH, WHITE = LOW
// Extra parking IR default: detected = LOW
// ============================================================


// ---------------- Line IR Sensors ----------------
#define IR_LEFT     2
#define IR_MIDDLE   3
#define IR_RIGHT    4


// ---------------- Extra Parking IR Sensor ----------------
#define PARK_IR_PIN A3
#define PARK_IR_DETECTED LOW   // change to HIGH if your sensor gives HIGH when detected


// ---------------- Ultrasonic Sensor ----------------
#define TRIG_PIN A1
#define ECHO_PIN A2

#define OBSTACLE_DISTANCE 15
#define CLEAR_DISTANCE    20


// ---------------- TB6612 Right Motor - Channel A ----------------
#define PWMA  10
#define AIN1   9
#define AIN2   8


// ---------------- TB6612 Left Motor - Channel B ----------------
#define PWMB   5
#define BIN1   7
#define BIN2   6


// ---------------- Standby Pin ----------------
#define STBY  12


// ============================================================
// NORMAL SPEED SETTINGS
// ============================================================

#define RIGHT_BASE  100
#define LEFT_BASE    92

#define SOFT_LEFT_R  105
#define SOFT_LEFT_L   75

#define HARD_LEFT_R  130
#define HARD_LEFT_L   60

#define SOFT_RIGHT_R  75
#define SOFT_RIGHT_L 105

#define HARD_RIGHT_R  60
#define HARD_RIGHT_L 130


// ============================================================
// PARKING MODE SLOW SPEED SETTINGS
// ============================================================

#define PARK_RIGHT_BASE  70
#define PARK_LEFT_BASE   64

#define PARK_SOFT_LEFT_R   75
#define PARK_SOFT_LEFT_L   52

#define PARK_HARD_LEFT_R   90
#define PARK_HARD_LEFT_L   45

#define PARK_SOFT_RIGHT_R  52
#define PARK_SOFT_RIGHT_L  75

#define PARK_HARD_RIGHT_R  45
#define PARK_HARD_RIGHT_L  90


// ============================================================
// MARKER DETECTION SETTINGS
// ============================================================

#define MARK_WINDOW_MS        420
#define MARK_COOLDOWN_MS      300
#define DOUBLE_MARK_MAX_GAP  1500
#define DOUBLE_MARK_MIN_GAP   120


// ============================================================
// REVERSE PARKING SETTINGS
// Tune these after testing
// ============================================================

#define PARK_STOP_TIME        100

#define REVERSE_STRAIGHT_R    80
#define REVERSE_STRAIGHT_L    78
#define REVERSE_STRAIGHT_MS   100

// Reverse into right-side slot
// Left motor faster backward, right motor slower backward
#define REVERSE_RIGHT_R       25
#define REVERSE_RIGHT_L       100
#define REVERSE_RIGHT_MS      950

#define FINAL_REVERSE_R       65
#define FINAL_REVERSE_L       65
#define FINAL_REVERSE_MS      350

#define PARK_COMPLETE_STOP_MS 1000


// ============================================================
// VARIABLES
// ============================================================

int lastTurn = 0;   // -1 = left, 1 = right, 0 = straight

bool parkingMode = false;
bool parkingFinished = false;

bool markWindowActive = false;
unsigned long markWindowStart = 0;

bool seenLeft = false;
bool seenMiddle = false;
bool seenRight = false;

unsigned long lastMarkerDetectedTime = 0;

int parkingExitMarkCount = 0;
unsigned long firstExitMarkTime = 0;


// ============================================================
// SETUP
// ============================================================

void setup() {
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_MIDDLE, INPUT);
  pinMode(IR_RIGHT, INPUT);

  pinMode(PARK_IR_PIN, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  stopMotors();

  Serial.begin(9600);
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // If parking is completed, robot stays stopped
  if (parkingFinished) {
    stopMotors();
    return;
  }


  // ------------------------------------------------------------
  // OBSTACLE CHECK
  // ------------------------------------------------------------
  if (obstacleDetected()) {
    stopMotors();
    Serial.println("Obstacle detected -> STOP");

    while (true) {
      stopMotors();

      long distance = getDistanceCM();

      Serial.print("Waiting, distance: ");
      Serial.println(distance);

      if (distance == -1 || distance > CLEAR_DISTANCE) {
        Serial.println("Path clear -> CONTINUE");
        break;
      }

      delay(80);
    }
  }


  // ------------------------------------------------------------
  // READ LINE IR SENSORS
  // ------------------------------------------------------------
  int L = digitalRead(IR_LEFT);
  int M = digitalRead(IR_MIDDLE);
  int R = digitalRead(IR_RIGHT);


  // ------------------------------------------------------------
  // PARKING MARKER DETECTION
  // ------------------------------------------------------------
  handleParkingMarkers(L, M, R);


  // ------------------------------------------------------------
  // EXTRA PARKING IR SENSOR
  // Only active when parking mode is ON
  // ------------------------------------------------------------
  if (parkingMode && parkingIRDetected()) {
    Serial.println("Vehicle IR signal detected");
    Serial.println("Starting reverse parking");

    doReverseParking();

    parkingFinished = true;
    parkingMode = false;

    Serial.println("PARKING COMPLETE");
    return;
  }


  // ------------------------------------------------------------
  // LINE FOLLOWING
  // ------------------------------------------------------------
  followLine(L, M, R);
}


// ============================================================
// EXTRA PARKING IR SENSOR FUNCTION
// ============================================================

bool parkingIRDetected() {
  static unsigned long detectStartTime = 0;

  int value = digitalRead(PARK_IR_PIN);

  if (value == PARK_IR_DETECTED) {
    if (detectStartTime == 0) {
      detectStartTime = millis();
    }

    // Very quick confirmation
    if (millis() - detectStartTime >= 5) {
      return true;
    }
  }
  else {
    detectStartTime = 0;
  }

  return false;
}


// ============================================================
// REVERSE PARKING FUNCTION
// ============================================================

void doReverseParking() {

  stopMotors();
  delay(PARK_STOP_TIME);

  // Small straight reverse first
  moveMotorsReverse(REVERSE_STRAIGHT_R, REVERSE_STRAIGHT_L);
  delay(REVERSE_STRAIGHT_MS);

  // Reverse turn into right-side parking slot
  moveMotorsReverse(REVERSE_RIGHT_R, REVERSE_RIGHT_L);
  delay(REVERSE_RIGHT_MS);

  // Final small reverse to settle inside parking slot
  moveMotorsReverse(FINAL_REVERSE_R, FINAL_REVERSE_L);
  delay(FINAL_REVERSE_MS);

  stopMotors();
  delay(PARK_COMPLETE_STOP_MS);
}


// ============================================================
// PARKING MARKER DETECTION
// ============================================================

void handleParkingMarkers(int L, int M, int R) {
  unsigned long now = millis();

  if (now - lastMarkerDetectedTime < MARK_COOLDOWN_MS) {
    return;
  }

  bool outerSeen = (L == HIGH || R == HIGH);

  if (!markWindowActive && outerSeen) {
    markWindowActive = true;
    markWindowStart = now;

    seenLeft = false;
    seenMiddle = false;
    seenRight = false;
  }

  if (markWindowActive) {

    if (L == HIGH) seenLeft = true;
    if (M == HIGH) seenMiddle = true;
    if (R == HIGH) seenRight = true;

    int seenCount = 0;
    if (seenLeft) seenCount++;
    if (seenMiddle) seenCount++;
    if (seenRight) seenCount++;

    bool markerConfirmed = false;

    if (!parkingMode) {
      if (seenLeft && seenMiddle && seenRight) {
        markerConfirmed = true;
      }
    }
    else {
      if (seenCount >= 2 && seenMiddle) {
        markerConfirmed = true;
      }
    }

    if (markerConfirmed) {
      lastMarkerDetectedTime = now;
      markWindowActive = false;

      Serial.println("HORIZONTAL MARK DETECTED");

      processMarkerEvent();
      return;
    }

    if (now - markWindowStart > MARK_WINDOW_MS) {
      markWindowActive = false;
    }
  }
}


// ============================================================
// PARKING MODE STATE LOGIC
// ============================================================

void processMarkerEvent() {
  unsigned long now = millis();

  if (!parkingMode) {
    parkingMode = true;

    parkingExitMarkCount = 0;
    firstExitMarkTime = 0;

    Serial.println("PARKING MODE ON -> SLOW SPEED");
    Serial.println("Extra parking IR sensor ACTIVE");
    return;
  }


  if (parkingMode) {

    if (parkingExitMarkCount == 0) {
      parkingExitMarkCount = 1;
      firstExitMarkTime = now;

      Serial.println("Parking exit mark 1 detected");
    }

    else if (parkingExitMarkCount == 1) {
      unsigned long gap = now - firstExitMarkTime;

      if (gap >= DOUBLE_MARK_MIN_GAP && gap <= DOUBLE_MARK_MAX_GAP) {
        parkingMode = false;

        parkingExitMarkCount = 0;
        firstExitMarkTime = 0;

        Serial.println("Parking exit mark 2 detected");
        Serial.println("PARKING MODE OFF -> NORMAL SPEED");
      }
      else {
        parkingExitMarkCount = 1;
        firstExitMarkTime = now;

        Serial.println("Exit mark gap invalid, restart count");
      }
    }
  }
}


// ============================================================
// LINE FOLLOWING
// ============================================================

void followLine(int L, int M, int R) {

  int rightBase, leftBase;
  int softLeftR, softLeftL;
  int hardLeftR, hardLeftL;
  int softRightR, softRightL;
  int hardRightR, hardRightL;

  if (parkingMode) {
    rightBase  = PARK_RIGHT_BASE;
    leftBase   = PARK_LEFT_BASE;

    softLeftR  = PARK_SOFT_LEFT_R;
    softLeftL  = PARK_SOFT_LEFT_L;

    hardLeftR  = PARK_HARD_LEFT_R;
    hardLeftL  = PARK_HARD_LEFT_L;

    softRightR = PARK_SOFT_RIGHT_R;
    softRightL = PARK_SOFT_RIGHT_L;

    hardRightR = PARK_HARD_RIGHT_R;
    hardRightL = PARK_HARD_RIGHT_L;
  }
  else {
    rightBase  = RIGHT_BASE;
    leftBase   = LEFT_BASE;

    softLeftR  = SOFT_LEFT_R;
    softLeftL  = SOFT_LEFT_L;

    hardLeftR  = HARD_LEFT_R;
    hardLeftL  = HARD_LEFT_L;

    softRightR = SOFT_RIGHT_R;
    softRightL = SOFT_RIGHT_L;

    hardRightR = HARD_RIGHT_R;
    hardRightL = HARD_RIGHT_L;
  }


  if (L == LOW && M == HIGH && R == LOW) {
    moveMotors(rightBase, leftBase);
    lastTurn = 0;
  }

  else if (L == HIGH && M == HIGH && R == LOW) {
    moveMotors(softLeftR, softLeftL);
    lastTurn = -1;
  }

  else if (L == LOW && M == HIGH && R == HIGH) {
    moveMotors(softRightR, softRightL);
    lastTurn = 1;
  }

  else if (L == HIGH && M == LOW && R == LOW) {
    moveMotors(hardLeftR, hardLeftL);
    lastTurn = -1;
  }

  else if (L == LOW && M == LOW && R == HIGH) {
    moveMotors(hardRightR, hardRightL);
    lastTurn = 1;
  }

  else if (L == LOW && M == LOW && R == LOW) {
    if (lastTurn == -1) {
      moveMotors(hardLeftR, hardLeftL);
    }
    else if (lastTurn == 1) {
      moveMotors(hardRightR, hardRightL);
    }
    else {
      moveMotors(rightBase, leftBase);
    }
  }

  else {
    moveMotors(rightBase, leftBase);
  }
}


// ============================================================
// ULTRASONIC
// ============================================================

bool obstacleDetected() {
  long distance = getDistanceCM();

  Serial.print("Distance: ");
  Serial.println(distance);

  if (distance > 0 && distance <= OBSTACLE_DISTANCE) {
    return true;
  }

  return false;
}


long getDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(5);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  return duration / 58;
}


// ============================================================
// MOTOR CONTROL
// ============================================================

void moveMotors(int rightSpeed, int leftSpeed) {
  digitalWrite(STBY, HIGH);

  rightSpeed = constrain(rightSpeed, 0, 255);
  leftSpeed  = constrain(leftSpeed, 0, 255);

  // Right motor forward
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, rightSpeed);

  // Left motor forward
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  analogWrite(PWMB, leftSpeed);
}


void moveMotorsReverse(int rightSpeed, int leftSpeed) {
  digitalWrite(STBY, HIGH);

  rightSpeed = constrain(rightSpeed, 0, 255);
  leftSpeed  = constrain(leftSpeed, 0, 255);

  // Right motor reverse
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, rightSpeed);

  // Left motor reverse
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, leftSpeed);
}


void stopMotors() {
  digitalWrite(STBY, HIGH);

  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}