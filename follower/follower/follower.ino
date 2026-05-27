#include <SoftwareSerial.h>

// Communication with leader
// Follower receives leader position on D10, sends force on D11
SoftwareSerial linkSerial(10, 11);  // RX=D10, TX=D11

// Follower encoder pins
const byte ENC_A = 2;
const byte ENC_B = 3;

// Force sensor pin
const int FSR_PIN = A0;

// Hapkit motor control pins
const int pwmPin = 5;
const int dirPin = 8;

// Control parameters
const float Kp = 1.05;
const float Kd = 0.06;
const int DEAD_BAND = 10;
const int MIN_PWM = 65;
const int MAX_PWM = 210;

// Absolute command mapping.
// Leader sends L:0 at open and L:1000 at closed.
// Boot with the follower at the closed mechanical position so count 0
// matches closed. Opening should move in the negative encoder direction.
const long LEADER_CMD_OPEN = 0;
const long LEADER_CMD_CLOSED = 1000;
const long FOLLOWER_OPEN_COUNT = -1200;
const long FOLLOWER_CLOSED_COUNT = 0;

// Motion shaping to reduce twitch and overshoot.
const float TARGET_ALPHA = 0.75;
const float TARGET_SLEW_COUNTS_PER_SECOND = 6000.0;
const unsigned long COMMAND_TIMEOUT_MS = 250;

// Direction tuning
bool INVERT_MOTOR_DIRECTION = true;
bool INVERT_FOLLOWER_ENCODER = false;

volatile long followerCount = 0;
volatile byte lastState = 0;

long leaderCommand = LEADER_CMD_OPEN;
long targetFollowerRaw = FOLLOWER_OPEN_COUNT;
float targetFollowerFiltered = FOLLOWER_OPEN_COUNT;
bool receivedLeaderCommand = false;
unsigned long lastLeaderCommandTime = 0;
unsigned long lastControlTime = 0;
long lastFollowerForVelocity = 0;

const int8_t deltaTable[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0
};

// FSR calibration values
const int FSR_NO_PRESS = 1000;
const int FSR_HARD_PRESS = 200;

int fsrRaw = 1000;
float forceLevel = 0.0;

char rxBuffer[32];
byte rxIndex = 0;

long roundedFloatToLong(float value) {
  if (value >= 0.0) {
    return (long)(value + 0.5);
  }

  return (long)(value - 0.5);
}

void updateFollowerEncoder() {
  byte a = digitalRead(ENC_A);
  byte b = digitalRead(ENC_B);

  byte state = (a << 1) | b;
  byte index = (lastState << 2) | state;

  int delta = deltaTable[index];

  if (INVERT_FOLLOWER_ENCODER) {
    followerCount -= delta;
  } else {
    followerCount += delta;
  }

  lastState = state;
}

int readFSRRaw() {
  long sum = 0;
  const int N = 10;

  for (int i = 0; i < N; i++) {
    sum += analogRead(FSR_PIN);
  }

  return sum / N;
}

void updateForceSensor() {
  fsrRaw = readFSRRaw();

  int clippedFSR = constrain(fsrRaw, FSR_HARD_PRESS, FSR_NO_PRESS);

  forceLevel = (float)(FSR_NO_PRESS - clippedFSR) /
               (float)(FSR_NO_PRESS - FSR_HARD_PRESS);

  forceLevel = constrain(forceLevel, 0.0, 1.0);
}

void parseLeaderLine(char *line) {
  // Expected format from leader:
  // L:absoluteCommand
  // example: L:438

  if (line[0] != 'L' || line[1] != ':') return;

  char *end = NULL;
  long parsedCommand = strtol(line + 2, &end, 10);
  if (*end != '\0') return;
  if (parsedCommand < LEADER_CMD_OPEN || parsedCommand > LEADER_CMD_CLOSED) return;

  leaderCommand = parsedCommand;
  targetFollowerRaw = map(
    leaderCommand,
    LEADER_CMD_OPEN,
    LEADER_CMD_CLOSED,
    FOLLOWER_OPEN_COUNT,
    FOLLOWER_CLOSED_COUNT
  );
  targetFollowerRaw = constrain(
    targetFollowerRaw,
    min(FOLLOWER_OPEN_COUNT, FOLLOWER_CLOSED_COUNT),
    max(FOLLOWER_OPEN_COUNT, FOLLOWER_CLOSED_COUNT)
  );
  lastLeaderCommandTime = millis();

  if (!receivedLeaderCommand) {
    targetFollowerFiltered = targetFollowerRaw;
    noInterrupts();
    lastFollowerForVelocity = followerCount;
    interrupts();
    lastControlTime = millis();
    receivedLeaderCommand = true;

    Serial.println("Received first absolute leader command");
  }
}

void readLeaderFromLink() {
  while (linkSerial.available()) {
    char c = linkSerial.read();

    if (c == '\n') {
      rxBuffer[rxIndex] = '\0';
      parseLeaderLine(rxBuffer);
      rxIndex = 0;
    } else if (c != '\r') {
      if (rxIndex < sizeof(rxBuffer) - 1) {
        rxBuffer[rxIndex++] = c;
      }
    }
  }
}

void sendForceToLeader() {
  int forceMilli = (int)(forceLevel * 1000.0);

  linkSerial.print("F:");
  linkSerial.print(fsrRaw);
  linkSerial.print(",");
  linkSerial.println(forceMilli);
}

void setup() {
  Serial.begin(115200);
  linkSerial.begin(38400);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  // No-resistor FSR connection:
  // FSR one side -> A0
  // FSR other side -> GND
  pinMode(FSR_PIN, INPUT_PULLUP);

  pinMode(pwmPin, OUTPUT);
  pinMode(dirPin, OUTPUT);

  analogWrite(pwmPin, 0);

  lastState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);

  attachInterrupt(digitalPinToInterrupt(ENC_A), updateFollowerEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), updateFollowerEncoder, CHANGE);

  Serial.println("Follower teleop + force feedback started");
  Serial.println("Waiting for leader data...");
  Serial.println("Absolute follower control enabled");
  Serial.print("Follower open count = ");
  Serial.println(FOLLOWER_OPEN_COUNT);
  Serial.print("Follower closed count = ");
  Serial.println(FOLLOWER_CLOSED_COUNT);
}

void loop() {
  updateForceSensor();
  readLeaderFromLink();

  unsigned long now = millis();

  if (!receivedLeaderCommand || now - lastLeaderCommandTime > COMMAND_TIMEOUT_MS) {
    analogWrite(pwmPin, 0);
    noInterrupts();
    lastFollowerForVelocity = followerCount;
    interrupts();
    lastControlTime = now;
  } else {
    noInterrupts();
    long currentFollower = followerCount;
    interrupts();

    float dt = (now - lastControlTime) / 1000.0;
    if (dt <= 0.0) dt = 0.001;

    float maxTargetStep = TARGET_SLEW_COUNTS_PER_SECOND * dt;
    float targetStep = targetFollowerRaw - targetFollowerFiltered;
    targetStep = constrain(targetStep, -maxTargetStep, maxTargetStep);
    float slewedTarget = targetFollowerFiltered + targetStep;
    targetFollowerFiltered =
      TARGET_ALPHA * slewedTarget +
      (1.0 - TARGET_ALPHA) * targetFollowerFiltered;

    long targetFollower = roundedFloatToLong(targetFollowerFiltered);
    long error = targetFollower - currentFollower;
    float followerVelocity = (currentFollower - lastFollowerForVelocity) / dt;

    int pwm = 0;

    if (abs(error) > DEAD_BAND) {
      float directionSign = (error > 0) ? 1.0 : -1.0;
      float velocityTowardTarget = followerVelocity * directionSign;
      float pwmCommand = Kp * abs(error) - Kd * velocityTowardTarget;
      pwm = (int)constrain(pwmCommand, 0.0, (float)MAX_PWM);

      if (pwm > 0 && pwm < MIN_PWM) {
        pwm = MIN_PWM;
      }

      pwm = constrain(pwm, 0, MAX_PWM);

      bool direction = (error > 0);

      if (INVERT_MOTOR_DIRECTION) {
        direction = !direction;
      }

      digitalWrite(dirPin, direction ? HIGH : LOW);
      analogWrite(pwmPin, pwm);
    } else {
      analogWrite(pwmPin, 0);
    }

    lastFollowerForVelocity = currentFollower;
    lastControlTime = now;

    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 100) {
      Serial.print("leaderCmd = ");
      Serial.print(leaderCommand);

      Serial.print(" | rawTarget = ");
      Serial.print(targetFollowerRaw);

      Serial.print(" | target = ");
      Serial.print(targetFollower);

      Serial.print(" | follower = ");
      Serial.print(currentFollower);

      Serial.print(" | error = ");
      Serial.print(error);

      Serial.print(" | velocity = ");
      Serial.print(followerVelocity, 1);

      Serial.print(" | pwm = ");
      Serial.print(pwm);

      Serial.print(" | fsrRaw = ");
      Serial.print(fsrRaw);

      Serial.print(" | forceLevel = ");
      Serial.println(forceLevel, 3);

      lastPrint = millis();
    }
  }

  // Send force back to leader at 20 Hz
  static unsigned long lastForceSend = 0;
  if (millis() - lastForceSend >= 50) {
    sendForceToLeader();
    lastForceSend = millis();
  }
}
