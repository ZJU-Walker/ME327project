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
float Kp = 1.5;
const int DEAD_BAND = 8;
const int MIN_PWM = 90;
const int MAX_PWM = 225;

// Direction tuning
bool INVERT_MOTOR_DIRECTION = false;
bool INVERT_FOLLOWER_ENCODER = false;

// Scale between leader and follower encoder counts
float FOLLOWER_PER_LEADER = -1.5;

volatile long followerCount = 0;
volatile byte lastState = 0;

long leaderCount = 0;

bool initialized = false;
long leaderZero = 0;
long followerZero = 0;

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
  // L:count
  // example: L:1234

  if (line[0] != 'L' || line[1] != ':') return;

  leaderCount = atol(line + 2);

  if (!initialized) {
    noInterrupts();
    long currentFollower = followerCount;
    interrupts();

    leaderZero = leaderCount;
    followerZero = currentFollower;
    initialized = true;

    Serial.println("Initialized zero positions");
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
  linkSerial.begin(9600);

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
}

void loop() {
  updateForceSensor();
  readLeaderFromLink();

  if (!initialized) {
    analogWrite(pwmPin, 0);
  } else {
    noInterrupts();
    long currentFollower = followerCount;
    interrupts();

    long leaderDelta = leaderCount - leaderZero;
    long targetFollower = followerZero + (long)(leaderDelta * FOLLOWER_PER_LEADER);

    long error = targetFollower - currentFollower;

    int pwm = 0;

    if (abs(error) > DEAD_BAND) {
      pwm = (int)(Kp * abs(error));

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

    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 100) {
      Serial.print("leader = ");
      Serial.print(leaderCount);

      Serial.print(" | target = ");
      Serial.print(targetFollower);

      Serial.print(" | follower = ");
      Serial.print(currentFollower);

      Serial.print(" | error = ");
      Serial.print(error);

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