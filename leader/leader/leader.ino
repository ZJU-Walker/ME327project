#include <SoftwareSerial.h>
#include <math.h>

// Communication with follower
// Leader receives force on D10, sends position on D11
SoftwareSerial linkSerial(10, 11);  // RX=D10, TX=D11

// Leader encoder pins
const byte ENC_A = 2;
const byte ENC_B = 3;

// Leader Hapkit motor pins
const int pwmPin = 5;
const int dirPin = 8;

// Encoder state
volatile long leaderCount = 0;
volatile byte lastState = 0;

const int8_t deltaTable[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0
};

// Force feedback variables received from follower
int followerFsrRaw = 1000;
float followerForceLevel = 0.0;  // 0.0 to 1.0

// Smoothed force level
float smoothedForceLevel = 0.0;
const float FORCE_ALPHA = 0.2;

// Haptic feedback tuning
const float FORCE_THRESHOLD = 0.05;

const int MIN_FEEDBACK_PWM = 70;
const int MAX_FEEDBACK_PWM = 240;

// Flip this if the leader motor helps your motion instead of resisting it
bool INVERT_FORCE_DIRECTION = true;

// Hapkit geometry parameters
// Same style as your Hapkit template
const double rh = 0.090;  // handle radius [m]
const double rp = 0.009;  // motor pulley radius [m]
const double rs = 0.070;  // sector pulley radius [m]

// Hapkit motor model:
// duty = sqrt(abs(Tp) / 0.0183)
// so Tp = 0.0183 * duty^2
const double MOTOR_TORQUE_CONSTANT_MODEL = 0.0183;

int feedbackPWM = 0;
double feedbackDuty = 0.0;
double motorTorqueCmd = 0.0;  // estimated motor pulley torque [N*m]
double handleForceCmd = 0.0;  // estimated handle force [N]

char rxBuffer[32];
byte rxIndex = 0;

void updateLeaderEncoder() {
  byte a = digitalRead(ENC_A);
  byte b = digitalRead(ENC_B);

  byte state = (a << 1) | b;
  byte index = (lastState << 2) | state;

  leaderCount += deltaTable[index];
  lastState = state;
}

void parseForceLine(char *line) {
  // Expected format from follower:
  // F:fsrRaw,forceMilli
  // example: F:650,438

  if (line[0] != 'F' || line[1] != ':') return;

  char *comma = strchr(line, ',');
  if (comma == NULL) return;

  *comma = '\0';

  followerFsrRaw = atoi(line + 2);
  int forceMilli = atoi(comma + 1);

  followerForceLevel = forceMilli / 1000.0;
  followerForceLevel = constrain(followerForceLevel, 0.0, 1.0);
}

void readForceFromFollower() {
  while (linkSerial.available()) {
    char c = linkSerial.read();

    if (c == '\n') {
      rxBuffer[rxIndex] = '\0';
      parseForceLine(rxBuffer);
      rxIndex = 0;
    } else if (c != '\r') {
      if (rxIndex < sizeof(rxBuffer) - 1) {
        rxBuffer[rxIndex++] = c;
      }
    }
  }
}

void applyForceFeedback() {
  // Smooth received force level
  smoothedForceLevel =
    FORCE_ALPHA * followerForceLevel +
    (1.0 - FORCE_ALPHA) * smoothedForceLevel;

  feedbackPWM = 0;
  feedbackDuty = 0.0;
  motorTorqueCmd = 0.0;
  handleForceCmd = 0.0;

  if (smoothedForceLevel > FORCE_THRESHOLD) {
    feedbackPWM = (int)(smoothedForceLevel * MAX_FEEDBACK_PWM);

    if (feedbackPWM > 0 && feedbackPWM < MIN_FEEDBACK_PWM) {
      feedbackPWM = MIN_FEEDBACK_PWM;
    }

    feedbackPWM = constrain(feedbackPWM, 0, MAX_FEEDBACK_PWM);

    // Direction should resist your hand
    digitalWrite(dirPin, INVERT_FORCE_DIRECTION ? HIGH : LOW);
    analogWrite(pwmPin, feedbackPWM);

    // Estimate commanded duty
    feedbackDuty = feedbackPWM / 255.0;

    // Estimate commanded motor torque using Hapkit model
    motorTorqueCmd = MOTOR_TORQUE_CONSTANT_MODEL * feedbackDuty * feedbackDuty;

    // Estimate handle force:
    // Tp = F_handle * rh * rp / rs
    // F_handle = Tp * rs / (rh * rp)
    handleForceCmd = motorTorqueCmd * rs / (rh * rp);
  } else {
    analogWrite(pwmPin, 0);
  }
}

void setup() {
  Serial.begin(115200);
  linkSerial.begin(9600);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  pinMode(pwmPin, OUTPUT);
  pinMode(dirPin, OUTPUT);

  analogWrite(pwmPin, 0);

  lastState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);

  attachInterrupt(digitalPinToInterrupt(ENC_A), updateLeaderEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), updateLeaderEncoder, CHANGE);

  Serial.println("Leader haptic teleop started");
}

void loop() {
  // 1. Receive force from follower
  readForceFromFollower();

  // 2. Read leader position
  noInterrupts();
  long count = leaderCount;
  interrupts();

  // 3. Send leader position to follower
  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 50) {
    linkSerial.print("L:");
    linkSerial.println(count);
    lastSend = millis();
  }

  // 4. Apply force feedback to leader motor
  applyForceFeedback();

  // 5. Print debug info
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    Serial.print("leaderCount = ");
    Serial.print(count);

    Serial.print(" | fsrRaw = ");
    Serial.print(followerFsrRaw);

    Serial.print(" | forceLevel = ");
    Serial.print(followerForceLevel, 3);

    Serial.print(" | smoothForceLevel = ");
    Serial.print(smoothedForceLevel, 3);

    Serial.print(" | feedbackPWM = ");
    Serial.print(feedbackPWM);

    Serial.print(" | duty = ");
    Serial.print(feedbackDuty, 3);

    Serial.print(" | motorTorqueCmd = ");
    Serial.print(motorTorqueCmd, 5);
    Serial.print(" Nm");

    Serial.print(" | handleForceCmd = ");
    Serial.print(handleForceCmd, 3);
    Serial.println(" N");

    lastPrint = millis();
  }
}