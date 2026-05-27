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

// ===============================
// New leader motor calibration
// ===============================
// From your measurement:
const long LEADER_OPEN_COUNT = -370;
const long LEADER_CLOSED_COUNT = 0;

// Send normalized leader command to follower
// open -> 0
// closed -> 1000
const long LEADER_CMD_OPEN = 0;
const long LEADER_CMD_CLOSED = 1000;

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
bool receivedForcePacket = false;

// Smoothed force level
float smoothedForceLevel = 0.0;
const float FORCE_ALPHA = 0.18;

// Haptic feedback tuning
const bool USE_FORCE = true;
const float FORCE_THRESHOLD = 0.02;
const float FORCE_RELEASE_THRESHOLD = 0.008;
const float FORCE_GAIN = 1.05;
const float FORCE_RESPONSE_EXPONENT = 0.40;

const int MIN_FEEDBACK_PWM = 55;
const int MAX_FEEDBACK_PWM = 190;
const float FEEDBACK_PWM_SLEW_PER_SECOND = 700.0;

// Flip this if the leader motor helps your motion instead of resisting it
bool INVERT_FORCE_DIRECTION = true;

// Velocity damping for leader-side haptics.
// If damping makes the oscillation worse, flip INVERT_DAMPING_DIRECTION.
const bool USE_LEADER_DAMPING = true;
const bool DAMPING_CAN_REVERSE_MOTOR = false;
const float LEADER_KD = 0.10;
const int MAX_DAMPING_PWM = 55;
bool INVERT_DAMPING_DIRECTION = false;

// Hapkit geometry parameters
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
float leaderVelocityCountsPerSecond = 0.0;
float feedbackPwmCommand = 0.0;
unsigned long lastFeedbackTime = 0;
unsigned long lastFeedbackCommandTime = 0;
long lastFeedbackLeaderCount = 0;
bool feedbackTimingInitialized = false;
bool forceFeedbackActive = false;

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

long getLeaderCommand(long rawCount) {
  // Clamp raw encoder count to measured physical range
  long clipped = constrain(rawCount, LEADER_OPEN_COUNT, LEADER_CLOSED_COUNT);

  // Map raw count to normalized command
  long cmd = map(
    clipped,
    LEADER_OPEN_COUNT,
    LEADER_CLOSED_COUNT,
    LEADER_CMD_OPEN,
    LEADER_CMD_CLOSED
  );

  return constrain(cmd, LEADER_CMD_OPEN, LEADER_CMD_CLOSED);
}

float getLeaderNormalized(long rawCount) {
  long clipped = constrain(rawCount, LEADER_OPEN_COUNT, LEADER_CLOSED_COUNT);

  float normalized =
    (float)(clipped - LEADER_OPEN_COUNT) /
    (float)(LEADER_CLOSED_COUNT - LEADER_OPEN_COUNT);

  return constrain(normalized, 0.0, 1.0);
}

void parseForceLine(char *line) {
  // Expected format from follower:
  // F:fsrRaw,forceMilli
  // example: F:650,438

  if (line[0] != 'F' || line[1] != ':') return;

  char *comma = strchr(line, ',');
  if (comma == NULL) return;

  *comma = '\0';

  char *fsrEnd = NULL;
  char *forceEnd = NULL;
  long parsedFsrRaw = strtol(line + 2, &fsrEnd, 10);
  long parsedForceMilli = strtol(comma + 1, &forceEnd, 10);
  if (*fsrEnd != '\0' || *forceEnd != '\0') return;

  followerFsrRaw = constrain(parsedFsrRaw, 0, 1023);
  int forceMilli = constrain(parsedForceMilli, 0, 1000);

  followerForceLevel = forceMilli / 1000.0;
  followerForceLevel = constrain(followerForceLevel, 0.0, 1.0);
  receivedForcePacket = true;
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

void stopForceFeedback() {
  analogWrite(pwmPin, 0);
  feedbackPWM = 0;
  feedbackDuty = 0.0;
  motorTorqueCmd = 0.0;
  handleForceCmd = 0.0;
  feedbackPwmCommand = 0.0;
  lastFeedbackCommandTime = millis();
  forceFeedbackActive = false;
}

void applySignedMotorCommand(float signedPwm) {
  int pwm = (int)constrain(fabs(signedPwm), 0.0, (float)MAX_FEEDBACK_PWM);

  if (pwm <= 0) {
    analogWrite(pwmPin, 0);
    feedbackPWM = 0;
    return;
  }

  digitalWrite(dirPin, signedPwm >= 0.0 ? HIGH : LOW);
  analogWrite(pwmPin, pwm);
  feedbackPWM = pwm;
}

void updateLeaderVelocity(long rawCount) {
  unsigned long now = millis();

  if (!feedbackTimingInitialized) {
    lastFeedbackLeaderCount = rawCount;
    lastFeedbackTime = now;
    leaderVelocityCountsPerSecond = 0.0;
    feedbackTimingInitialized = true;
    return;
  }

  float dt = (now - lastFeedbackTime) / 1000.0;
  if (dt <= 0.0) dt = 0.001;

  float measuredVelocity = (rawCount - lastFeedbackLeaderCount) / dt;
  leaderVelocityCountsPerSecond =
    0.25 * measuredVelocity +
    0.75 * leaderVelocityCountsPerSecond;

  lastFeedbackLeaderCount = rawCount;
  lastFeedbackTime = now;
}

void applyForceFeedback(long rawCount) {
  updateLeaderVelocity(rawCount);

  if (!USE_FORCE) {
    stopForceFeedback();
    smoothedForceLevel = 0.0;
    return;
  }

  if (!receivedForcePacket) {
    stopForceFeedback();
    return;
  }

  // Smooth received force level
  smoothedForceLevel =
    FORCE_ALPHA * followerForceLevel +
    (1.0 - FORCE_ALPHA) * smoothedForceLevel;

  feedbackDuty = 0.0;
  motorTorqueCmd = 0.0;
  handleForceCmd = 0.0;

  if (forceFeedbackActive) {
    if (smoothedForceLevel < FORCE_RELEASE_THRESHOLD) {
      stopForceFeedback();
      return;
    }
  } else if (smoothedForceLevel > FORCE_THRESHOLD) {
    forceFeedbackActive = true;
  }

  if (forceFeedbackActive) {
    float forceCommand =
      (smoothedForceLevel - FORCE_THRESHOLD) /
      (1.0 - FORCE_THRESHOLD);
    forceCommand = constrain(forceCommand, 0.0, 1.0);
    forceCommand = pow(forceCommand, FORCE_RESPONSE_EXPONENT);
    forceCommand = constrain(forceCommand * FORCE_GAIN, 0.0, 1.0);

    float targetForcePwm = forceCommand * MAX_FEEDBACK_PWM;

    if (targetForcePwm > 0.0 && targetForcePwm < MIN_FEEDBACK_PWM) {
      targetForcePwm = MIN_FEEDBACK_PWM;
    }

    unsigned long now = millis();
    float dt = (now - lastFeedbackCommandTime) / 1000.0;
    if (dt <= 0.0) dt = 0.001;
    lastFeedbackCommandTime = now;

    float maxStep = FEEDBACK_PWM_SLEW_PER_SECOND * dt;
    float pwmStep = targetForcePwm - feedbackPwmCommand;
    pwmStep = constrain(pwmStep, -maxStep, maxStep);
    feedbackPwmCommand += pwmStep;

    float forceSign = INVERT_FORCE_DIRECTION ? 1.0 : -1.0;
    float signedPwm = forceSign * feedbackPwmCommand;

    if (USE_LEADER_DAMPING) {
      float dampingPwm =
        constrain(
          LEADER_KD * fabs(leaderVelocityCountsPerSecond),
          0.0,
          (float)MAX_DAMPING_PWM
        );
      float dampingSign = leaderVelocityCountsPerSecond >= 0.0 ? -1.0 : 1.0;

      if (INVERT_DAMPING_DIRECTION) {
        dampingSign = -dampingSign;
      }

      float dampingSignedPwm = dampingSign * dampingPwm;

      if (DAMPING_CAN_REVERSE_MOTOR) {
        signedPwm += dampingSignedPwm;
      } else {
        float velocityAlongForce =
          leaderVelocityCountsPerSecond * forceSign;

        if (velocityAlongForce > 0.0) {
          float dampedMagnitude =
            constrain(
              feedbackPwmCommand - dampingPwm,
              0.0,
              (float)MAX_FEEDBACK_PWM
            );
          signedPwm = forceSign * dampedMagnitude;
        }
      }
    }

    applySignedMotorCommand(signedPwm);

    // Estimate commanded duty
    feedbackDuty = feedbackPWM / 255.0;

    // Estimate commanded motor torque
    motorTorqueCmd = MOTOR_TORQUE_CONSTANT_MODEL * feedbackDuty * feedbackDuty;

    // Estimate handle force:
    // Tp = F_handle * rh * rp / rs
    // F_handle = Tp * rs / (rh * rp)
    handleForceCmd = motorTorqueCmd * rs / (rh * rp);
  } else {
    stopForceFeedback();
  }
}

void setup() {
  Serial.begin(115200);
  linkSerial.begin(38400);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  pinMode(pwmPin, OUTPUT);
  pinMode(dirPin, OUTPUT);

  analogWrite(pwmPin, 0);

  lastState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);

  attachInterrupt(digitalPinToInterrupt(ENC_A), updateLeaderEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), updateLeaderEncoder, CHANGE);

  Serial.println("Leader haptic teleop started");
  Serial.println("New leader calibration:");
  Serial.print("Open count = ");
  Serial.println(LEADER_OPEN_COUNT);
  Serial.print("Closed count = ");
  Serial.println(LEADER_CLOSED_COUNT);
}

void loop() {
  // 1. Receive force from follower
  readForceFromFollower();

  // 2. Read leader raw encoder position
  noInterrupts();
  long rawCount = leaderCount;
  interrupts();

  // 3. Convert leader raw count to normalized command
  long leaderCmd = getLeaderCommand(rawCount);
  float leaderNorm = getLeaderNormalized(rawCount);

  // 4. Send normalized leader position to follower
  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 10) {
    linkSerial.print("L:");
    linkSerial.println(leaderCmd);
    lastSend = millis();
  }

  // 5. Apply force feedback to leader motor
  applyForceFeedback(rawCount);

  // 6. Print debug info
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    Serial.print("rawLeaderCount = ");
    Serial.print(rawCount);

    Serial.print(" | leaderCmd = ");
    Serial.print(leaderCmd);

    Serial.print(" | leaderNorm = ");
    Serial.print(leaderNorm, 3);

    Serial.print(" | fsrRaw = ");
    Serial.print(followerFsrRaw);

    Serial.print(" | forceLevel = ");
    Serial.print(followerForceLevel, 3);

    Serial.print(" | smoothForceLevel = ");
    Serial.print(smoothedForceLevel, 3);

    Serial.print(" | feedbackPWM = ");
    Serial.print(feedbackPWM);

    Serial.print(" | forceActive = ");
    Serial.print(forceFeedbackActive);

    Serial.print(" | leaderVelocity = ");
    Serial.print(leaderVelocityCountsPerSecond, 1);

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
