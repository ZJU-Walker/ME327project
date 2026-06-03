#include <SoftwareSerial.h>
#include <math.h>

// Leader receives force on D10, sends position on D11
SoftwareSerial linkSerial(10, 11);  // RX=D10, TX=D11

// Leader encoder pins
const byte ENC_A = 2;
const byte ENC_B = 3;

// Leader Hapkit motor pins
const int pwmPin = 5;
const int dirPin = 8;

// Leader motor calibration 
const long LEADER_OPEN_COUNT = -370;
const long LEADER_CLOSED_COUNT = -100;

// Send normalized leader command to follower
// open -> 0
// closed -> 1000
const long LEADER_CMD_OPEN = 0;
const long LEADER_CMD_CLOSED = 1000;
const int LEADER_SEND_DEADBAND_COUNTS = 2;

// Logging modes.
const bool CSV_LOGGING = true;
const bool PLOTTER_MODE = false;
const unsigned long LOG_INTERVAL_MS = 100;
const long FOLLOWER_LOG_OPEN_COUNT = -1200;
const long FOLLOWER_LOG_CLOSED_COUNT = 0;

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
bool followerContact = false;
bool receivedForcePacket = false;
long followerCountRemote = 0;
long followerTargetRemote = 0;
long followerErrorRemote = 0;
int followerPwmRemote = 0;

// Virtual wall haptic feedback tuning
const bool USE_FORCE = false;
const int WALL_DEADBAND_COUNTS = 0;
const int WALL_RELEASE_OPEN_COUNTS = 25;
const byte WALL_CONTACT_CONFIRM_COUNT = 3;
const byte WALL_NO_CONTACT_RELEASE_COUNT = 20;
const float WALL_CONTACT_LATENCY_COMP_MS = 35.0;
const float WALL_KP = 4.0;
const float WALL_KD = 0.55;
const int MIN_WALL_PWM = 120;
const int MAX_WALL_PWM = 255;
bool INVERT_FORCE_DIRECTION = true;

// Hapkit geometry parameters
const double rh = 0.090;  // handle radius [m]
const double rp = 0.009;  // motor pulley radius [m]
const double rs = 0.070;  // sector pulley radius [m]

// Hapkit motor model:
const double MOTOR_TORQUE_CONSTANT_MODEL = 0.0183;

int feedbackPWM = 0;
double feedbackDuty = 0.0;
double motorTorqueCmd = 0.0;  // estimated motor pulley torque [N*m]
double handleForceCmd = 0.0;  // estimated handle force [N]
float leaderVelocityCountsPerSecond = 0.0;
unsigned long lastFeedbackTime = 0;
long lastFeedbackLeaderCount = 0;
bool feedbackTimingInitialized = false;
bool virtualWallActive = false;
long virtualWallCount = 0;
byte wallContactStreak = 0;
byte wallNoContactStreak = 0;
long heldCommandRawCount = LEADER_CLOSED_COUNT;
bool heldCommandInitialized = false;

char rxBuffer[64];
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

float getFollowerNormalized(long rawCount) {
  long clipped = constrain(rawCount, FOLLOWER_LOG_OPEN_COUNT, FOLLOWER_LOG_CLOSED_COUNT);

  float normalized =
    (float)(clipped - FOLLOWER_LOG_OPEN_COUNT) /
    (float)(FOLLOWER_LOG_CLOSED_COUNT - FOLLOWER_LOG_OPEN_COUNT);

  return constrain(normalized, 0.0, 1.0);
}

void parseForceLine(char *line) {

  if (line[0] != 'F' || line[1] != ':') return;

  char *comma = strchr(line, ',');
  if (comma == NULL) return;

  *comma = '\0';

  char *fsrEnd = NULL;
  long parsedFsrRaw = strtol(line + 2, &fsrEnd, 10);
  if (*fsrEnd != '\0') return;

  char *contactField = comma + 1;
  char *nextComma = strchr(contactField, ',');
  if (nextComma != NULL) *nextComma = '\0';

  char *contactEnd = NULL;
  long parsedContact = strtol(contactField, &contactEnd, 10);
  if (*contactEnd != '\0') return;

  followerFsrRaw = constrain(parsedFsrRaw, 0, 1023);
  int contactValue = constrain(parsedContact, 0, 1);

  followerContact = (contactValue == 1);

  if (nextComma != NULL) {
    char *followerField = nextComma + 1;
    char *targetComma = strchr(followerField, ',');
    if (targetComma != NULL) {
      *targetComma = '\0';
      char *targetField = targetComma + 1;
      char *errorComma = strchr(targetField, ',');
      if (errorComma != NULL) {
        *errorComma = '\0';
        char *errorField = errorComma + 1;
        char *pwmComma = strchr(errorField, ',');
        if (pwmComma != NULL) {
          *pwmComma = '\0';
          char *pwmField = pwmComma + 1;

          followerCountRemote = strtol(followerField, NULL, 10);
          followerTargetRemote = strtol(targetField, NULL, 10);
          followerErrorRemote = strtol(errorField, NULL, 10);
          followerPwmRemote = (int)strtol(pwmField, NULL, 10);
        }
      }
    }
  }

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
}

void clearVirtualWall() {
  virtualWallActive = false;
  wallContactStreak = 0;
  wallNoContactStreak = 0;
  stopForceFeedback();
}

void applySignedMotorCommand(float signedPwm) {
  int pwm = (int)constrain(fabs(signedPwm), 0.0, (float)MAX_WALL_PWM);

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
    0.60 * measuredVelocity +
    0.40 * leaderVelocityCountsPerSecond;

  lastFeedbackLeaderCount = rawCount;
  lastFeedbackTime = now;
}

void applyForceFeedback(long rawCount) {
  updateLeaderVelocity(rawCount);

  if (!USE_FORCE) {
    clearVirtualWall();
    return;
  }

  if (!receivedForcePacket) {
    stopForceFeedback();
    return;
  }

  feedbackDuty = 0.0;
  motorTorqueCmd = 0.0;
  handleForceCmd = 0.0;

  if (followerContact) {
    if (wallContactStreak < 255) wallContactStreak++;
    wallNoContactStreak = 0;
  } else {
    if (wallNoContactStreak < 255) wallNoContactStreak++;
    wallContactStreak = 0;
  }

  if (!virtualWallActive && wallContactStreak >= WALL_CONTACT_CONFIRM_COUNT) {
    float closingVelocity =
      leaderVelocityCountsPerSecond > 0.0 ? leaderVelocityCountsPerSecond : 0.0;
    long latencyCompCounts =
      (long)(closingVelocity * WALL_CONTACT_LATENCY_COMP_MS / 1000.0);
    virtualWallCount = rawCount - latencyCompCounts;
    virtualWallCount = constrain(virtualWallCount, LEADER_OPEN_COUNT, LEADER_CLOSED_COUNT);
    virtualWallActive = true;
  } else if (
    virtualWallActive &&
    (
      rawCount < virtualWallCount - WALL_RELEASE_OPEN_COUNTS ||
      wallNoContactStreak >= WALL_NO_CONTACT_RELEASE_COUNT
    )
  ) {
    clearVirtualWall();
    return;
  }

  long penetrationCounts = rawCount - virtualWallCount;

  if (virtualWallActive && penetrationCounts > WALL_DEADBAND_COUNTS) {
    float closingVelocity =
      leaderVelocityCountsPerSecond > 0.0 ? leaderVelocityCountsPerSecond : 0.0;
    float pwmCommand =
      WALL_KP * (penetrationCounts - WALL_DEADBAND_COUNTS) +
      WALL_KD * closingVelocity;
    pwmCommand = constrain(pwmCommand, 0.0, (float)MAX_WALL_PWM);

    if (pwmCommand > 0.0 && pwmCommand < MIN_WALL_PWM) {
      pwmCommand = MIN_WALL_PWM;
    }

    float wallSign = INVERT_FORCE_DIRECTION ? 1.0 : -1.0;
    float signedPwm = wallSign * pwmCommand;

    applySignedMotorCommand(signedPwm);

    feedbackDuty = feedbackPWM / 255.0;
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

  if (PLOTTER_MODE) {
    Serial.println("leader_norm follower_norm contact wall feedback_scaled");
  } else if (CSV_LOGGING) {
    Serial.println("time_ms,leader_raw,leader_cmd,leader_norm,follower_raw,follower_norm,follower_target,follower_error,follower_pwm,fsr_raw,contact,wall_active,wall_count,penetration,feedback_pwm");
  } else {
    Serial.println("Leader haptic teleop started");
    Serial.println("New leader calibration:");
    Serial.print("Open count = ");
    Serial.println(LEADER_OPEN_COUNT);
    Serial.print("Closed count = ");
    Serial.println(LEADER_CLOSED_COUNT);
  }
}

void loop() {

  readForceFromFollower();

  noInterrupts();
  long rawCount = leaderCount;
  interrupts();

  applyForceFeedback(rawCount);

  long commandRawCount = rawCount;
  if (virtualWallActive && rawCount > virtualWallCount) {
    commandRawCount = virtualWallCount;
  }

  if (!heldCommandInitialized) {
    heldCommandRawCount = commandRawCount;
    heldCommandInitialized = true;
  } else if (abs(commandRawCount - heldCommandRawCount) >= LEADER_SEND_DEADBAND_COUNTS) {
    heldCommandRawCount = commandRawCount;
  }

  long leaderCmd = getLeaderCommand(heldCommandRawCount);
  float leaderNorm = getLeaderNormalized(heldCommandRawCount);

  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 10) {
    linkSerial.print("L:");
    linkSerial.println(leaderCmd);
    lastSend = millis();
  }

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= LOG_INTERVAL_MS) {
    if (PLOTTER_MODE) {
      Serial.print("leader_norm:");
      Serial.print(leaderNorm, 5);
      Serial.print(" follower_norm:");
      Serial.print(getFollowerNormalized(followerCountRemote), 5);
      Serial.print(" contact:");
      Serial.print(followerContact ? 1 : 0);
      Serial.print(" wall:");
      Serial.print(virtualWallActive ? 1 : 0);
      Serial.print(" feedback_scaled:");
      Serial.println(feedbackPWM / 255.0, 5);

      lastPrint = millis();
      return;
    }

    if (CSV_LOGGING) {
      Serial.print(millis());
      Serial.print(",");
      Serial.print(rawCount);
      Serial.print(",");
      Serial.print(leaderCmd);
      Serial.print(",");
      Serial.print(leaderNorm, 5);
      Serial.print(",");
      Serial.print(followerCountRemote);
      Serial.print(",");
      Serial.print(getFollowerNormalized(followerCountRemote), 5);
      Serial.print(",");
      Serial.print(followerTargetRemote);
      Serial.print(",");
      Serial.print(followerErrorRemote);
      Serial.print(",");
      Serial.print(followerPwmRemote);
      Serial.print(",");
      Serial.print(followerFsrRaw);
      Serial.print(",");
      Serial.print(followerContact ? 1 : 0);
      Serial.print(",");
      Serial.print(virtualWallActive ? 1 : 0);
      Serial.print(",");
      Serial.print(virtualWallCount);
      Serial.print(",");
      Serial.print(rawCount - virtualWallCount);
      Serial.print(",");
      Serial.println(feedbackPWM);

      lastPrint = millis();
      return;
    }

    Serial.print("rawLeaderCount = ");
    Serial.print(rawCount);

    Serial.print(" | leaderCmd = ");
    Serial.print(leaderCmd);

    Serial.print(" | commandRaw = ");
    Serial.print(commandRawCount);

    Serial.print(" | heldCommandRaw = ");
    Serial.print(heldCommandRawCount);

    Serial.print(" | leaderNorm = ");
    Serial.print(leaderNorm, 3);

    Serial.print(" | fsrRaw = ");
    Serial.print(followerFsrRaw);

    Serial.print(" | contact = ");
    Serial.print(followerContact);

    Serial.print(" | wallActive = ");
    Serial.print(virtualWallActive);

    Serial.print(" | contactStreak = ");
    Serial.print(wallContactStreak);

    Serial.print(" | noContactStreak = ");
    Serial.print(wallNoContactStreak);

    Serial.print(" | wallCount = ");
    Serial.print(virtualWallCount);

    Serial.print(" | penetration = ");
    Serial.print(rawCount - virtualWallCount);

    Serial.print(" | feedbackPWM = ");
    Serial.print(feedbackPWM);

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
