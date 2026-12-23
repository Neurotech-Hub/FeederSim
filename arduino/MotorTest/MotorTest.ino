// 28BYJ-48 motor test over the USB serial monitor.
//
// Driver: ULN2003. Connect IN1-IN4 to the pins below, 5 V, and GND.
// Default drive energizes 2 coils and is 1024 steps per output revolution.
// coils 1 uses one coil at a time. Both modes are 1024 steps/rev.
// Default speed is 500 steps/sec, about 29 rpm at 1024 steps/rev.
// Default direction is -1.
//
// Open the serial monitor at 115200 baud with newline endings, then send:
//   start
//   stop
//   direction 1
//   direction -1
//   speed 500
//   coils 2
//   reverse 4 0.5
//   agit 1
//   agit 2
//   agit 3
//   agit 4
//   agit 5
//   agit off
//   help
//
// reverse every_s for_s runs in the set direction for every_s seconds, then
// reverses for for_s seconds so the load can resettle and clean. If either
// value is 0, timed reverse is off.
//
// agit 1-5 starts one of five shake patterns. agit off stops the shake and
// releases the motor. Each pattern pauses at the turn so the motor can reverse.
//   1  fast twitch: 16 steps at 650 steps/sec, 3 ms turn pause
//   2  short shake: 28 steps at 550 steps/sec, 6 ms turn pause
//   3  drum rock: 80 steps at 450 steps/sec, 8 ms turn pause
//   4  full-step punch: 24 steps at 280 steps/sec, 8 ms turn pause
//   5  slam: 48 steps at 700 steps/sec, 40 ms hold at each turn
//
// stop releases all four coils so the motor is unpowered.

const int PIN_IN1 = 8;
const int PIN_IN2 = 9;
const int PIN_IN3 = 10;
const int PIN_IN4 = 11;

const int STEPS_PER_REV = 1024;
const float DEFAULT_STEPS_PER_SEC = 500.0;

const byte ONE_COIL[4] = {
  0b1000,
  0b0100,
  0b0010,
  0b0001
};

const byte TWO_COIL[4] = {
  0b1100,
  0b0110,
  0b0011,
  0b1001
};

enum MotorMode {
  MODE_STOPPED,
  MODE_RUN,
  MODE_AGIT
};

MotorMode mode = MODE_STOPPED;
int direction = -1;
int coilCount = 2;
float stepsPerSec = DEFAULT_STEPS_PER_SEC;
float reverseEverySeconds = 0.0;
float reverseForSeconds = 0.0;
bool reverseActive = false;
int agitMode = 0;
int agitStroke = 2;
int agitStepSize = 1;
float agitSpeed = 1200.0;
unsigned int agitHoldMs = 0;
bool agitHolding = false;
unsigned long agitHoldUntilMs = 0;

int phase = 0;
unsigned long lastStepUs = 0;
unsigned long segmentStartMs = 0;
int agitRemaining = 0;
int agitSign = 1;

char line[64];
byte lineLen = 0;

void setup() {
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  releaseMotor();

  Serial.begin(115200);
  while (!Serial && millis() < 2000) {
  }

  Serial.println(F("28BYJ-48 MotorTest"));
  printHelp();
  printStatus();
}

void loop() {
  readSerial();
  updateReverse();
  updateMotion();
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      line[lineLen] = '\0';
      if (lineLen > 0) {
        handleLine(line);
      }
      lineLen = 0;
      continue;
    }
    if (lineLen + 1 < sizeof(line)) {
      line[lineLen++] = c;
    }
  }
}

void handleLine(char *text) {
  char *command = strtok(text, " \t");
  if (command == NULL) {
    return;
  }
  lower(command);

  if (strcmp(command, "help") == 0 || strcmp(command, "?") == 0) {
    printHelp();
    return;
  }
  if (strcmp(command, "status") == 0) {
    printStatus();
    return;
  }
  if (strcmp(command, "start") == 0) {
    startRun();
    return;
  }
  if (strcmp(command, "stop") == 0) {
    stopMotor();
    Serial.println(F("stopped, coils released"));
    return;
  }
  if (strcmp(command, "direction") == 0) {
    setDirection(strtok(NULL, " \t"));
    return;
  }
  if (strcmp(command, "speed") == 0) {
    setSpeed(strtok(NULL, " \t"));
    return;
  }
  if (strcmp(command, "coils") == 0) {
    setCoils(strtok(NULL, " \t"));
    return;
  }
  if (strcmp(command, "reverse") == 0) {
    char *everyValue = strtok(NULL, " \t");
    char *forValue = strtok(NULL, " \t");
    setReverse(everyValue, forValue);
    return;
  }
  if (strcmp(command, "agit") == 0) {
    char *first = strtok(NULL, " \t");
    char *second = strtok(NULL, " \t");
    setAgit(first, second);
    return;
  }

  Serial.print(F("unknown command: "));
  Serial.println(command);
  printHelp();
}

void startRun() {
  mode = MODE_RUN;
  reverseActive = false;
  segmentStartMs = millis();
  lastStepUs = micros();
  Serial.println(F("running"));
  printStatus();
}

void stopMotor() {
  mode = MODE_STOPPED;
  reverseActive = false;
  agitMode = 0;
  agitRemaining = 0;
  agitHolding = false;
  releaseMotor();
}

void setDirection(char *value) {
  if (value == NULL) {
    Serial.println(F("usage: direction 1   or   direction -1"));
    return;
  }
  int next = atoi(value);
  if (next != 1 && next != -1) {
    Serial.println(F("direction must be 1 or -1"));
    return;
  }
  direction = next;
  agitSign = direction;
  reverseActive = false;
  segmentStartMs = millis();
  Serial.print(F("direction "));
  Serial.println(direction);
}

void setSpeed(char *value) {
  if (value == NULL) {
    Serial.print(F("speed "));
    Serial.print(stepsPerSec, 1);
    Serial.println(F(" steps/sec"));
    return;
  }
  float next = atof(value);
  if (next < 1.0 || next > 1200.0) {
    Serial.println(F("speed must be 1 to 1200 steps/sec"));
    return;
  }
  stepsPerSec = next;
  Serial.print(F("speed "));
  Serial.print(stepsPerSec, 1);
  Serial.print(F(" steps/sec, about "));
  Serial.print(stepsPerSec * 60.0 / STEPS_PER_REV, 2);
  Serial.println(F(" rpm"));
}

void setCoils(char *value) {
  if (value == NULL) {
    Serial.print(F("coils "));
    Serial.println(coilCount);
    return;
  }
  int next = atoi(value);
  if (next != 1 && next != 2) {
    Serial.println(F("coils must be 1 or 2"));
    return;
  }
  coilCount = next;
  if (mode != MODE_STOPPED) {
    writeCoils(coilPattern());
  }
  Serial.print(F("coils "));
  Serial.println(coilCount);
}

bool reverseEnabled() {
  return reverseEverySeconds > 0.0 && reverseForSeconds > 0.0;
}

void setReverse(char *everyValue, char *forValue) {
  if (everyValue == NULL && forValue == NULL) {
    Serial.print(F("reverse "));
    Serial.print(reverseEverySeconds, 2);
    Serial.print(F(" "));
    Serial.println(reverseForSeconds, 2);
    return;
  }
  if (everyValue == NULL || forValue == NULL) {
    Serial.println(F("usage: reverse every_s for_s"));
    return;
  }
  float everySeconds = atof(everyValue);
  float forSeconds = atof(forValue);
  if (everySeconds < 0.0 || forSeconds < 0.0) {
    Serial.println(F("reverse times must be 0 or greater"));
    return;
  }
  reverseEverySeconds = everySeconds;
  reverseForSeconds = forSeconds;
  reverseActive = false;
  segmentStartMs = millis();
  Serial.print(F("reverse "));
  Serial.print(reverseEverySeconds, 2);
  Serial.print(F(" "));
  Serial.print(reverseForSeconds, 2);
  if (!reverseEnabled()) {
    Serial.print(F("  off"));
  }
  Serial.println();
}

void setAgit(char *first, char *second) {
  if (first != NULL) {
    lower(first);
  }
  if (first != NULL && strcmp(first, "off") == 0) {
    stopMotor();
    Serial.println(F("agitation stopped, coils released"));
    return;
  }
  if (first == NULL || second != NULL) {
    Serial.println(F("usage: agit 1-5   or   agit off"));
    return;
  }

  int nextMode = atoi(first);
  if (nextMode < 1 || nextMode > 5) {
    Serial.println(F("usage: agit 1-5   or   agit off"));
    return;
  }

  agitMode = nextMode;
  agitStepSize = 1;
  if (agitMode == 1) {
    agitStroke = 16;
    agitSpeed = 650.0;
    agitHoldMs = 3;
  } else if (agitMode == 2) {
    agitStroke = 28;
    agitSpeed = 550.0;
    agitHoldMs = 6;
  } else if (agitMode == 3) {
    agitStroke = 80;
    agitSpeed = 450.0;
    agitHoldMs = 8;
  } else if (agitMode == 4) {
    agitStroke = 24;
    agitSpeed = 280.0;
    agitHoldMs = 8;
  } else {
    agitStroke = 48;
    agitSpeed = 700.0;
    agitHoldMs = 40;
  }

  mode = MODE_AGIT;
  agitSign = direction;
  agitRemaining = agitStroke;
  agitHolding = false;
  segmentStartMs = millis();
  lastStepUs = micros();
  printAgitMode();
}

void updateReverse() {
  if (mode != MODE_RUN || !reverseEnabled()) {
    reverseActive = false;
    return;
  }
  float spanSeconds = reverseActive ? reverseForSeconds : reverseEverySeconds;
  unsigned long spanMs = (unsigned long)(spanSeconds * 1000.0);
  if (spanMs < 1) {
    spanMs = 1;
  }
  if (millis() - segmentStartMs >= spanMs) {
    reverseActive = !reverseActive;
    segmentStartMs = millis();
    if (reverseActive) {
      Serial.println(F("reverse"));
    } else {
      Serial.println(F("forward"));
    }
  }
}

void updateMotion() {
  if (mode == MODE_STOPPED) {
    return;
  }

  float rate = (mode == MODE_AGIT) ? agitSpeed : stepsPerSec;
  unsigned long intervalUs = (unsigned long)(1000000.0 / rate);
  if (intervalUs < 1) {
    intervalUs = 1;
  }

  unsigned long now = micros();
  if (now - lastStepUs < intervalUs) {
    return;
  }
  lastStepUs = now;

  if (mode == MODE_RUN) {
    stepMotor(reverseActive ? -direction : direction);
    return;
  }

  if (agitHolding) {
    if ((long)(millis() - agitHoldUntilMs) < 0) {
      return;
    }
    agitHolding = false;
    agitSign = -agitSign;
    agitRemaining = agitStroke;
    lastStepUs = micros();
  }

  stepMotor(agitSign * agitStepSize);
  agitRemaining--;
  if (agitRemaining <= 0) {
    if (agitHoldMs > 0) {
      agitHolding = true;
      agitHoldUntilMs = millis() + agitHoldMs;
    } else {
      agitSign = -agitSign;
      agitRemaining = agitStroke;
    }
  }
}

byte coilPattern() {
  if (coilCount == 1) {
    return ONE_COIL[phase];
  }
  return TWO_COIL[phase];
}

void stepMotor(int stepDelta) {
  phase += stepDelta;
  while (phase > 3) {
    phase -= 4;
  }
  while (phase < 0) {
    phase += 4;
  }
  writeCoils(coilPattern());
}

void writeCoils(byte pattern) {
  digitalWrite(PIN_IN1, pattern & 0b1000 ? HIGH : LOW);
  digitalWrite(PIN_IN2, pattern & 0b0100 ? HIGH : LOW);
  digitalWrite(PIN_IN3, pattern & 0b0010 ? HIGH : LOW);
  digitalWrite(PIN_IN4, pattern & 0b0001 ? HIGH : LOW);
}

void releaseMotor() {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
}

void printHelp() {
  Serial.println(F("commands:"));
  Serial.println(F("  start"));
  Serial.println(F("  stop"));
  Serial.println(F("  direction 1 | -1"));
  Serial.println(F("  speed <steps/sec>"));
  Serial.println(F("  coils 1 | 2"));
  Serial.println(F("  reverse <every_s> <for_s>"));
  Serial.println(F("  agit 1  fast twitch"));
  Serial.println(F("  agit 2  short shake"));
  Serial.println(F("  agit 3  drum rock"));
  Serial.println(F("  agit 4  full-step punch"));
  Serial.println(F("  agit 5  slam"));
  Serial.println(F("  agit off"));
  Serial.println(F("  status"));
}

void printAgitMode() {
  Serial.print(F("agit "));
  Serial.print(agitMode);
  if (agitMode == 1) {
    Serial.print(F("  fast twitch"));
  } else if (agitMode == 2) {
    Serial.print(F("  short shake"));
  } else if (agitMode == 3) {
    Serial.print(F("  drum rock"));
  } else if (agitMode == 4) {
    Serial.print(F("  full-step punch"));
  } else if (agitMode == 5) {
    Serial.print(F("  slam"));
  }
  Serial.print(F("  "));
  Serial.print(agitStroke);
  Serial.print(F(" steps  "));
  Serial.print(agitSpeed, 0);
  Serial.println(F("/s"));
}

void printStatus() {
  Serial.print(F("mode "));
  if (mode == MODE_RUN) {
    Serial.print(F("run"));
  } else if (mode == MODE_AGIT) {
    Serial.print(F("agit"));
  } else {
    Serial.print(F("stopped"));
  }
  Serial.print(F("  direction "));
  Serial.print(direction);
  Serial.print(F("  coils "));
  Serial.print(coilCount);
  Serial.print(F("  speed "));
  Serial.print(stepsPerSec, 1);
  Serial.print(F("  reverse "));
  Serial.print(reverseEverySeconds, 2);
  Serial.print(F(" "));
  Serial.print(reverseForSeconds, 2);
  Serial.print(F("  agit "));
  Serial.println(agitMode);
}

void lower(char *text) {
  for (; *text; text++) {
    if (*text >= 'A' && *text <= 'Z') {
      *text = *text + 32;
    }
  }
}
