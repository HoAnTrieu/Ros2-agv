/*
  Huong dan an toan (ESP32 classic / WROOM-32, KHONG dung ESP32-S3):
  - Arduino IDE: cai board package esp32 by Espressif Systems 3.3.12;
    chon "ESP32 Dev Module", dung cap USB va chon dung cong COM, bam Upload.
  - NANG CA 4 BANH khoi mat dat, san sang ngat nguon dong co 12 V truoc
    moi thu nghiem. Toc do mac dinh chi 30%; thu WHEEL tung banh truoc MAN.
  - Mo Serial Monitor 230400 baud, line ending Newline; gui HELP de xem lenh.
    Dong Serial Monitor truoc khi mo cong COM bang chuong trinh khac.
  - GPIO34/35/36/39 chi INPUT, khong co pull-up noi. Neu encoder troi,
    kiem tra day, GND chung va pull-up ngoai 4.7-10 kOhm len 3.3 V.
  - Tat nguon motor khi do RAW bang cach xoay banh bang tay. SELFTEST chi
    in vector, khong kich hoat dong co. STOP de nha tat ca 8 ngo ra.
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t FL_IN1 = 25, FL_IN2 = 26;
constexpr uint8_t FR_IN1 = 32, FR_IN2 = 33;
constexpr uint8_t RL_IN1 = 18, RL_IN2 = 19;
constexpr uint8_t RR_IN1 = 16, RR_IN2 = 17;
constexpr bool FL_INV = true, FR_INV = false, RL_INV = false, RR_INV = true;

constexpr uint8_t FL_ENC_A = 34, FL_ENC_B = 35;
constexpr uint8_t FR_ENC_A = 36, FR_ENC_B = 39;
constexpr uint8_t RL_ENC_A = 13, RL_ENC_B = 14;
constexpr uint8_t RR_ENC_A = 23, RR_ENC_B = 27;

enum WheelIndex { FL, FR, RL, RR, WHEEL_COUNT };
// Display/protocol labels only: physical motor wiring and vector indexes stay unchanged.
const char *const wheelNames[WHEEL_COUNT] = {"FL", "FR", "RR", "RL"};
struct Motor {
  uint8_t in1, in2;
  bool invert;
  int8_t direction;
  uint8_t duty;
};
Motor motors[WHEEL_COUNT] = {
  {FL_IN1, FL_IN2, FL_INV, 0, 0},
  {FR_IN1, FR_IN2, FR_INV, 0, 0},
  {RL_IN1, RL_IN2, RL_INV, 0, 0},
  {RR_IN1, RR_IN2, RR_INV, 0, 0}
};
struct EncoderPins { uint8_t a, b; };
const EncoderPins encPins[WHEEL_COUNT] = {
  {FL_ENC_A, FL_ENC_B}, {FR_ENC_A, FR_ENC_B},
  {RL_ENC_A, RL_ENC_B}, {RR_ENC_A, RR_ENC_B}
};

constexpr uint32_t PWM_PERIOD_US = 2000; // 500 Hz, active LOW / open drain
uint8_t speedPercent = 30;
char activeCommand[32] = "STOP";

volatile int32_t encoderCounts[WHEEL_COUNT] = {0, 0, 0, 0};
volatile uint8_t previousState[WHEEL_COUNT] = {0, 0, 0, 0};
// Index = previous two-bit AB state << 2 | new two-bit AB state.
const int8_t transition[16] = {0, +1, -1, 0, -1, 0, 0, +1,
                               +1, 0, 0, -1, 0, -1, +1, 0};

void decodeWheel(uint8_t index) {
  const uint8_t state = (digitalRead(encPins[index].a) << 1) |
                        digitalRead(encPins[index].b);
  encoderCounts[index] += transition[(previousState[index] << 2) | state];
  previousState[index] = state;
}
void isrFLA() { decodeWheel(FL); }
void isrFLB() { decodeWheel(FL); }
void isrFRA() { decodeWheel(FR); }
void isrFRB() { decodeWheel(FR); }
void isrRLA() { decodeWheel(RL); }
void isrRLB() { decodeWheel(RL); }
void isrRRA() { decodeWheel(RR); }
void isrRRB() { decodeWheel(RR); }

void stopAll() {
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    motors[i].direction = 0;
    motors[i].duty = 0;
    digitalWrite(motors[i].in1, HIGH); // HIGH = released / high-Z
    digitalWrite(motors[i].in2, HIGH);
  }
  strcpy(activeCommand, "STOP");
}

void servicePWM() {
  const uint32_t phase = micros() % PWM_PERIOD_US;
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    const Motor &motor = motors[i];
    if (motor.direction == 0 || motor.duty == 0) {
      digitalWrite(motor.in1, HIGH);
      digitalWrite(motor.in2, HIGH);
      continue;
    }
    const int8_t physicalDirection = motor.invert ? -motor.direction : motor.direction;
    const uint8_t active = physicalDirection > 0 ? motor.in1 : motor.in2;
    const uint8_t passive = physicalDirection > 0 ? motor.in2 : motor.in1;
    digitalWrite(passive, HIGH);
    digitalWrite(active, phase < PWM_PERIOD_US * motor.duty / 100UL ? LOW : HIGH);
  }
}

struct Vector { const char *name; int8_t sign[WHEEL_COUNT]; };
const Vector vectors[] = {
  {"FWD",   {+1, +1, +1, +1}},
  {"BACK",  {-1, -1, -1, -1}},
  // Display/protocol labels remapped; physical vector signs are unchanged.
  {"CCW",   {-1, +1, +1, -1}}, // old LEFT behavior
  {"CW",    {+1, -1, -1, +1}}, // old RIGHT behavior
  {"RIGHT", {+1, -1, +1, -1}}, // old CW behavior
  {"LEFT",  {-1, +1, -1, +1}}  // old CCW behavior
};
constexpr uint8_t VECTOR_COUNT = sizeof(vectors) / sizeof(vectors[0]);

void error(const char *reason) {
  stopAll(); // including malformed/unknown motion commands and overflow
  Serial.print("ERR,");
  Serial.println(reason);
}

void printReadings(const char *tag) {
  int32_t counts[WHEEL_COUNT];
  noInterrupts();
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) counts[i] = encoderCounts[i];
  interrupts();
  char line[384];
  int written = snprintf(line, sizeof(line), "%s,SPD=%u,CMD=%s", tag, speedPercent, activeCommand);
  if (written < 0 || static_cast<size_t>(written) >= sizeof(line)) return;
  size_t length = static_cast<size_t>(written);
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    written = snprintf(line + length, sizeof(line) - length,
                       ",%s_COUNT=%ld,%s_A=%d,%s_B=%d",
                       wheelNames[i], static_cast<long>(counts[i]),
                       wheelNames[i], digitalRead(encPins[i].a),
                       wheelNames[i], digitalRead(encPins[i].b));
    if (written < 0 || static_cast<size_t>(written) >= sizeof(line) - length) return;
    length += static_cast<size_t>(written);
  }
  if (length + 1 >= sizeof(line)) return;
  line[length++] = '\n';
  // Drop complete telemetry frames rather than stalling the 500 Hz PWM loop.
  if (!strcmp(tag, "TEL") && Serial.availableForWrite() < length) return;
  Serial.write(reinterpret_cast<const uint8_t *>(line), length);
}

void printStatus() {
  Serial.print("STATUS,SPD="); Serial.print(speedPercent);
  Serial.print(",CMD="); Serial.print(activeCommand);
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.print(','); Serial.print(wheelNames[i]); Serial.print("_IN1="); Serial.print(motors[i].in1);
    Serial.print(','); Serial.print(wheelNames[i]); Serial.print("_IN2="); Serial.print(motors[i].in2);
    Serial.print(','); Serial.print(wheelNames[i]); Serial.print("_INV="); Serial.print(motors[i].invert ? 1 : 0);
    Serial.print(','); Serial.print(wheelNames[i]); Serial.print("_ENC_A="); Serial.print(encPins[i].a);
    Serial.print(','); Serial.print(wheelNames[i]); Serial.print("_ENC_B="); Serial.print(encPins[i].b);
  }
  Serial.println();
}

void selfTest() {
  for (uint8_t i = 0; i < VECTOR_COUNT; ++i) {
    Serial.print("VEC,"); Serial.print(vectors[i].name);
    for (uint8_t w = 0; w < WHEEL_COUNT; ++w) {
      Serial.print(',');
      if (vectors[i].sign[w] > 0) Serial.print('+');
      Serial.print(vectors[i].sign[w]);
    }
    Serial.println();
  }
  bool valid = true;
  for (uint8_t w = 0; w < WHEEL_COUNT; ++w) {
    valid &= vectors[2].sign[w] == -vectors[3].sign[w]; // CCW vs CW
    valid &= vectors[4].sign[w] == -vectors[5].sign[w]; // RIGHT vs LEFT
  }
  valid &= memcmp(vectors[2].sign, vectors[5].sign, WHEEL_COUNT) != 0;
  valid &= memcmp(vectors[3].sign, vectors[4].sign, WHEEL_COUNT) != 0;
  Serial.println(valid ? "EVENT,SELFTEST,PASS" : "ERR,SELFTEST,VECTORS");
}

// Called only with exactly one newline-terminated, nonempty line.
void parseCommand(char *line) {
  char *args[4] = {nullptr, nullptr, nullptr, nullptr};
  uint8_t fields = 0;
  args[fields++] = line;
  for (char *p = line; *p; ++p) {
    if (*p == ',') {
      *p = '\0';
      if (fields == 4) { error("FIELDS"); return; }
      args[fields++] = p + 1;
    }
  }
  const char *command = args[0];
  if (fields == 1) {
    if (!strcmp(command, "HELP")) {
      Serial.println("EVENT,HELP: HELP STATUS SPD,<20..100> STOP ZERO MAN,<FWD|BACK|CCW|CW|RIGHT|LEFT> WHEEL,<FL|FR|RR|RL>,<FWD|BACK|STOP> RAW SELFTEST");
      return;
    }
    if (!strcmp(command, "STATUS")) { printStatus(); return; }
    if (!strcmp(command, "STOP")) { stopAll(); Serial.println("EVENT,STOP"); return; }
    if (!strcmp(command, "ZERO")) {
      noInterrupts();
      for (uint8_t i = 0; i < WHEEL_COUNT; ++i) encoderCounts[i] = 0;
      interrupts();
      Serial.println("EVENT,ZERO"); return;
    }
    if (!strcmp(command, "RAW")) { printReadings("RAW"); return; }
    if (!strcmp(command, "SELFTEST")) { selfTest(); return; }
  }
  if (!strcmp(command, "SPD") && fields == 2) {
    char *end = nullptr;
    long value = strtol(args[1], &end, 10);
    if (end == args[1] || *end || args[1][0] == '+') {
      error("SPD"); return;
    }
    speedPercent = static_cast<uint8_t>(constrain(value, 20L, 100L));
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i)
      if (motors[i].direction != 0) motors[i].duty = speedPercent;
    Serial.print("EVENT,SPD,"); Serial.println(speedPercent);
    return;
  }
  if (!strcmp(command, "MAN") && fields == 2) {
    for (uint8_t v = 0; v < VECTOR_COUNT; ++v) {
      if (!strcmp(args[1], vectors[v].name)) {
        stopAll();
        for (uint8_t w = 0; w < WHEEL_COUNT; ++w) {
          motors[w].direction = vectors[v].sign[w];
          motors[w].duty = speedPercent;
        }
        snprintf(activeCommand, sizeof(activeCommand), "MAN:%s", vectors[v].name);
        Serial.print("EVENT,MAN,"); Serial.println(vectors[v].name);
        return;
      }
    }
  }
  if (!strcmp(command, "WHEEL") && fields == 3) {
    int8_t wheel = -1;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i)
      if (!strcmp(args[1], wheelNames[i])) wheel = i;
    if (wheel >= 0 && (!strcmp(args[2], "FWD") || !strcmp(args[2], "BACK") || !strcmp(args[2], "STOP"))) {
      stopAll();
      if (strcmp(args[2], "STOP")) {
        motors[wheel].direction = !strcmp(args[2], "FWD") ? +1 : -1;
        motors[wheel].duty = speedPercent;
        snprintf(activeCommand, sizeof(activeCommand), "WHEEL:%s:%s", args[1], args[2]);
      }
      Serial.print("EVENT,WHEEL,"); Serial.print(args[1]); Serial.print(','); Serial.println(args[2]);
      return;
    }
  }
  error("COMMAND");
}

char inputLine[64];
uint8_t inputLength = 0;
bool discardingLine = false;

void pollSerial() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n') {
      if (!discardingLine && inputLength) {
        inputLine[inputLength] = '\0';
        parseCommand(inputLine);
      }
      inputLength = 0;
      discardingLine = false;
    } else if (!discardingLine && ch != '\r') {
      if (inputLength >= sizeof(inputLine) - 1) {
        inputLength = 0;
        discardingLine = true;
        error("LINE_TOO_LONG");
      } else {
        inputLine[inputLength++] = ch;
      }
    }
    servicePWM(); // Do not starve software PWM on long UART bursts.
  }
}

void setup() {
  Serial.begin(230400);
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    // Preload HIGH before enabling open-drain outputs so startup is released.
    digitalWrite(motors[i].in1, HIGH);
    digitalWrite(motors[i].in2, HIGH);
    pinMode(motors[i].in1, OUTPUT_OPEN_DRAIN);
    pinMode(motors[i].in2, OUTPUT_OPEN_DRAIN);
  }
  stopAll();
  pinMode(FL_ENC_A, INPUT); pinMode(FL_ENC_B, INPUT);
  pinMode(FR_ENC_A, INPUT); pinMode(FR_ENC_B, INPUT);
  pinMode(RL_ENC_A, INPUT); pinMode(RL_ENC_B, INPUT);
  pinMode(RR_ENC_A, INPUT); pinMode(RR_ENC_B, INPUT);
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i)
    previousState[i] = (digitalRead(encPins[i].a) << 1) | digitalRead(encPins[i].b);
  attachInterrupt(digitalPinToInterrupt(FL_ENC_A), isrFLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FL_ENC_B), isrFLB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_A), isrFRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_B), isrFRB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_A), isrRLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_B), isrRLB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_A), isrRRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_B), isrRRB, CHANGE);
  Serial.println("EVENT,READY,230400; HELP for commands; raise wheels before motor tests");
}

void loop() {
  servicePWM();
  pollSerial();
  servicePWM();
  static uint32_t lastTelemetry = millis();
  const uint32_t now = millis();
  if (now - lastTelemetry >= 250) {
    lastTelemetry = now;
    printReadings("TEL");
  }
}
