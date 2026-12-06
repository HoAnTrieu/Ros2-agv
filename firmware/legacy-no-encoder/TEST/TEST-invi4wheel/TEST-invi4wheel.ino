#include <Arduino.h>

// ============================================================
// XY-160D x2 - 4 MOTOR OPEN-DRAIN PWM TEST
//
// ENA / ENB của cả 2 driver -> 5V
//
// FRONT DRIVER
// FL -> GPIO25 / GPIO26
// FR -> GPIO32 / GPIO33
//
// REAR DRIVER
// RL -> GPIO27 / GPIO14
// RR -> GPIO18 / GPIO19
//
// HIGH = RELEASE / FLOAT
// LOW  = ESP32 kéo xuống GND
//
// PWM bằng cách luân phiên LOW <-> RELEASE
// ============================================================


// ============================================================
// PIN MAP
// ============================================================

#define FL_IN1 25
#define FL_IN2 26

#define FR_IN1 32
#define FR_IN2 33

#define RL_IN1 16
#define RL_IN2 17

#define RR_IN1 18
#define RR_IN2 19


// ============================================================
// MOTOR STRUCT
// ============================================================

enum MotorID {
  FL = 0,
  FR = 1,
  RL = 2,
  RR = 3
};

struct Motor {
  uint8_t pinA;
  uint8_t pinB;

  const char* name;

  // -1 reverse
  //  0 stop
  // +1 forward
  int8_t direction;

  uint8_t speed;

  bool pinALow;
  bool pinBLow;
};


Motor motors[4] = {

  {
    FL_IN1,
    FL_IN2,
    "FL",
    0,
    0,
    false,
    false
  },

  {
    FR_IN1,
    FR_IN2,
    "FR",
    0,
    0,
    false,
    false
  },

  {
    RL_IN1,
    RL_IN2,
    "RL",
    0,
    0,
    false,
    false
  },

  {
    RR_IN1,
    RR_IN2,
    "RR",
    0,
    0,
    false,
    false
  }
};


// ============================================================
// PWM
// ============================================================

const uint32_t PWM_FREQ = 500;

const uint32_t PWM_PERIOD_US =
  1000000UL / PWM_FREQ;


// Tốc độ test mặc định
uint8_t testSpeed = 160;


// ============================================================
// OPEN DRAIN CONTROL
// ============================================================

// GPIO kéo LOW
void sinkLow(
  uint8_t pin,
  bool &state
) {

  if (state) {
    return;
  }

  digitalWrite(
    pin,
    LOW
  );

  pinMode(
    pin,
    OUTPUT
  );

  state = true;
}


// GPIO thả nổi
// XY-160D tự kéo HIGH
void releaseHigh(
  uint8_t pin,
  bool &state
) {

  if (!state) {
    return;
  }

  pinMode(
    pin,
    INPUT
  );

  state = false;
}


// ============================================================
// MOTOR COAST
// HIGH / HIGH
// ============================================================

void motorCoast(
  Motor &m
) {

  releaseHigh(
    m.pinA,
    m.pinALow
  );

  releaseHigh(
    m.pinB,
    m.pinBLow
  );
}


// ============================================================
// MOTOR BRAKE
// LOW / LOW
// ============================================================

void motorBrake(
  Motor &m
) {

  sinkLow(
    m.pinA,
    m.pinALow
  );

  sinkLow(
    m.pinB,
    m.pinBLow
  );
}


// ============================================================
// SET MOTOR
// ============================================================

void setMotor(
  Motor &m,
  int direction,
  uint8_t speedValue
) {

  m.direction =
    constrain(
      direction,
      -1,
      1
    );

  m.speed =
    speedValue;
}


// ============================================================
// STOP MOTOR
// ============================================================

void stopMotor(
  Motor &m
) {

  m.direction = 0;
  m.speed = 0;

  motorCoast(m);
}


// ============================================================
// STOP ALL
// ============================================================

void stopAll() {

  for (int i = 0; i < 4; i++) {
    stopMotor(
      motors[i]
    );
  }

  Serial.println(
    "STOP ALL"
  );
}


// ============================================================
// PWM ENGINE
// ============================================================

void updatePWM() {

  uint32_t phase =
    micros() %
    PWM_PERIOD_US;


  for (int i = 0; i < 4; i++) {

    Motor &m =
      motors[i];


    // STOP
    if (
      m.direction == 0 ||
      m.speed == 0
    ) {

      motorCoast(m);

      continue;
    }


    uint32_t onTime =
      (
        (uint32_t)m.speed *
        PWM_PERIOD_US
      ) /
      255UL;


    bool pwmOn =
      phase < onTime;


    // ========================================================
    // FORWARD
    //
    // ON:
    // A = HIGH/release
    // B = LOW
    //
    // OFF:
    // A = HIGH
    // B = HIGH
    // ========================================================

    if (
      m.direction > 0
    ) {

      releaseHigh(
        m.pinA,
        m.pinALow
      );


      if (pwmOn) {

        sinkLow(
          m.pinB,
          m.pinBLow
        );

      } else {

        releaseHigh(
          m.pinB,
          m.pinBLow
        );
      }
    }


    // ========================================================
    // REVERSE
    //
    // ON:
    // A = LOW
    // B = HIGH/release
    //
    // OFF:
    // A = HIGH
    // B = HIGH
    // ========================================================

    else {

      releaseHigh(
        m.pinB,
        m.pinBLow
      );


      if (pwmOn) {

        sinkLow(
          m.pinA,
          m.pinALow
        );

      } else {

        releaseHigh(
          m.pinA,
          m.pinALow
        );
      }
    }
  }
}


// ============================================================
// TEST MOTOR
// ============================================================

void testMotorForward(
  MotorID id
) {

  stopAll();

  delay(50);

  setMotor(
    motors[id],
    +1,
    testSpeed
  );


  Serial.print(
    motors[id].name
  );

  Serial.print(
    " FORWARD | PWM="
  );

  Serial.println(
    testSpeed
  );
}


void testMotorReverse(
  MotorID id
) {

  stopAll();

  delay(50);

  setMotor(
    motors[id],
    -1,
    testSpeed
  );


  Serial.print(
    motors[id].name
  );

  Serial.print(
    " REVERSE | PWM="
  );

  Serial.println(
    testSpeed
  );
}


// ============================================================
// ALL FORWARD
// ============================================================

void allForward() {

  stopAll();

  delay(50);


  for (int i = 0; i < 4; i++) {

    setMotor(
      motors[i],
      +1,
      testSpeed
    );
  }


  Serial.println(
    "ALL FORWARD"
  );
}


// ============================================================
// ALL REVERSE
// ============================================================

void allReverse() {

  stopAll();

  delay(50);


  for (int i = 0; i < 4; i++) {

    setMotor(
      motors[i],
      -1,
      testSpeed
    );
  }


  Serial.println(
    "ALL REVERSE"
  );
}


// ============================================================
// SPEED
// ============================================================

void showSpeed() {

  Serial.println();

  Serial.print(
    "PWM = "
  );

  Serial.print(
    testSpeed
  );

  Serial.print(
    " / 255 = "
  );

  Serial.print(
    testSpeed * 100 / 255
  );

  Serial.println("%");
}


void increaseSpeed() {

  int value =
    testSpeed + 15;

  if (
    value > 255
  ) {
    value = 255;
  }

  testSpeed =
    value;

  showSpeed();
}


void decreaseSpeed() {

  int value =
    testSpeed - 15;

  if (
    value < 0
  ) {
    value = 0;
  }

  testSpeed =
    value;

  showSpeed();
}


// ============================================================
// AUTO TEST
// ============================================================
//
// Vì PWM cần loop chạy liên tục,
// auto-test dùng state machine,
// không dùng delay dài.
// ============================================================

bool autoTestActive = false;

uint8_t autoStep = 0;

uint32_t autoTimer = 0;


void startAutoTest() {

  stopAll();

  autoTestActive = true;

  autoStep = 0;

  autoTimer =
    millis();

  Serial.println();
  Serial.println(
    "AUTO TEST START"
  );
}


void updateAutoTest() {

  if (
    !autoTestActive
  ) {
    return;
  }


  uint32_t now =
    millis();


  if (
    now - autoTimer <
    1800
  ) {
    return;
  }


  autoTimer =
    now;


  stopAll();


  delay(20);


  switch (autoStep) {

    // FL
    case 0:

      setMotor(
        motors[FL],
        +1,
        testSpeed
      );

      Serial.println(
        "AUTO: FL FORWARD"
      );

      break;


    case 1:

      setMotor(
        motors[FL],
        -1,
        testSpeed
      );

      Serial.println(
        "AUTO: FL REVERSE"
      );

      break;


    // FR
    case 2:

      setMotor(
        motors[FR],
        +1,
        testSpeed
      );

      Serial.println(
        "AUTO: FR FORWARD"
      );

      break;


    case 3:

      setMotor(
        motors[FR],
        -1,
        testSpeed
      );

      Serial.println(
        "AUTO: FR REVERSE"
      );

      break;


    // RL
    case 4:

      setMotor(
        motors[RL],
        +1,
        testSpeed
      );

      Serial.println(
        "AUTO: RL FORWARD"
      );

      break;


    case 5:

      setMotor(
        motors[RL],
        -1,
        testSpeed
      );

      Serial.println(
        "AUTO: RL REVERSE"
      );

      break;


    // RR
    case 6:

      setMotor(
        motors[RR],
        +1,
        testSpeed
      );

      Serial.println(
        "AUTO: RR FORWARD"
      );

      break;


    case 7:

      setMotor(
        motors[RR],
        -1,
        testSpeed
      );

      Serial.println(
        "AUTO: RR REVERSE"
      );

      break;


    default:

      stopAll();

      autoTestActive =
        false;

      Serial.println();
      Serial.println(
        "AUTO TEST COMPLETE"
      );

      return;
  }


  autoStep++;
}


// ============================================================
// MENU
// ============================================================

void printMenu() {

  Serial.println();
  Serial.println(
    "================================"
  );

  Serial.println(
    "XY-160D 4 MOTOR PWM TEST"
  );

  Serial.println(
    "================================"
  );


  Serial.println();
  Serial.println(
    "FRONT LEFT"
  );

  Serial.println(
    "1 = FL Forward"
  );

  Serial.println(
    "2 = FL Reverse"
  );


  Serial.println();
  Serial.println(
    "FRONT RIGHT"
  );

  Serial.println(
    "3 = FR Forward"
  );

  Serial.println(
    "4 = FR Reverse"
  );


  Serial.println();
  Serial.println(
    "REAR LEFT"
  );

  Serial.println(
    "5 = RL Forward"
  );

  Serial.println(
    "6 = RL Reverse"
  );


  Serial.println();
  Serial.println(
    "REAR RIGHT"
  );

  Serial.println(
    "7 = RR Forward"
  );

  Serial.println(
    "8 = RR Reverse"
  );


  Serial.println();
  Serial.println(
    "W = ALL Forward"
  );

  Serial.println(
    "S = ALL Reverse"
  );


  Serial.println();
  Serial.println(
    "0 = STOP ALL"
  );


  Serial.println();
  Serial.println(
    "+ = Increase Speed"
  );

  Serial.println(
    "- = Decrease Speed"
  );


  Serial.println();
  Serial.println(
    "F = 100%"
  );

  Serial.println(
    "H = 50%"
  );

  Serial.println(
    "L = 25%"
  );


  Serial.println();
  Serial.println(
    "T = Auto Test"
  );


  Serial.println(
    "================================"
  );
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(
    115200
  );

  delay(
    500
  );


  // Tất cả bắt đầu ở trạng thái
  // RELEASE / HIGH-Z

  for (
    int i = 0;
    i < 4;
    i++
  ) {

    pinMode(
      motors[i].pinA,
      INPUT
    );

    pinMode(
      motors[i].pinB,
      INPUT
    );

    motors[i].pinALow =
      false;

    motors[i].pinBLow =
      false;

    motors[i].direction =
      0;

    motors[i].speed =
      0;
  }


  Serial.println();
  Serial.println(
    "================================"
  );

  Serial.println(
    "ESP32 4WD OPEN-DRAIN PWM READY"
  );

  Serial.println(
    "================================"
  );


  Serial.println();
  Serial.println(
    "FL: GPIO25 / GPIO26"
  );

  Serial.println(
    "FR: GPIO32 / GPIO33"
  );

  Serial.println(
    "RL: GPIO27 / GPIO14"
  );

  Serial.println(
    "RR: GPIO18 / GPIO19"
  );


  Serial.println();
  Serial.println(
    "ENA / ENB = 5V"
  );


  Serial.print(
    "PWM Frequency = "
  );

  Serial.print(
    PWM_FREQ
  );

  Serial.println(
    " Hz"
  );


  showSpeed();

  printMenu();
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  // QUAN TRỌNG:
  // PWM engine phải chạy liên tục
  updatePWM();


  // Auto test state machine
  updateAutoTest();


  // ==========================================================
  // SERIAL
  // ==========================================================

  if (
    !Serial.available()
  ) {
    return;
  }


  char cmd =
    Serial.read();


  if (
    cmd == '\r' ||
    cmd == '\n'
  ) {
    return;
  }


  // Dừng auto-test khi người dùng
  // nhập lệnh thủ công
  autoTestActive =
    false;


  switch (cmd) {

    // FL
    case '1':

      testMotorForward(
        FL
      );

      break;


    case '2':

      testMotorReverse(
        FL
      );

      break;


    // FR
    case '3':

      testMotorForward(
        FR
      );

      break;


    case '4':

      testMotorReverse(
        FR
      );

      break;


    // RL
    case '5':

      testMotorForward(
        RL
      );

      break;


    case '6':

      testMotorReverse(
        RL
      );

      break;


    // RR
    case '7':

      testMotorForward(
        RR
      );

      break;


    case '8':

      testMotorReverse(
        RR
      );

      break;


    // ALL
    case 'W':
    case 'w':

      allForward();

      break;


    case 'S':
    case 's':

      allReverse();

      break;


    // STOP
    case '0':

      stopAll();

      break;


    // SPEED +
    case '+':

      increaseSpeed();

      break;


    // SPEED -
    case '-':

      decreaseSpeed();

      break;


    // FULL
    case 'F':
    case 'f':

      testSpeed =
        255;

      showSpeed();

      break;


    // 50%
    case 'H':
    case 'h':

      testSpeed =
        128;

      showSpeed();

      break;


    // 25%
    case 'L':
    case 'l':

      testSpeed =
        64;

      showSpeed();

      break;


    // AUTO TEST
    case 'T':
    case 't':

      startAutoTest();

      break;


    default:

      printMenu();

      break;
  }
}