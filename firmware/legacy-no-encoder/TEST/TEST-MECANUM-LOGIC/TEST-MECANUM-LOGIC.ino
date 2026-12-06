#include <Arduino.h>

// ============================================================
// ESP32 38 PIN + 2x XY-160D
// 4 BÁNH MECANUM - OPEN-DRAIN PWM TEST
//
// ENA / ENB của cả 2 driver -> 5V
//
// PIN MAP ĐÃ XÁC NHẬN:
// FL -> GPIO25 / GPIO26
// FR -> GPIO32 / GPIO33
// RL -> GPIO16 / GPIO17
// RR -> GPIO18 / GPIO19
//
// Logic XY-160D:
// HIGH = RELEASE / INPUT / High-Z
// LOW  = GPIO kéo xuống GND
//
// Các chiều xe đã xác nhận thực tế:
//
// TIẾN       = 1 4 5 8
// LÙI        = 2 3 6 7
// NGANG TRÁI = 2 3 5 8
// NGANG PHẢI = 1 4 6 7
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
// MOTOR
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

  // +1 = lệnh số lẻ cũ
  // -1 = lệnh số chẵn cũ
  //  0 = stop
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

uint8_t driveSpeed = 160;


// ============================================================
// OPEN-DRAIN CONTROL
// ============================================================

// LOW thật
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


// HIGH = thả GPIO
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
// MOTOR STOP
// ============================================================

void coastMotor(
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


void stopMotor(
  Motor &m
) {

  m.direction = 0;
  m.speed = 0;

  coastMotor(m);
}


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
// SET MOTOR
// ============================================================

void setMotor(
  MotorID id,
  int direction,
  uint8_t speedValue
) {

  motors[id].direction =
    constrain(
      direction,
      -1,
      1
    );

  motors[id].speed =
    speedValue;
}


// ============================================================
// SOFTWARE PWM ENGINE
// ============================================================

void updatePWM() {

  uint32_t phase =
    micros() %
    PWM_PERIOD_US;


  for (int i = 0; i < 4; i++) {

    Motor &m =
      motors[i];


    if (
      m.direction == 0 ||
      m.speed == 0
    ) {

      coastMotor(m);

      continue;
    }


    uint32_t onTime =
      (
        (uint32_t)m.speed *
        PWM_PERIOD_US
      )
      / 255UL;


    bool pwmOn =
      phase < onTime;


    // ========================================================
    // DIRECTION +1
    //
    // pinA = RELEASE / HIGH
    // pinB = LOW PWM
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
    // DIRECTION -1
    //
    // pinA = LOW PWM
    // pinB = RELEASE / HIGH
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
// APPLY MOVEMENT
// ============================================================

void move4(
  int fl,
  int fr,
  int rl,
  int rr
) {

  setMotor(
    FL,
    fl,
    driveSpeed
  );

  setMotor(
    FR,
    fr,
    driveSpeed
  );

  setMotor(
    RL,
    rl,
    driveSpeed
  );

  setMotor(
    RR,
    rr,
    driveSpeed
  );
}


// ============================================================
// DIRECTIONS ĐÃ TEST THỰC TẾ
// ============================================================

// TIẾN = 1 4 5 8
void forward() {

  move4(
    +1,   // 1
    -1,   // 4
    +1,   // 5
    -1    // 8
  );

  Serial.println(
    "FORWARD | 1 4 5 8"
  );
}


// LÙI = 2 3 6 7
void backward() {

  move4(
    -1,   // 2
    +1,   // 3
    -1,   // 6
    +1    // 7
  );

  Serial.println(
    "BACKWARD | 2 3 6 7"
  );
}


// NGANG TRÁI = 2 3 5 8
void strafeLeft() {

  move4(
    -1,   // 2
    +1,   // 3
    +1,   // 5
    -1    // 8
  );

  Serial.println(
    "STRAFE LEFT | 2 3 5 8"
  );
}


// NGANG PHẢI = 1 4 6 7
void strafeRight() {

  move4(
    +1,   // 1
    -1,   // 4
    -1,   // 6
    +1    // 7
  );

  Serial.println(
    "STRAFE RIGHT | 1 4 6 7"
  );
}


// ============================================================
// XOAY TẠI CHỖ
// ============================================================
//
// Theo mapping thực tế:
//
// Xoay trái:
// bánh trái lùi
// bánh phải tiến
//
// = 2 4 6 8
//
// Xoay phải:
// bánh trái tiến
// bánh phải lùi
//
// = 1 3 5 7
//
// ============================================================

void rotateLeft() {

  move4(
    -1,   // 2
    -1,   // 4
    -1,   // 6
    -1    // 8
  );

  Serial.println(
    "ROTATE LEFT | 2 4 6 8"
  );
}


void rotateRight() {

  move4(
    +1,   // 1
    +1,   // 3
    +1,   // 5
    +1    // 7
  );

  Serial.println(
    "ROTATE RIGHT | 1 3 5 7"
  );
}


// ============================================================
// DIAGONAL
// ============================================================

// Tiến trái
// RL + RR hoạt động
void forwardLeft() {

  setMotor(
    FL,
    0,
    0
  );

  setMotor(
    FR,
    0,
    0
  );

  setMotor(
    RL,
    +1,
    driveSpeed
  );

  setMotor(
    RR,
    -1,
    driveSpeed
  );

  Serial.println(
    "FORWARD LEFT | 5 8"
  );
}


// Tiến phải
// FL + FR hoạt động
void forwardRight() {

  setMotor(
    FL,
    +1,
    driveSpeed
  );

  setMotor(
    FR,
    -1,
    driveSpeed
  );

  setMotor(
    RL,
    0,
    0
  );

  setMotor(
    RR,
    0,
    0
  );

  Serial.println(
    "FORWARD RIGHT | 1 4"
  );
}


// Lùi trái
void backwardLeft() {

  setMotor(
    FL,
    -1,
    driveSpeed
  );

  setMotor(
    FR,
    +1,
    driveSpeed
  );

  setMotor(
    RL,
    0,
    0
  );

  setMotor(
    RR,
    0,
    0
  );

  Serial.println(
    "BACKWARD LEFT | 2 3"
  );
}


// Lùi phải
void backwardRight() {

  setMotor(
    FL,
    0,
    0
  );

  setMotor(
    FR,
    0,
    0
  );

  setMotor(
    RL,
    -1,
    driveSpeed
  );

  setMotor(
    RR,
    +1,
    driveSpeed
  );

  Serial.println(
    "BACKWARD RIGHT | 6 7"
  );
}


// ============================================================
// TEST TỪNG LỆNH MOTOR 1 -> 8
// ============================================================

void individualCommand(
  int command
) {

  stopAll();


  switch (command) {

    // FL
    case 1:

      setMotor(
        FL,
        +1,
        driveSpeed
      );

      Serial.println(
        "1 = FL DIR +"
      );

      break;


    case 2:

      setMotor(
        FL,
        -1,
        driveSpeed
      );

      Serial.println(
        "2 = FL DIR -"
      );

      break;


    // FR
    case 3:

      setMotor(
        FR,
        +1,
        driveSpeed
      );

      Serial.println(
        "3 = FR DIR +"
      );

      break;


    case 4:

      setMotor(
        FR,
        -1,
        driveSpeed
      );

      Serial.println(
        "4 = FR DIR -"
      );

      break;


    // RL
    case 5:

      setMotor(
        RL,
        +1,
        driveSpeed
      );

      Serial.println(
        "5 = RL DIR +"
      );

      break;


    case 6:

      setMotor(
        RL,
        -1,
        driveSpeed
      );

      Serial.println(
        "6 = RL DIR -"
      );

      break;


    // RR
    case 7:

      setMotor(
        RR,
        +1,
        driveSpeed
      );

      Serial.println(
        "7 = RR DIR +"
      );

      break;


    case 8:

      setMotor(
        RR,
        -1,
        driveSpeed
      );

      Serial.println(
        "8 = RR DIR -"
      );

      break;
  }
}


// ============================================================
// SPEED
// ============================================================

void showSpeed() {

  Serial.print(
    "PWM = "
  );

  Serial.print(
    driveSpeed
  );

  Serial.print(
    " / 255 = "
  );

  Serial.print(
    driveSpeed * 100 / 255
  );

  Serial.println("%");
}


void speedUp() {

  int value =
    driveSpeed + 15;

  if (value > 255) {
    value = 255;
  }

  driveSpeed =
    value;

  showSpeed();
}


void speedDown() {

  int value =
    driveSpeed - 15;

  if (value < 0) {
    value = 0;
  }

  driveSpeed =
    value;

  showSpeed();
}


// ============================================================
// MENU
// ============================================================

void printMenu() {

  Serial.println();
  Serial.println(
    "=================================="
  );

  Serial.println(
    "4WD MECANUM MOVEMENT TEST"
  );

  Serial.println(
    "=================================="
  );

  Serial.println();

  Serial.println(
    "W = Di thang"
  );

  Serial.println(
    "S = Di lui"
  );

  Serial.println();

  Serial.println(
    "A = Ngang trai"
  );

  Serial.println(
    "D = Ngang phai"
  );

  Serial.println();

  Serial.println(
    "Q = Xoay trai"
  );

  Serial.println(
    "E = Xoay phai"
  );

  Serial.println();

  Serial.println(
    "U = Cheo truoc trai"
  );

  Serial.println(
    "I = Cheo truoc phai"
  );

  Serial.println(
    "J = Cheo sau trai"
  );

  Serial.println(
    "K = Cheo sau phai"
  );

  Serial.println();

  Serial.println(
    "0 = STOP"
  );

  Serial.println();

  Serial.println(
    "1..8 = Test tung chieu tung banh"
  );

  Serial.println();

  Serial.println(
    "+ = Tang toc"
  );

  Serial.println(
    "- = Giam toc"
  );

  Serial.println();

  Serial.println(
    "F = Full 100%"
  );

  Serial.println(
    "H = 50%"
  );

  Serial.println(
    "L = 25%"
  );

  Serial.println();

  Serial.println(
    "=================================="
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


  // Tất cả chân bắt đầu RELEASE / HIGH-Z

  for (int i = 0; i < 4; i++) {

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
    "=================================="
  );

  Serial.println(
    "MECANUM TEST READY"
  );

  Serial.println(
    "=================================="
  );

  Serial.println();

  Serial.println(
    "FL = GPIO25 / GPIO26"
  );

  Serial.println(
    "FR = GPIO32 / GPIO33"
  );

  Serial.println(
    "RL = GPIO16 / GPIO17"
  );

  Serial.println(
    "RR = GPIO18 / GPIO19"
  );

  Serial.println();

  Serial.println(
    "ENA / ENB = 5V"
  );

  Serial.print(
    "PWM = "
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

  // PWM engine phải chạy liên tục
  updatePWM();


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


  // ==========================================================
  // TEST TỪNG BÁNH 1 -> 8
  // ==========================================================

  if (
    cmd >= '1' &&
    cmd <= '8'
  ) {

    individualCommand(
      cmd - '0'
    );

    return;
  }


  // uppercase
  if (
    cmd >= 'a' &&
    cmd <= 'z'
  ) {

    cmd =
      cmd - 32;
  }


  switch (cmd) {

    // ========================================================
    // MAIN MOVEMENT
    // ========================================================

    case 'W':

      forward();

      break;


    case 'S':

      backward();

      break;


    case 'A':

      strafeLeft();

      break;


    case 'D':

      strafeRight();

      break;


    // ========================================================
    // ROTATION
    // ========================================================

    case 'Q':

      rotateLeft();

      break;


    case 'E':

      rotateRight();

      break;


    // ========================================================
    // DIAGONAL
    // ========================================================

    case 'U':

      forwardLeft();

      break;


    case 'I':

      forwardRight();

      break;


    case 'J':

      backwardLeft();

      break;


    case 'K':

      backwardRight();

      break;


    // ========================================================
    // STOP
    // ========================================================

    case '0':

      stopAll();

      break;


    // ========================================================
    // SPEED
    // ========================================================

    case '+':

      speedUp();

      break;


    case '-':

      speedDown();

      break;


    case 'F':

      driveSpeed =
        255;

      showSpeed();

      break;


    case 'H':

      driveSpeed =
        128;

      showSpeed();

      break;


    case 'L':

      driveSpeed =
        64;

      showSpeed();

      break;


    default:

      printMenu();

      break;
  }
}