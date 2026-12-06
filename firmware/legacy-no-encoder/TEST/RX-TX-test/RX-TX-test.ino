#include <Arduino.h>

// ============================================================
// ESP32 #2 - ROBOT UART MONITOR
// ============================================================
//
// Chức năng hiện tại:
// - USB Serial: debug trên PC
// - UART2: nhận dữ liệu từ ESP32 motor
// - KHÔNG gửi command xuống robot
//
// ESP32 MOTOR:
//   TX0 GPIO1  --->  ESP32 #2 RX2 GPIO16
//   RX0 GPIO3  <---  ESP32 #2 TX2 GPIO17 (chưa cần nối lúc này)
//   GND        ----- GND
//
// ============================================================


// ============================================================
// USB DEBUG
// ============================================================

static const uint32_t DEBUG_BAUD = 115200;


// ============================================================
// ROBOT UART
// ============================================================

HardwareSerial RobotSerial(2);

static const uint32_t ROBOT_BAUD = 230400;

static const int ROBOT_RX = 16;
static const int ROBOT_TX = 17;


// ============================================================
// RX BUFFER
// ============================================================

static const size_t RX_BUFFER_SIZE = 256;

char robotRxBuffer[RX_BUFFER_SIZE];

size_t robotRxLength = 0;


// ============================================================
// STATISTICS
// ============================================================

uint32_t totalLines = 0;
uint32_t telemetryLines = 0;
uint32_t statusLines = 0;
uint32_t eventLines = 0;
uint32_t errorLines = 0;

uint32_t lastRobotDataMs = 0;


// ============================================================
// TELEMETRY DATA
// ============================================================

struct RobotTelemetry {

  uint32_t timestamp;
  uint32_t flags;

  int fl;
  int fr;
  int rl;
  int rr;

  float ax;
  float ay;
  float az;

  float gx;
  float gy;
  float gz;

  float roll;
  float pitch;
  float yaw;

  bool valid;
};


RobotTelemetry telemetry;


// ============================================================
// PARSE TELEMETRY
// ============================================================

bool parseTelemetry(
  const char *line
) {

  RobotTelemetry temp;

  unsigned long timestamp;
  unsigned long flags;


  int result = sscanf(
    line,

    "TEL,%lu,%lu,%d,%d,%d,%d,"
    "%f,%f,%f,"
    "%f,%f,%f,"
    "%f,%f,%f",

    &timestamp,
    &flags,

    &temp.fl,
    &temp.fr,
    &temp.rl,
    &temp.rr,

    &temp.ax,
    &temp.ay,
    &temp.az,

    &temp.gx,
    &temp.gy,
    &temp.gz,

    &temp.roll,
    &temp.pitch,
    &temp.yaw
  );


  if (result != 15) {
    return false;
  }


  temp.timestamp =
    (uint32_t)timestamp;

  temp.flags =
    (uint32_t)flags;

  temp.valid =
    true;


  telemetry =
    temp;


  return true;
}


// ============================================================
// DISPLAY TELEMETRY
// ============================================================

void printTelemetry() {

  if (!telemetry.valid) {
    return;
  }


  Serial.println();
  Serial.println(
    "========== ROBOT TELEMETRY =========="
  );


  Serial.print(
    "Robot time : "
  );

  Serial.print(
    telemetry.timestamp
  );

  Serial.println(
    " ms"
  );


  Serial.print(
    "Flags      : "
  );

  Serial.println(
    telemetry.flags
  );


  Serial.println();


  Serial.print(
    "FL: "
  );

  Serial.print(
    telemetry.fl
  );


  Serial.print(
    "   FR: "
  );

  Serial.println(
    telemetry.fr
  );


  Serial.print(
    "RL: "
  );

  Serial.print(
    telemetry.rl
  );


  Serial.print(
    "   RR: "
  );

  Serial.println(
    telemetry.rr
  );


  Serial.println();


  Serial.print(
    "ACC  X:"
  );

  Serial.print(
    telemetry.ax,
    3
  );


  Serial.print(
    " Y:"
  );

  Serial.print(
    telemetry.ay,
    3
  );


  Serial.print(
    " Z:"
  );

  Serial.println(
    telemetry.az,
    3
  );


  Serial.print(
    "GYRO X:"
  );

  Serial.print(
    telemetry.gx,
    2
  );


  Serial.print(
    " Y:"
  );

  Serial.print(
    telemetry.gy,
    2
  );


  Serial.print(
    " Z:"
  );

  Serial.println(
    telemetry.gz,
    2
  );


  Serial.println();


  Serial.print(
    "Roll : "
  );

  Serial.print(
    telemetry.roll,
    2
  );

  Serial.println(
    " deg"
  );


  Serial.print(
    "Pitch: "
  );

  Serial.print(
    telemetry.pitch,
    2
  );

  Serial.println(
    " deg"
  );


  Serial.print(
    "Yaw  : "
  );

  Serial.print(
    telemetry.yaw,
    2
  );

  Serial.println(
    " deg"
  );


  Serial.println(
    "====================================="
  );
}


// ============================================================
// PROCESS ROBOT LINE
// ============================================================

void processRobotLine(
  const char *line
) {

  totalLines++;

  lastRobotDataMs =
    millis();


  // ==========================================================
  // TELEMETRY
  // ==========================================================

  if (
    strncmp(
      line,
      "TEL,",
      4
    ) == 0
  ) {

    telemetryLines++;


    if (
      parseTelemetry(line)
    ) {

      // In dữ liệu dạng raw trước
      Serial.print(
        "[TEL] "
      );

      Serial.println(
        line
      );

    } else {

      Serial.print(
        "[TEL PARSE ERROR] "
      );

      Serial.println(
        line
      );
    }


    return;
  }


  // ==========================================================
  // STATUS
  // ==========================================================

  if (
    strncmp(
      line,
      "STATUS,",
      7
    ) == 0
  ) {

    statusLines++;

    Serial.print(
      "[STATUS] "
    );

    Serial.println(
      line
    );

    return;
  }


  // ==========================================================
  // CONFIG
  // ==========================================================

  if (
    strncmp(
      line,
      "CFG,",
      4
    ) == 0
  ) {

    Serial.print(
      "[CONFIG] "
    );

    Serial.println(
      line
    );

    return;
  }


  // ==========================================================
  // EVENT
  // ==========================================================

  if (
    strncmp(
      line,
      "EVT,",
      4
    ) == 0
  ) {

    eventLines++;

    Serial.print(
      "[EVENT] "
    );

    Serial.println(
      line
    );

    return;
  }


  // ==========================================================
  // ERROR
  // ==========================================================

  if (
    strncmp(
      line,
      "ERR,",
      4
    ) == 0 ||
    strncmp(
      line,
      "FATAL,",
      6
    ) == 0
  ) {

    errorLines++;

    Serial.print(
      "[ERROR] "
    );

    Serial.println(
      line
    );

    return;
  }


  // ==========================================================
  // BOOT / READY / ACK / HELLO / PONG...
  // ==========================================================

  Serial.print(
    "[ROBOT] "
  );

  Serial.println(
    line
  );
}


// ============================================================
// READ UART2
// ============================================================

void updateRobotUART() {

  while (
    RobotSerial.available() > 0
  ) {

    char c =
      (char)RobotSerial.read();


    // bỏ CR
    if (
      c == '\r'
    ) {

      continue;
    }


    // hết một packet
    if (
      c == '\n'
    ) {

      robotRxBuffer[
        robotRxLength
      ] = '\0';


      if (
        robotRxLength > 0
      ) {

        processRobotLine(
          robotRxBuffer
        );
      }


      robotRxLength =
        0;


      continue;
    }


    // nhận bình thường
    if (
      robotRxLength <
      RX_BUFFER_SIZE - 1
    ) {

      robotRxBuffer[
        robotRxLength++
      ] = c;

    } else {

      // overflow
      robotRxLength =
        0;


      Serial.println(
        "[UART ERROR] RX BUFFER OVERFLOW"
      );
    }
  }
}


// ============================================================
// PERIODIC STATUS
// ============================================================

void printMonitorStatus() {

  static uint32_t lastPrint =
    0;


  uint32_t now =
    millis();


  if (
    now - lastPrint <
    5000
  ) {

    return;
  }


  lastPrint =
    now;


  Serial.println();
  Serial.println(
    "----------- UART MONITOR -----------"
  );


  Serial.print(
    "Total lines : "
  );

  Serial.println(
    totalLines
  );


  Serial.print(
    "TEL lines   : "
  );

  Serial.println(
    telemetryLines
  );


  Serial.print(
    "STATUS      : "
  );

  Serial.println(
    statusLines
  );


  Serial.print(
    "EVENT       : "
  );

  Serial.println(
    eventLines
  );


  Serial.print(
    "ERROR       : "
  );

  Serial.println(
    errorLines
  );


  Serial.print(
    "Last RX     : "
  );


  if (
    lastRobotDataMs == 0
  ) {

    Serial.println(
      "NO DATA"
    );

  } else {

    Serial.print(
      now - lastRobotDataMs
    );

    Serial.println(
      " ms ago"
    );
  }


  Serial.println(
    "------------------------------------"
  );
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  // USB Debug
  Serial.begin(
    DEBUG_BAUD
  );


  delay(
    500
  );


  Serial.println();
  Serial.println(
    "====================================="
  );

  Serial.println(
    "ESP32 #2 ROBOT UART MONITOR"
  );

  Serial.println(
    "====================================="
  );


  // UART2
  RobotSerial.begin(
    ROBOT_BAUD,
    SERIAL_8N1,
    ROBOT_RX,
    ROBOT_TX
  );


  telemetry.valid =
    false;


  Serial.print(
    "USB Debug baud : "
  );

  Serial.println(
    DEBUG_BAUD
  );


  Serial.print(
    "Robot UART baud: "
  );

  Serial.println(
    ROBOT_BAUD
  );


  Serial.print(
    "Robot RX2      : GPIO"
  );

  Serial.println(
    ROBOT_RX
  );


  Serial.print(
    "Robot TX2      : GPIO"
  );

  Serial.println(
    ROBOT_TX
  );


  Serial.println();
  Serial.println(
    "LISTEN-ONLY MODE"
  );

  Serial.println(
    "No command will be sent to robot."
  );

  Serial.println();
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  updateRobotUART();

  printMonitorStatus();
}