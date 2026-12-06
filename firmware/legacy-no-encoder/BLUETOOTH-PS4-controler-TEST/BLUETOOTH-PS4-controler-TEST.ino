#include <Bluepad32.h>

// ============================================================
// ESP32 #2 - PS4 / GAMEPAD BLUETOOTH TEST
// ============================================================

ControllerPtr myController = nullptr;


// ============================================================
// CONNECT CALLBACK
// ============================================================

void onConnectedController(ControllerPtr ctl) {

  if (myController == nullptr) {

    myController = ctl;

    Serial.println();
    Serial.println("=================================");
    Serial.println("GAMEPAD CONNECTED");
    Serial.println("=================================");

    ControllerProperties properties =
      ctl->getProperties();

    Serial.printf(
      "Model: %s\n",
      ctl->getModelName().c_str()
    );

    Serial.printf(
      "VID: 0x%04x\n",
      properties.vendor_id
    );

    Serial.printf(
      "PID: 0x%04x\n",
      properties.product_id
    );

    Serial.println();
  }
}


// ============================================================
// DISCONNECT CALLBACK
// ============================================================

void onDisconnectedController(ControllerPtr ctl) {

  if (myController == ctl) {

    Serial.println();
    Serial.println("GAMEPAD DISCONNECTED");

    myController = nullptr;
  }
}


// ============================================================
// PRINT GAMEPAD
// ============================================================

void printGamepad(ControllerPtr ctl) {

  Serial.println();
  Serial.println("------------- PS4 DATA -------------");

  Serial.printf(
    "LX: %4d   LY: %4d\n",
    ctl->axisX(),
    ctl->axisY()
  );

  Serial.printf(
    "RX: %4d   RY: %4d\n",
    ctl->axisRX(),
    ctl->axisRY()
  );

  Serial.printf(
    "L2: %4d   R2: %4d\n",
    ctl->brake(),
    ctl->throttle()
  );

  Serial.printf(
    "DPad: 0x%02x\n",
    ctl->dpad()
  );

  Serial.printf(
    "Buttons: 0x%04x\n",
    ctl->buttons()
  );

  Serial.printf(
    "Misc: 0x%02x\n",
    ctl->miscButtons()
  );

  Serial.printf(
    "Battery: %d\n",
    ctl->battery()
  );

  Serial.println("------------------------------------");
}


// ============================================================
// PROCESS CONTROLLER
// ============================================================

void processController(ControllerPtr ctl) {

  if (!ctl) {
    return;
  }

  if (!ctl->isConnected()) {
    return;
  }

  if (!ctl->hasData()) {
    return;
  }

  printGamepad(ctl);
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


  Serial.println();
  Serial.println("=================================");
  Serial.println("ESP32 PS4 CONTROLLER TEST");
  Serial.println("=================================");


  // Callback connect / disconnect
  BP32.setup(
    &onConnectedController,
    &onDisconnectedController
  );


  // Xóa bonding cũ nếu muốn test sạch.
  // Sau khi pair ổn có thể comment dòng này.
  BP32.forgetBluetoothKeys();


  Serial.println();
  Serial.println("Bluetooth ready.");
  Serial.println("Put PS4 controller in pairing mode:");
  Serial.println("Hold SHARE + PS until LED flashes rapidly.");
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  // Bluepad32 cập nhật trạng thái Bluetooth
  bool dataUpdated =
    BP32.update();


  if (dataUpdated) {

    processController(
      myController
    );
  }


  delay(
    5
  );
}