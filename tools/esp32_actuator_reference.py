"""
ESP32 Linear Servo Actuator - Arduino firmware reference.

Hardware:
  - ESP32 UART2: GPIO16=RX2 (Pi TX), GPIO17=TX2 (Pi RX), 115200 baud
  - PCA9685 PWM driver at I2C 0x40 (SDA=GPIO21, SCL=GPIO22), 50Hz
  - 4x linear servo channels: PCA9685 channels 0,1,2,3
  - 2x limit switches: GPIO4 (SW1), GPIO18 (SW2), INPUT_PULLUP

Servo pulse widths:
  PROTRACT (unlock): 500 us
  RETRACT  (lock):  2000 us

Behavior:
  - Press BOTH limit switches simultaneously to toggle lock/unlock
  - UART commands from Pi are also handled (LOCK, UNLOCK, thesis flow)
  - Debounce: 80ms

UART commands accepted from Pi:
  PING                    -> PONG
  STATUS                  -> prints SW1/SW2/ACTUATOR state
  LOCK                    -> retract (lock), sends LOCK_DONE when done
  UNLOCK                  -> protract (unlock), sends UNLOCK_DONE when done
  pickup_full_bin         -> checks DOCKED, locks, sends pickup_done
  drop_bin_at_disposal    -> unlocks, sends disposal_done
  pickup_replacement_bin  -> checks DOCKED, locks, sends replacement_pickup_done
  install_replacement_bin -> unlocks, sends install_done

UART messages sent to Pi:
  ACTUATOR_READY          on boot
  UNLOCKED                on boot and after protracting finishes
  LOCKED                  after retracting finishes
  RETRACTING              when retract starts
  PROTRACTING             when protract starts
  DOCKED                  when both limit switches pressed
  NOT_DOCKED              when switches released
  LOCK_DONE               after manual LOCK command completes
  UNLOCK_DONE             after manual UNLOCK command completes
  pickup_done             after pickup_full_bin completes
  disposal_done           after drop_bin_at_disposal completes
  replacement_pickup_done after pickup_replacement_bin completes
  install_done            after install_replacement_bin completes
  ERR,NOT_DOCKED          if pickup command sent when not docked
  ERR,UNKNOWN,<cmd>       unknown command received

Full Arduino source (copy into Arduino IDE or PlatformIO main.cpp):
"""

ARDUINO_SOURCE = r"""
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =====================================================
// UART TO RASPBERRY PI
// ESP32 GPIO16 = RX2 <- Raspberry Pi TX
// ESP32 GPIO17 = TX2 -> Raspberry Pi RX
// =====================================================
HardwareSerial PiSerial(2);

const int PI_RX_PIN = 16;
const int PI_TX_PIN = 17;
const long PI_BAUD = 115200;

// =====================================================
// PCA9685 SERVO DRIVER
// =====================================================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int SERVO_CHANNELS[] = {0, 1, 2, 3};
const int SERVO_COUNT = sizeof(SERVO_CHANNELS) / sizeof(SERVO_CHANNELS[0]);

const int PROTRACT_US[] = {500,  500,  500,  500 };   // UNLOCKED
const int RETRACT_US[]  = {2000, 2000, 2000, 2000};   // LOCKED

const unsigned long SERVO_MOVE_TIME_MS = 300;
const bool STOP_SERVO_AFTER_MOVE = false;

// =====================================================
// LIMIT SWITCHES (INPUT_PULLUP: released=HIGH, pressed=LOW)
// =====================================================
const int LIMIT_SWITCH_1_PIN = 4;
const int LIMIT_SWITCH_2_PIN = 18;

// =====================================================
// STATE
// =====================================================
bool isLocked          = false;
bool isMoving          = false;
bool targetLockedState = false;
unsigned long servoMoveStartMs = 0;

bool lastRawBothPressed  = false;
bool stableBothPressed   = false;
bool pressReady          = true;
unsigned long lastSwitchChangeMs = 0;
const unsigned long DEBOUNCE_MS  = 80;

String pendingCommand = "";   // tracks what triggered the current move
String inputLine      = "";   // UART input buffer from Pi

// =====================================================
// HELPERS
// =====================================================
void sendToBoth(String msg) {
  Serial.println(msg);
  PiSerial.println(msg);
}

bool switch1Pressed()    { return digitalRead(LIMIT_SWITCH_1_PIN) == LOW; }
bool switch2Pressed()    { return digitalRead(LIMIT_SWITCH_2_PIN) == LOW; }
bool bothSwitchesPressed() { return switch1Pressed() && switch2Pressed(); }

int usToPwmCount(int us) { return (us * 4096) / 20000; }

void setServoUS(int ch, int us) {
  pwm.setPWM(ch, 0, usToPwmCount(us));
}

void setAllServosRetract() {
  for (int i = 0; i < SERVO_COUNT; i++)
    setServoUS(SERVO_CHANNELS[i], RETRACT_US[i]);
}

void setAllServosProtract() {
  for (int i = 0; i < SERVO_COUNT; i++)
    setServoUS(SERVO_CHANNELS[i], PROTRACT_US[i]);
}

void stopAllServoSignals() {
  for (int i = 0; i < SERVO_COUNT; i++)
    pwm.setPWM(SERVO_CHANNELS[i], 0, 0);
}

void printStatus() {
  Serial.print("SW1=");
  Serial.print(switch1Pressed() ? "PRESSED" : "RELEASED");
  Serial.print(" | SW2=");
  Serial.print(switch2Pressed() ? "PRESSED" : "RELEASED");
  Serial.print(" | ACTUATOR=");
  if (isMoving) Serial.println("MOVING");
  else          Serial.println(isLocked ? "LOCKED" : "UNLOCKED");
}

// =====================================================
// MOVEMENT (non-blocking)
// =====================================================
void startRetractLock(String triggeredBy = "") {
  if (isMoving) return;
  pendingCommand = triggeredBy;
  sendToBoth("RETRACTING");
  setAllServosRetract();
  isMoving = true;
  targetLockedState = true;
  servoMoveStartMs = millis();
}

void startProtractUnlock(String triggeredBy = "") {
  if (isMoving) return;
  pendingCommand = triggeredBy;
  sendToBoth("PROTRACTING");
  setAllServosProtract();
  isMoving = true;
  targetLockedState = false;
  servoMoveStartMs = millis();
}

void updateServoMovement() {
  if (!isMoving) return;
  if ((millis() - servoMoveStartMs) < SERVO_MOVE_TIME_MS) return;

  isMoving = false;
  isLocked = targetLockedState;

  if (STOP_SERVO_AFTER_MOVE) stopAllServoSignals();

  sendToBoth(isLocked ? "LOCKED" : "UNLOCKED");

  // Send thesis flow completion message
  if      (pendingCommand == "pickup_full_bin")         sendToBoth("pickup_done");
  else if (pendingCommand == "drop_bin_at_disposal")    sendToBoth("disposal_done");
  else if (pendingCommand == "pickup_replacement_bin")  sendToBoth("replacement_pickup_done");
  else if (pendingCommand == "install_replacement_bin") sendToBoth("install_done");
  else if (pendingCommand == "LOCK")                    sendToBoth("LOCK_DONE");
  else if (pendingCommand == "UNLOCK")                  sendToBoth("UNLOCK_DONE");

  pendingCommand = "";
  printStatus();
}

// =====================================================
// LIMIT SWITCH TOGGLE (physical press, debounced)
// =====================================================
void updateSwitchToggle() {
  bool rawBothPressed = bothSwitchesPressed();
  unsigned long now = millis();

  if (rawBothPressed != lastRawBothPressed) {
    lastRawBothPressed = rawBothPressed;
    lastSwitchChangeMs = now;
  }

  if ((now - lastSwitchChangeMs) < DEBOUNCE_MS) return;

  if (rawBothPressed != stableBothPressed) {
    stableBothPressed = rawBothPressed;

    if (stableBothPressed) {
      sendToBoth("DOCKED");
      if (pressReady && !isMoving) {
        pressReady = false;
        if (isLocked) startProtractUnlock("switch_toggle");
        else          startRetractLock("switch_toggle");
        printStatus();
      }
    } else {
      sendToBoth("NOT_DOCKED");
      pressReady = true;
      printStatus();
    }
  }
}

// =====================================================
// UART COMMAND HANDLER (commands from Pi)
// =====================================================
void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  Serial.print("[CMD] "); Serial.println(line);

  String upper = line;
  upper.toUpperCase();

  if (upper == "PING")   { sendToBoth("PONG");   return; }
  if (upper == "STATUS") { printStatus();         return; }

  // Manual commands (from teleop)
  if (upper == "LOCK") {
    if (!isMoving) startRetractLock("LOCK");
    return;
  }
  if (upper == "UNLOCK") {
    if (!isMoving) startProtractUnlock("UNLOCK");
    return;
  }

  // Thesis flow commands (from mission node)
  if (line == "pickup_full_bin" || line == "pickup_replacement_bin") {
    if (!bothSwitchesPressed()) { sendToBoth("ERR,NOT_DOCKED"); return; }
    if (!isMoving) startRetractLock(line);
    return;
  }
  if (line == "drop_bin_at_disposal" || line == "install_replacement_bin") {
    if (!isMoving) startProtractUnlock(line);
    return;
  }

  sendToBoth("ERR,UNKNOWN," + line);
}

// =====================================================
// READ UART FROM PI
// =====================================================
void readPiSerial() {
  while (PiSerial.available()) {
    char c = (char)PiSerial.read();
    if (c == '\n') {
      handleCommand(inputLine);
      inputLine = "";
    } else if (c != '\r') {
      inputLine += c;
    }
  }
}

// =====================================================
// SETUP / LOOP
// =====================================================
void setup() {
  Serial.begin(115200);
  PiSerial.begin(PI_BAUD, SERIAL_8N1, PI_RX_PIN, PI_TX_PIN);

  pinMode(LIMIT_SWITCH_1_PIN, INPUT_PULLUP);
  pinMode(LIMIT_SWITCH_2_PIN, INPUT_PULLUP);

  Wire.begin(21, 22);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  stopAllServoSignals();

  sendToBoth("ACTUATOR_READY");
  sendToBoth("UNLOCKED");
  printStatus();
}

void loop() {
  readPiSerial();          // read UART commands from Pi
  updateSwitchToggle();    // physical limit switch toggle
  updateServoMovement();   // non-blocking servo timer
}
"""
