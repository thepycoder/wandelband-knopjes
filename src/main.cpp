#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <Wire.h>
#include <cstdlib>
#include <esp_bt.h>
#include <esp_wifi.h>

constexpr uint8_t BUTTON_START_STOP = 25;  // Former D5 button
constexpr uint8_t BUTTON_SPEED_DOWN = 26;  // Former D4 button
constexpr uint8_t BUTTON_SPEED_UP = 27;    // Former D6 button

constexpr uint8_t OLED_SDA = 21;
constexpr uint8_t OLED_SCL = 22;
constexpr uint8_t OLED_ADDRESS = 0x3C;
constexpr uint8_t SCREEN_WIDTH = 128;
constexpr uint8_t SCREEN_HEIGHT = 64;

constexpr char WALKINGPAD_ADDRESS[] = "04:57:91:B0:F1:71";
constexpr char WALKINGPAD_SERVICE[] = "0000fe00-0000-1000-8000-00805f9b34fb";
constexpr char WALKINGPAD_NOTIFY[] = "0000fe01-0000-1000-8000-00805f9b34fb";
constexpr char WALKINGPAD_COMMAND[] = "0000fe02-0000-1000-8000-00805f9b34fb";

constexpr uint8_t MODE_MANUAL = 1;
constexpr uint8_t MIN_SPEED_UNITS = 5;       // 0.5 km/h, the pad's minimum
constexpr uint8_t MAX_SPEED_UNITS = 60;      // 6.0 km/h, the pad's maximum
constexpr uint8_t DEFAULT_SPEED_UNITS = 20;  // 2.0 km/h
constexpr uint8_t SPEED_STEP_UNITS = 5;      // 0.5 km/h

constexpr uint32_t BUTTON_DEBOUNCE_MS = 40;
constexpr uint32_t MIN_COMMAND_INTERVAL_MS = 690;
constexpr uint32_t STATUS_INTERVAL_MS = 750;
constexpr uint32_t RECONNECT_INTERVAL_MS = 5000;
constexpr uint32_t REQUESTED_SPEED_DISPLAY_MS = 1500;

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool displayAvailable = false;

NimBLEClient *walkingPadClient = nullptr;
NimBLERemoteCharacteristic *notifyCharacteristic = nullptr;
NimBLERemoteCharacteristic *commandCharacteristic = nullptr;

volatile bool padConnected = false;
volatile bool beltRunning = false;
volatile uint8_t currentSpeedUnits = 0;
volatile uint8_t requestedSpeedUnits = DEFAULT_SPEED_UNITS;
volatile bool speedSetByController = false;
volatile uint32_t stepCount = 0;
volatile uint8_t beltState = 0;
volatile uint8_t manualMode = 0;
volatile bool statusPending = false;
volatile bool displayDirty = true;

uint32_t lastCommandAt = 0;
uint32_t lastStatusRequestAt = 0;
uint32_t lastConnectionAttemptAt = 0;
uint32_t lastDisplayAt = 0;
uint32_t requestedSpeedDisplayUntil = 0;

constexpr size_t SERIAL_COMMAND_BUFFER_SIZE = 40;
char serialCommandBuffer[SERIAL_COMMAND_BUFFER_SIZE];
size_t serialCommandLength = 0;
bool serialCommandOverflowed = false;

class Button {
 public:
  explicit Button(uint8_t pin) : pin(pin) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    stableState = digitalRead(pin);
    lastReading = stableState;
    pressArmed = stableState == HIGH;
    lastChangeAt = millis();
  }

  bool wasPressed() {
    const bool reading = digitalRead(pin);
    const uint32_t now = millis();

    if (reading != lastReading) {
      lastReading = reading;
      lastChangeAt = now;
    }

    if (reading != stableState && now - lastChangeAt >= BUTTON_DEBOUNCE_MS) {
      stableState = reading;
      if (stableState == HIGH) {
        pressArmed = true;
      } else if (pressArmed) {
        pressArmed = false;
        return true;
      }
    }

    return false;
  }

 private:
  const uint8_t pin;
  bool lastReading = HIGH;
  bool stableState = HIGH;
  bool pressArmed = true;
  uint32_t lastChangeAt = 0;
};

Button startStopButton(BUTTON_START_STOP);
Button speedDownButton(BUTTON_SPEED_DOWN);
Button speedUpButton(BUTTON_SPEED_UP);

class WalkingPadClientCallbacks : public NimBLEClientCallbacks {
 public:
  void onDisconnect(NimBLEClient *client, int reason) override {
    padConnected = false;
    notifyCharacteristic = nullptr;
    commandCharacteristic = nullptr;
    displayDirty = true;
    Serial.printf("WalkingPad disconnected (reason %d)\n", reason);
  }
};

WalkingPadClientCallbacks clientCallbacks;

void disableUnusedRadios() {
  WiFi.persistent(false);
  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_OFF);
  esp_wifi_stop();
  esp_wifi_deinit();

  // BLE is needed, but Bluetooth Classic is not.
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
}

bool validCurrentStatus(const uint8_t *data, size_t length) {
  if (length < 20 || data[0] != 0xF8 || data[1] != 0xA2 || data[length - 1] != 0xFD) {
    return false;
  }

  uint8_t checksum = 0;
  for (size_t i = 1; i < length - 2; ++i) {
    checksum += data[i];
  }

  return checksum == data[length - 2];
}

uint32_t readThreeByteInteger(const uint8_t *data) {
  return (static_cast<uint32_t>(data[0]) << 16) |
         (static_cast<uint32_t>(data[1]) << 8) |
         static_cast<uint32_t>(data[2]);
}

void onWalkingPadNotification(NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
  if (!validCurrentStatus(data, length)) {
    return;
  }

  const uint8_t speed = data[3];
  currentSpeedUnits = speed;
  beltState = data[2];
  manualMode = data[4];
  if (!speedSetByController && speed > 0) {
    requestedSpeedUnits = speed;
  }
  beltRunning = speed > 0;
  stepCount = readThreeByteInteger(data + 11);
  statusPending = true;
  displayDirty = true;
}

bool sendCommand(uint8_t *command, size_t length) {
  if (!padConnected || walkingPadClient == nullptr || !walkingPadClient->isConnected() ||
      commandCharacteristic == nullptr) {
    return false;
  }

  command[length - 2] = 0;
  for (size_t i = 1; i < length - 2; ++i) {
    command[length - 2] += command[i];
  }

  if (lastCommandAt != 0) {
    const uint32_t elapsed = millis() - lastCommandAt;
    if (elapsed < MIN_COMMAND_INTERVAL_MS) {
      delay(MIN_COMMAND_INTERVAL_MS - elapsed);
    }
  }

  const bool sent = commandCharacteristic->writeValue(command, length, false);
  if (sent) {
    lastCommandAt = millis();
  }
  return sent;
}

bool requestStatus() {
  uint8_t command[] = {0xF7, 0xA2, 0x00, 0x00, 0xA2, 0xFD};
  return sendCommand(command, sizeof(command));
}

bool switchMode(uint8_t mode) {
  uint8_t command[] = {0xF7, 0xA2, 0x02, mode, 0xFF, 0xFD};
  return sendCommand(command, sizeof(command));
}

bool changeSpeed(uint8_t speed) {
  uint8_t command[] = {0xF7, 0xA2, 0x01, speed, 0xFF, 0xFD};
  return sendCommand(command, sizeof(command));
}

bool startBelt() {
  uint8_t command[] = {0xF7, 0xA2, 0x04, 0x01, 0xFF, 0xFD};
  return sendCommand(command, sizeof(command));
}

bool connectToWalkingPad() {
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(50);

  Serial.printf("Scanning for %s...\n", WALKINGPAD_ADDRESS);
  const NimBLEScanResults results = scan->getResults(5000, false);
  const NimBLEAdvertisedDevice *walkingPad = nullptr;

  for (int i = 0; i < results.getCount(); ++i) {
    const NimBLEAdvertisedDevice *device = results.getDevice(i);
    if (device == nullptr) {
      continue;
    }

    const String address = device->getAddress().toString().c_str();
    if (address.equalsIgnoreCase(WALKINGPAD_ADDRESS)) {
      walkingPad = device;
      break;
    }
  }

  if (walkingPad == nullptr) {
    Serial.println("WalkingPad not found");
    return false;
  }

  if (walkingPadClient == nullptr) {
    walkingPadClient = NimBLEDevice::createClient();
    walkingPadClient->setClientCallbacks(&clientCallbacks, false);
    walkingPadClient->setConnectTimeout(10000);
  }

  speedSetByController = false;
  Serial.println("Connecting to WalkingPad...");
  if (!walkingPadClient->connect(walkingPad, true, false, true)) {
    Serial.println("WalkingPad connection failed");
    return false;
  }

  NimBLERemoteService *service = walkingPadClient->getService(WALKINGPAD_SERVICE);
  if (service == nullptr) {
    Serial.println("WalkingPad service not found");
    walkingPadClient->disconnect();
    return false;
  }

  notifyCharacteristic = service->getCharacteristic(WALKINGPAD_NOTIFY);
  commandCharacteristic = service->getCharacteristic(WALKINGPAD_COMMAND);
  if (notifyCharacteristic == nullptr || commandCharacteristic == nullptr ||
      !notifyCharacteristic->canNotify() ||
      (!commandCharacteristic->canWriteNoResponse() && !commandCharacteristic->canWrite())) {
    Serial.println("WalkingPad characteristics not found");
    walkingPadClient->disconnect();
    notifyCharacteristic = nullptr;
    commandCharacteristic = nullptr;
    return false;
  }

  if (!notifyCharacteristic->subscribe(true, onWalkingPadNotification)) {
    Serial.println("Could not enable WalkingPad notifications");
    walkingPadClient->disconnect();
    notifyCharacteristic = nullptr;
    commandCharacteristic = nullptr;
    return false;
  }

  padConnected = true;
  lastStatusRequestAt = millis();
  Serial.println("WalkingPad connected");
  requestStatus();
  return true;
}

void adjustSpeed(int16_t delta) {
  int16_t speed = requestedSpeedUnits;
  if (speed == 0) {
    speed = currentSpeedUnits > 0 ? currentSpeedUnits : DEFAULT_SPEED_UNITS;
  }

  speed = constrain(speed + delta, MIN_SPEED_UNITS, MAX_SPEED_UNITS);
  if (changeSpeed(static_cast<uint8_t>(speed))) {
    requestedSpeedUnits = static_cast<uint8_t>(speed);
    speedSetByController = true;
    requestedSpeedDisplayUntil = millis() + REQUESTED_SPEED_DISPLAY_MS;
    displayDirty = true;
    Serial.printf("Requested speed: %.1f km/h\n", speed / 10.0f);
  }
}

void setSpeedKilometersPerHour(float speedKilometersPerHour) {
  if (!padConnected) {
    Serial.println("WalkingPad is not connected");
    return;
  }

  if (speedKilometersPerHour == 0.0f) {
    if (changeSpeed(0)) {
      beltRunning = false;
      displayDirty = true;
      Serial.println("Belt stopped");
    }
    return;
  }

  const int16_t protocolSpeed = constrain(
      static_cast<int16_t>(speedKilometersPerHour * 10.0f + 0.5f), MIN_SPEED_UNITS, MAX_SPEED_UNITS);
  if (changeSpeed(static_cast<uint8_t>(protocolSpeed))) {
    requestedSpeedUnits = static_cast<uint8_t>(protocolSpeed);
    speedSetByController = true;
    requestedSpeedDisplayUntil = millis() + REQUESTED_SPEED_DISPLAY_MS;
    displayDirty = true;
    Serial.printf("Requested speed: %.1f km/h\n", protocolSpeed / 10.0f);
  }
}

bool startWalkingPad() {
  if (!padConnected) {
    Serial.println("WalkingPad is not connected");
    return false;
  }

  if (beltRunning) {
    Serial.println("Belt is already running");
    return true;
  }

  if (!switchMode(MODE_MANUAL)) {
    Serial.println("Could not switch WalkingPad to manual mode");
    return false;
  }

  if (!startBelt()) {
    Serial.println("Could not start belt");
    return false;
  }

  beltRunning = true;
  displayDirty = true;
  Serial.println("Belt started");
  return true;
}

bool stopWalkingPad() {
  if (!padConnected) {
    Serial.println("WalkingPad is not connected");
    return false;
  }

  if (!changeSpeed(0)) {
    Serial.println("Could not stop belt");
    return false;
  }

  beltRunning = false;
  displayDirty = true;
  Serial.println("Belt stopped");
  return true;
}

void toggleBelt() {
  if (beltRunning) {
    stopWalkingPad();
  } else {
    startWalkingPad();
  }
}

void printCurrentStatus() {
  const uint8_t speed = currentSpeedUnits;
  const uint8_t selectedSpeed = requestedSpeedUnits;
  const uint32_t steps = stepCount;
  Serial.printf("Status: belt=%s, speed=%.1f km/h, target=%.1f km/h, steps=%lu, state=%u, mode=%s\n",
                beltRunning ? "running" : "stopped", speed / 10.0f,
                selectedSpeed / 10.0f, static_cast<unsigned long>(steps), beltState,
                manualMode ? "manual" : "automatic");
}

void printPendingStatus() {
  if (!statusPending) {
    return;
  }

  statusPending = false;
  printCurrentStatus();
}

void printSerialHelp() {
  Serial.println("Commands:");
  Serial.println("  start          start the belt");
  Serial.println("  stop           stop the belt");
  Serial.println("  toggle         start or stop the belt");
  Serial.println("  speed <km/h>   set speed, e.g. speed 2.0");
  Serial.println("  speed +        increase by 0.5 km/h");
  Serial.println("  speed -        decrease by 0.5 km/h");
  Serial.println("  status         print the latest status");
  Serial.println("  help           print this help");
}

void processSerialCommand(char *commandText) {
  String command(commandText);
  command.trim();
  command.toLowerCase();

  if (command.length() == 0) {
    return;
  }

  if (command == "start") {
    startWalkingPad();
  } else if (command == "stop") {
    stopWalkingPad();
  } else if (command == "toggle") {
    toggleBelt();
  } else if (command == "speed +" || command == "up") {
    adjustSpeed(SPEED_STEP_UNITS);
  } else if (command == "speed -" || command == "down") {
    adjustSpeed(-SPEED_STEP_UNITS);
  } else if (command == "status") {
    printCurrentStatus();
  } else if (command == "help") {
    printSerialHelp();
  } else if (command.startsWith("speed ")) {
    String value = command.substring(6);
    value.trim();
    const char *valueText = value.c_str();
    char *end = nullptr;
    const float speedKilometersPerHour = strtof(valueText, &end);
    while (*end == ' ' || *end == '\t') {
      ++end;
    }

    if (end == valueText || *end != '\0' || speedKilometersPerHour < 0.0f) {
      Serial.println("Invalid speed; use e.g. speed 2.0");
    } else {
      setSpeedKilometersPerHour(speedKilometersPerHour);
    }
  } else {
    Serial.println("Unknown command; type help");
  }
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());

    if (character == '\r') {
      continue;
    }

    if (character == '\n') {
      if (serialCommandOverflowed) {
        Serial.println("Command is too long");
      } else {
        serialCommandBuffer[serialCommandLength] = '\0';
        processSerialCommand(serialCommandBuffer);
      }
      serialCommandLength = 0;
      serialCommandOverflowed = false;
    } else if (!serialCommandOverflowed) {
      if (serialCommandLength < SERIAL_COMMAND_BUFFER_SIZE - 1) {
        serialCommandBuffer[serialCommandLength++] = character;
      } else {
        serialCommandOverflowed = true;
      }
    }
  }
}

void updateDisplay() {
  if (!displayAvailable) {
    return;
  }

  const uint32_t now = millis();
  if (!displayDirty && now - lastDisplayAt < 500) {
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  if (now < requestedSpeedDisplayUntil) {
    const String speedText = String(requestedSpeedUnits / 10.0f, 1);
    const int16_t speedWidth = static_cast<int16_t>(speedText.length()) * 24;
    display.setTextSize(4);
    display.setCursor((SCREEN_WIDTH - speedWidth) / 2, 0);
    display.print(speedText);
    display.setTextSize(2);
    display.setCursor((SCREEN_WIDTH - 48) / 2, 48);
    display.print("km/h");
  } else {
    const uint32_t shownSteps = stepCount > 99999 ? 99999 : stepCount;
    const String stepsText = String(shownSteps);
    const int16_t stepsWidth = static_cast<int16_t>(stepsText.length()) * 24;
    display.setTextSize(4);
    display.setCursor((SCREEN_WIDTH - stepsWidth) / 2, 0);
    display.print(stepsText);

    const String speedText = String(currentSpeedUnits / 10.0f, 1) + " km/h";
    const int16_t speedWidth = static_cast<int16_t>(speedText.length()) * 12;
    int16_t speedX = (SCREEN_WIDTH - speedWidth) / 2;
    if (speedX < 0) {
      speedX = 0;
    }
    display.setTextSize(2);
    display.setCursor(speedX, 48);
    display.print(speedText);
  }
  display.display();

  lastDisplayAt = now;
  displayDirty = false;
}

void setup() {
  Serial.begin(115200);

  disableUnusedRadios();

  startStopButton.begin();
  speedDownButton.begin();
  speedUpButton.begin();

  Wire.begin(OLED_SDA, OLED_SCL);
  displayAvailable = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS);
  if (!displayAvailable) {
    Serial.println("OLED not found");
  }

  NimBLEDevice::init("WalkingPad control");
  NimBLEDevice::setPower(3);
  lastConnectionAttemptAt = millis() - RECONNECT_INTERVAL_MS;
  Serial.println("WalkingPad serial control ready");
  printSerialHelp();
}

void loop() {
  const uint32_t now = millis();
  handleSerialInput();

  if (walkingPadClient == nullptr || !walkingPadClient->isConnected()) {
    if (padConnected) {
      padConnected = false;
      notifyCharacteristic = nullptr;
      commandCharacteristic = nullptr;
      speedSetByController = false;
      displayDirty = true;
    }

    if (now - lastConnectionAttemptAt >= RECONNECT_INTERVAL_MS) {
      lastConnectionAttemptAt = now;
      connectToWalkingPad();
    }
  } else {
    printPendingStatus();

    if (startStopButton.wasPressed()) {
      toggleBelt();
    }
    if (speedDownButton.wasPressed()) {
      adjustSpeed(-SPEED_STEP_UNITS);
    }
    if (speedUpButton.wasPressed()) {
      adjustSpeed(SPEED_STEP_UNITS);
    }

    if (now - lastStatusRequestAt >= STATUS_INTERVAL_MS) {
      if (requestStatus()) {
        lastStatusRequestAt = millis();
      }
    }
  }

  updateDisplay();
  delay(5);
}
