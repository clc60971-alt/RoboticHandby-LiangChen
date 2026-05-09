#include <Arduino.h>
#include <SCServo.h>

// Official-style direct servo read diagnostic for ESP32-P4.
// Purpose:
// 1. Bypass the project control stack completely
// 2. Read servos the same way as FTServo example sketches do
// 3. Help distinguish "project logic issue" vs "bus/ID/wiring issue"

struct BusConfig {
  const char* name;
  HardwareSerial* serial;
  int rxPin;
  int txPin;
};

static const uint32_t kServoBaud = 1000000;
static const uint8_t kIdMin = 1;
static const uint8_t kIdMax = 30;                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         

// Match the current project bus definitions first.
static BusConfig kBuses[] = {
    {"bus0", &Serial1, 21, 20},
    {"bus1", &Serial2, 23, 22},
    {"bus2", &Serial3, 27, 26},
    {"bus3", &Serial4, 33, 32},
};

static SMS_STS gServo;

static void printServoFeedback(uint8_t id) {
  gServo.FeedBack(id);
  if (gServo.getLastError()) {
    Serial.printf("  id=%u feedback error=%d\n", id, gServo.getLastError());
    return;
  }

  const int pos = gServo.ReadPos(-1);
  const int speed = gServo.ReadSpeed(-1);
  const int load = gServo.ReadLoad(-1);
  const int voltage = gServo.ReadVoltage(-1);
  const int temp = gServo.ReadTemper(-1);
  const int move = gServo.ReadMove(-1);
  const int current = gServo.ReadCurrent(-1);

  Serial.printf(
      "  id=%u pos=%d speed=%d load=%d voltage=%d temp=%d move=%d current=%d\n",
      id, pos, speed, load, voltage, temp, move, current);
}

static void scanOneBus(const BusConfig& bus) {
  Serial.println();
  Serial.printf("=== %s rx=%d tx=%d baud=%lu ===\n",
                bus.name, bus.rxPin, bus.txPin, kServoBaud);

  bus.serial->begin(kServoBaud, SERIAL_8N1, bus.rxPin, bus.txPin);
  gServo.pSerial = bus.serial;
  delay(100);

  bool foundAny = false;
  for (uint8_t id = kIdMin; id <= kIdMax; ++id) {
    const int reply = gServo.Ping(id);
    if (!gServo.getLastError()) {
      foundAny = true;
      Serial.printf("FOUND %s id=%u reply=%d\n", bus.name, id, reply);
      printServoFeedback(id);
      delay(20);
    }
  }

  if (!foundAny) {
    Serial.printf("No servo replied on %s\n", bus.name);
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  delay(1000);
  Serial.println();
  Serial.println("=== FTServo Official-Style Read Diagnostic ===");
  Serial.println("This sketch scans all 4 configured servo buses with Ping + FeedBack.");
}

void loop() {
  for (const auto& bus : kBuses) {
    scanOneBus(bus);
  }

  Serial.println();
  Serial.println("Scan complete. Waiting 2 seconds...");
  delay(2000);
}
