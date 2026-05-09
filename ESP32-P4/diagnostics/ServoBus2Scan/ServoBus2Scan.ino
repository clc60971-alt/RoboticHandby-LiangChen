#include <Arduino.h>
#include <SCServo.h>

// Minimal diagnostic sketch for the RoboticHand ESP32-P4 servo bus 2.
// It only scans the configured bus and prints which servo IDs reply.

static const int kBusIndex = 2;
static const int kRxPin = 27;
static const int kTxPin = 26;
static const uint32_t kServoBaud = 1000000;
static const uint8_t kScanIdMin = 1;
static const uint8_t kScanIdMax = 30;

SMS_STS sms_sts;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  Serial.println();
  Serial.println("=== Servo Bus 2 Scan ===");
  Serial.printf("bus=%d rx=%d tx=%d baud=%lu\n", kBusIndex, kRxPin, kTxPin, kServoBaud);

  Serial3.begin(kServoBaud, SERIAL_8N1, kRxPin, kTxPin);
  sms_sts.pSerial = &Serial3;
  delay(1000);
}

void loop() {
  bool foundAny = false;
  Serial.println("--- scanning IDs ---");

  for (uint8_t id = kScanIdMin; id <= kScanIdMax; ++id) {
    int reply = sms_sts.Ping(id);
    if (!sms_sts.getLastError()) {
      foundAny = true;
      Serial.printf("FOUND id=%u reply=%d\n", id, reply);
      delay(20);
    }
  }

  if (!foundAny) {
    Serial.println("No servo replied on bus2.");
    Serial.println("Check: power, GND/common ground, bus2 wiring, baud, protocol, and servo ID.");
  }

  Serial.println("Waiting 2 seconds before next scan...");
  delay(2000);
}
