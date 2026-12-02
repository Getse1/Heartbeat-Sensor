// Squad beacon - one per teammate (EE 105 Heartbeat Sensor)
//
// Makes this board broadcast "I'm SQUAD-2" over Bluetooth Low Energy so the
// scanner can tell friendlies from unknown contacts.
// Works on any Arduino with BLE: Nano 33 BLE / BLE Sense (with or without the
// EE 105 demo board), Nano 33 IoT, Nano RP2040 Connect.
//
// Setup: Arduino IDE > Library Manager > install "ArduinoBLE".
// Change BEACON_NAME on each board (SQUAD-1, SQUAD-2, ...) so they're all different.
// Power it from a USB power bank and keep it in a pocket or on a lanyard.

#include <ArduinoBLE.h>

const char* BEACON_NAME = "SQUAD-2";   // <-- different on every board

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  if (!BLE.begin()) {
    // Bluetooth failed to start: blink fast forever so you notice.
    while (true) {
      digitalWrite(LED_BUILTIN, HIGH); delay(100);
      digitalWrite(LED_BUILTIN, LOW);  delay(100);
    }
  }

  BLE.setLocalName(BEACON_NAME);
  BLE.setAdvertisingInterval(160);     // 160 x 0.625 ms = every 100 ms, so the scanner hears it often
  BLE.advertise();
}

void loop() {
  BLE.poll();

  // Slow blink = beacon is on and broadcasting.
  digitalWrite(LED_BUILTIN, (millis() / 1000) % 2);
}
