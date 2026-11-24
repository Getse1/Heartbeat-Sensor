// Squad beacon scanner - runs on the radar board (EE 105 Heartbeat Sensor)
//
// Listens for SQUAD-x beacons and prints one line per beacon heard:
//     F,SQUAD-2,-67,0      (name, signal strength in dBm, bpm = 0)
// which heartbeat_display.py turns into friendly blips.
//
// Use it on its own now to test the beacons; once the radar arrives, copy the
// pieces marked "MERGE" into the radar sketch. BLE uses the board's built-in
// radio, so it doesn't conflict with the radar on Serial1 (pins D0/D1).
//
// Setup: Arduino IDE > Library Manager > install "ArduinoBLE".

#include <ArduinoBLE.h>                          // MERGE

const char* PREFIX = "SQUAD-";                   // MERGE: only report our own beacons
unsigned long lastScanRestart = 0;               // MERGE

void setup() {
  Serial.begin(115200);                          // must match the Python program

  if (!BLE.begin()) {                            // MERGE (from here...
    Serial.println("BLE failed to start");
    while (true) {}
  }
  BLE.scan(true);                                // true = report every packet, not just the first
  lastScanRestart = millis();                    // ...to here)
}

void loop() {
  checkBeacons();                                // MERGE: call this every loop, keep loop() fast

  // (radar reading goes here later)
}

void checkBeacons() {                            // MERGE (whole function)
  BLEDevice dev = BLE.available();
  if (dev && dev.hasLocalName()) {
    String name = dev.localName();
    if (name.startsWith(PREFIX)) {
      Serial.print("F,");
      Serial.print(name);
      Serial.print(",");
      Serial.print(dev.rssi());
      Serial.println(",0");
    }
  }

  // Restarting the scan every few seconds keeps reports flowing on long runs.
  if (millis() - lastScanRestart > 5000) {
    BLE.stopScan();
    BLE.scan(true);
    lastScanRestart = millis();
  }
}
