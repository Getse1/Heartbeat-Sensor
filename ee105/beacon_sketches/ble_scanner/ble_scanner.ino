// Squad beacon scanner - runs on the radar board (EE 105 Heartbeat Sensor)
//
// Listens for SQUAD-x beacons (and the Flipper used for testing) and prints one
// line per beacon heard:
//     F,SQUAD-2,-67,0      (name, signal strength in dBm, bpm = 0)
// which heartbeat_display.py turns into friendly blips.
// It also prints a status line once per second:
//     # still scanning, named devices heard: 12
// (lines starting with # are ignored by heartbeat_display.py)
//
// Use it on its own now to test the beacons; once the radar arrives, copy the
// pieces marked "MERGE" into the radar sketch. BLE uses the board's built-in
// radio, so it doesn't conflict with the radar on Serial1 (pins D0/D1).
//
// Setup: Arduino IDE > Library Manager > install "ArduinoBLE".
// Note: setup() waits for the laptop to open the port (Serial Monitor or
// heartbeat_display.py), so this board must stay plugged into the laptop.

#include <ArduinoBLE.h>                          // MERGE

const char* PREFIX = "SQUAD-";                   // MERGE: only report our own beacons
const char* TEST_NAME = "bebe";                  // MERGE: also report the Flipper (L0bebe); lowercase, "" to turn off
unsigned long lastScanRestart = 0;               // MERGE
unsigned long lastStatus = 0;                    // MERGE
int heardCount = 0;                              // MERGE

void setup() {
  Serial.begin(115200);                          // must match the Python program
  while (!Serial) {}                             // wait for the laptop, so the messages below aren't lost
  Serial.println("# scanner starting...");

  if (!BLE.begin()) {                            // MERGE (from here...
    Serial.println("# BLE failed to start - unplug the board, plug it back in, and try again");
    while (true) {}
  }
  BLE.scan(true);                                // true = report every packet, not just the first
  lastScanRestart = millis();                    // ...to here)
  Serial.println("# scanning for beacons...");
}

void loop() {
  checkBeacons();                                // MERGE: call this every loop, keep loop() fast

  // (radar reading goes here later)
}

void checkBeacons() {                            // MERGE (whole function)
  BLEDevice dev = BLE.available();
  if (dev && dev.hasLocalName()) {
    String name = dev.localName();
    String lower = name;
    lower.toLowerCase();
    bool isTest = strlen(TEST_NAME) > 0 && lower.indexOf(TEST_NAME) >= 0;
    if (name.startsWith(PREFIX) || isTest) {
      heardCount++;
      Serial.print("F,");
      Serial.print(name);
      Serial.print(",");
      Serial.print(dev.rssi());
      Serial.println(",0");
    }
  }

  // Status line once per second, so you can tell the sketch is alive.
  if (millis() - lastStatus > 1000) {
    Serial.print("# still scanning, named devices heard: ");
    Serial.println(heardCount);
    lastStatus = millis();
  }

  // Restarting the scan every few seconds keeps reports flowing on long runs.
  if (millis() - lastScanRestart > 5000) {
    BLE.stopScan();
    BLE.scan(true);
    lastScanRestart = millis();
  }
}
