// Radar + beacon scanner for the HLK-LD2450 (EE 105 Heartbeat Sensor)
//
// Reads the LD2450 on Serial1 and listens for SQUAD-x Bluetooth beacons, then
// prints lines for heartbeat_display.py over USB:
//     R,x1,y1,x2,y2,x3,y3   up to 3 people, in meters (0,0 = empty slot), ~10x per second
//     F,SQUAD-2,-67,0       a beacon: name, signal strength (dBm), bpm
//     # ...                 status / debug lines (ignored by the display)
//
// WIRING (LD2450 -> Nano 33 BLE Sense Rev2) - check the labels/datasheet for your cable's colors
//     5V  -> VIN (or the power bank's 5 V, with the grounds joined)
//     GND -> GND
//     TX  -> RX (D0)
//     RX  -> TX (D1)
//
// Setup: Arduino IDE > Library Manager > install "ArduinoBLE".
// This board must stay plugged into the laptop (setup waits for the port to open).

#include <ArduinoBLE.h>

// ----------------------------- settings -----------------------------
const unsigned long RADAR_BAUD = 256000;   // LD2450 default. If "radar frames" stays at 0, use the
                                           // HLKRadarTool app to set the radar to 115200, and put 115200 here.
const bool FLIP_X = false;                 // set true if dots move left when you step right
const char* PREFIX = "SQUAD-";             // teammates' beacons
const char* TEST_NAME = "bebe";            // also report the Flipper (L0bebe); "" to turn off

// ----------------------------- radar parsing -----------------------------
// LD2450 frame: AA FF 03 00 | 3 targets x 8 bytes | 55 CC   (30 bytes)
// Each target: x, y, speed, resolution (16-bit little-endian; x/y in mm).
const uint8_t HEADER[4] = {0xAA, 0xFF, 0x03, 0x00};
const int FRAME_LEN = 30;
uint8_t frame[FRAME_LEN];
int framePos = 0;

unsigned long radarFrames = 0;
unsigned long beaconsHeard = 0;
unsigned long lastStatus = 0;
unsigned long lastScanRestart = 0;

// The LD2450 marks the sign with the top bit: 1 = positive, 0 = negative.
int decodeSigned(uint8_t lo, uint8_t hi) {
  uint16_t raw = lo | (hi << 8);
  int value = raw & 0x7FFF;
  return (raw & 0x8000) ? value : -value;
}

void handleFrame() {
  radarFrames++;
  Serial.print("R");
  for (int i = 0; i < 3; i++) {
    int b = 4 + 8 * i;
    bool empty = true;
    for (int k = 0; k < 8; k++) {
      if (frame[b + k] != 0) empty = false;
    }
    if (empty) {
      Serial.print(",0,0");
      continue;
    }
    float x = decodeSigned(frame[b], frame[b + 1]) / 1000.0;           // mm -> m
    float y = abs(decodeSigned(frame[b + 2], frame[b + 3])) / 1000.0;  // always in front of the radar
    if (FLIP_X) x = -x;
    Serial.print(",");
    Serial.print(x, 2);
    Serial.print(",");
    Serial.print(y, 2);
  }
  Serial.println();
}

void readRadar() {
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    if (framePos < 4) {                       // still looking for the header
      if (c == HEADER[framePos]) {
        frame[framePos++] = c;
      } else if (c == HEADER[0]) {
        frame[0] = c;
        framePos = 1;
      } else {
        framePos = 0;
      }
    } else {
      frame[framePos++] = c;
      if (framePos == FRAME_LEN) {
        if (frame[28] == 0x55 && frame[29] == 0xCC) handleFrame();   // only complete, valid frames
        framePos = 0;
      }
    }
  }
}

// ----------------------------- beacons -----------------------------
void checkBeacons() {
  BLEDevice dev = BLE.available();
  if (dev && dev.hasLocalName()) {
    String name = dev.localName();
    String lower = name;
    lower.toLowerCase();
    bool isTest = strlen(TEST_NAME) > 0 && lower.indexOf(TEST_NAME) >= 0;
    if (name.startsWith(PREFIX) || isTest) {
      // heart-rate beacons broadcast "SQUAD-2:84" (name:bpm); plain beacons just "SQUAD-2"
      int bpm = 0;
      int colon = name.indexOf(':');
      if (colon >= 0) {
        bpm = name.substring(colon + 1).toInt();
        name = name.substring(0, colon);
      }
      beaconsHeard++;
      Serial.print("F,");
      Serial.print(name);
      Serial.print(",");
      Serial.print(dev.rssi());
      Serial.print(",");
      Serial.println(bpm);
    }
  }
  if (millis() - lastScanRestart > 5000) {     // keeps beacon reports flowing on long runs
    BLE.stopScan();
    BLE.scan(true);
    lastScanRestart = millis();
  }
}

// ----------------------------- main -----------------------------
void setup() {
  Serial.begin(115200);
  while (!Serial) {}                           // wait for the laptop so these messages aren't lost
  Serial.println("# scanner starting (LD2450)...");

  Serial1.begin(RADAR_BAUD);

  if (!BLE.begin()) {
    Serial.println("# BLE failed to start - beacons off, radar still running");
  } else {
    BLE.scan(true);
    lastScanRestart = millis();
  }
  Serial.println("# reading radar and scanning for beacons...");
}

void loop() {
  readRadar();       // keep loop() fast: no delay() anywhere
  checkBeacons();

  if (millis() - lastStatus > 1000) {
    Serial.print("# radar frames: ");
    Serial.print(radarFrames);
    Serial.print("   beacons heard: ");
    Serial.println(beaconsHeard);
    lastStatus = millis();
  }
}
