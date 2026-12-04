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
const bool FORCE_MULTI_TARGET = true;      // at startup, put the radar in multi-target mode (up to 3
                                           // people). In single-target mode it only ever reports one.

// Lingering targets: after someone walks away, the LD2450 often keeps reporting their last
// position, wobbling around one spot. A target that stays within FROZEN_MM of one spot for
// TARGET_TIMEOUT_S seconds is treated as gone (it comes back as soon as it moves again).
// Randoms still lingering: raise FROZEN_MM (150-200) or lower TARGET_TIMEOUT_S.
// Real people vanish while standing still: lower FROZEN_MM or raise TARGET_TIMEOUT_S.
const float TARGET_TIMEOUT_S = 2.0;        // seconds a target may stay in one spot before it's dropped
const int   FROZEN_MM = 65;                // staying within this (mm) of one spot counts as frozen
                                           // (was 20: leftovers wobble more than that, so never dropped)
const float MAX_RANGE_M = 6.0;             // drop targets farther than this...
const float MAX_ANGLE_DEG = 60;            // ...or more than this far off-center (LD2450 sees about +/-60)

// Ghost targets: radar noise (reflections off walls, metal, fans) makes "people" pop up for a
// moment or jump around. A target must be tracked steadily for CONFIRM_S seconds before it is
// shown; if it jumps farther than MAX_JUMP_MM between frames (~0.1 s apart, faster than a person
// can move) it starts over. Raise CONFIRM_S if ghosts still appear, lower it if real people
// show up too slowly.
const float CONFIRM_S = 0;                 // seconds a new target must persist before it's shown.
                                           // 0 = off: heartbeat_display.py does this now (CONFIRM_S there),
                                           // because it can follow people across radar slots
const int   MAX_JUMP_MM = 500;             // a bigger jump between frames counts as a new target
const float MIN_RANGE_M = 0.2;             // drop targets closer than this (noise right at the radar)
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
unsigned long targetsDropped = 0;
unsigned long ghostsFiltered = 0;

// per radar slot: where the target was when it last moved, and when that was
int anchorX[3], anchorY[3];
unsigned long lastMoved[3];
int prevX[3], prevY[3];                    // position in the previous frame
unsigned long firstSeen[3];                // when this slot's current target appeared (or last jumped)
bool slotUsed[3] = {false, false, false};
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
      slotUsed[i] = false;
      Serial.print(",0,0");
      continue;
    }
    int xmm = decodeSigned(frame[b], frame[b + 1]);
    int ymm = abs(decodeSigned(frame[b + 2], frame[b + 3]));            // always in front of the radar
    unsigned long now = millis();

    // ghost check: a new target, or one that teleported, has to prove itself for CONFIRM_S
    if (!slotUsed[i] || abs(xmm - prevX[i]) > MAX_JUMP_MM || abs(ymm - prevY[i]) > MAX_JUMP_MM) {
      firstSeen[i] = now;
      slotUsed[i] = false;                                               // also restart the frozen check
    }
    prevX[i] = xmm;
    prevY[i] = ymm;
    bool unconfirmed = now - firstSeen[i] < (unsigned long)(CONFIRM_S * 1000);

    // frozen check: restart the clock whenever the target moves FROZEN_MM or more
    if (!slotUsed[i] || abs(xmm - anchorX[i]) >= FROZEN_MM || abs(ymm - anchorY[i]) >= FROZEN_MM) {
      anchorX[i] = xmm;
      anchorY[i] = ymm;
      lastMoved[i] = now;
      slotUsed[i] = true;
    }
    bool frozen = now - lastMoved[i] > (unsigned long)(TARGET_TIMEOUT_S * 1000);
    float x = xmm / 1000.0;                                              // mm -> m
    float y = ymm / 1000.0;
    float angle = degrees(atan2(abs(x), y));
    float range = sqrt(x * x + y * y);
    bool outside = range > MAX_RANGE_M || range < MIN_RANGE_M || angle > MAX_ANGLE_DEG;
    if (unconfirmed && !outside) {
      ghostsFiltered++;
      Serial.print(",0,0");                                              // not confirmed yet
      continue;
    }
    if (frozen || outside) {
      targetsDropped++;
      Serial.print(",0,0");                                              // report the slot as empty
      continue;
    }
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

// LD2450 command frame: FD FC FB FA | length (2 bytes) | command (2) | value | 04 03 02 01
// The radar's replies use that same header, so readRadar() skips them.
void sendRadarCommand(uint16_t cmd, const uint8_t* value, int valueLen) {
  const uint8_t head[4] = {0xFD, 0xFC, 0xFB, 0xFA};
  const uint8_t tail[4] = {0x04, 0x03, 0x02, 0x01};
  int len = 2 + valueLen;
  Serial1.write(head, 4);
  Serial1.write((uint8_t)(len & 0xFF));
  Serial1.write((uint8_t)(len >> 8));
  Serial1.write((uint8_t)(cmd & 0xFF));
  Serial1.write((uint8_t)(cmd >> 8));
  if (valueLen > 0) Serial1.write(value, valueLen);
  Serial1.write(tail, 4);
  Serial1.flush();
  delay(150);                                  // give the radar time to answer
}

void setMultiTarget() {
  const uint8_t enableValue[2] = {0x01, 0x00};
  sendRadarCommand(0x00FF, enableValue, 2);    // enter config mode
  sendRadarCommand(0x0090, nullptr, 0);        // multi-target tracking (0x0080 = single target)
  sendRadarCommand(0x00FE, nullptr, 0);        // leave config mode, back to reporting
  while (Serial1.available()) Serial1.read();  // throw away the replies
  Serial.println("# asked the radar for multi-target mode");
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
  if (FORCE_MULTI_TARGET) {
    delay(500);                                // let the radar finish booting
    setMultiTarget();
  }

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
    Serial.print(beaconsHeard);
    Serial.print("   targets dropped: ");
    Serial.print(targetsDropped);
    Serial.print("   ghost frames filtered: ");
    Serial.println(ghostsFiltered);
    lastStatus = millis();
  }
}
