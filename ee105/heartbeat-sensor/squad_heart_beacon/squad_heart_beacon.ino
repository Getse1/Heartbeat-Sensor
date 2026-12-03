// Squad heart-rate beacon (EE 105 Heartbeat Sensor)
//
// For a teammate's board: measures the wearer's pulse with the MAX30102 on
// Module 3 and broadcasts it over Bluetooth with their squad name, e.g. "SQUAD-2:84"
// (name:bpm, bpm = 0 while there's no steady reading). The scanner splits that back
// into name and BPM, and the laptop shows "SQUAD-2  84 bpm" on their dot.
//
// SETUP
//   1. Nano on the demo board, rotary selector on Module 3 (powers the sensor).
//   2. Arduino IDE > Library Manager > install "ArduinoBLE" and
//      "SparkFun MAX3010x Pulse and Proximity Sensor Library".
//   3. Change BEACON_NAME on each board (SQUAD-1, SQUAD-2, ...), upload.
//   4. Unplug from the laptop and run it from a USB power bank. The wearer rests a
//      fingertip lightly on the MAX30102 (small dark part with a clear window; it glows red).
//      The orange LED (and the M3 status LED) flashes with every heartbeat.
//   Optional: while plugged into the laptop, the Serial Monitor shows H,ir,filtered,bpm.
//
// LED codes: fast blinking forever = Bluetooth failed; slow blinking forever = sensor
// not found (check the rotary selector is on Module 3).

#include <ArduinoBLE.h>
#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"

// ----------------------------- settings -----------------------------
const char* BEACON_NAME = "SQUAD-0";          // <-- different on every board
const unsigned long NAME_UPDATE_MS = 2000;    // re-broadcast the BPM every 2 s
const long FINGER_THRESHOLD = 50000;          // IR below this = no finger

// ----------------------------- heart rate -----------------------------
MAX30105 sensor;
const int N = 4;
float rates[N];
int   nRates = 0, rateSpot = 0;
long  lastBeat = 0;
float bpm = 0;
float baseline = 0;

unsigned long lastNameUpdate = 0;
unsigned long ledOffAt = 0;
char advName[24];                             // must stay alive while advertising

void blinkForever(int ms) {
  while (true) {
    digitalWrite(LED_BUILTIN, HIGH); delay(ms);
    digitalWrite(LED_BUILTIN, LOW);  delay(ms);
  }
}

void broadcastBpm() {
  snprintf(advName, sizeof(advName), "%s:%d", BEACON_NAME, (int)(bpm + 0.5));
  BLE.stopAdvertise();
  BLE.setLocalName(advName);
  BLE.advertise();
}

void setup() {
  Serial.begin(115200);                       // no waiting: usually runs on a power bank
  pinMode(LED_BUILTIN, OUTPUT);

  if (!sensor.begin(Wire, I2C_SPEED_STANDARD)) blinkForever(600);
  sensor.setup(0x1F, 4, 2, 400, 411, 4096);   // red + IR

  if (!BLE.begin()) blinkForever(100);
  BLE.setAdvertisingInterval(160);            // every 100 ms
  broadcastBpm();                             // starts as "SQUAD-2:0"
}

void loop() {
  BLE.poll();

  long ir = sensor.getIR();
  bool finger = ir > FINGER_THRESHOLD;

  if (finger && checkForBeat(ir)) {
    long now = millis();
    float rate = 60000.0 / (now - lastBeat);
    lastBeat = now;
    if (rate > 30 && rate < 200) {
      rates[rateSpot] = rate;
      rateSpot = (rateSpot + 1) % N;
      if (nRates < N) nRates++;
      if (nRates == N) {
        float sum = 0;
        for (int i = 0; i < N; i++) sum += rates[i];
        bpm = sum / N;
      }
    }
    digitalWrite(LED_BUILTIN, HIGH);
    ledOffAt = millis() + 60;
  }
  if (ledOffAt && millis() > ledOffAt) { digitalWrite(LED_BUILTIN, LOW); ledOffAt = 0; }

  if (!finger || millis() - lastBeat > 2500) { bpm = 0; nRates = 0; }

  if (millis() - lastNameUpdate > NAME_UPDATE_MS) {
    broadcastBpm();
    lastNameUpdate = millis();
  }

  if (Serial) {                               // debug output only when a laptop is listening
    if (baseline == 0) baseline = ir;
    baseline += 0.02 * (ir - baseline);
    Serial.print("H,"); Serial.print(ir); Serial.print(",");
    Serial.print(finger ? -(ir - baseline) : 0, 1); Serial.print(",");
    Serial.println(bpm, 0);
  }
}
