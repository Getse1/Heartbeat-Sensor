// Heart-rate monitor - MAX30102 pulse sensor on Module 3 of the EE 105 demo board
//
// The MAX30102 (U5 on the schematic) shines red + infrared light into your
// fingertip and measures how much comes back; the tiny dip with each heartbeat
// gives your pulse. It talks to the Nano over I2C (SDA/SCL), so no analog pin
// needs to be chosen.
//
// Prints lines for heartbeat_display.py over USB:
//     H,ir,filtered,bpm     (bpm = 0 until it has a steady reading)
//
// SETUP
//   1. Nano on the demo board, rotary selector on Module 3 (powers the sensor).
//   2. Arduino IDE > Library Manager > install
//      "SparkFun MAX3010x Pulse and Proximity Sensor Library".
//   3. Upload, open the Serial Monitor (115200). Rest a fingertip LIGHTLY on the
//      MAX30102 (small dark part with a clear window; it glows red) and keep still.
//      The last number settles to your BPM in ~5-10 s.
//   4. Close the monitor and run:  python3 heartbeat_display.py --heart YOUR_PORT

#include <Wire.h>
#include "MAX30105.h"      // the SparkFun library handles the MAX30102 too
#include "heartRate.h"     // SparkFun's beat detector

MAX30105 sensor;

const long FINGER_THRESHOLD = 50000;   // IR reading below this = no finger on the sensor
const int  N = 4;                      // average the last 4 beats
float rates[N];
int   nRates = 0, rateSpot = 0;
long  lastBeat = 0;
float bpm = 0;
float baseline = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  pinMode(LED_BUILTIN, OUTPUT);        // on this board D13 is also the M3 status LED

  if (!sensor.begin(Wire, I2C_SPEED_STANDARD)) {   // 100 kHz: slower but more reliable
    // Say why: read the chip's ID register (0xFF) ourselves. A MAX30102 answers 0x15.
    Wire.beginTransmission(0x57);
    Wire.write(0xFF);
    byte err = Wire.endTransmission(false);
    Wire.requestFrom(0x57, 1);
    int id = Wire.available() ? Wire.read() : -1;
    Serial.print("# MAX30102 not found. I2C error: ");
    Serial.print(err);
    Serial.print("  part ID: 0x");
    Serial.println(id, HEX);
    Serial.println("# (error 2 = no answer: is the rotary selector on Module 3?)");
    while (true) {}
  }
  // brightness, sample average, LED mode (2 = red + IR), sample rate, pulse width, ADC range
  sensor.setup(0x1F, 4, 2, 400, 411, 4096);
  Serial.println("# heart monitor ready - rest a fingertip on the sensor");
}

void loop() {
  long ir = sensor.getIR();
  bool finger = ir > FINGER_THRESHOLD;

  if (finger && checkForBeat(ir)) {
    long now = millis();
    float rate = 60000.0 / (now - lastBeat);
    lastBeat = now;
    if (rate > 30 && rate < 200) {                 // ignore impossible values
      rates[rateSpot] = rate;
      rateSpot = (rateSpot + 1) % N;
      if (nRates < N) nRates++;
      if (nRates == N) {
        float sum = 0;
        for (int i = 0; i < N; i++) sum += rates[i];
        bpm = sum / N;
      }
    }
    digitalWrite(LED_BUILTIN, HIGH);               // flash with each beat
  } else {
    digitalWrite(LED_BUILTIN, LOW);
  }

  if (!finger || millis() - lastBeat > 2500) {     // finger off or pulse lost: start over
    bpm = 0;
    nRates = 0;
  }

  // drift-free waveform for the display's plot
  if (baseline == 0) baseline = ir;
  baseline += 0.02 * (ir - baseline);
  float filtered = finger ? -(ir - baseline) : 0;  // flipped so beats point up

  Serial.print("H,");
  Serial.print(ir);
  Serial.print(",");
  Serial.print(filtered, 1);
  Serial.print(",");
  Serial.println(bpm, 0);
}
