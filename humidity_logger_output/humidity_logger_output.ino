/*
  humidity_logger_output.ino

  Reads a DHT11 once per second, averages the valid reads over a 5 s window,
  and holds that average as an analog voltage for a Graphtec GL260 channel.

  Mapping:   0 %RH -> 0 V,  100 %RH -> full scale (5 V on 5 V boards)
  Failure:   0 V if every read in a 5 s window failed
  Logger:    channel range 5 V, scaling 0-5 V = 0-100 %RH
             (calibrate: set FORCE_TEST_VOLTAGE below and compare readings)

  Wiring
    DHT11 data  -> D2 (with 10k pull-up to 5 V if your module lacks one)
    Output      -> logger channel +
    Arduino GND -> logger channel -

  OUTPUT_MODE 1 (Uno / Nano / Mega): PWM + RC low-pass filter
    D9 ---[10 kOhm]---+---> logger +
                      |
                    [10 uF]
                      |
    GND --------------+---> logger -
    (~1.6 Hz cutoff, ~0.5 s settling per step)

  OUTPUT_MODE 2 (Uno R4 Minima / WiFi): built-in 12-bit DAC on A0, no filter
  OUTPUT_MODE 3: MCP4725 I2C DAC module (SDA/SCL), output from its VOUT pin

  Libraries (Library Manager)
    "DHT sensor library" by Adafruit (+ "Adafruit Unified Sensor")
    Mode 3 only: "Adafruit MCP4725"
*/

#include <DHT.h>

// ---------------- Configuration ----------------
#define OUTPUT_MODE 1          // 1 = PWM+RC, 2 = Uno R4 DAC, 3 = MCP4725

const uint8_t DHT_PIN     = 2;
const uint8_t PWM_OUT_PIN = 9; // mode 1 only
#define DHT_TYPE DHT11

const unsigned long READ_INTERVAL_MS = 1000;  // DHT11 max rate ~1 Hz
const unsigned long HOLD_INTERVAL_MS = 5000;  // logged value updates every 5 s
const float RH_FULL_SCALE = 100.0;            // %RH that maps to full-scale output

// Calibration helper: set to a %RH value (e.g. 20.0, 50.0, 80.0) to output a
// fixed voltage and check what the logger reads. Set to -1 for normal operation.
const float FORCE_TEST_VOLTAGE = -1;
// ------------------------------------------------

#if OUTPUT_MODE == 3
  #include <Wire.h>
  #include <Adafruit_MCP4725.h>
  Adafruit_MCP4725 dac;
  const uint8_t MCP4725_ADDR = 0x60;          // some modules use 0x62
#endif

DHT dht(DHT_PIN, DHT_TYPE);

unsigned long lastReadMs = 0;
unsigned long lastHoldMs = 0;
float   rhSum   = 0;
uint8_t rhCount = 0;
float   heldRH  = NAN;

// Write a %RH value to the analog output. NAN -> 0 V (failure marker).
void writeOutput(float rh) {
  float frac = isnan(rh) ? 0.0 : constrain(rh / RH_FULL_SCALE, 0.0, 1.0);
#if OUTPUT_MODE == 1
  analogWrite(PWM_OUT_PIN, (int)(frac * 255.0 + 0.5));
#elif OUTPUT_MODE == 2
  analogWrite(A0, (int)(frac * 4095.0 + 0.5));
#elif OUTPUT_MODE == 3
  dac.setVoltage((uint16_t)(frac * 4095.0 + 0.5), false);
#endif
}

// Fan control hook. Called every 1 s with the FRESH read (NAN if it failed),
// not the 5 s held value. Put your humidity PID / fan relay logic here.
void controlUpdate(float rh) {
  if (isnan(rh)) {
    // Decide what the fan should do when a read fails (e.g. hold last state).
    return;
  }
  // e.g. pid.compute(rh); analogWrite(FAN_PIN, output);
}

void setup() {
  Serial.begin(115200);
  dht.begin();

#if OUTPUT_MODE == 1
  pinMode(PWM_OUT_PIN, OUTPUT);
#elif OUTPUT_MODE == 2
  analogWriteResolution(12);
#elif OUTPUT_MODE == 3
  dac.begin(MCP4725_ADDR);
#endif

  writeOutput(NAN);                 // 0 V until the first window completes
  lastReadMs = lastHoldMs = millis();
  Serial.println(F("t_ms,rh_read,rh_held"));
}

void loop() {
  if (FORCE_TEST_VOLTAGE >= 0) {    // calibration mode
    writeOutput(FORCE_TEST_VOLTAGE);
    return;
  }

  unsigned long now = millis();

  // Every 1 s: read sensor, feed control loop, accumulate for the average
  if (now - lastReadMs >= READ_INTERVAL_MS) {
    lastReadMs += READ_INTERVAL_MS;

    // force=true: the Adafruit library otherwise returns a cached value for
    // reads less than 2 s apart, which would double-count in the average.
    float rh = dht.readHumidity(true);

    if (!isnan(rh)) {
      rhSum += rh;
      rhCount++;
    }
    controlUpdate(rh);

    Serial.print(now);            Serial.print(',');
    if (isnan(rh)) Serial.print(F("fail")); else Serial.print(rh, 0);
    Serial.print(',');
    if (isnan(heldRH)) Serial.println(F("fail")); else Serial.println(heldRH, 1);
  }

  // Every 5 s: output the window average and start a new window
  if (now - lastHoldMs >= HOLD_INTERVAL_MS) {
    lastHoldMs += HOLD_INTERVAL_MS;

    heldRH = (rhCount > 0) ? rhSum / rhCount : NAN;
    writeOutput(heldRH);

    rhSum = 0;
    rhCount = 0;
  }
}
