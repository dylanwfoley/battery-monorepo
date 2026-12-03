/*
  humidity_logger_output.ino

  Reads a DHT22 every 2 s, averages the valid humidity reads over a 5 s window,
  and holds that average as an analog voltage for a Graphtec GL260 channel.

  Serial Monitor (9600 baud) prints the same lines as Adafruit's DHTtester
  example, so you can check the Arduino-sensor link the same way:
    Humidity: 45.20%  Temperature: 22.30°C 72.14°F  Heat index: ...
    Failed to read from DHT sensor!
  plus one line per 5 s window showing what is being sent to the logger:
    >> Logger output: 45.1 %RH = 2.25 V (2/2 reads OK)

  Mapping:   0 %RH -> 0 V,  100 %RH -> full scale (5 V on 5 V boards)
  Failure:   0 V if every read in a 5 s window failed
  Logger:    channel range 5 V, scaling 0-5 V = 0-100 %RH
             (calibrate: set FORCE_TEST_VOLTAGE below and compare readings)

  Wiring
    DHT22 DATA  -> D2 (with 10k pull-up to 5 V if using the bare 4-pin sensor)
    DHT22 VCC   -> 5V,  DHT22 GND -> GND  (check the module's silkscreen)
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
#define DHT_TYPE DHT22         // DHT11 also works: set READ_INTERVAL_MS to 1000

const unsigned long READ_INTERVAL_MS = 2000;  // DHT22 max rate 0.5 Hz
const unsigned long HOLD_INTERVAL_MS = 5000;  // logged value updates every 5 s
const float RH_FULL_SCALE = 100.0;            // %RH that maps to full-scale output
const float OUTPUT_FULL_SCALE_V = 5.0;        // for the serial printout only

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
float   rhSum    = 0;
uint8_t rhCount  = 0;   // valid reads in this window
uint8_t rdCount  = 0;   // total read attempts in this window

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

// Fan control hook. Called on every read with the FRESH humidity (NAN if it
// failed), not the 5 s held value. Put your humidity PID / fan relay logic here.
void controlUpdate(float rh) {
  if (isnan(rh)) {
    // Decide what the fan should do when a read fails (e.g. hold last state).
    return;
  }
  // e.g. pid.compute(rh); analogWrite(FAN_PIN, output);
}

void setup() {
  Serial.begin(9600);                 // same baud as Adafruit's DHTtester
  Serial.println(F("DHT22 humidity logger output"));
  dht.begin();

#if OUTPUT_MODE == 1
  pinMode(PWM_OUT_PIN, OUTPUT);
#elif OUTPUT_MODE == 2
  analogWriteResolution(12);
#elif OUTPUT_MODE == 3
  dac.begin(MCP4725_ADDR);
#endif

  writeOutput(NAN);                   // 0 V until the first window completes
  lastReadMs = lastHoldMs = millis();
}

void loop() {
  if (FORCE_TEST_VOLTAGE >= 0) {      // calibration mode
    writeOutput(FORCE_TEST_VOLTAGE);
    return;
  }

  unsigned long now = millis();

  // Every read interval: read sensor, print like DHTtester, feed control loop
  if (now - lastReadMs >= READ_INTERVAL_MS) {
    lastReadMs += READ_INTERVAL_MS;
    rdCount++;

    // force=true takes a fresh reading; the two temperature calls then reuse
    // that same reading, so all three values come from one sensor transaction.
    float h = dht.readHumidity(true);
    float t = dht.readTemperature();      // Celsius
    float f = dht.readTemperature(true);  // Fahrenheit

    if (isnan(h) || isnan(t) || isnan(f)) {
      Serial.println(F("Failed to read from DHT sensor!"));
    } else {
      float hif = dht.computeHeatIndex(f, h);
      float hic = dht.computeHeatIndex(t, h, false);

      Serial.print(F("Humidity: "));
      Serial.print(h);
      Serial.print(F("%  Temperature: "));
      Serial.print(t);
      Serial.print(F("°C "));
      Serial.print(f);
      Serial.print(F("°F  Heat index: "));
      Serial.print(hic);
      Serial.print(F("°C "));
      Serial.print(hif);
      Serial.println(F("°F"));
    }

    if (!isnan(h)) {
      rhSum += h;
      rhCount++;
    }
    controlUpdate(h);
  }

  // Every 5 s: output the window average and start a new window
  if (now - lastHoldMs >= HOLD_INTERVAL_MS) {
    lastHoldMs += HOLD_INTERVAL_MS;

    float heldRH = (rhCount > 0) ? rhSum / rhCount : NAN;
    writeOutput(heldRH);

    Serial.print(F(">> Logger output: "));
    if (isnan(heldRH)) {
      Serial.print(F("FAIL = 0.00 V"));
    } else {
      Serial.print(heldRH, 1);
      Serial.print(F(" %RH = "));
      Serial.print(constrain(heldRH / RH_FULL_SCALE, 0.0, 1.0) * OUTPUT_FULL_SCALE_V, 2);
      Serial.print(F(" V"));
    }
    Serial.print(F(" ("));
    Serial.print(rhCount);
    Serial.print('/');
    Serial.print(rdCount);
    Serial.println(F(" reads OK)"));

    rhSum = 0;
    rhCount = 0;
    rdCount = 0;
  }
}
