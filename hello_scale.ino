#include <Wire.h>
#include <Adafruit_NAU7802.h>

Adafruit_NAU7802 nau;

const uint8_t TCA_ADDR = 0x70;

void tcaSelect(uint8_t ch) {
  if (ch > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // ESP32 FireBeetle I2C
  Wire.begin(21, 22);   // SDA, SCL

  Serial.println("Init TCA9548A + NAU7802...");

  // Select channel 0 where the NAU7802 is connected
  tcaSelect(0);

  // Init NAU7802 on that channel
  if (!nau.begin()) {
    Serial.println("ERROR: NAU7802 not detected on channel 0");
    while (1) delay(10);
  }
  Serial.println("NAU7802 detected");

  nau.setLDO(NAU7802_3V0);
  nau.setGain(NAU7802_GAIN_128);
  nau.setRate(NAU7802_RATE_40SPS);

  // Throw away some startup samples
  for (uint8_t i = 0; i < 10; i++) {
    while (!nau.available()) delay(1);
    nau.read();
  }

  // Internal calibration
  while (!nau.calibrate(NAU7802_CALMOD_INTERNAL)) {
    Serial.println("Retry internal cal...");
    delay(500);
  }

  // System offset (no weight!)
  while (!nau.calibrate(NAU7802_CALMOD_OFFSET)) {
    Serial.println("Retry offset cal...");
    delay(500);
  }

  Serial.println("Ready.");
}

void loop() {
  // Always select channel 0 before talking to this NAU
  tcaSelect(0);

  if (nau.available()) {
    int32_t raw = nau.read();
    Serial.println(raw);
  }

  // add delay or median logic here if you want
}
