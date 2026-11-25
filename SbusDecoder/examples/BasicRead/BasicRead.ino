// BasicRead - read an RX8R's SBUS pin on an ESP32 and print what the radio is doing.
// Wiring: RX8R SBUS signal -> D2, common GND. Serial monitor at 115200.
#include <Arduino.h>
#include <SbusReceiver.h>

sbus::Receiver rc(Serial1, D2);     // UART1, SBUS wire on D2

void setup() {
  Serial.begin(115200);
  delay(1500);
  rc.begin();
  rc.decoder.startCalibration(0x0003);   // CH1 + CH2 sticks: keep them untouched for ~1 s
}

void loop() {
  rc.update();

  static uint32_t last = 0;
  if (millis() - last >= 200) {
    last = millis();
    if (!rc.connected()) {
      Serial.println("no signal");
    } else {
      Serial.printf("x %+.2f  y %+.2f  SH %d | ok %lu rejected %lu\n",
                    rc.decoder.axis(1), rc.decoder.axis(2), rc.decoder.on(3),
                    (unsigned long)rc.decoder.framesAccepted(),
                    (unsigned long)rc.decoder.framesRejected());
    }
  }
}
