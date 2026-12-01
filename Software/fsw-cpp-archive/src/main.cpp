#include <SPI.h>
#include <RF24.h>

RF24 radio(4, 5);  // CE, CSN

void setup() {
  Serial.begin(115200);
  delay(500);
  if (!radio.begin()) {
    Serial.println("radio.begin() failed - check wiring/power");
    while (1) {}
  }
  Serial.println(radio.isChipConnected() ? "nRF24 detected" : "No SPI response");
  radio.setPALevel(RF24_PA_LOW);   // keep power low for bench testing
  radio.printPrettyDetails();      // dumps registers to Serial
}

void loop() {}