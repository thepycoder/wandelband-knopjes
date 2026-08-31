#include <Arduino.h>

const uint8_t BUTTON_D6 = D6;
const uint8_t BUTTON_D5 = D5;
const uint8_t BUTTON_D4 = D4;

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_D6, INPUT_PULLUP);
  pinMode(BUTTON_D5, INPUT_PULLUP);
  pinMode(BUTTON_D4, INPUT_PULLUP);

  Serial.println();
  Serial.println("Button test started");
}

void loop() {
  Serial.print("D6: ");
  Serial.print(digitalRead(BUTTON_D6) == HIGH ? "HIGH" : "LOW");
  Serial.print(" | D5: ");
  Serial.print(digitalRead(BUTTON_D5) == HIGH ? "HIGH" : "LOW");
  Serial.print(" | D4: ");
  Serial.println(digitalRead(BUTTON_D4) == HIGH ? "HIGH" : "LOW");

  delay(250);
}
