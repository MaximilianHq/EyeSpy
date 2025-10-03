#include <Servo.h>

#define SERVO1 2
#define SERVO2 3
#define SERVO3 4
#define SERVO4 5
#define SERVO5 6

Servo servo[5];
const int NUM_SERVOS = 5;
const int servoPins[NUM_SERVOS] = {SERVO1, SERVO2, SERVO3, SERVO4, SERVO5};

void waitForUserReady(int index) {
  while (Serial.available()) Serial.read();
  Serial.print(">> Montera armen pa servo ");
  Serial.print(index + 1);
  Serial.println(". Skriv 'klar' (eller bara Enter) nar du ar fardig.");

  String input;
  unsigned long lastHint = millis();
  for (;;) {
    if (millis() - lastHint > 10000UL) {
      Serial.println("(Vantar... skriv 'klar' for att fortsatta.)");
      lastHint = millis();
    }
    if (Serial.available()) {
      input = Serial.readStringUntil('\n');
      input.trim(); input.toLowerCase();
      if (input == "klar" || input.length() == 0) {
        Serial.println("Tack! Gar vidare.");
        break;
      }
      Serial.println("Forstod inte. Skriv 'klar' eller bara Enter.");
    }
  }
}

void setup() {
  Serial.begin(9600);
  while (!Serial) { /* for USB-based boards */ }

  Serial.println("== Eyespy Servo Assembly ==");
  Serial.println("Vi satter ETT servo i taget till 90°.");
  Serial.println("Tips: Line ending = Newline.");
}

void loop() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    Serial.println();
    Serial.print("== Servo "); Serial.print(i + 1); Serial.println(" ==");

    // Attach just-in-time
    servo[i].attach(servoPins[i]);
    delay(50);                 // ge timern tid att starta
    servo[i].write(90);
    delay(300);                // lat servot fysiskt komma fram

    waitForUserReady(i);

    // Valfritt: los servot sa det inte haller emot nar du pillar vidare
    servo[i].detach();
  }

  Serial.println();
  Serial.println("Alla servon ar centrerade och monterade. Klart!");
  while (true) { /* stopp */ }
}
