// Ejemplo: detectar de qué lado está el objetivo
#include <TresUltrasonicos.h>

TresUltrasonicos sensores(14, 35, 13, 34, 23, 32);

void setup() {
  Serial.begin(115200);
  sensores.begin();
  sensores.setMuestras(3);
}

void loop() {
  DireccionObjetivo dir = sensores.direccionObjetivo(50.0);  // umbral: 50 cm

  switch (dir) {
    case OBJETIVO_IZQUIERDA: Serial.println("Objetivo a la IZQUIERDA"); break;
    case OBJETIVO_CENTRO:    Serial.println("Objetivo al CENTRO");      break;
    case OBJETIVO_DERECHA:   Serial.println("Objetivo a la DERECHA");   break;
    default:                 Serial.println("Sin objetivo");            break;
  }
  delay(100);
}
