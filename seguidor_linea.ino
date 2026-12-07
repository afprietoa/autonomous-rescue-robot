#include <AFMotor.h>

AF_DCMotor motorIzquierdo(1);
AF_DCMotor motorDerecho(2);

#define trig A0
#define echo A1
#define si   A2   // sensor de línea izquierdo (1 = negro)
#define sd   A3   // sensor de línea derecho   (1 = negro)

// ================= AJUSTES (calíbralos con tu robot) =================
const int  vel             = 100;   // velocidad siguiendo la línea
const int  velGiro         = 130;   // velocidad al girar (vel + 30)
const int  distObstaculo   = 8;     // cm para considerar obstáculo

const unsigned long tGiroMax        = 1500; // ms máximo girando antes de rendirse
const unsigned long tGiro180Min     = 500;  // ms mínimos del giro de 180° (evita parar a medio giro)
const unsigned long tPerdido        = 2000; // ms con ambos sensores en blanco antes de buscar la línea
                                            // (pon 0 para desactivar; debe ser mayor que tu recta más larga)
const unsigned long intervaloRadar  = 50;   // ms entre mediciones del ultrasónico
// =====================================================================

enum Lado { LADO_IZQ, LADO_DER };
Lado ultimoLado = LADO_DER;        // último lado donde vimos la línea
unsigned long inicioBlanco = 0;    // desde cuándo ambos sensores ven blanco (0 = no aplica)
unsigned long ultimoRadar = 0;
byte lecturasObstaculo = 0;        // lecturas seguidas con obstáculo (antirruido)

// ---------- Movimiento básico ----------
void detener() {
  motorIzquierdo.setSpeed(0); motorIzquierdo.run(RELEASE);
  motorDerecho.setSpeed(0);   motorDerecho.run(RELEASE);
}

void pivotarDerecha(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(BACKWARD);
}

void pivotarIzquierda(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(FORWARD);
}

// ---------- Ultrasónico ----------
int medirDistancia() {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long tiempo = pulseIn(echo, HIGH, 12000);   // ~2 m máx. (antes 30000 hacía el loop lento)
  if (tiempo == 0) return 999;
  return (tiempo * 0.017);
}

// ---------- Maniobras con sensores (no solo por tiempo) ----------

// Obstáculo: gira ~180° y se detiene cuando vuelve a tener la línea entre los sensores.
// Al volver por el mismo camino, en el Y se aplica otra vez "mano derecha":
// la rama que no tomó queda a su derecha.
void giro180() {
  detener();
  delay(400);

  unsigned long t0 = millis();
  pivotarDerecha(velGiro);

  // Fase 1: esperar a que algún sensor cruce la línea (aprox. 90°)
  while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < tGiroMax) {}

  // Fase 2: seguir girando hasta que ambos vuelvan a blanco (línea en el centro, aprox. 180°)
  while (millis() - t0 < tGiroMax) {
    if (millis() - t0 > tGiro180Min && !digitalRead(si) && !digitalRead(sd)) break;
  }

  detener();
  delay(200);
  inicioBlanco = 0;
}

// Y: ambos sensores en negro -> pivota a la derecha hasta que el sensor izquierdo
// salga de la rama izquierda y llegue a la rama derecha.
void tomarDerechaEnY() {
  unsigned long t0 = millis();
  pivotarDerecha(velGiro);

  while (digitalRead(si) == 1 && millis() - t0 < tGiroMax) {}  // sale de la rama izquierda
  while (digitalRead(si) == 0 && millis() - t0 < tGiroMax) {}  // llega a la rama derecha

  detener();
  ultimoLado = LADO_DER;
  inicioBlanco = 0;
}

// Se salió de la cinta: barre hacia el último lado donde la vio y luego hacia el otro.
void buscarLinea() {
  bool izq = (ultimoLado == LADO_IZQ);

  for (byte intento = 0; intento < 2; intento++) {
    unsigned long t0 = millis();
    unsigned long limite = (intento == 0) ? 700 : 1400;

    if (izq) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
    while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < limite) {}

    if (digitalRead(si) || digitalRead(sd)) break;
    izq = !izq;
  }

  detener();
  inicioBlanco = 0;
}

// ---------- Programa ----------
void setup() {
  pinMode(si, INPUT);
  pinMode(sd, INPUT);
  pinMode(echo, INPUT);
  pinMode(trig, OUTPUT);

  detener();

  // Espera hasta tener la línea negra en medio (ambos sensores en blanco)
  while (digitalRead(si) == 1 || digitalRead(sd) == 1) {
    delay(100);
  }
  delay(1500); // tiempo para soltarlo
}

void loop() {
  ///// 1. OBSTÁCULO (con antirruido: 2 lecturas seguidas) /////
  if (millis() - ultimoRadar >= intervaloRadar) {
    ultimoRadar = millis();
    int cm = medirDistancia();

    if (cm > 0 && cm < distObstaculo) lecturasObstaculo++;
    else lecturasObstaculo = 0;

    if (lecturasObstaculo >= 2) {
      lecturasObstaculo = 0;
      giro180();
      return;
    }
  }

  byte sensorI = digitalRead(si);
  byte sensorD = digitalRead(sd);

  ///// 2. INTERSECCIÓN "Y" (ambos en negro): mano derecha /////
  if (sensorI == 1 && sensorD == 1) {
    tomarDerechaEnY();
    return;
  }

  ///// 3. SEGUIDOR DE LÍNEA /////
  if (sensorI == 0 && sensorD == 0) {
    motorIzquierdo.setSpeed(vel); motorIzquierdo.run(FORWARD);
    motorDerecho.setSpeed(vel);   motorDerecho.run(FORWARD);

    // Con 2 sensores, (0,0) es "en la línea" o "perdido". Si dura demasiado, buscamos.
    if (inicioBlanco == 0) inicioBlanco = millis();
    if (tPerdido > 0 && millis() - inicioBlanco > tPerdido) {
      buscarLinea();
    }
  }
  else if (sensorI == 1 && sensorD == 0) {
    inicioBlanco = 0;
    ultimoLado = LADO_IZQ;

    // Freno en reversa para frenar inercia
    motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
    motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
    delay(15);
    // Corrección fuerte de 100 ms hacia la izquierda
    motorIzquierdo.setSpeed(0);   motorIzquierdo.run(RELEASE);
    motorDerecho.setSpeed(vel);   motorDerecho.run(FORWARD);
    delay(100);
  }
  else if (sensorI == 0 && sensorD == 1) {
    inicioBlanco = 0;
    ultimoLado = LADO_DER;

    // Freno en reversa para frenar inercia
    motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
    motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
    delay(15);
    // Corrección fuerte de 100 ms hacia la derecha
    motorIzquierdo.setSpeed(vel); motorIzquierdo.run(FORWARD);
    motorDerecho.setSpeed(0);     motorDerecho.run(RELEASE);
    delay(100);
  }
}
