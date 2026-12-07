#include <AFMotor.h>
#include <EEPROM.h>

AF_DCMotor motorIzquierdo(1);
AF_DCMotor motorDerecho(2);

#define trig A0
#define echo A1
#define si   A2   // sensor de línea izquierdo (1 = negro)
#define sd   A3   // sensor de línea derecho   (1 = negro)

// ======================= AJUSTES (calíbralos con tu robot) =======================
const int  vel             = 100;   // velocidad siguiendo la línea
const int  velGiro         = 130;   // velocidad al girar
const int  distObstaculo   = 8;     // cm para considerar obstáculo
const unsigned long intervaloRadar = 50;   // ms entre mediciones del ultrasónico

// --- Bifurcaciones (Y) ---
// Cuando SOLO el sensor izquierdo ve negro, el robot avanza recto este tiempo vigilando
// al derecho. Si el derecho también ve negro, era una bifurcación y se toma la derecha.
// Si no, era una curva a la izquierda y se corrige normal. (0 = desactivar)
const unsigned long tConfirmarY        = 50;   // ms, en marcha normal
const unsigned long tConfirmarYRegreso = 250;  // ms, después de un giro de 180° (más margen)
const unsigned long tBloqueoY          = 500;  // ms sin detectar otro Y tras una maniobra (anti-rebote)
const unsigned long tGiroYMax          = 600;  // ms máx. girando a la derecha en un Y (~170°)

// --- Giros y búsqueda ---
const unsigned long tGiroMax    = 1500; // ms máximo del giro de 180° antes de rendirse
const unsigned long tGiro180Min = 500;  // ms mínimos del giro de 180°
const unsigned long tPerdido    = 2000; // ms con ambos sensores en blanco antes de buscar la línea
                                        // (0 = desactivar; debe ser mayor que tu recta más larga)
// =================================================================================

// ---------- Registro de eventos en la memoria EEPROM ----------
// Durante la corrida el robot anota lo que decide. Después conectas el USB, abres el
// Monitor Serial a 115200 y al reiniciarse el Arduino te muestra el registro.
// Formato: bytes 0-1 = cantidad de eventos, byte 2 = marca 0xA5, luego 4 bytes por evento.
#define EV_Y         1   // dato: modo (0/1/2) + 10 si venía regresando + 100 si se acabó el tiempo
#define EV_OBSTACULO 2   // dato: distancia en cm
#define EV_GIRO_FIN  3   // dato: 1 = terminó por sensores, 0 = por tiempo
#define EV_PERDIDO   4   // dato: último lado (0 = izquierdo, 1 = derecho)
#define EV_ENCONTRO  5   // dato: 1 = encontró la línea, 0 = no

const uint16_t EE_MAX = (1024 - 3) / 4;   // 255 eventos
uint16_t numEventos = 0;
bool registroNuevo = true;       // el primer evento de una corrida borra el registro anterior
unsigned long t0Corrida = 0;
int ultimoCm = 999;

void registrar(byte tipo, byte dato) {
  if (registroNuevo) {
    numEventos = 0;
    registroNuevo = false;
    EEPROM.update(2, 0xA5);
  }
  if (numEventos >= EE_MAX) return;

  uint16_t t = (millis() - t0Corrida) / 100;   // décimas de segundo desde que arrancó
  int dir = 3 + numEventos * 4;
  EEPROM.update(dir,     t & 0xFF);
  EEPROM.update(dir + 1, t >> 8);
  EEPROM.update(dir + 2, tipo);
  EEPROM.update(dir + 3, dato);

  numEventos++;
  EEPROM.update(0, numEventos & 0xFF);
  EEPROM.update(1, numEventos >> 8);
}

void volcarRegistro() {
  Serial.begin(115200);

  uint16_t n = EEPROM.read(0) | ((uint16_t)EEPROM.read(1) << 8);
  if (EEPROM.read(2) != 0xA5 || n > EE_MAX) n = 0;   // memoria sin registro válido

  Serial.println(F("=== REGISTRO DE LA ULTIMA CORRIDA ==="));
  if (n == 0) Serial.println(F("(sin eventos)"));

  for (uint16_t i = 0; i < n; i++) {
    int dir = 3 + i * 4;
    uint16_t t = EEPROM.read(dir) | ((uint16_t)EEPROM.read(dir + 1) << 8);
    byte tipo = EEPROM.read(dir + 2);
    byte dato = EEPROM.read(dir + 3);

    Serial.print(t / 10); Serial.print('.'); Serial.print(t % 10); Serial.print(F(" s  "));

    switch (tipo) {
      case EV_Y:
        Serial.print(F("Y -> giro a la derecha"));
        if (dato % 10 == 0)      Serial.print(F(" [ambos sensores en negro]"));
        else if (dato % 10 == 1) Serial.print(F(" [izquierdo y luego derecho]"));
        else                     Serial.print(F(" [durante una correccion]"));
        if ((dato % 100) >= 10)  Serial.print(F(" [venia regresando]"));
        if (dato >= 100)         Serial.print(F(" [NO encontro la rama: se acabo el tiempo]"));
        break;
      case EV_OBSTACULO:
        Serial.print(F("OBSTACULO a ")); Serial.print(dato); Serial.print(F(" cm -> giro 180"));
        break;
      case EV_GIRO_FIN:
        if (dato) Serial.print(F("Fin del giro 180: termino por sensores"));
        else      Serial.print(F("Fin del giro 180: termino por tiempo (no vio la linea)"));
        break;
      case EV_PERDIDO:
        if (dato == 0) Serial.print(F("LINEA PERDIDA (ultimo lado: izquierdo)"));
        else           Serial.print(F("LINEA PERDIDA (ultimo lado: derecho)"));
        break;
      case EV_ENCONTRO:
        if (dato) Serial.print(F("Busqueda: la encontro"));
        else      Serial.print(F("Busqueda: NO la encontro"));
        break;
      default:
        Serial.print(F("?"));
    }
    Serial.println();
  }
  Serial.println(F("=== FIN ==="));
}

enum Lado { LADO_IZQ, LADO_DER };
Lado ultimoLado = LADO_DER;          // último lado donde vimos la línea
bool regresando = false;             // true después del giro de 180° hasta el siguiente Y
unsigned long inicioBlanco = 0;      // desde cuándo ambos sensores ven blanco (0 = no aplica)
unsigned long finManiobra = 0;       // fin de la última maniobra (Y o giro 180)
unsigned long ultimoRadar = 0;
byte lecturasObstaculo = 0;          // lecturas seguidas con obstáculo (antirruido)

// ---------- Movimiento básico ----------
void detener() {
  motorIzquierdo.setSpeed(0); motorIzquierdo.run(RELEASE);
  motorDerecho.setSpeed(0);   motorDerecho.run(RELEASE);
}

void avanzar(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(FORWARD);
}

void pivotarDerecha(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(BACKWARD);
}

void pivotarIzquierda(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(FORWARD);
}

bool puedeY() {
  return millis() - finManiobra > tBloqueoY;
}

// ---------- Ultrasónico ----------
int medirDistancia() {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long tiempo = pulseIn(echo, HIGH, 12000);   // ~2 m máx.
  if (tiempo == 0) return 999;
  return (tiempo * 0.017);
}

// Mide cada 'intervaloRadar' ms. Devuelve true tras 2 lecturas seguidas con obstáculo.
bool revisarRadar() {
  if (millis() - ultimoRadar < intervaloRadar) return false;
  ultimoRadar = millis();

  int cm = medirDistancia();

  if (cm > 0 && cm < distObstaculo) {
    lecturasObstaculo++;
    ultimoCm = cm;
  } else {
    lecturasObstaculo = 0;
  }

  if (lecturasObstaculo >= 2) {
    lecturasObstaculo = 0;
    return true;
  }
  return false;
}

// ---------- Maniobras con sensores (no solo por tiempo) ----------

// Obstáculo: gira ~180° y se detiene cuando vuelve a tener la línea entre los sensores.
void giro180() {
  detener();
  registrar(EV_OBSTACULO, (byte)ultimoCm);
  delay(400);

  unsigned long t0 = millis();
  pivotarDerecha(velGiro);

  // Fase 1: esperar a que algún sensor cruce la línea (aprox. 90°)
  while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < tGiroMax) {}

  // Fase 2: seguir girando hasta que ambos vuelvan a blanco (línea en el centro, aprox. 180°)
  bool porSensores = false;
  while (millis() - t0 < tGiroMax) {
    if (millis() - t0 > tGiro180Min && !digitalRead(si) && !digitalRead(sd)) {
      porSensores = true;
      break;
    }
  }

  detener();
  registrar(EV_GIRO_FIN, porSensores ? 1 : 0);
  delay(200);
  inicioBlanco = 0;
  regresando = true;
  finManiobra = millis();
}

// Y / cruce: pivota a la derecha hasta que el sensor izquierdo salga de la rama
// izquierda y llegue a la rama derecha. Después el seguidor normal lo centra.
// modo: 0 = ambos en negro, 1 = izquierdo y luego derecho, 2 = durante una corrección
void tomarDerechaEnY(byte modo) {
  bool veniaRegresando = regresando;

  unsigned long t0 = millis();
  pivotarDerecha(velGiro);

  while (digitalRead(si) == 1 && millis() - t0 < tGiroYMax) {}  // sale de la rama izquierda

  bool llego = false;
  while (millis() - t0 < tGiroYMax) {                            // llega a la rama derecha
    if (digitalRead(si) == 1) { llego = true; break; }
  }

  detener();
  registrar(EV_Y, modo + (veniaRegresando ? 10 : 0) + (llego ? 0 : 100));

  ultimoLado = LADO_DER;
  inicioBlanco = 0;
  regresando = false;
  finManiobra = millis();
}

// Avanza recto hasta 'ms' milisegundos. Devuelve true si el sensor derecho ve negro.
bool avanzarVigilandoDerecho(unsigned long ms) {
  avanzar(vel);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (digitalRead(sd) == 1) return true;
  }
  return false;
}

// Correcciones del seguidor (mismo freno y misma duración que el código original).
// Devuelven true si durante la corrección ambos sensores vieron negro (cruce).
bool corregirIzquierda() {
  // Freno en reversa para frenar inercia
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(15);
  // Corrección fuerte de 100 ms hacia la izquierda
  motorIzquierdo.setSpeed(0);   motorIzquierdo.run(RELEASE);
  motorDerecho.setSpeed(vel);   motorDerecho.run(FORWARD);

  unsigned long t0 = millis();
  while (millis() - t0 < 100) {
    if (digitalRead(si) == 1 && digitalRead(sd) == 1) return true;
  }
  return false;
}

bool corregirDerecha() {
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(15);
  // Corrección fuerte de 100 ms hacia la derecha
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(0);     motorDerecho.run(RELEASE);

  unsigned long t0 = millis();
  while (millis() - t0 < 100) {
    if (digitalRead(si) == 1 && digitalRead(sd) == 1) return true;
  }
  return false;
}

// Se salió de la cinta: barre hacia el último lado donde la vio y luego hacia el otro.
// Mientras busca sigue vigilando el radar para no chocar.
void buscarLinea() {
  detener();
  registrar(EV_PERDIDO, ultimoLado == LADO_IZQ ? 0 : 1);

  bool izq = (ultimoLado == LADO_IZQ);
  bool encontro = false;

  for (byte intento = 0; intento < 2; intento++) {
    unsigned long t0 = millis();
    unsigned long limite = (intento == 0) ? 700 : 1400;

    if (izq) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
    while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < limite) {
      if (revisarRadar()) { giro180(); return; }
    }

    if (digitalRead(si) || digitalRead(sd)) { encontro = true; break; }
    izq = !izq;
  }

  detener();
  registrar(EV_ENCONTRO, encontro ? 1 : 0);
  inicioBlanco = 0;
}

// ---------- Programa ----------
void setup() {
  pinMode(si, INPUT);
  pinMode(sd, INPUT);
  pinMode(echo, INPUT);
  pinMode(trig, OUTPUT);

  detener();

  volcarRegistro();   // muestra por Serial lo ocurrido en la corrida anterior

  // Espera hasta tener la línea negra en medio (ambos sensores en blanco)
  while (digitalRead(si) == 1 || digitalRead(sd) == 1) {
    delay(100);
  }
  delay(1500); // tiempo para soltarlo
  t0Corrida = millis();
}

void loop() {
  ///// 1. OBSTÁCULO /////
  if (revisarRadar()) {
    giro180();
    return;
  }

  byte sensorI = digitalRead(si);
  byte sensorD = digitalRead(sd);

  ///// 2. BIFURCACIÓN: ambos en negro -> mano derecha /////
  if (sensorI == 1 && sensorD == 1) {
    if (puedeY()) {
      tomarDerechaEnY(0);
    } else {
      avanzar(vel);   // acabamos de maniobrar: seguir recto sin volver a disparar
    }
    return;
  }

  ///// 3. SEGUIDOR DE LÍNEA /////
  if (sensorI == 0 && sensorD == 0) {
    avanzar(vel);

    // Con 2 sensores, (0,0) es "en la línea" o "perdido". Si dura demasiado, buscamos.
    if (inicioBlanco == 0) inicioBlanco = millis();
    if (tPerdido > 0 && millis() - inicioBlanco > tPerdido) {
      buscarLinea();
    }
  }
  else if (sensorI == 1 && sensorD == 0) {
    // Solo el izquierdo vio negro: puede ser una curva a la izquierda o la rama
    // izquierda de un Y. Esperamos un momento a ver si el derecho también aparece.
    inicioBlanco = 0;
    ultimoLado = LADO_IZQ;

    unsigned long ventana = regresando ? tConfirmarYRegreso : tConfirmarY;
    if (puedeY() && ventana > 0 && avanzarVigilandoDerecho(ventana)) {
      tomarDerechaEnY(1);     // el derecho también vio negro: bifurcación
      return;
    }

    // La corrección SIEMPRE se hace (aunque estemos en el bloqueo anti-rebote).
    bool cruce = corregirIzquierda();
    if (cruce && puedeY()) {
      tomarDerechaEnY(2);
    }
  }
  else if (sensorI == 0 && sensorD == 1) {
    // El derecho siempre se atiende de inmediato: coincide con preferir la derecha.
    inicioBlanco = 0;
    ultimoLado = LADO_DER;

    bool cruce = corregirDerecha();
    if (cruce && puedeY()) {
      tomarDerechaEnY(2);
    }
  }
}
