// =====================================================================================
//  ROBOT EXPLORADOR DE LABERINTO EN CUADRICULA
//  Fase 1: EXPLORA con busqueda en profundidad (DFS con retroceso) hasta hallar la meta.
//  Fase 2: VUELVE al inicio por la ruta mas corta conocida (BFS).
//  Fase 3: RECORRE la ruta OPTIMA inicio -> meta (BFS sobre el mapa aprendido).
//
//  Hardware: Arduino UNO + Adafruit Motor Shield v1 + 2 TCRT5000 + HC-SR04.
//
//  ---------------------------------- LA PISTA ----------------------------------------
//  * Cuadricula de cinta negra de 1,6 cm. Se dibujan TODAS las aristas (lineas rectas entre
//    nodos vecinos, ~30 cm). Los obstaculos son objetos puestos sobre una arista.
//  * Prolonga cada linea ~10 cm MAS ALLA del ultimo nodo (en el borde y las esquinas). Asi
//    todos los nodos son cruces en "+" y los dos sensores ven negro a la vez.
//  * Inicio: nodo (0,0), esquina. El robot se coloca con las ruedas sobre el centro de ese
//    nodo, mirando al NORTE (+Y), con los dos sensores sobre la linea que sale al norte.
//    La cuadricula se extiende hacia adelante (Y) y hacia la derecha (X).
//  * Meta: almohadilla de cinta negra de ~7 x 7 cm centrada en un nodo (el robot la
//    reconoce porque ve negro con ambos sensores mucho mas tiempo que en un cruce).
//  * Deja libres ~20 cm alrededor de la cuadricula (paredes cerca confunden al ultrasonico).
//  * Sensores de linea: separalos ~3 cm de centro a centro (con cinta de 1,6 cm).
//
//  ------------------------------- CALIBRACION (en orden) -----------------------------
//  1. Pon MODO_CALIBRACION en 1. El robot da vueltas a una celda girando a la derecha en
//     cada nodo. Pilas nuevas.
//  2. tAvanceNodo: en cada nodo debe parar con el EJE DE LAS RUEDAS sobre el centro del
//     cruce. Si se pasa, bajalo; si se queda corto, subelo.
//  3. tGiro90: el giro de 90 grados debe dejarlo casi alineado con la nueva linea. Si gira
//     de mas, bajalo; de menos, subelo.
//  4. Pon MODO_CALIBRACION en 0, deja correr una vez y lee el registro (USB + Monitor
//     Serial a 115200). "cruce: negro durante X ms": X debe ser parecido en todos los
//     cruces (copia ese valor en tCintaTipica) y la meta debe salir claramente mayor.
//     Pon tMetaMs a medio camino entre ambos.
//  5. Si hay "giro ... [NO vio la linea]", "LINEA PERDIDA" o un FALLO, el registro dice
//     donde paso. Todos los tiempos dependen de la velocidad: recalibra si cambias pilas.
// =====================================================================================
#include <AFMotor.h>
#include <EEPROM.h>

AF_DCMotor motorIzquierdo(1);
AF_DCMotor motorDerecho(2);

#define trig A0
#define echo A1
#define si   A2   // sensor de linea izquierdo (1 = negro)
#define sd   A3   // sensor de linea derecho   (1 = negro)

// ============================== MAPA ==============================
const int8_t ANCHO = 4;       // nodos en X (hacia la derecha del inicio)
const int8_t ALTO  = 4;       // nodos en Y (hacia adelante del inicio)
#define MAX_NODOS 36          // ANCHO * ALTO no debe superar 36

// 0 = la meta es una almohadilla negra que el robot detecta (recomendado)
// 1 = la meta esta en las coordenadas de abajo
#define META_POR_COORDENADAS 0
const int8_t META_X = 3;
const int8_t META_Y = 3;

// 1 = modo calibracion: da vueltas a una celda girando siempre a la derecha (ver arriba)
#define MODO_CALIBRACION 0

// ======================= AJUSTES (calibralos con tu robot) =======================
const int  vel            = 100;   // velocidad siguiendo la linea
const int  velGiro        = 130;   // velocidad al girar
const int  distObstaculo  = 8;     // cm para considerar obstaculo mientras avanza (emergencia)
const int  distBloqueoNodo = 20;    // cm: antes de salir de un nodo, si hay algo mas cerca que
                                   // esto en esa arista, se marca bloqueada (~largo de celda - 10)
const unsigned long intervaloRadar = 50;   // ms entre mediciones del ultrasonico

// --- Giros ---
const unsigned long tGiro90      = 380;   // ms que tarda en girar 90 grados a velGiro  (CALIBRAR)
const unsigned long tFrenoGiro   = 20;    // ms de freno en reversa al terminar un giro
const unsigned long tDebounce    = 12;    // ms que un sensor debe mantener su lectura al girar

// --- Nodos (cruces) ---
const unsigned long tAvanceNodo  = 320;   // ms que avanza tras cruzar la cinta para que las
                                          // ruedas queden sobre el centro del nodo  (CALIBRAR)
const unsigned long tFrenoNodo   = 30;    // ms de freno en reversa al parar en un nodo
const unsigned long tConfirmaNodo = 40;   // ms con ambos sensores en negro para aceptar un nodo
const unsigned long tMetaMs      = 300;   // ms en negro que separan "cruce" (~130-180) de
                                          // "almohadilla de meta" (~400-540)  (CALIBRAR)
const unsigned long tCintaTipica = 150;   // ms en negro de un cruce normal (mira el registro)
const unsigned long tIgnorarNodo = 400;   // ms tras salir de un nodo sin buscar otro
const unsigned long tCercaNodo   = 900;   // (rara vez se usa) si aparece un obstaculo antes de este
                                          // tiempo desde que salio, retrocede en vez de dar media vuelta

// --- Seguridad ---
const unsigned long tAristaMax   = 9000;  // ms maximos para recorrer una arista (si no, se detiene)
const unsigned long tPerdido     = 3000;  // ms con ambos sensores en blanco antes de buscar la linea
const unsigned long tPausa       = 3000;  // ms de pausa entre fases
// =================================================================================

// ---------- Direcciones: 0 = N (+Y), 1 = E (+X), 2 = S, 3 = O ----------
const int8_t DX[4] = {0, 1, 0, -1};
const int8_t DY[4] = {1, 0, -1, 0};

// ---------- Registro de eventos en EEPROM ----------
// Despues de la corrida conecta el USB, abre el Monitor Serial a 115200 y el Arduino
// mostrara lo que paso. Formato: bytes 0-1 = cantidad, byte 2 = marca 0xA5, 4 bytes/evento.
#define EV_DUR       1   // dato: duracion del negro en el cruce (x10 ms)
#define EV_LLEGADA   2   // dato: nodo al que llego (x + y*ANCHO)
#define EV_GIRO      3   // dato: 0 izq, 1 der, 2 media vuelta; +10 si no vio la linea
#define EV_BLOQUEO   4   // dato: nodo*4 + direccion de la arista bloqueada
#define EV_META      5   // dato: nodo de la meta
#define EV_PERDIDO   6   // dato: ultimo lado (0 izq, 1 der)
#define EV_ENCONTRO  7   // dato: 1 = encontro la linea, 0 = no
#define EV_FASE      8   // dato: 1 explorar, 2 volver, 3 ruta optima, 4 fin
#define EV_FALLO     9   // dato: codigo de fallo

#define F_PERDIDO       1   // no encontro el siguiente nodo
#define F_REGRESO       2   // no pudo volver al nodo tras un obstaculo
#define F_SIN_SOLUCION  3   // exploro todo y no hay meta alcanzable
#define F_SIN_CAMINO    4   // no hay camino al destino
#define F_GIRO          5   // no encontro la linea despues de girar

const uint16_t EE_MAX = (1024 - 3) / 4;   // 255 eventos
uint16_t numEventos = 0;
bool registroNuevo = true;       // el primer evento de una corrida borra el registro anterior
unsigned long t0Corrida = 0;

void registrar(byte tipo, byte dato) {
  if (registroNuevo) {
    numEventos = 0;
    registroNuevo = false;
    EEPROM.update(2, 0xA5);
  }
  if (numEventos >= EE_MAX) return;

  uint16_t t = (millis() - t0Corrida) / 100;   // decimas de segundo
  int dir = 3 + numEventos * 4;
  EEPROM.update(dir,     t & 0xFF);
  EEPROM.update(dir + 1, t >> 8);
  EEPROM.update(dir + 2, tipo);
  EEPROM.update(dir + 3, dato);

  numEventos++;
  EEPROM.update(0, numEventos & 0xFF);
  EEPROM.update(1, numEventos >> 8);
}

void imprimirNodo(byte n) {
  Serial.print('('); Serial.print(n % ANCHO); Serial.print(',');
  Serial.print(n / ANCHO); Serial.print(')');
}

void imprimirDir(byte d) {
  if (d == 0)      Serial.print(F("N"));
  else if (d == 1) Serial.print(F("E"));
  else if (d == 2) Serial.print(F("S"));
  else             Serial.print(F("O"));
}

void volcarRegistro() {
  Serial.begin(115200);

  uint16_t n = EEPROM.read(0) | ((uint16_t)EEPROM.read(1) << 8);
  if (EEPROM.read(2) != 0xA5 || n > EE_MAX) n = 0;

  Serial.println(F("=== REGISTRO DE LA ULTIMA CORRIDA ==="));
  if (n == 0) Serial.println(F("(sin eventos)"));

  for (uint16_t i = 0; i < n; i++) {
    int dir = 3 + i * 4;
    uint16_t t = EEPROM.read(dir) | ((uint16_t)EEPROM.read(dir + 1) << 8);
    byte tipo = EEPROM.read(dir + 2);
    byte dato = EEPROM.read(dir + 3);

    Serial.print(t / 10); Serial.print('.'); Serial.print(t % 10); Serial.print(F(" s  "));

    switch (tipo) {
      case EV_DUR:
        Serial.print(F("cruce: negro durante ")); Serial.print(dato * 10); Serial.print(F(" ms"));
        if ((unsigned long)dato * 10 >= tMetaMs) Serial.print(F("  -> ALMOHADILLA DE META"));
        break;
      case EV_LLEGADA:
        Serial.print(F("llego al nodo ")); imprimirNodo(dato);
        break;
      case EV_GIRO:
        Serial.print(F("giro "));
        if (dato % 10 == 0)      Serial.print(F("izquierda"));
        else if (dato % 10 == 1) Serial.print(F("derecha"));
        else                     Serial.print(F("media vuelta"));
        if (dato >= 10) Serial.print(F("  [NO vio la linea al terminar]"));
        break;
      case EV_BLOQUEO:
        Serial.print(F("OBSTACULO: arista bloqueada desde "));
        imprimirNodo(dato / 4); Serial.print(F(" hacia ")); imprimirDir(dato % 4);
        break;
      case EV_META:
        Serial.print(F("META en el nodo ")); imprimirNodo(dato);
        break;
      case EV_PERDIDO:
        Serial.print(F("LINEA PERDIDA (ultimo lado: "));
        Serial.print(dato == 0 ? F("izquierdo") : F("derecho")); Serial.print(F(")"));
        break;
      case EV_ENCONTRO:
        Serial.print(dato ? F("busqueda: la encontro") : F("busqueda: NO la encontro"));
        break;
      case EV_FASE:
        if (dato == 1)      Serial.print(F("--- FASE 1: explorar (DFS)"));
        else if (dato == 2) Serial.print(F("--- FASE 2: volver al inicio (BFS)"));
        else if (dato == 3) Serial.print(F("--- FASE 3: ruta optima (BFS)"));
        else                Serial.print(F("--- FIN"));
        break;
      case EV_FALLO:
        Serial.print(F("FALLO: "));
        if (dato == F_PERDIDO)            Serial.print(F("no encontro el siguiente nodo"));
        else if (dato == F_REGRESO)       Serial.print(F("no pudo volver al nodo tras un obstaculo"));
        else if (dato == F_SIN_SOLUCION)  Serial.print(F("exploro todo y no hay meta alcanzable"));
        else if (dato == F_SIN_CAMINO)    Serial.print(F("no hay camino al destino"));
        else                              Serial.print(F("no encontro la linea tras girar"));
        break;
      default:
        Serial.print(F("?"));
    }
    Serial.println();
  }
  Serial.println(F("=== FIN ==="));
}

// ---------- Estado del mapa ----------
int8_t cx = 0, cy = 0;          // nodo actual
uint8_t rumbo = 0;              // direccion a la que mira el robot
int8_t metaX = -1, metaY = -1;  // coordenadas de la meta (cuando se conocen)
uint8_t bloqueada[MAX_NODOS];   // bit d = la arista hacia la direccion d esta bloqueada
bool visitado[MAX_NODOS];
uint8_t distMapa[MAX_NODOS];    // distancias de BFS

enum Lado { LADO_IZQ, LADO_DER };
Lado ultimoLado = LADO_DER;
unsigned long inicioBlanco = 0;
unsigned long ultimoRadar = 0;
byte lecturasObstaculo = 0;
bool ultimoEsMeta = false;           // el ultimo cruce fue la almohadilla de meta
unsigned long ultimoRecorrido = 0;   // ms recorridos antes de ver un obstaculo

#define R_NODO       0
#define R_BLOQUEADA  1
#define R_PERDIDO    2

// ---------- Movimiento basico ----------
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

void retroceder(unsigned long ms) {
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(ms);
  detener();
  delay(150);
}

void fallar(uint8_t codigo) {
  detener();
  registrar(EV_FALLO, codigo);
  while (true) { delay(100); }
}

// ---------- Ultrasonico ----------
int medirDistancia() {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long tiempo = pulseIn(echo, HIGH, 12000);   // ~2 m max.
  if (tiempo == 0) return 999;
  return (tiempo * 0.017);
}

// Mide cada 'intervaloRadar' ms. Devuelve true tras 2 lecturas seguidas con obstaculo.
bool revisarRadar() {
  if (millis() - ultimoRadar < intervaloRadar) return false;
  ultimoRadar = millis();

  int cm = medirDistancia();
  if (cm > 0 && cm < distObstaculo) lecturasObstaculo++;
  else lecturasObstaculo = 0;

  if (lecturasObstaculo >= 2) {
    lecturasObstaculo = 0;
    return true;
  }
  return false;
}

// ---------- Seguidor de linea (mismo freno y duracion que el codigo original) ----------
// Devuelven true si durante la correccion ambos sensores vieron negro (posible cruce).
bool corregirIzquierda() {
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(15);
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
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(0);     motorDerecho.run(RELEASE);

  unsigned long t0 = millis();
  while (millis() - t0 < 100) {
    if (digitalRead(si) == 1 && digitalRead(sd) == 1) return true;
  }
  return false;
}

// Se salio de la cinta: barre hacia el ultimo lado donde la vio y luego hacia el otro.
// Devuelve 1 si la encontro, 0 si no, -1 si vio un obstaculo.
int8_t buscarLinea() {
  detener();
  registrar(EV_PERDIDO, ultimoLado == LADO_IZQ ? 0 : 1);

  bool izq = (ultimoLado == LADO_IZQ);
  int8_t resultado = 0;

  for (byte intento = 0; intento < 2; intento++) {
    unsigned long t0 = millis();
    unsigned long limite = (intento == 0) ? 700 : 1400;

    if (izq) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
    while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < limite) {
      if (revisarRadar()) { detener(); return -1; }
    }

    if (digitalRead(si) || digitalRead(sd)) { resultado = 1; break; }
    izq = !izq;
  }

  detener();
  registrar(EV_ENCONTRO, resultado);
  inicioBlanco = 0;
  return resultado;
}

// ---------- Nodos ----------
// Sigue la linea durante 'ms' ms (sin buscar nodos ni obstaculos). Se usa para el ultimo
// tramo hasta el centro del nodo: asi el robot llega alineado y no a ciegas.
void seguirLineaPorMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    byte sensorI = digitalRead(si);
    byte sensorD = digitalRead(sd);
    if (sensorI == 1 && sensorD == 0)      corregirIzquierda();
    else if (sensorI == 0 && sensorD == 1) corregirDerecha();
    else                                   avanzar(vel);
  }
}

// Se llama cuando ambos sensores ven negro. Mide cuanto dura el negro: una cinta que
// cruza dura poco; la almohadilla de meta dura mas. Luego avanza hasta que las ruedas
// quedan sobre el centro del nodo y se detiene. Devuelve false si fue una falsa alarma.
bool procesarCruce() {
  unsigned long t1 = millis();
  unsigned long ultimoAmbos = t1;
  avanzar(vel);

  while (millis() - ultimoAmbos < 25 && millis() - t1 < 2000) {
    if (digitalRead(si) && digitalRead(sd)) ultimoAmbos = millis();
  }

  unsigned long dur = ultimoAmbos - t1;
  if (dur < tConfirmaNodo) return false;   // roce de un sensor: no era un nodo

  ultimoEsMeta = (dur >= tMetaMs);
  registrar(EV_DUR, (byte)(dur / 10 > 255 ? 255 : dur / 10));

  // Avanzar hasta el centro del nodo y frenar. En la almohadilla de meta el centro queda
  // mas atras (la almohadilla es mas larga que una cinta), asi que se avanza menos.
  unsigned long avance = tAvanceNodo;
  if (ultimoEsMeta && dur > tCintaTipica) {
    unsigned long resta = (dur - tCintaTipica) / 2;
    avance = (resta < avance) ? avance - resta : 0;
  }
  seguirLineaPorMs(avance);
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(tFrenoNodo);
  detener();
  delay(250);
  return true;
}

// Sigue la linea hasta llegar a un nodo. Devuelve R_NODO, R_BLOQUEADA (vio un obstaculo;
// en ese caso 'ultimoRecorrido' dice cuanto avanzo) o R_PERDIDO.
uint8_t seguirLineaHastaNodo(unsigned long ignorarMs) {
  unsigned long inicio = millis();
  inicioBlanco = 0;
  ultimoEsMeta = false;
  lecturasObstaculo = 0;

  while (true) {
    unsigned long ahora = millis();
    if (ahora - inicio > tAristaMax) { detener(); return R_PERDIDO; }

    if (revisarRadar()) {
      detener();
      ultimoRecorrido = millis() - inicio;
      delay(150);
      return R_BLOQUEADA;
    }

    bool cruce = false;
    byte sensorI = digitalRead(si);
    byte sensorD = digitalRead(sd);

    if (sensorI == 1 && sensorD == 1) {
      cruce = true;
    }
    else if (sensorI == 0 && sensorD == 0) {
      avanzar(vel);
      if (inicioBlanco == 0) inicioBlanco = ahora;
      if (tPerdido > 0 && ahora - inicioBlanco > tPerdido) {
        int8_t r = buscarLinea();
        if (r < 0) { ultimoRecorrido = millis() - inicio; delay(150); return R_BLOQUEADA; }
        if (r == 0) return R_PERDIDO;
      }
    }
    else if (sensorI == 1) {
      inicioBlanco = 0;
      ultimoLado = LADO_IZQ;
      cruce = corregirIzquierda();
    }
    else {
      inicioBlanco = 0;
      ultimoLado = LADO_DER;
      cruce = corregirDerecha();
    }

    if (cruce) {
      if (millis() - inicio < ignorarMs) {
        avanzar(vel);                 // aun estamos saliendo del nodo anterior
      } else if (procesarCruce()) {
        return R_NODO;
      }
    }
  }
}

// ---------- Giros en un nodo ----------
// Espera (hasta 'limite' ms despues de t0) a que el sensor 'pin' se mantenga en 'valor'
// durante tDebounce ms seguidos. Devuelve false si se acaba el tiempo.
bool esperarSensor(uint8_t pin, uint8_t valor, unsigned long t0, unsigned long limite) {
  bool cumple = false;
  unsigned long desde = 0;
  while (millis() - t0 < limite) {
    if (digitalRead(pin) == valor) {
      if (!cumple) { cumple = true; desde = millis(); }
      if (millis() - desde >= tDebounce) return true;
    } else {
      cumple = false;
    }
  }
  return false;
}

// q: +1 = 90 grados a la derecha, -1 = 90 a la izquierda, 2 = media vuelta (por la derecha).
// Gira "a ciegas" hasta ~45 grados antes del destino; luego espera a que el sensor que
// llega primero vea la nueva linea y la pase: ahi la linea queda centrada entre los dos.
// Devuelve false si no la vio (se rindio por tiempo).
bool girarCuartos(int8_t q) {
  bool derecha = (q > 0);
  uint8_t n = (q < 0) ? -q : q;
  unsigned long ciego = tGiro90 * (2 * n - 1) / 2;
  unsigned long maximo = ciego + tGiro90;
  uint8_t lider = derecha ? sd : si;

  unsigned long t0 = millis();
  if (derecha) pivotarDerecha(velGiro); else pivotarIzquierda(velGiro);

  while (millis() - t0 < ciego) {}

  // El sensor debe MANTENER el estado unos ms: en el borde de la cinta la lectura parpadea.
  bool visto = esperarSensor(lider, 1, t0, maximo);          // llega a la nueva linea
  if (visto) esperarSensor(lider, 0, t0, maximo + 300);      // y la pasa: queda centrada

  // Freno en reversa para no pasarse
  if (derecha) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
  delay(tFrenoGiro);
  detener();
  delay(200);
  return visto;
}

// Gira el robot para que mire hacia la direccion d (0..3).
void orientarA(uint8_t d) {
  uint8_t delta = (d + 4 - rumbo) & 3;
  if (delta == 0) return;

  int8_t q = (delta == 1) ? 1 : (delta == 3) ? -1 : 2;
  bool ok = girarCuartos(q);
  registrar(EV_GIRO, (q < 0 ? 0 : (q == 1 ? 1 : 2)) + (ok ? 0 : 10));
  rumbo = d;

  if (!ok) {
    if (buscarLinea() != 1) fallar(F_GIRO);
  }
}

// ---------- Mapa y busqueda ----------
uint8_t idNodo(int8_t x, int8_t y) { return (uint8_t)(y * ANCHO + x); }

bool dentro(int8_t x, int8_t y) { return x >= 0 && x < ANCHO && y >= 0 && y < ALTO; }

// La arista desde (x,y) hacia d existe (dentro de la cuadricula) y no esta bloqueada.
bool libre(int8_t x, int8_t y, uint8_t d) {
  int8_t nx = x + DX[d], ny = y + DY[d];
  if (!dentro(nx, ny)) return false;
  return !(bloqueada[idNodo(x, y)] & (1 << d));
}

void marcarBloqueada(int8_t x, int8_t y, uint8_t d) {
  bloqueada[idNodo(x, y)] |= (1 << d);
  int8_t nx = x + DX[d], ny = y + DY[d];
  if (dentro(nx, ny)) bloqueada[idNodo(nx, ny)] |= (1 << ((d + 2) & 3));
}

// BFS desde el destino: distMapa[nodo] = pasos minimos hasta (gx,gy) por aristas no
// bloqueadas (255 = inalcanzable). Las aristas aun no probadas cuentan como libres.
void bfsDesde(int8_t gx, int8_t gy) {
  uint8_t cola[MAX_NODOS];
  uint8_t cabeza = 0, cola_n = 0;

  for (uint8_t i = 0; i < MAX_NODOS; i++) distMapa[i] = 255;
  uint8_t g = idNodo(gx, gy);
  distMapa[g] = 0;
  cola[cola_n++] = g;

  while (cabeza < cola_n) {
    uint8_t n = cola[cabeza++];
    int8_t x = n % ANCHO, y = n / ANCHO;
    for (uint8_t d = 0; d < 4; d++) {
      if (!libre(x, y, d)) continue;
      uint8_t m = idNodo(x + DX[d], y + DY[d]);
      if (distMapa[m] == 255) {
        distMapa[m] = distMapa[n] + 1;
        cola[cola_n++] = m;
      }
    }
  }
}

// Primer paso (direccion) del camino mas corto desde el nodo actual hasta (gx,gy).
// A igual largo prefiere seguir derecho (menos giros). 255 = no hay camino.
uint8_t siguientePaso(int8_t gx, int8_t gy) {
  bfsDesde(gx, gy);
  uint8_t dAqui = distMapa[idNodo(cx, cy)];
  if (dAqui == 255 || dAqui == 0) return 255;

  static const uint8_t pref[4] = {0, 1, 3, 2};   // frente, derecha, izquierda, atras
  for (uint8_t k = 0; k < 4; k++) {
    uint8_t d = (rumbo + pref[k]) & 3;
    if (!libre(cx, cy, d)) continue;
    if (distMapa[idNodo(cx + DX[d], cy + DY[d])] == dAqui - 1) return d;
  }
  return 255;
}

// Mira hacia adelante (el robot ya esta orientado a la arista): true si hay un obstaculo.
// Se toman 3 medidas y basta con que 2 vean algo cerca.
bool obstaculoAdelante() {
  byte cerca = 0;
  for (byte i = 0; i < 3; i++) {
    int cm = medirDistancia();
    if (cm > 0 && cm < distBloqueoNodo) cerca++;
    delay(30);
  }
  return cerca >= 2;
}

// Recorre la arista desde el nodo actual hacia d.
// R_NODO: llego al nodo vecino (posicion actualizada).
// R_BLOQUEADA: habia un obstaculo; la arista queda marcada y el robot esta de nuevo en el
//              nodo de partida (retrocedio, o dio media vuelta y volvio por la linea).
uint8_t recorrerArista(uint8_t d) {
  orientarA(d);

  // Antes de salir: si ya se ve un obstaculo en esta arista, se marca sin moverse.
  if (obstaculoAdelante()) {
    marcarBloqueada(cx, cy, d);
    registrar(EV_BLOQUEO, idNodo(cx, cy) * 4 + d);
    return R_BLOQUEADA;
  }

  uint8_t r = seguirLineaHastaNodo(tIgnorarNodo);
  if (r == R_PERDIDO) fallar(F_PERDIDO);

  if (r == R_NODO) {
    cx += DX[d];
    cy += DY[d];
    registrar(EV_LLEGADA, idNodo(cx, cy));
    return R_NODO;
  }

  // Obstaculo en la arista
  marcarBloqueada(cx, cy, d);
  registrar(EV_BLOQUEO, idNodo(cx, cy) * 4 + d);

  if (ultimoRecorrido < tCercaNodo) {
    retroceder(ultimoRecorrido);          // todavia estaba en el nodo: volver al centro
    return R_BLOQUEADA;
  }

  // A mitad de la arista: media vuelta y regresar al nodo de partida
  bool ok = girarCuartos(2);
  registrar(EV_GIRO, 2 + (ok ? 0 : 10));
  rumbo = (d + 2) & 3;
  if (!ok && buscarLinea() != 1) fallar(F_GIRO);

  if (seguirLineaHastaNodo(0) != R_NODO) fallar(F_REGRESO);
  return R_BLOQUEADA;
}

// Lleva al robot hasta (gx,gy) por el camino mas corto conocido, replanificando si
// aparece un obstaculo nuevo.
void navegarA(int8_t gx, int8_t gy) {
  while (cx != gx || cy != gy) {
    uint8_t d = siguientePaso(gx, gy);
    if (d == 255) fallar(F_SIN_CAMINO);
    recorrerArista(d);
  }
}

bool esMetaAqui() {
#if META_POR_COORDENADAS
  return cx == META_X && cy == META_Y;
#else
  return ultimoEsMeta;
#endif
}

// FASE 1: busqueda en profundidad (DFS). En cada nodo prueba, en este orden relativo a
// hacia donde mira: derecha, frente, izquierda, atras; solo vecinos no visitados y no
// bloqueados. Si no hay ninguno (callejon), retrocede por el camino recorrido.
void explorar() {
  uint8_t pila[MAX_NODOS];
  uint8_t tope = 0;

  pila[tope++] = idNodo(cx, cy);
  visitado[idNodo(cx, cy)] = true;

  while (true) {
    uint8_t elegida = 255;
    static const uint8_t pref[4] = {1, 0, 3, 2};
    for (uint8_t k = 0; k < 4; k++) {
      uint8_t d = (rumbo + pref[k]) & 3;
      if (libre(cx, cy, d) && !visitado[idNodo(cx + DX[d], cy + DY[d])]) { elegida = d; break; }
    }

    if (elegida != 255) {
      if (recorrerArista(elegida) == R_NODO) {
        uint8_t n = idNodo(cx, cy);
        visitado[n] = true;
        pila[tope++] = n;
        if (esMetaAqui()) {
          metaX = cx;
          metaY = cy;
          registrar(EV_META, n);
          return;
        }
      }
      // Si fue R_BLOQUEADA seguimos en el mismo nodo con la arista ya marcada.
    } else {
      if (tope <= 1) fallar(F_SIN_SOLUCION);
      tope--;                                   // saco el nodo actual
      uint8_t previo = pila[tope - 1];
      navegarA(previo % ANCHO, previo / ANCHO); // retroceso (BFS de 1 paso)
    }
  }
}

// ---------- Programa ----------
void setup() {
  pinMode(si, INPUT);
  pinMode(sd, INPUT);
  pinMode(echo, INPUT);
  pinMode(trig, OUTPUT);

  detener();
  volcarRegistro();   // muestra por Serial lo ocurrido en la corrida anterior

#if META_POR_COORDENADAS
  metaX = META_X;
  metaY = META_Y;
#endif

  // Espera hasta tener la linea negra en medio (ambos sensores en blanco)
  while (digitalRead(si) == 1 || digitalRead(sd) == 1) {
    delay(100);
  }
  delay(1500);   // tiempo para soltarlo
  t0Corrida = millis();
}

void loop() {
#if MODO_CALIBRACION
  // Da vueltas a una celda: en cada nodo gira a la derecha. Sirve para calibrar
  // tAvanceNodo y tGiro90 (ver README) y para revisar el registro.
  while (true) {
    uint8_t r = seguirLineaHastaNodo(tIgnorarNodo);
    if (r != R_NODO) fallar(F_PERDIDO);
    bool ok = girarCuartos(1);
    registrar(EV_GIRO, 1 + (ok ? 0 : 10));
    if (!ok && buscarLinea() != 1) fallar(F_GIRO);
  }
#else
  registrar(EV_FASE, 1);
  explorar();                         // FASE 1: DFS hasta hallar la meta
  detener();

  registrar(EV_FASE, 2);
  delay(tPausa);
  navegarA(0, 0);                     // FASE 2: volver al inicio por la ruta mas corta
  orientarA(0);
  detener();

  registrar(EV_FASE, 3);
  delay(tPausa);
  navegarA(metaX, metaY);             // FASE 3: ruta optima hacia la meta

  registrar(EV_FASE, 4);
  detener();
  while (true) { delay(100); }
#endif
}
