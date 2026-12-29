// =====================================================================
//  VELOCISTA V2 - firmware de prueba + PID
//  Basado en el firmware del V1, adaptado a la placa V2:
//   - 8x QRE1113GR, pitch 10 mm (con este circuito: NEGRO = valor alto)
//   - Arranque con boton BOOT (GPIO0), LED de largada = LED del DevKit (GPIO2)
//   - VBAT_SENSE en GPIO27, divisor 47k / 10k
//   - Parametros guardables en flash (sin PC en competencia)
//  Requiere: placa ESP32 (WROOM), core arduino-esp32 3.x (usa ledcAttach)
// =====================================================================
#include "BluetoothSerial.h"
#include <Preferences.h>

BluetoothSerial BT;
Preferences prefs;

// ================== PINES ==================
const int NUM = 8;
const int pinS[NUM] = {36, 39, 34, 35, 32, 33, 25, 26};
const int POS[NUM]  = {0, 10, 20, 30, 40, 50, 60, 70};   // mm, pitch 10
const int L_IN1 = 17, L_IN2 = 16;
const int R_IN1 = 19, R_IN2 = 18;
// La placa no tiene LED ni pulsador propios: se usan los del DevKit
const int PIN_LED  = 2;            // LED azul del DevKit (si tu clon lo tiene)
const int PIN_BTN  = 0;            // boton BOOT del DevKit (apretarlo con el programa ya corriendo)
const int PIN_VBAT = 27;
const float K_VBAT = 5.57;         // (47k + 10k) / 10k

// ================== PARAMETROS (se guardan con "guardar") ==================
float Kp = 3.0, Ki = 0.0, Kd = 0.0;   // Kd en PWM por (mm/s): valores chicos, 0.02 a 0.2
int   BASE   = 25;                 // arranca bajo a proposito
int   CENTRO = 35;                 // mitad del array (0..70 mm)
int   INV_L = 1, INV_R = 1;        // sentido de cada motor
int   DB_L = 0, DB_R = 0;          // zona muerta: hay que medirla de nuevo
int   SIGNO = 1;                   // sentido de la correccion del PID
bool  LINEA_NEGRA = true;          // false si la pista es linea blanca
const int VMAX = 255;
int   REV = 0;                    // marcha atras maxima que puede pedir el PID (0 = la rueda frena pero no invierte)
float FIL = 0.3;                  // filtro de la derivada: 1 = sin filtro, 0.1 = muy filtrada
float AFL = 0.0;                  // afloja en curva: PWM que le saca a la BASE por cada mm de error (0 = no afloja)

const float VBAT_AVISO = 7.0;      // avisa
const float VBAT_MIN   = 6.6;      // no arranca / corta
const unsigned long T_PERDIDA = 400;   // ms sin linea -> para (seguridad)
const int RANGO_MIN = 200;             // rango minimo para que un sensor cuente

// ================== ESTADO ==================
int minV[NUM], maxV[NUM];
bool calibrado = false, corriendo = false;
float integral = 0, errAnt = 0, derivF = 0;
int ultimoLado = 0;
unsigned long tAntUs = 0, tTelem = 0, tSinLinea = 0, tVbat = 0, tBajo = 0, tVals = 0;
bool telem = false, perdida = false, vals = false, bajo = false, primero = true;
float vbat = 0;

bool btnAnt = HIGH;
unsigned long tBtn = 0;

// stats de la corrida
unsigned long tInicio = 0;
long nMuestras = 0, nPerdida = 0, nFrenada = 0;
double sumaAbsErr = 0;
int maxAbsErr = 0, oscilaciones = 0, signoAnt = 0;

void say(String s)  { Serial.println(s); BT.println(s); }
void sayp(String s) { Serial.print(s);   BT.print(s); }

// ================== MOTORES ==================
// Compensa la zona muerta de forma pareja: 1..255 pasa a db..255,
// asi un pedido chico ya mueve la rueda y no hay un escalon en el medio.
int conDB(int a, int db) { return db + (long)a * (VMAX - db) / VMAX; }

// PWM en modo "impulso / freno" (decaimiento lento): un pin queda en alto y el
// otro lleva el PWM invertido. Entre pulsos el motor queda frenado, no suelto,
// y asi la velocidad sale proporcional al valor pedido y arranca desde mas abajo.
// (Antes era "impulso / suelto": arrancaba recien con mucho PWM y se embalaba.)
void salida(int pinAlto, int pinPwm, int d) {
  ledcWrite(pinAlto, VMAX);
  ledcWrite(pinPwm, VMAX - d);
}

void motorL(int v) {
  v = constrain(v * INV_L, -VMAX, VMAX);
  if (v > 0)      salida(L_IN1, L_IN2, conDB(v, DB_L));
  else if (v < 0) salida(L_IN2, L_IN1, conDB(-v, DB_L));
  else            { ledcWrite(L_IN1, 0); ledcWrite(L_IN2, 0); }
}
void motorR(int v) {
  v = constrain(v * INV_R, -VMAX, VMAX);
  if (v > 0)      salida(R_IN1, R_IN2, conDB(v, DB_R));
  else if (v < 0) salida(R_IN2, R_IN1, conDB(-v, DB_R));
  else            { ledcWrite(R_IN1, 0); ledcWrite(R_IN2, 0); }
}
void frenar() { motorL(0); motorR(0); }

// Para el PID: limita la marcha atras a REV y, si la rueda tiene que parar,
// la frena (los dos pines en alto) en vez de soltarla. Asi el paso de
// "empuja poco" a "parada" es continuo y no hay golpe al invertir.
void motorPidL(int v) {
  v = constrain(v, -REV, VMAX);
  if (v == 0) { ledcWrite(L_IN1, VMAX); ledcWrite(L_IN2, VMAX); }
  else motorL(v);
}
void motorPidR(int v) {
  v = constrain(v, -REV, VMAX);
  if (v == 0) { ledcWrite(R_IN1, VMAX); ledcWrite(R_IN2, VMAX); }
  else motorR(v);
}

// ================== BATERIA ==================
float leerVbat() {
  uint32_t mv = 0;
  for (int k = 0; k < 8; k++) mv += analogReadMilliVolts(PIN_VBAT);
  return (mv / 8.0) / 1000.0 * K_VBAT;
}
void actualizarVbat() {
  if (millis() - tVbat < 200) return;
  tVbat = millis();
  float v = leerVbat();
  vbat = (vbat == 0) ? v : 0.8 * vbat + 0.2 * v;   // filtro suave
}

// ================== SENSORES ==================
void leer(int *v) {
  for (int i = 0; i < NUM; i++) {
    long acc = 0;
    for (int k = 0; k < 2; k++) acc += analogRead(pinS[i]);
    v[i] = acc / 2;
  }
}

int sensoresValidos() {
  int n = 0;
  for (int i = 0; i < NUM; i++) if (maxV[i] - minV[i] >= RANGO_MIN) n++;
  return n;
}

// Posicion de la linea en mm (0..70), con decimales. -1 si no la ve.
float posicion() {
  int v[NUM]; leer(v);
  long num = 0, den = 0;
  for (int i = 0; i < NUM; i++) {
    int r = maxV[i] - minV[i];
    if (r < RANGO_MIN) continue;                    // sensor muerto queda afuera solo
    int n = constrain((long)(v[i] - minV[i]) * 1000 / r, 0, 1000);
    if (!LINEA_NEGRA) n = 1000 - n;                  // pista de linea blanca
    num += (long)n * POS[i]; den += n;
  }
  if (den < 300) return -1;                          // no ve linea
  return (float)num / den;
}

// ================== FLASH ==================
void guardarCal() {
  prefs.begin("cal", false);
  for (int i = 0; i < NUM; i++) {
    prefs.putInt(("mn" + String(i)).c_str(), minV[i]);
    prefs.putInt(("mx" + String(i)).c_str(), maxV[i]);
  }
  prefs.end();
}
bool cargarCal() {
  prefs.begin("cal", true);
  bool existe = prefs.isKey("mx0");
  if (existe) for (int i = 0; i < NUM; i++) {
    minV[i] = prefs.getInt(("mn" + String(i)).c_str(), 4095);
    maxV[i] = prefs.getInt(("mx" + String(i)).c_str(), 0);
  }
  prefs.end();
  return existe && sensoresValidos() >= 4;
}

void guardarPar() {
  prefs.begin("par", false);
  prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
  prefs.putInt("base", BASE); prefs.putInt("centro", CENTRO);
  prefs.putInt("invl", INV_L); prefs.putInt("invr", INV_R);
  prefs.putInt("dbl", DB_L); prefs.putInt("dbr", DB_R);
  prefs.putInt("rev", REV); prefs.putFloat("fil", FIL); prefs.putFloat("afl", AFL);
  prefs.putInt("signo", SIGNO); prefs.putBool("negra", LINEA_NEGRA);
  prefs.end();
}
void cargarPar() {
  prefs.begin("par", true);
  if (prefs.isKey("kp")) {
    Kp = prefs.getFloat("kp", Kp); Ki = prefs.getFloat("ki", Ki); Kd = prefs.getFloat("kd", Kd);
    BASE = prefs.getInt("base", BASE); CENTRO = prefs.getInt("centro", CENTRO);
    INV_L = prefs.getInt("invl", INV_L); INV_R = prefs.getInt("invr", INV_R);
    DB_L = prefs.getInt("dbl", DB_L); DB_R = prefs.getInt("dbr", DB_R);
    REV = prefs.getInt("rev", REV); FIL = prefs.getFloat("fil", FIL); AFL = prefs.getFloat("afl", AFL);
    SIGNO = prefs.getInt("signo", SIGNO); LINEA_NEGRA = prefs.getBool("negra", LINEA_NEGRA);
    say(">> Parametros cargados de flash");
  }
  prefs.end();
}

void mostrarRangos() {
  sayp("Rangos: ");
  for (int i = 0; i < NUM; i++) { sayp(String(maxV[i] - minV[i])); sayp(" "); }
  say("");
  say("Utiles: " + String(sensoresValidos()) + "/8");
}

void calibrar() {
  for (int i = 0; i < NUM; i++) { minV[i] = 4095; maxV[i] = 0; }
  say("Calibrando 10s: pasa el array sobre la linea y el fondo");
  unsigned long t0 = millis(); int v[NUM];
  while (millis() - t0 < 10000) {
    leer(v);
    for (int i = 0; i < NUM; i++) {
      if (v[i] < minV[i]) minV[i] = v[i];
      if (v[i] > maxV[i]) maxV[i] = v[i];
    }
    delay(15);
  }
  mostrarRangos();
  if (sensoresValidos() >= 4) { calibrado = true; guardarCal(); say(">> OK y guardada"); }
  else { calibrado = false; say(">> MALA, repetila"); }
}

// ================== STATS ==================
void resetStats() {
  nMuestras = 0; nPerdida = 0; nFrenada = 0; sumaAbsErr = 0;
  maxAbsErr = 0; oscilaciones = 0; signoAnt = 0;
  tInicio = millis();
}
void resumen() {
  if (nMuestras == 0) { say("sin datos"); return; }
  float seg = (millis() - tInicio) / 1000.0;
  say("");
  say("===== RESUMEN =====");
  say("Kp=" + String(Kp) + " Kd=" + String(Kd, 3) + " BASE=" + String(BASE));
  say("REV=" + String(REV) + " FIL=" + String(FIL, 2) + " AFL=" + String(AFL, 2));
  say("tiempo:     " + String(seg, 1) + " s");
  say("error prom: " + String(sumaAbsErr / nMuestras, 1) + " mm");
  say("error max:  " + String(maxAbsErr) + " mm");
  say("oscil/seg:  " + String(oscilaciones / seg, 1));
  say("sin linea:  " + String(100.0 * nPerdida / (nMuestras + nPerdida), 1) + " %");
  say("rueda frenada: " + String(100.0 * nFrenada / nMuestras, 1) + " %");
  say("bateria:    " + String(vbat, 2) + " V");
  say("===================");
}

// ================== ARRANQUE / PARADA ==================
void arrancar() {
  if (!calibrado) { say(">> falta calibrar (c)"); return; }
  vbat = leerVbat();
  if (vbat < 3.0)      { say(">> no hay bateria (solo USB): los motores no andan"); return; }
  if (vbat < VBAT_MIN) { say(">> bateria baja: " + String(vbat, 2) + " V. Cargala"); return; }
  say("Arranca en 1 s...");
  delay(1000);                       // tiempo para sacar la mano
  integral = 0; errAnt = 0; derivF = 0; primero = true; tAntUs = micros();
  perdida = false; bajo = false;
  resetStats();
  corriendo = true;
  digitalWrite(PIN_LED, HIGH);       // reglamento: LED junto con el movimiento
  say("ARRANCA");
}

void parar(String motivo) {
  bool estaba = corriendo;
  corriendo = false;
  frenar();
  digitalWrite(PIN_LED, LOW);
  say(motivo);
  if (estaba) resumen();
}

bool botonApretado() {
  bool b = digitalRead(PIN_BTN);
  bool evento = false;
  if (b == LOW && btnAnt == HIGH && millis() - tBtn > 250) { evento = true; tBtn = millis(); }
  btnAnt = b;
  return evento;
}

// ================== COMANDOS ==================
void ayuda() {
  say("--- COMANDOS ---");
  say("c calibrar | g arrancar | x parar | s estado");
  say("t telemetria | v valores crudos (on/off)");
  say("p3 i0 d0.05 b80 k35 -> Kp Ki Kd BASE CENTRO");
  say("l120 / r120 -> mueve SOLO motor izq/der (l0 r0 paran)");
  say("dbl60 dbr60 -> zona muerta izq/der");
  say("rev0 -> marcha atras maxima del PID (0 = frena sin invertir)");
  say("fil0.3 -> filtro de la derivada (1 = sin filtro)");
  say("afl0 -> afloja en curva: PWM menos por mm de error");
  say("invl invr -> invierte sentido de un motor");
  say("signo -> invierte la correccion del PID");
  say("linea -> alterna linea negra / blanca");
  say("guardar -> guarda parametros en flash | ayuda");
  say("Pulsador: arranca / para");
}

void estado() {
  say(String(calibrado ? "calib SI" : "calib NO") + "  bateria " + String(vbat, 2) + " V" +
      String(vbat < VBAT_AVISO && vbat > 3 ? "  (BAJA)" : ""));
  say("Kp=" + String(Kp) + " Ki=" + String(Ki) + " Kd=" + String(Kd, 3) +
      " BASE=" + String(BASE) + " centro=" + String(CENTRO));
  say("INV_L=" + String(INV_L) + " INV_R=" + String(INV_R) +
      " DB_L=" + String(DB_L) + " DB_R=" + String(DB_R) +
      " REV=" + String(REV) + " FIL=" + String(FIL, 2) + " AFL=" + String(AFL, 2) + " signo=" + String(SIGNO) + " linea=" + String(LINEA_NEGRA ? "NEGRA" : "BLANCA"));
  mostrarRangos();
}

void procesar(String s) {
  s.trim(); s.toLowerCase();
  if (!s.length()) return;

  // comandos de varias letras primero (algunos empiezan igual que los de una)
  if (s.startsWith("dbl"))     { DB_L = s.substring(3).toInt(); say("DB_L=" + String(DB_L)); return; }
  if (s.startsWith("dbr"))     { DB_R = s.substring(3).toInt(); say("DB_R=" + String(DB_R)); return; }
  if (s.startsWith("rev"))     { REV = constrain(s.substring(3).toInt(), 0, VMAX); say("REV=" + String(REV)); return; }
  if (s.startsWith("fil"))     { FIL = constrain(s.substring(3).toFloat(), 0.05, 1.0); say("FIL=" + String(FIL, 2)); return; }
  if (s.startsWith("afl"))     { AFL = constrain(s.substring(3).toFloat(), 0.0, 10.0); say("AFL=" + String(AFL, 2)); return; }
  if (s == "invl")             { INV_L = -INV_L; say("INV_L=" + String(INV_L)); return; }
  if (s == "invr")             { INV_R = -INV_R; say("INV_R=" + String(INV_R)); return; }
  if (s == "signo")            { SIGNO = -SIGNO; say("signo=" + String(SIGNO)); return; }
  if (s == "linea")            { LINEA_NEGRA = !LINEA_NEGRA; say(LINEA_NEGRA ? "linea NEGRA" : "linea BLANCA"); return; }
  if (s == "guardar")          { guardarPar(); say(">> parametros guardados"); return; }
  if (s == "ayuda")            { ayuda(); return; }

  char c = s.charAt(0);
  float val = s.substring(1).toFloat();

  if (c == 'c')      { parar("PARA"); calibrar(); }
  else if (c == 'g') { arrancar(); }
  else if (c == 'x') { parar("PARA"); }
  else if (c == 't') { telem = !telem; say(telem ? "telem ON" : "telem OFF"); }
  else if (c == 'v') { vals = !vals;   say(vals ? "valores ON" : "valores OFF"); }
  else if (c == 's') { estado(); }
  else if (c == 'p') { Kp = val; say("Kp=" + String(Kp)); }
  else if (c == 'i') { Ki = val; say("Ki=" + String(Ki)); }
  else if (c == 'd') { Kd = val; say("Kd=" + String(Kd, 3)); }
  else if (c == 'b') { BASE = (int)val; say("BASE=" + String(BASE)); }
  else if (c == 'k') { CENTRO = (int)val; say("centro=" + String(CENTRO)); }
  else if (c == 'l') {
    if (corriendo) { say(">> para primero (x)"); return; }
    motorL((int)val); say("motor IZQ=" + String((int)val));
  }
  else if (c == 'r') {
    if (corriendo) { say(">> para primero (x)"); return; }
    motorR((int)val); say("motor DER=" + String((int)val));
  }
  else say("? comando desconocido. Manda: ayuda");
}

void comandos() {
  if (Serial.available()) procesar(Serial.readStringUntil('\n'));
  if (BT.available())     procesar(BT.readStringUntil('\n'));
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  BT.begin("VELOCISTA_V2");
  BT.setTimeout(20);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BTN, INPUT_PULLUP);

  ledcAttach(L_IN1, 20000, 8); ledcAttach(L_IN2, 20000, 8);
  ledcAttach(R_IN1, 20000, 8); ledcAttach(R_IN2, 20000, 8);
  frenar();
  delay(300);

  vbat = leerVbat();
  say("BT listo: VELOCISTA_V2");
  cargarPar();
  if (cargarCal()) { calibrado = true; say(">> Calibracion cargada"); mostrarRangos(); }
  else say(">> SIN CALIBRACION - manda c");
  say("Bateria: " + String(vbat, 2) + " V");
  ayuda();
}

// ================== LOOP ==================
void loop() {
  comandos();
  actualizarVbat();

  if (botonApretado()) {
    if (corriendo) parar("PARA (boton)");
    else arrancar();
  }

  if (!corriendo) {
    // modo prueba: valores crudos de los sensores
    if (vals && millis() - tVals > 200) {
      tVals = millis();
      int v[NUM]; leer(v);
      String out = "";
      for (int i = 0; i < NUM; i++) out += String(v[i]) + " ";
      out += "| " + String(vbat, 2) + "V";
      say(out);
    }
    return;
  }

  unsigned long ahora = millis();

  // corte por bateria baja sostenida (2 s), para no cortar por caidas de un instante
  if (vbat < VBAT_MIN) {
    if (!bajo) { bajo = true; tBajo = ahora; }
    else if (ahora - tBajo > 2000) { parar("BATERIA BAJA: " + String(vbat, 2) + " V"); return; }
  } else bajo = false;

  unsigned long ahoraUs = micros();
  float dt = (ahoraUs - tAntUs) / 1000000.0;
  if (dt < 0.002) return;                 // lazo a 500 Hz
  tAntUs = ahoraUs;

  float p = posicion();

  if (p < 0) {
    nPerdida++;
    if (!perdida) { perdida = true; tSinLinea = ahora; }
    if (ahora - tSinLinea > T_PERDIDA) { parar("LINEA PERDIDA"); return; }
    int lado = ultimoLado * SIGNO;
    if (lado > 0) { motorPidL(BASE); motorPidR(-BASE); }
    else          { motorPidL(-BASE); motorPidR(BASE); }
    primero = true;                        // al reencontrar la linea, la derivada arranca limpia
    return;
  }
  perdida = false;

  float err = p - CENTRO;
  if (err > 3) ultimoLado = 1; else if (err < -3) ultimoLado = -1;

  nMuestras++;
  int ae = abs((int)err);
  sumaAbsErr += ae;
  if (ae > maxAbsErr) maxAbsErr = ae;
  int sg = (err > 2) ? 1 : (err < -2 ? -1 : 0);
  if (sg != 0) { if (signoAnt != 0 && sg != signoAnt) oscilaciones++; signoAnt = sg; }

  integral += err * dt;
  integral = constrain(integral, -100, 100);
  if (primero) { errAnt = err; derivF = 0; primero = false; }   // sin esto, la primera derivada es un pico falso
  float deriv = (err - errAnt) / dt;       // mm por segundo
  errAnt = err;
  derivF = (1.0 - FIL) * derivF + FIL * deriv;   // filtro: la derivada cruda es muy ruidosa
  float u = SIGNO * (Kp * err + Ki * integral + Kd * derivF);

  float base = BASE - AFL * fabs(err);     // con AFL > 0 va mas despacio cuando esta lejos de la linea
  if (base < 0) base = 0;
  int vl = (int)(base + u), vr = (int)(base - u);
  if (vl <= 0 || vr <= 0) nFrenada++;
  motorPidL(vl);
  motorPidR(vr);

  if (telem && ahora - tTelem > 100) {
    tTelem = ahora;
    BT.println("p:" + String(p, 1) + " e:" + String(err, 1) + " u:" + String((int)u) +
               " v:" + String(vbat, 1));
  }
}
