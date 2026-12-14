#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_arduino_version.h>
#include <esp_system.h>
#include <math.h>
#include "modelo_ia.h"
#include <LittleFS.h>

// ==========================================
// CONFIGURACION GENERAL
// ==========================================

// Orden: U6, U5, U7
const int pins[] = {5, 4, 6};
const int lo[] = {800, 750, 750};
const int hi[] = {2250, 2250, 2250};

const int maxSpeed[] = {5, 10, 10};
const int autoSpeed[] = {20, 25, 25};
const float autoAccel[] = {1.2f, 1.5f, 1.5f};

const int magnet = 7;

const unsigned long tick = 20;
const unsigned long timeout = 1000;
const unsigned long motionTimeout = 350;

const unsigned long magnetManualLimit = 5000;
const unsigned long magnetAutoLimit = 25000;

// ==========================================
// POSICIONES
// ==========================================

const int NUM_POS = 7;

// 0 = HOME
// 1 = A1
// 2 = B1
// 3 = A2
// 4 = B2
// 5 = A3
// 6 = B3

const char* positionNames[] = {
  "HOME", "A1", "B1",
  "A2", "B2", "A3", "B3"
};

WebServer server(80);
Preferences prefs;

int pwm[] = {1500, 1500, 1500};

int pos[NUM_POS][3] = {};

int safeZ = 2190;

bool saved[NUM_POS] = {};
bool attached[3] = {};

bool memoryOK = false;
bool enabled = false;
bool inicializando = false;
bool fault = false;
bool neutral = true;
bool autoRun = false;
bool fullCycle = false;
bool mag = false;
bool waiting = false;

int axis = -1;
int dir = 0;
int manualSpeed = 5;

int initIndex = 0;
int stepIndex = 0;
int count = 0;
int progress = 0;

int piecesTarget = 0;
int piecesDone = 0;
int currentPiece = 0;

unsigned long last = 0;
unsigned long lastTick = 0;
unsigned long initTime = 0;
unsigned long magTime = 0;
unsigned long startTime = 0;
unsigned long elapsed = 0;
unsigned long cycles = 0;
unsigned long session = 0;
unsigned long bootId = 0;
unsigned long commStops = 0;
unsigned long seq = 0;
unsigned long waitStart = 0;

int resetCause = 0;

float rate = 0;
float fraction = 0;

String reason = "Esperando habilitacion";
String stage = "Esperando inicio";

// ==========================================
// COMANDOS
// ==========================================

const int CMD_HEARTBEAT = 0;
const int CMD_ENABLE = 1;
const int CMD_DISABLE = 2;
const int CMD_CANCEL = 3;
const int CMD_HOME = 4;
const int CMD_RUN_ONE = 5;

const int CMD_SAVE_HOME = 6;
const int CMD_SAVE_A1 = 7;
const int CMD_SAVE_B1 = 8;

const int CMD_SAVE_Z = 9;
const int CMD_MAGNET = 10;
const int CMD_RECOVER = 11;

const int CMD_SAVE_A2 = 12;
const int CMD_SAVE_B2 = 13;
const int CMD_SAVE_A3 = 14;
const int CMD_SAVE_B3 = 15;

const int CMD_RUN_THREE = 16;
const int CMD_RUN_TWO = 17;
const int CMD_RUN_PIECE3 = 18;

// ==========================================
// TRAYECTORIA AUTOMATICA
// ==========================================

const int MAG_ON = -2;
const int MAG_OFF = -3;
const int PIECE_DONE = -4;

const int MAX_STEPS = 64;

struct Step {

  int axis;
  int target;
  unsigned long wait;
  int piece;
  int position;
  char label[64];
};

Step steps[MAX_STEPS];

// IA informativa: 0 sin prediccion, 1 en curso,
// 2 completada, 3 interrumpida.
int iaStatus = 0;
float iaNominal = 0.0f;
float iaPrediction = 0.0f;
bool iaKnown = false;

void prepareIA(int mode) {
  iaStatus = 0;
  iaNominal = iaPrediction = 0.0f;
  iaKnown = false;
  if (mode == 0) return;
  const int trained[7][3] = {
    {1500,1500,2250}, {2250,750,750}, {980,750,750},
    {2148,751,750}, {1899,2250,750}, {2032,786,823},
    {2052,1983,1003}
  };
  int current[3] = {pwm[0], pwm[1], pwm[2]};
  iaKnown = safeZ == 2250;
  for (int a = 0; a < 3; a++) {
    if (current[a] != trained[0][a] || pos[0][a] != trained[0][a]) iaKnown = false;
  }
  for (int p = 1; p <= 3; p++) {
    if (mode != 4 && mode != p) continue;
    for (int k = 2*p-1; k <= 2*p; k++) {
      for (int a = 0; a < 3; a++) {
        if (pos[k][a] != trained[k][a]) iaKnown = false;
      }
    }
  }
  for (int i = 0; i < count; i++) {
    const Step &s = steps[i];
    iaNominal += s.wait / 1000.0f;
    if (s.axis >= 0 && s.axis < 3) {
      int a = s.axis;
      iaNominal += abs(s.target-current[a]) * (tick/1000.0f) / autoSpeed[a];
      current[a] = s.target;
    }
  }
  iaPrediction = predecirTiempoIA(iaNominal);
  iaStatus = 1;
}

// ==========================================
// CONTROL DEL ELECTROIMAN
// ==========================================

void magnetOff() {

  digitalWrite(magnet, LOW);

  mag = false;
}

void magnetOn() {

  if (!mag) {

    digitalWrite(magnet, HIGH);

    mag = true;

    magTime = millis();
  }
}

// ==========================================
// PROTECCIONES
// ==========================================

void stopMotion() {

  axis = -1;
  dir = 0;
  rate = 0;
  fraction = 0;
}

void cancel(const char* why) {

  if (autoRun) {

    elapsed = millis() - startTime;

    stage = why;
    if (iaStatus == 1) iaStatus = 3;
  }

  autoRun = false;
  waiting = false;

  stopMotion();

  magnetOff();

  neutral = true;

  reason = why;
}

void disable(const char* why) {

  cancel(why);

  enabled = false;
  inicializando = false;

  Serial.println(why);
}

// ==========================================
// CONTROL PWM LEDC
// ==========================================

bool writePWM(int i, int p) {

  if (i < 0 || i >= 3)
    return false;

  p = constrain(p, lo[i], hi[i]);

  if (attached[i] && p == pwm[i])
    return true;

  uint32_t duty =
    (p * 16384UL + 10000UL) / 20000UL;

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  if (!ledcWriteChannel(i, duty))
    return false;

#else

  ledcWrite(i, duty);

#endif

  pwm[i] = p;

  return true;
}

bool attachPWM(int i) {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  if (!ledcAttachChannel(
    pins[i], 50, 14, i
  )) return false;

#else

  if (ledcSetup(i, 50, 14) <= 0)
    return false;

  ledcAttachPin(pins[i], i);

#endif

  return writePWM(
    i,
    i == 2 ? safeZ : 1500
  );
}

void pwmError() {

  fault = true;

  disable("Error PWM: reiniciar");
}

// ==========================================
// MEMORIA PERMANENTE
// ==========================================

void load() {

  memoryOK = prefs.begin(
    "scara_teach", false
  );

  if (!memoryOK)
    return;

  for (int i = 0; i < NUM_POS; i++) {

    String key = "pos" + String(i);

    if (
      prefs.getBytesLength(key.c_str())
      != sizeof(pos[i])
    ) continue;

    if (
      prefs.getBytes(
        key.c_str(),
        pos[i],
        sizeof(pos[i])
      ) != sizeof(pos[i])
    ) continue;

    saved[i] = true;

    for (int j = 0; j < 3; j++) {

      if (
        pos[i][j] < lo[j] ||
        pos[i][j] > hi[j]
      ) {

        saved[i] = false;
      }
    }
  }

  safeZ = prefs.getInt(
    "altura", 2190
  );

  if (
    safeZ < lo[2] ||
    safeZ > hi[2]
  ) {

    safeZ = 2190;
  }
}

// ==========================================
// VALIDACION DE POSICIONES
// ==========================================

bool homeOK() {

  return saved[0] &&
         pos[0][2] == safeZ;
}

bool pieceOK(int piece) {

  if (piece < 1 || piece > 3)
    return false;

  int a = piece * 2 - 1;
  int b = piece * 2;

  return homeOK() &&
         saved[a] &&
         saved[b] &&
         pos[a][2] < safeZ &&
         pos[b][2] < safeZ;
}

bool allOK() {

  return pieceOK(1) &&
         pieceOK(2) &&
         pieceOK(3);
}

// ==========================================
// AGREGAR PASOS
// ==========================================

bool add(
  int a,
  int p,
  unsigned long w,
  const char* label,
  int piece = 0,
  int position = -1
) {

  if (count >= MAX_STEPS)
    return false;

  Step &s = steps[count++];

  s.axis = a;
  s.target = p;
  s.wait = w;
  s.piece = piece;
  s.position = position;

  snprintf(
    s.label,
    sizeof(s.label),
    "%s",
    label
  );

  return true;
}

// ==========================================
// TRAYECTORIA HOME
// ==========================================

bool home() {

  return

  add(
    2, safeZ,
    700,
    "Elevar U7"
  ) &&

  add(
    0, pos[0][0],
    400,
    "HOME U6"
  ) &&

  add(
    1, pos[0][1],
    400,
    "HOME U5"
  );
}

// ==========================================
// TRAYECTORIA DE UNA PIEZA
// ==========================================

bool addPiece(int piece) {

  int a = piece * 2 - 1;
  int b = piece * 2;

  char label[64];

  // Aproximacion a A

  snprintf(
    label, sizeof(label),
    "Pieza %d: A%d U6",
    piece, piece
  );

  if (!add(
    0, pos[a][0],
    400, label, piece
  )) return false;

  snprintf(
    label, sizeof(label),
    "Pieza %d: A%d U5",
    piece, piece
  );

  if (!add(
    1, pos[a][1],
    400, label, piece
  )) return false;

  // Descenso en A

  snprintf(
    label, sizeof(label),
    "Pieza %d: descenso A%d",
    piece, piece
  );

  if (!add(
    2, pos[a][2],
    700, label, piece
  )) return false;

  // Encender electroiman

  snprintf(
    label, sizeof(label),
    "Recogiendo pieza %d",
    piece
  );

  if (!add(
    MAG_ON, 0,
    1000, label, piece, a
  )) return false;

  // Elevar pieza

  snprintf(
    label, sizeof(label),
    "Elevando pieza %d",
    piece
  );

  if (!add(
    2, safeZ,
    700, label, piece
  )) return false;

  // Traslado a B

  snprintf(
    label, sizeof(label),
    "Pieza %d: traslado B%d U6",
    piece, piece
  );

  if (!add(
    0, pos[b][0],
    400, label, piece
  )) return false;

  snprintf(
    label, sizeof(label),
    "Pieza %d: traslado B%d U5",
    piece, piece
  );

  if (!add(
    1, pos[b][1],
    400, label, piece
  )) return false;

  // Descenso en B

  snprintf(
    label, sizeof(label),
    "Pieza %d: descenso B%d",
    piece, piece
  );

  if (!add(
    2, pos[b][2],
    700, label, piece
  )) return false;

  // Apagar electroiman

  snprintf(
    label, sizeof(label),
    "Liberando pieza %d",
    piece
  );

  if (!add(
    MAG_OFF, 0,
    1000, label, piece, b
  )) return false;

  // Elevar antes de siguiente pieza

  snprintf(
    label, sizeof(label),
    "Elevacion despues de pieza %d",
    piece
  );

  if (!add(
    2, safeZ,
    700, label, piece
  )) return false;

  // Registrar traslado terminado

  snprintf(
    label, sizeof(label),
    "Traslado %d terminado",
    piece
  );

  if (!add(
    PIECE_DONE, 0,
    0, label, piece
  )) return false;

  return true;
}

// ==========================================
// INICIAR AUTOMATICO
// ==========================================

// mode:
// 0 = HOME
// 1 = Pieza 1
// 2 = Pieza 2
// 3 = Pieza 3
// 4 = Las tres piezas

void beginAuto(int mode) {

  if (
    !enabled ||
    inicializando ||
    fault ||
    autoRun ||
    !homeOK() ||
    axis != -1 ||
    mag
  ) {

    reason =
      "Revisar posiciones o detener movimiento";

    return;
  }

  if (
    mode >= 1 &&
    mode <= 3 &&
    !pieceOK(mode)
  ) {

    reason =
      "Faltan posiciones de la pieza";

    return;
  }

  if (mode == 4 && !allOK()) {

    reason =
      "Guardar las siete posiciones";

    return;
  }

  stopMotion();

  magnetOff();

  count = 0;
  stepIndex = 0;
  progress = 0;

  piecesDone = 0;
  currentPiece = 0;

  piecesTarget =
    mode == 0 ? 0 :
    mode == 4 ? 3 : 1;

  bool valid = home();

  if (mode >= 1 && mode <= 3) {

    valid = valid && addPiece(mode);

  } else if (mode == 4) {

    for (int p = 1; p <= 3; p++) {

      valid = valid && addPiece(p);
    }
  }

  // Regresar a HOME al final

  if (mode != 0) {

    valid = valid && home();
  }

  if (!valid) {

    disable("Error al construir trayectoria");

    return;
  }

  prepareIA(mode);

  fullCycle = mode != 0;

  autoRun = true;
  waiting = false;
  neutral = true;

  startTime = millis();
  lastTick = millis();

  elapsed = 0;

  if (mode == 4) {

    reason =
      "Pick & Place: tres piezas";

  } else if (mode == 0) {

    reason =
      "Regresando a HOME";

  } else {

    reason =
      "Prueba individual pieza " +
      String(mode);
  }
}

// ==========================================
// MOVIMIENTO PROGRESIVO
// ==========================================

void moveToward(
  int a,
  int target,
  int cap
) {

  int d = target - pwm[a];

  if (!d)
    return;

  float accel =
    (autoRun && fullCycle)
    ? autoAccel[a]
    : (a == 0 ? 0.35f : 0.7f);

  float desired = fminf(
    cap,
    sqrtf(
      2.0f * accel * abs(d)
    )
  );

  rate = fminf(
    desired,
    rate + accel
  );

  fraction += rate;

  int n = (int)fraction;

  fraction -= n;

  if (n > abs(d)) {

    n = abs(d);
  }

  if (
    n &&
    !writePWM(
      a,
      pwm[a] + (d > 0 ? n : -n)
    )
  ) {

    pwmError();
  }
}

// ==========================================
// VERIFICAR POSICION PWM
// ==========================================

bool atPosition(int p) {

  if (
    p < 0 ||
    p >= NUM_POS ||
    !saved[p]
  ) return false;

  return

    pwm[0] == pos[p][0] &&
    pwm[1] == pos[p][1] &&
    pwm[2] == pos[p][2];
}

// ==========================================
// AVANZAR PASO
// ==========================================

void nextStep() {

  waiting = false;

  stepIndex++;

  progress =
    count > 0
    ? 100 * stepIndex / count
    : 0;
}

// ==========================================
// MOVIMIENTO AUTOMATICO
// ==========================================

void updateAuto() {

  if (!autoRun)
    return;

  if (!enabled || fault) {

    cancel("Automatico interrumpido");

    return;
  }

  unsigned long now = millis();

  elapsed = now - startTime;

  // Secuencia terminada

  if (stepIndex >= count) {

    autoRun = false;

    stopMotion();

    magnetOff();

    neutral = true;
    progress = 100;
    currentPiece = 0;

    if (fullCycle) {

      cycles++;
      if (iaStatus == 1) iaStatus = 2;

      stage =
        "Rutina completada por PWM";

    } else {

      stage =
        "HOME alcanzado por PWM";
    }

    reason = "Control habilitado";

    return;
  }

  Step &s = steps[stepIndex];

  stage = s.label;

  currentPiece = s.piece;

  // Esperar estabilizacion

  if (waiting) {

    if (now - waitStart >= s.wait) {

      nextStep();
    }

    return;
  }

  // ========================================
  // ENCENDER ELECTROIMAN
  // ========================================

  if (s.axis == MAG_ON) {

    stopMotion();

    if (
      !fullCycle ||
      mag ||
      !atPosition(s.position)
    ) {

      disable(
        "Error de posicion PWM en recogida"
      );

      return;
    }

    magnetOn();

    waiting = true;

    waitStart = now;

    Serial.printf(
      "Electroiman ON: pieza %d\n",
      s.piece
    );

    return;
  }

  // ========================================
  // APAGAR ELECTROIMAN
  // ========================================

  if (s.axis == MAG_OFF) {

    stopMotion();

    if (
      !mag ||
      !atPosition(s.position)
    ) {

      disable(
        "Error de posicion PWM en entrega"
      );

      return;
    }

    magnetOff();

    waiting = true;

    waitStart = now;

    Serial.printf(
      "Electroiman OFF: pieza %d\n",
      s.piece
    );

    return;
  }

  // ========================================
  // PIEZA TERMINADA
  // ========================================

  if (s.axis == PIECE_DONE) {

    stopMotion();

    if (
      mag ||
      pwm[2] != safeZ
    ) {

      disable(
        "Error al terminar traslado"
      );

      return;
    }

    piecesDone++;

    Serial.printf(
      "Traslado %d completado por PWM\n",
      s.piece
    );

    nextStep();

    return;
  }

  // ========================================
  // VALIDAR EJE
  // ========================================

  if (
    s.axis < 0 ||
    s.axis >= 3
  ) {

    disable(
      "Paso automatico invalido"
    );

    return;
  }

  // Altura segura para movimiento horizontal

  if (
    s.axis != 2 &&
    pwm[2] != safeZ
  ) {

    disable(
      "Altura segura no alcanzada por PWM"
    );

    return;
  }

  // Posicion alcanzada

  if (pwm[s.axis] == s.target) {

    stopMotion();

    waiting = true;

    waitStart = now;

    return;
  }

  if (now - lastTick < tick)
    return;

  lastTick = now;

  axis = s.axis;

  moveToward(
    axis,
    s.target,
    fullCycle
      ? autoSpeed[axis]
      : maxSpeed[axis]
  );
}

// ==========================================
// MOVIMIENTO MANUAL
// ==========================================

void updateManual() {

  if (
    !enabled ||
    fault ||
    neutral ||
    axis < 0 ||
    !dir ||
    autoRun
  ) return;

  unsigned long now = millis();

  if (now - lastTick < tick)
    return;

  lastTick = now;

  int a = axis;

  moveToward(
    a,
    dir > 0 ? hi[a] : lo[a],
    min(manualSpeed, maxSpeed[a])
  );

  if (
    pwm[a] ==
    (dir > 0 ? hi[a] : lo[a])
  ) {

    stopMotion();
  }
}

// ==========================================
// WATCHDOG
// ==========================================

void watchdog() {

  unsigned long now = millis();

  if (
    (enabled || inicializando) &&
    now - last >= timeout
  ) {

    commStops++;

    disable(
      "Tiempo de comunicacion agotado"
    );

  } else if (
    !autoRun &&
    axis >= 0 &&
    now - last >= motionTimeout
  ) {

    commStops++;

    cancel(
      "Pausa por comunicacion"
    );
  }

  // Proteccion del electroiman

  if (mag) {

    if (autoRun && fullCycle) {

      if (
        now - magTime >= magnetAutoLimit
      ) {

        disable(
          "Limite de electroiman automatico"
        );
      }

    } else {

      if (
        now - magTime >= magnetManualLimit
      ) {

        magnetOff();
      }
    }
  }
}

// ==========================================
// INICIALIZACION SECUENCIAL
// ==========================================

void updateInit() {

  if (
    !inicializando ||
    millis() - initTime < 1500
  ) return;

  initTime = millis();

  const int order[] = {2, 0, 1};

  while (
    initIndex < 3 &&
    attached[order[initIndex]]
  ) {

    initIndex++;
  }

  if (initIndex == 3) {

    inicializando = false;
    enabled = true;
    neutral = true;

    reason = "Control habilitado";

    return;
  }

  int a = order[initIndex++];

  if (!attachPWM(a)) {

    pwmError();

    return;
  }

  attached[a] = true;

  reason =
    "Inicializando U" +
    String(
      a == 0 ? 6 :
      a == 1 ? 5 : 7
    );
}

// ==========================================
// DIAGNOSTICO DE REINICIOS
// ==========================================

String resetName() {

  switch (resetCause) {

    case ESP_RST_POWERON:
      return "ENCENDIDO";

    case ESP_RST_SW:
      return "SOFTWARE";

    case ESP_RST_PANIC:
      return "PANIC";

    case ESP_RST_INT_WDT:
      return "INTERRUPT WATCHDOG";

    case ESP_RST_TASK_WDT:
      return "TASK WATCHDOG";

    case ESP_RST_WDT:
      return "WATCHDOG";

    case ESP_RST_BROWNOUT:
      return "BROWNOUT";

    default:
      return String(resetCause);
  }
}

// ==========================================
// ESTADO JSON
// ==========================================

String flag(bool b) {

  return b ? "true" : "false";
}

String arr(const int* a) {

  return "[" +
    String(a[0]) + "," +
    String(a[1]) + "," +
    String(a[2]) + "]";
}

void state() {

  String j;

  j.reserve(2800);

  j =
    "{\"pwm\":" + arr(pwm) +
    ",\"lo\":" + arr(lo) +
    ",\"hi\":" + arr(hi) +

    ",\"enabled\":" + flag(enabled) +

    ",\"inicializando\":" +
      flag(inicializando) +

    ",\"fault\":" + flag(fault) +

    ",\"neutral\":" + flag(neutral) +

    ",\"auto\":" + flag(autoRun) +

    ",\"mag\":" + flag(mag) +

    ",\"magElapsed\":" +
      String(
        mag ? millis() - magTime : 0UL
      ) +

    ",\"axis\":" + String(axis) +

    ",\"sid\":" + String(session) +

    ",\"ack\":" + String(seq) +

    ",\"boot\":" + String(bootId) +

    ",\"reset\":\"" + resetName() + "\"" +

    ",\"commStops\":" + String(commStops) +

    ",\"uptime\":" + String(millis()) +

    ",\"reason\":\"" + reason + "\"" +

    ",\"stage\":\"" + stage + "\"" +

    ",\"progress\":" + String(progress) +

    ",\"elapsed\":" + String(elapsed) +

    ",\"cycles\":" + String(cycles) +

    ",\"piecesDone\":" + String(piecesDone) +

    ",\"piecesTarget\":" + String(piecesTarget) +

    ",\"currentPiece\":" + String(currentPiece) +

    ",\"safe\":" + String(safeZ) +

    ",\"home\":" + flag(homeOK()) +

    ",\"ready\":" + flag(allOK()) +

    ",\"piece1\":" + flag(pieceOK(1)) +

    ",\"piece2\":" + flag(pieceOK(2)) +

    ",\"piece3\":" + flag(pieceOK(3)) +

    ",\"memory\":" + flag(memoryOK) +

    ",\"attached\":[" +

      flag(attached[0]) + "," +
      flag(attached[1]) + "," +
      flag(attached[2]) + "]" +

    ",\"positions\":[";

  for (int i = 0; i < NUM_POS; i++) {

    if (i)
      j += ",";

    j += saved[i]
      ? arr(pos[i])
      : String("null");
  }

  j += "],\"iaStatus\":" + String(iaStatus);
  j += ",\"iaKnown\":" + flag(iaKnown);
  j += ",\"iaNominal\":" + String(iaNominal, 6);
  j += ",\"iaPrediction\":" + String(iaPrediction, 6);
  j += "}";

  server.sendHeader(
    "Cache-Control",
    "no-store"
  );

  server.send(
    200,
    "application/json",
    j
  );
}

// ==========================================
// VALIDAR PARAMETROS
// ==========================================

bool readInt(
  const char* k,
  int low,
  int high,
  int &v
) {

  if (!server.hasArg(k))
    return false;

  String s = server.arg(k);

  if (
    !s.length() ||
    s.length() > 6
  ) return false;

  unsigned i =
    s[0] == '-' ? 1 : 0;

  if (i == s.length())
    return false;

  for (; i < s.length(); i++) {

    if (
      s[i] < '0' ||
      s[i] > '9'
    ) return false;
  }

  v = s.toInt();

  return v >= low && v <= high;
}

// ==========================================
// GUARDAR POSICIONES
// ==========================================

int commandPosition(int cmd) {

  switch (cmd) {

    case CMD_SAVE_HOME: return 0;
    case CMD_SAVE_A1: return 1;
    case CMD_SAVE_B1: return 2;
    case CMD_SAVE_A2: return 3;
    case CMD_SAVE_B2: return 4;
    case CMD_SAVE_A3: return 5;
    case CMD_SAVE_B3: return 6;

    default: return -1;
  }
}

void savePosition(int i) {

  if (
    i < 0 ||
    i >= NUM_POS ||
    !memoryOK
  ) return;

  if (
    i == 0 &&
    pwm[2] != safeZ
  ) {

    reason =
      "HOME requiere altura segura";

    return;
  }

  if (
    i != 0 &&
    pwm[2] >= safeZ
  ) {

    reason =
      "Bajar U7 antes de guardar A o B";

    return;
  }

  String key =
    "pos" + String(i);

  if (
    prefs.putBytes(
      key.c_str(),
      pwm,
      sizeof(pwm)
    ) == sizeof(pwm)
  ) {

    memcpy(
      pos[i],
      pwm,
      sizeof(pwm)
    );

    saved[i] = true;

    reason =
      String(positionNames[i]) +
      " guardada";

    Serial.printf(
      "%s guardada: %d / %d / %d\n",
      positionNames[i],
      pwm[0],
      pwm[1],
      pwm[2]
    );

  } else {

    reason =
      "Error al guardar posicion";
  }
}

// ==========================================
// RECIBIR COMANDOS
// ==========================================

void control() {

  bool wasEnabled = enabled;
  bool wasInit = inicializando;

  watchdog();

  bool expired =
    (wasEnabled || wasInit) &&
    !enabled &&
    !inicializando;

  if (
    !server.hasArg("sid") ||
    !server.hasArg("seq") ||

    (unsigned long)
    server.arg("sid").toInt() != session
  ) {

    server.send(
      409,
      "text/plain",
      "Sesion invalida"
    );

    return;
  }

  unsigned long q =
    server.arg("seq").toInt();

  if (q <= seq) {

    state();

    return;
  }

  int a, d, v, cmd;

  if (
    !readInt("a", -1, 2, a) ||
    !readInt("d", -1, 1, d) ||
    !readInt("v", 2, 10, v) ||
    !readInt("cmd", 0, 18, cmd)
  ) {

    server.send(
      400,
      "text/plain",
      "Parametros invalidos"
    );

    return;
  }

  seq = q;

  last = millis();

  manualSpeed = v;

  // Detener todo

  if (cmd == CMD_DISABLE) {

    disable(
      "Detencion solicitada"
    );

    state();

    return;
  }

  // Recuperar comunicacion

  if (cmd == CMD_RECOVER) {

    disable(
      "Comunicacion recuperada: habilitar"
    );

    state();

    return;
  }

  // Cancelar

  if (cmd == CMD_CANCEL) {

    cancel(
      "Secuencia cancelada"
    );

    state();

    return;
  }

  if (fault || expired) {

    state();

    return;
  }

  // Habilitar

  if (
    cmd == CMD_ENABLE &&
    !enabled &&
    !inicializando &&
    a == -1 &&
    d == 0
  ) {

    inicializando = true;

    initIndex = 0;

    initTime = millis() - 1500;

    neutral = true;

    reason =
      "Iniciando servomotores";
  }

  if (!enabled || inicializando) {

    state();

    return;
  }

  if (autoRun) {

    state();

    return;
  }

  // Recuperacion neutral

  if (neutral) {

    if (
      a == -1 &&
      d == 0 &&
      cmd == CMD_HEARTBEAT
    ) {

      neutral = false;
    }

    state();

    return;
  }

  // Rutinas automaticas

  if (
    cmd == CMD_HOME ||
    cmd == CMD_RUN_ONE ||
    cmd == CMD_RUN_TWO ||
    cmd == CMD_RUN_PIECE3 ||
    cmd == CMD_RUN_THREE
  ) {

    if (a == -1 && d == 0) {

      if (cmd == CMD_HOME)
        beginAuto(0);

      if (cmd == CMD_RUN_ONE)
        beginAuto(1);

      if (cmd == CMD_RUN_TWO)
        beginAuto(2);

      if (cmd == CMD_RUN_PIECE3)
        beginAuto(3);

      if (cmd == CMD_RUN_THREE)
        beginAuto(4);
    }

    state();

    return;
  }

  // Guardar altura segura

  if (cmd == CMD_SAVE_Z) {

    if (
      memoryOK &&
      axis == -1 &&
      a == -1 &&
      d == 0 &&
      !mag
    ) {

      if (
        prefs.putInt(
          "altura",
          pwm[2]
        ) == sizeof(int)
      ) {

        safeZ = pwm[2];

        reason =
          "Altura guardada";

      } else {

        reason =
          "Error al guardar altura";
      }
    }

    state();

    return;
  }

  // Guardar HOME, A1, B1, A2, B2, A3, B3

  int p = commandPosition(cmd);

  if (p >= 0) {

    if (
      memoryOK &&
      axis == -1 &&
      a == -1 &&
      d == 0 &&
      !mag
    ) {

      savePosition(p);
    }

    state();

    return;
  }

  // Electroiman manual

  if (
    cmd == CMD_MAGNET &&
    !mag &&
    axis == -1 &&
    a == -1 &&
    d == 0
  ) {

    magnetOn();
  }

  // Movimiento manual

  if (a < 0 || d == 0) {

    stopMotion();

  } else if (
    axis != a ||
    dir != d
  ) {

    stopMotion();

    axis = a;
    dir = d;

    lastTick = millis();
  }

  state();
}

// ==========================================
// INTERFAZ WEB
// ==========================================

const char page[] PROGMEM = R"HTML(

<!doctype html>

<html lang="es">

<head>

<meta charset="utf-8">

<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>SCARA CONTROL</title>

<style>

body{
  font:16px Arial;
  background:#0f172a;
  color:white;
  max-width:760px;
  margin:auto;
  padding:15px;
  text-align:center;
}

section{
  background:#1e293b;
  border-radius:14px;
  padding:16px;
  margin:12px 0;
}

button,select{
  padding:13px;
  margin:5px;
  border:0;
  border-radius:8px;
  font-size:15px;
}

button{
  background:#2563eb;
  color:white;
  touch-action:none;
  user-select:none;
  cursor:pointer;
}

button:disabled{
  opacity:.35;
  cursor:default;
}

button.red{
  background:#dc2626;
}

button.green{
  background:#15803d;
}

button.orange{
  background:#b45309;
}

progress{
  width:95%;
}

small{
  color:#a5b4fc;
}

#stop{
  position:sticky;
  bottom:8px;
  width:95%;
  padding:20px;
  font-weight:bold;
}

.value{
  font-size:28px;
  color:#60a5fa;
}

#diag{
  font-size:13px;
  line-height:1.8;
  color:#cbd5e1;
  white-space:pre-line;
}

#mag{
  font-size:24px;
  font-weight:bold;
}

#magAuto{
  font-weight:bold;
  padding:12px;
  border-radius:8px;
  background:#334155;
}

.pieceCard{
  background:#0f172a;
  border:1px solid #475569;
  border-radius:12px;
  padding:12px;
  margin:12px 0;
}

.position{
  background:#334155;
  padding:10px;
  margin:8px;
  border-radius:8px;
}

.metrics{
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:10px;
}

.metric{
  background:#0f172a;
  padding:14px;
  border-radius:10px;
}

.metric strong{
  display:block;
  font-size:30px;
  margin-top:8px;
  color:#60a5fa;
}

.pieceIndicator{
  display:inline-block;
  padding:12px;
  margin:5px;
  border-radius:8px;
  background:#334155;
  min-width:65px;
}

#runAll{
  width:95%;
  padding:20px;
  font-size:18px;
  font-weight:bold;
}

</style>

</head>

<body>

<h1>ROBOT SCARA RRP</h1>

<small>
ESP32-S3 | PICK & PLACE DE 3 PIEZAS
</small>

<section>

<h2 id="status">CONECTANDO</h2>

<p id="reason"></p>

<p id="diag"></p>

<button id="enable"
class="green"
onclick="enviarComando(1)"
disabled>
HABILITAR CONTROL
</button>

</section>

<section>

<h2>MODELO 3D SCARA</h2>
<canvas id="scaraCanvas" style="width:100%;height:340px;touch-action:none;border-radius:10px"></canvas>
<p id="scaraMsg">Preparando geometria...</p>
<small>Arrastra para girar; rueda para zoom. Pose PWM estimada, no medida. Carrera Z provisional: 30 mm.</small>
</section><section>
<h2>PRODUCCION AUTOMATICA</h2>

<p id="ready"></p>

<div class="metrics">

  <div class="metric">

    Traslados terminados

    <strong id="pieces">0 / 3</strong>

  </div>

  <div class="metric">

    Tiempo total

    <strong id="time">0.00 s</strong>

  </div>

</div>

<p>

  <span class="pieceIndicator"
  id="indicator1">
    PIEZA 1
  </span>

  <span class="pieceIndicator"
  id="indicator2">
    PIEZA 2
  </span>

  <span class="pieceIndicator"
  id="indicator3">
    PIEZA 3
  </span>

</p>

<h3 id="stage">
Esperando inicio
</h3>

<progress id="progress"
max="100" value="0">
</progress>

<p id="stats"></p>

<p id="magAuto">
ELECTROIMAN APAGADO
</p>

<button id="runAll"
class="green"
onclick="enviarComando(16)"
disabled>
INICIAR PICK & PLACE - 3 PIEZAS
</button>

<p>

<button id="home"
onclick="enviarComando(4)"
disabled>
IR A HOME
</button>

<button class="red"
onclick="enviarComando(3)">
CANCELAR / APAGAR IMAN
</button>

</p>

<small>
HOME - A1 - B1 - A2 - B2 - A3 - B3 - HOME
</small>

<p>
Los traslados se contabilizan por PWM.
Verificar fisicamente la entrega.
</p>

</section>

<section>

<h2>INTELIGENCIA ARTIFICIAL</h2>
<p id="iaState">Esperando rutina</p>
<div class="metrics">
  <div class="metric">Tiempo predicho<strong id="iaPred">--</strong></div>
  <div class="metric">Tiempo registrado<strong id="iaReal">--</strong></div>
  <div class="metric">Tiempo restante estimado<strong id="iaRemain">--</strong></div>
  <div class="metric">Error de prediccion<strong id="iaError">--</strong></div>
</div>
<p><small>Regresion lineal ejecutada en ESP32-S3. MAE de comprobacion: 0.103131 s. Entrenamiento sin carga; tiempos de ejecucion PWM.</small></p>
</section>
<section>
<h2>PRUEBAS INDIVIDUALES</h2>

<button id="run1"
class="orange"
onclick="enviarComando(5)"
disabled>
PROBAR PIEZA 1
</button>

<button id="run2"
class="orange"
onclick="enviarComando(17)"
disabled>
PROBAR PIEZA 2
</button>

<button id="run3"
class="orange"
onclick="enviarComando(18)"
disabled>
PROBAR PIEZA 3
</button>

<p>

<small>
Cada prueba individual comienza y termina en HOME.
</small>

</p>

</section>

<section>

<h2>CONTROL MANUAL</h2>

<select id="speed">

<option value="2">LENTA</option>

<option value="5" selected>
MEDIA
</option>

<option value="10">
RAPIDA
</option>

</select>

<div id="axes"></div>

</section>

<section>

<h2>ELECTROIMAN</h2>

<p id="mag"></p>

<p id="magTime"></p>

<button id="on"
onclick="enviarComando(10)"
disabled>
ENCENDER (5 s)
</button>

<button class="red"
onclick="enviarComando(3)">
APAGAR
</button>

<p>

<small>
Proteccion manual: 5 segundos.
Proteccion automatica: 25 segundos
por activacion.
</small>

</p>

</section>

<section>

<h2>TEACH & PLAYBACK</h2>

<div class="position">

<h3>POSICION HOME</h3>

<p id="pos0">--</p>

<button id="save0"
onclick="enviarComando(6)"
disabled>
GUARDAR HOME
</button>

</div>

<div id="positions"></div>

<p id="safe"></p>

<button id="saveZ"
onclick="enviarComando(9)"
disabled>
GUARDAR ALTURA SEGURA
</button>

</section>

<section>

<h3>CONFIGURACION DE MOVIMIENTO</h3>

<p>
U6: 20 | U5: 25 | U7: 25 us/20 ms
</p>

<small>
Movimiento rapido y progresivo.
Un servomotor a la vez.
</small>

</section>

<button id="stop"
class="red"
onclick="enviarComando(2)">
DETENER TODO
</button>

<script>

const $ = id =>
  document.getElementById(id);

const names = [
  'U6','U5','U7'
];

const positionNames = [
  'HOME','A1','B1',
  'A2','B2','A3','B3'
];

const saveCommands = [
  6,7,8,12,13,14,15
];

let a = -1;
let d = 0;

let pointer = null;
let held = null;

let pending = 0;
let sid = null;
let seq = 0;

let busy = false;
let recover = true;
let online = false;
let invalidSession = false;

let errors = 0;
let lastState = null;
let revision = 0;

let runSelection = [];

// ==========================================
// PANELES DE SERVOMOTORES
// ==========================================

$('axes').innerHTML =
  names.map((n,i)=>`

  <section>

    <h3>${n}</h3>

    <small>
      ${i===0
        ?'MG996R | GPIO5'
        :i===1
          ?'MG996R | GPIO4'
          :'MG90S | GPIO6'}
    </small>

    <div class="value"
    id="p${i}">
      --
    </div>

    <progress
    id="bar${i}"
    max="100">
    </progress>

    <div>

      <button id="l${i}" disabled>
        ${i===2?'SUBIR':'IZQUIERDA'}
      </button>

      <button id="r${i}" disabled>
        ${i===2?'BAJAR':'DERECHA'}
      </button>

    </div>

  </section>

`).join('');

// ==========================================
// PANELES TEACH & PLAYBACK
// ==========================================

$('positions').innerHTML =
  [1,2,3].map(piece=>{

    let ai = piece*2-1;
    let bi = piece*2;

    return `

    <div class="pieceCard">

      <h3>PIEZA ${piece}</h3>

      <div class="position">

        <strong>
          RECOGIDA A${piece}
        </strong>

        <p id="pos${ai}">--</p>

        <button id="save${ai}"
        onclick="enviarComando(${saveCommands[ai]})"
        disabled>
          GUARDAR A${piece}
        </button>

      </div>

      <div class="position">

        <strong>
          ENTREGA B${piece}
        </strong>

        <p id="pos${bi}">--</p>

        <button id="save${bi}"
        onclick="enviarComando(${saveCommands[bi]})"
        disabled>
          GUARDAR B${piece}
        </button>

      </div>

    </div>

    `;

  }).join('');

// ==========================================
// LIBERAR MOVIMIENTO MANUAL
// ==========================================

function release(){

  let b = held;
  let p = pointer;

  held = null;
  pointer = null;

  a = -1;
  d = 0;

  if(b && p!==null){

    try{

      if(b.hasPointerCapture(p)){

        b.releasePointerCapture(p);
      }

    }catch(e){}
  }
}

// ==========================================
// CONTROL DISPONIBLE
// ==========================================

function allowed(){

  return online &&
         !recover &&
         !invalidSession &&
         lastState &&
         lastState.enabled &&
         !lastState.fault &&
         !lastState.inicializando &&
         !lastState.neutral &&
         !lastState.auto &&
         !document.hidden;
}

// ==========================================
// BOTONES DE MOVIMIENTO
// ==========================================

function bind(id,i,sign){

  let b = $(id);

  b.onpointerdown = e=>{

    e.preventDefault();

    if(
      !allowed() ||
      pending ||
      e.button!==0
    ) return;

    release();

    try{

      b.setPointerCapture(
        e.pointerId
      );

    }catch(e){

      return;
    }

    held = b;
    pointer = e.pointerId;

    a = i;
    d = sign;

    revision++;

    poll();
  };

  for(const event of [
    'pointerup',
    'pointercancel',
    'lostpointercapture'
  ]){

    b.addEventListener(event,e=>{

      if(
        held===b &&
        pointer===e.pointerId
      ){

        release();

        revision++;

        poll();
      }
    });
  }

  b.oncontextmenu =
    e=>e.preventDefault();
}

for(let i=0;i<3;i++){

  bind(
    'l'+i,
    i,
    i===1?-1:1
  );

  bind(
    'r'+i,
    i,
    i===1?1:-1
  );
}

window.addEventListener(
  'pointerup',
  e=>{

    if(pointer===e.pointerId){

      release();

      revision++;

      poll();
    }
  }
);

window.addEventListener(
  'pointercancel',
  e=>{

    if(pointer===e.pointerId){

      release();

      revision++;

      poll();
    }
  }
);

// ==========================================
// ENVIAR COMANDOS
// ==========================================

function enviarComando(c){

  if(invalidSession || (c===1 && vista3D.loading()))
    return;

  if(
    c!==2 &&
    c!==3 &&
    (
      !online ||
      recover ||
      document.hidden
    )
  ) return;

  if(
    c!==1 &&
    c!==2 &&
    c!==3 &&
    !allowed()
  ) return;

  release();

  if(pending===2 && c!==2){

    return;
  }

  pending = c;

  if(c===1){

    $('enable').disabled = true;
  }

  revision++;

  poll();
}

// ==========================================
// PROTECCION AL PERDER EL FOCO
// ==========================================

window.addEventListener(
  'blur',
  ()=>{

    if(
      held ||
      [4,5,16,17,18].includes(pending) ||
      (
        lastState &&
        (
          lastState.auto ||
          lastState.axis>=0 ||
          lastState.mag
        )
      )
    ){

      enviarComando(3);

    }else{

      release();

      revision++;

      poll();
    }
  }
);

document.addEventListener(
  'visibilitychange',
  ()=>{

    if(document.hidden){

      enviarComando(2);
    }
  }
);

// ==========================================
// MOSTRAR ESTADO
// ==========================================

function render(s){

  lastState = s;
  const ia = s.iaStatus;
  const pred = s.iaPrediction;
  const real = s.elapsed / 1000;
  $('iaState').textContent = !ia ? 'Esperando rutina Pick & Place' :
    (ia === 1 ? 'Prediccion en curso' : ia === 2 ? 'Rutina completada' : 'Rutina interrumpida') +
    (s.iaKnown ? ' | Trayectoria conocida' : ' | Trayectoria no validada');
  $('iaPred').textContent = ia ? pred.toFixed(3)+' s' : '--';
  $('iaReal').textContent = ia ? real.toFixed(3)+' s' : '--';
  $('iaRemain').textContent = ia === 1 ? Math.max(0,pred-real).toFixed(2)+' s' : ia === 2 ? '0 s' : '--';
  $('iaError').textContent = ia === 2 && real > 0 ? (100*Math.abs(pred-real)/real).toFixed(3)+' %' : '--';

  let ok = allowed();

  let idle =
    ok &&
    s.axis===-1 &&
    a===-1 &&
    !s.mag &&
    !pending;

  $('status').textContent =
    s.fault
    ? 'ERROR PWM'
    : recover
      ? 'RECUPERANDO'
      : s.inicializando
        ? 'INICIALIZANDO'
        : s.auto
          ? 'AUTOMATICO'
          : s.enabled
            ? 'CONTROL HABILITADO'
            : 'CONTROL DESHABILITADO';

  $('status').style.color =
    s.fault
      ? '#ef4444'
      : ok || s.auto
        ? '#4ade80'
        : '#fbbf24';

  $('reason').textContent =
    s.reason;

  $('diag').textContent =
    `Encendido: ${Math.floor(s.uptime/1000)} s
Interrupciones WiFi: ${errors}
Neutral: ${s.neutral?'SI':'NO'}
ID de arranque: ${s.boot}
Causa de reinicio: ${s.reset}
Cortes watchdog: ${s.commStops}`;

  $('enable').disabled =
    vista3D.loading() ||
    !online ||
    recover ||
    s.enabled ||
    s.inicializando ||
    s.fault ||
    !!pending ||
    document.hidden;

  $('home').disabled =
    !idle || !s.home;

  $('runAll').disabled =
    !idle || !s.ready;

  $('run1').disabled =
    !idle || !s.piece1;

  $('run2').disabled =
    !idle || !s.piece2;

  $('run3').disabled =
    !idle || !s.piece3;

  $('on').disabled =
    !idle || s.mag;

  $('ready').textContent =
    s.ready
    ? 'LAS 7 POSICIONES DISPONIBLES'
    : 'GUARDAR POSICIONES PENDIENTES';

  $('ready').style.color =
    s.ready
    ? '#4ade80'
    : '#fbbf24';

  $('stage').textContent =
    s.stage;

  $('progress').value =
    s.progress;

  $('stats').textContent =
    `${s.progress}% | Rutinas: ${s.cycles}`;

  $('time').textContent =
    (s.elapsed/1000).toFixed(2)+' s';

  $('pieces').textContent =
    `${s.piecesDone} / ${s.piecesTarget||3}`;

  // Indicadores de las piezas

  if(s.piecesTarget===3){

    runSelection = [1,2,3];

  }else if(
    s.auto &&
    s.piecesTarget===1 &&
    s.currentPiece>0
  ){

    runSelection = [s.currentPiece];

  }else if(s.piecesTarget===0){

    runSelection = [];
  }

  for(let i=1;i<=3;i++){

    let b = $('indicator'+i);

    let index =
      runSelection.indexOf(i);

    if(
      index>=0 &&
      index<s.piecesDone
    ){

      b.style.background = '#15803d';

      b.textContent =
        'PIEZA '+i+' OK PWM';

    }else if(
      s.auto &&
      s.currentPiece===i
    ){

      b.style.background = '#2563eb';

      b.textContent =
        'PIEZA '+i+' EN PROCESO';

    }else{

      b.style.background = '#334155';

      b.textContent =
        'PIEZA '+i;
    }
  }

  // Electroiman

  $('mag').textContent =
    s.mag
    ? 'ENCENDIDO'
    : 'APAGADO';

  $('mag').style.color =
    s.mag
    ? '#4ade80'
    : '#94a3b8';

  $('magAuto').textContent =
    s.mag
    ? 'ELECTROIMAN ENCENDIDO'
    : 'ELECTROIMAN APAGADO';

  $('magAuto').style.background =
    s.mag
    ? '#15803d'
    : '#334155';

  $('magTime').textContent =
    s.mag
    ? 'Tiempo activo: '+
      (s.magElapsed/1000).toFixed(1)+' s'
    : 'Tiempo activo: 0 s';

  $('safe').textContent =
    'Altura segura: '+s.safe+' us';

  $('saveZ').disabled =
    !idle || !s.memory;

  // Servomotores

  for(let i=0;i<3;i++){

    $('p'+i).textContent =
      s.attached[i]
      ? s.pwm[i]+' us'
      : 'SIN INICIALIZAR';

    $('bar'+i).value =
      100*
      (s.pwm[i]-s.lo[i])/
      (s.hi[i]-s.lo[i]);

    $('l'+i).disabled =
      $('r'+i).disabled = !ok;
  }

  // Posiciones guardadas

  for(let i=0;i<7;i++){

    $('pos'+i).textContent =
      s.positions[i]
      ? 'GUARDADA: '+
        s.positions[i].join(' / ')+' us'
      : 'SIN GUARDAR';

    $('pos'+i).style.color =
      s.positions[i]
      ? '#4ade80'
      : '#fbbf24';

    $('save'+i).disabled =
      !idle || !s.memory;
  }

  if(!ok){

    release();
  }
}

// ==========================================
// COMUNICACION WIFI
// ==========================================

async function poll(){

  if(busy || invalidSession)
    return;

  busy = true;

  let rev = revision;

  let ctl =
    new AbortController();

  let timer = setTimeout(
    ()=>ctl.abort(),
    800
  );

  let wasRecover = recover;
  let sent = 0;
  let sentSeq = 0;

  try{

    let url = '/estado';

    if(sid!==null){

      sent =
        document.hidden
        ? 2
        : pending===2
          ? 2
          : recover
            ? 11
            : pending;

      if(sent===pending){

        pending = 0;
      }

      sentSeq = ++seq;

      url =
        `/control?sid=${sid}`+
        `&seq=${sentSeq}`+
        `&a=${recover||sent||document.hidden?-1:a}`+
        `&d=${recover||sent||document.hidden?0:d}`+
        `&v=${$('speed').value}`+
        `&cmd=${sent}`;
    }

    let r = await fetch(url,{

      cache:'no-store',

      signal:ctl.signal
    });

    if(r.status===409){

      invalidSession = true;

      throw Error(
        'Sesion invalida. Recargar pagina'
      );
    }

    if(!r.ok){

      throw Error(
        'HTTP '+r.status
      );
    }

    let s = await r.json();

    if(
      sentSeq &&
      s.sid===sid &&
      s.ack!==sentSeq
    ){

      throw Error(
        'Comando no confirmado'
      );
    }

    online = true;

    if(sid!==s.sid){

      sid = s.sid;

      seq = 0;

      release();

      recover = true;

      pending = 2;

      revision++;

    }else if(
      wasRecover &&
      s.axis===-1 &&
      !s.auto &&
      !s.mag &&
      !s.enabled &&
      !s.inicializando &&
      (sent===2 || sent===11)
    ){

      recover = false;
    }

    render(s);

  }catch(e){

    online = false;
    $('iaState').textContent = 'Sin comunicacion: datos no confirmados';
    for (const id of ['iaPred','iaReal','iaRemain','iaError']) $(id).textContent = '--';

    recover = true;

    release();

    if(sent===2 || pending===2){

      pending = 2;

    }else{

      pending = 0;
    }

    errors++;

    $('status').textContent =
      invalidSession
      ? 'RECARGAR PAGINA'
      : 'RECONECTANDO';

    $('reason').textContent =
      'Movimiento interrumpido: '+e.message;

    $('magAuto').textContent =
      'ESTADO DEL ELECTROIMAN NO CONFIRMADO';

    $('magAuto').style.background =
      '#92400e';

    $('mag').textContent =
      'ESTADO DESCONOCIDO';

    $('mag').style.color =
      '#fbbf24';

    $('magTime').textContent =
      'Sin comunicacion';

    document.querySelectorAll(
      'button:not(.red)'
    ).forEach(
      b=>b.disabled=true
    );

  }finally{

    clearTimeout(timer);

    busy = false;

    if(
      online &&
      rev!==revision
    ){

      poll();
    }
  }
}

// ==========================================
// INICIAR INTERFAZ
// ==========================================

const vista3D = (()=>{
 const canvas=$('scaraCanvas'), msg=$('scaraMsg');
 let loading=true, meshes=[], gl, program, loc, yaw=-0.65, pitch=0.65, zoom=1, dirty=true, prev='', drag=null;
 const names3=['base','brazo1','brazo2','eje_z'];
 function shader(type,src){const sh=gl.createShader(type);gl.shaderSource(sh,src);gl.compileShader(sh);if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(sh));return sh;}
 function init(){
 gl=canvas.getContext('webgl',{antialias:true});if(!gl)throw Error('WebGL no disponible');
 program=gl.createProgram();
 gl.attachShader(program,shader(gl.VERTEX_SHADER,`attribute vec3 p; attribute vec3 n; uniform vec3 pivot; uniform vec3 elbow; uniform vec3 angles; uniform float dz; uniform float groupId; uniform vec3 camera; uniform vec2 scale; varying float light;
 vec3 rot(vec3 v,float a){float c=cos(a),s=sin(a);return vec3(c*v.x-s*v.y,s*v.x+c*v.y,v.z);}
 void main(){vec3 v=p;vec3 normal=n;if(groupId>2.5)v.z+=dz;if(groupId>1.5){v=elbow+rot(v-elbow,angles.y);normal=rot(normal,angles.y);}if(groupId>0.5){v=pivot+rot(v-pivot,angles.x);normal=rot(normal,angles.x);}light=0.38+0.62*abs(dot(normalize(normal),normalize(vec3(0.4,-0.5,1.0))));v=rot(v-vec3(78.72,68.24,75.0),camera.x);float c=cos(camera.y),s=sin(camera.y);vec3 q=vec3(v.x,c*v.z-s*v.y,c*v.y+s*v.z);gl_Position=vec4(q.x*scale.x,q.y*scale.y,-q.z/400.0,1.0);}`));
 gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`precision mediump float; uniform vec3 color; varying float light; void main(){gl_FragColor=vec4(color*light,1.0);}`));
 gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));gl.useProgram(program);
 loc={};for(const k of ['pivot','elbow','angles','dz','groupId','camera','scale','color'])loc[k]=gl.getUniformLocation(program,k);
 loc.p=gl.getAttribLocation(program,'p');loc.n=gl.getAttribLocation(program,'n');gl.enableVertexAttribArray(loc.p);gl.enableVertexAttribArray(loc.n);gl.enable(gl.DEPTH_TEST);
 }
 async function load(){try{init();for(const name of names3){msg.textContent='Cargando '+name+'...';const ctl=new AbortController();const timer=setTimeout(()=>ctl.abort(),12000);let buf;try{const r=await fetch('/modelo3d?id='+name,{signal:ctl.signal});if(!r.ok)throw Error('HTTP '+r.status);buf=await r.arrayBuffer();}finally{clearTimeout(timer);}let dv=new DataView(buf);if(buf.byteLength<84)throw Error('STL incompleto');const count=dv.getUint32(80,true);if(84+50*count!==buf.byteLength)throw Error('Formato STL inesperado');const data=new Float32Array(count*18);for(let i=0;i<count;i++){let o=84+50*i;for(let j=0;j<3;j++){let k=i*18+j*6;for(let t=0;t<3;t++){data[k+t]=dv.getFloat32(o+12+j*12+t*4,true);data[k+3+t]=dv.getFloat32(o+t*4,true);}}}const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,data,gl.STATIC_DRAW);meshes.push({b,count:count*3});}msg.textContent='Modelo CAD listo';dirty=true;}catch(e){msg.textContent='Vista 3D no disponible: '+e.message;meshes=[];}finally{loading=false;}}
 function draw(){if(meshes.length!==4||document.hidden)return;const s=lastState;const p=s?s.pwm:[1500,1500,2250];const key=p.join(',')+':'+(s&&s.mag)+':'+online;const w=Math.min(1000,Math.max(1,Math.round(canvas.clientWidth*devicePixelRatio))),h=Math.min(650,Math.max(1,Math.round(canvas.clientHeight*devicePixelRatio)));if(!dirty&&key===prev&&canvas.width===w&&canvas.height===h)return;dirty=false;prev=key;canvas.width=w;canvas.height=h;gl.viewport(0,0,w,h);gl.clearColor(.045,.075,.13,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(program);gl.uniform3f(loc.pivot,78.72,68.24,0);gl.uniform3f(loc.elbow,158.72,68.24,0);gl.uniform3f(loc.angles,(p[0]-1500)*Math.PI/1500,-(p[1]-1500)*Math.PI/1500,0);gl.uniform1f(loc.dz,(p[2]-2250)*30/1500);gl.uniform3f(loc.camera,yaw,pitch,0);gl.uniform2f(loc.scale,zoom/185*Math.min(1,h/w),zoom/185*Math.min(1,w/h));const colors=[[.24,.26,.30],[.85,.10,.12],[.72,.09,.12],[.72,.75,.79]];meshes.forEach((m,i)=>{gl.bindBuffer(gl.ARRAY_BUFFER,m.b);gl.vertexAttribPointer(loc.p,3,gl.FLOAT,false,24,0);gl.vertexAttribPointer(loc.n,3,gl.FLOAT,false,24,12);gl.uniform1f(loc.groupId,i);gl.uniform3fv(loc.color,colors[i]);gl.drawArrays(gl.TRIANGLES,0,m.count);});msg.textContent=!online?'Sin comunicacion: ultima pose conocida':`PWM: ${p.join(' / ')} us | Electroiman: ${s&&s.mag?'ON':'OFF'}`;}
 canvas.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);});canvas.addEventListener('pointermove',e=>{if(!drag)return;yaw+=(e.clientX-drag[0])*.01;pitch=Math.max(-1.4,Math.min(1.4,pitch+(e.clientY-drag[1])*.01));drag=[e.clientX,e.clientY];dirty=true;});for(const ev of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(ev,()=>drag=null);canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.5,Math.min(3,zoom*Math.exp(-e.deltaY*.001)));dirty=true;},{passive:false});
 setInterval(()=>{try{draw();}catch(e){meshes=[];msg.textContent='Error de visualizacion: '+e.message;}},100);
 return {load,loading:()=>loading};
})();

 vista3D.load();
poll();

setInterval(poll,100);

</script>

</body>

</html>

)HTML";

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  bootId =
    esp_random() & 0x3fffffff;

  resetCause =
    (int)esp_reset_reason();

  Serial.println("====================");
  Serial.println("SCARA CONTROL");
  Serial.println("PICK & PLACE 3 PIEZAS");
  Serial.println("====================");

  Serial.print("ID de arranque: ");
  Serial.println(bootId);

  Serial.print("Causa de reinicio: ");
  Serial.println(resetName());

  digitalWrite(magnet, LOW);

  pinMode(magnet, OUTPUT);

  for (int i = 0; i < 3; i++) {

    pinMode(pins[i], OUTPUT);

    digitalWrite(pins[i], LOW);
  }

  stopMotion();

  magnetOff();

  load();
  if (LittleFS.begin(false)) {
    Serial.println("LittleFS OK");
    Serial.printf("LittleFS: %u / %u bytes\n",
      (unsigned)LittleFS.usedBytes(),
      (unsigned)LittleFS.totalBytes());
  } else {
    Serial.println("Error LittleFS");
  }

  session =
    esp_random() & 0x3fffffff;

  WiFi.mode(WIFI_AP);

  if (!WiFi.softAP(
    "SCARA_ESP32",
    "SCARA2026"
  )) {

    Serial.println("Error WiFi");

    return;
  }

  server.on("/", []() {

    disable("Nueva sesion");

    session =
      (session + 1) & 0x3fffffff;

    seq = 0;

    server.sendHeader(
      "Cache-Control",
      "no-store"
    );

    server.send_P(
      200,
      "text/html",
      page
    );
  });

  server.on(
    "/estado",
    state
  );

  server.on(
    "/control",
    control
  );

  server.on("/modelo3d", HTTP_GET, []() {
    if (enabled || inicializando || autoRun || mag) {
      server.send(409, "text/plain", "Deshabilitar control primero");
      return;
    }
    String nombre = server.arg("id");
    if (nombre != "base" && nombre != "brazo1" &&
        nombre != "brazo2" && nombre != "eje_z") {
      server.send(400, "text/plain", "Modelo invalido");
      return;
    }
    String ruta = "/modelos/" + nombre + ".stl.gz";
    File archivo = LittleFS.open(ruta, "r");
    if (!archivo) {
      server.send(404, "text/plain", "Modelo no encontrado");
      return;
    }
    server.streamFile(archivo, "application/octet-stream");
    archivo.close();
  });

  server.begin();

  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());

  Serial.print("Altura segura: ");
  Serial.println(safeZ);

  Serial.println(
    "Manual U6:5 U5:10 U7:10"
  );

  Serial.println(
    "Pick & Place U6:20 U5:25 U7:25"
  );

  Serial.println(
    "Electroiman automatico habilitado"
  );

  Serial.println(
    "Limite manual: 5 segundos"
  );

  Serial.println(
    "Limite automatico: 25 segundos"
  );

  Serial.println(
    "Posiciones almacenadas:"
  );

  for (int i = 0; i < NUM_POS; i++) {

    Serial.print(positionNames[i]);

    Serial.print(": ");

    if (saved[i]) {

      Serial.printf(
        "%d / %d / %d\n",
        pos[i][0],
        pos[i][1],
        pos[i][2]
      );

    } else {

      Serial.println("SIN GUARDAR");
    }
  }

  Serial.println(
    "Esperando habilitacion"
  );
}

// ==========================================
// LOOP PRINCIPAL
// ==========================================

void loop() {

  watchdog();

  updateInit();

  if (autoRun) {

    updateAuto();

  } else {

    updateManual();
  }

  server.handleClient();
}