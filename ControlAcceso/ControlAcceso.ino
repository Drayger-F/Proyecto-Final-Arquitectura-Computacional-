#include <Keypad.h>
#include <LiquidCrystal.h>
#include <LiquidMenu.h>
#include <Servo.h>
#include <DHT.h>
#include <StateMachineLib.h>
#include <AsyncTaskLib.h>
#include <SPI.h>
#include <MFRC522.h>
#include <EEPROM.h>

#define MAX_INTENTOS        3
#define USOS_CAMBIO_CLAVE   4
#define LARGO_MIN           4
#define LARGO_MAX           6
#define N_HIST              3

#define T_ERROR_MS          2000UL
#define T_APERTURA_MS      10000UL
#define T_PUERTA_MAX_MS    10000UL
#define T_HALL_IGNORAR      1500UL
#define T_CAMBIO_MS        30000UL
#define T_ALARMA_MS        10000UL
#define T_BLOQUEO_MS       30000UL
#define T_MONITOR_MS        6000UL
#define T_PMV_ALTO_MS       5000UL
#define T_PMV_BAJO_MS       5000UL
#define T_LECTURA_MS        1000UL
#define T_TARJETA_MS       15000UL
#define T_ADMIN_MS         60000UL
#define MAX_USUARIOS            8
#define T_MENU_INACTIVO_MS 30000UL
#define T_MENU_REFRESCO_MS  1000UL
#define T_AMBIENTE_MS       2000UL
#define T_MENSAJE_MS        2000UL
#define T_POLL_RFID_MS       100UL

#define UMBRAL_PMV_ALTO     0.5
#define UMBRAL_PMV_BAJO    -0.7
#define TEMP_ALARMA        30.0
#define LECTURAS_ALARMA     3
#define SEG_POR_HORA        60
#define HORA_INICIAL        8

#define SERVO_INICIO        0
#define SERVO_CENTRO       90
#define SERVO_PMV_ALTO    180
#define SERVO_PMV_BAJO      0

const byte FILAS[4] = {36, 38, 40, 42};
const byte COLS[4]  = {44, 46, 48, 34};

#define LCD_RS             12
#define LCD_EN             11
#define LCD_D4              5
#define LCD_D5              4
#define LCD_D6              3
#define LCD_D7              2

#define PIN_PUERTA         A0
#define HALL_UMBRAL        40
#define HALL_ADAPTA    0.0002
#define PIN_LDR            A2
#define PIN_DHT            A3
#define PIN_BUZZER          6
#define BUZZER_ON        HIGH
#define BUZZER_OFF        LOW
#define T_PITIDO_ERROR_MS 400

#define PIN_RFID_SS        53
#define PIN_RFID_RST       49

#define PIN_LED_ROJO       24
#define PIN_LED_VERDE      26
#define PIN_LED_AZUL       22
#define LED_ON             HIGH
#define LED_OFF            LOW

#define PIN_SERVO          13
#define PIN_VENT           28
#define VENT_ON            LOW
#define VENT_OFF           HIGH

enum Perfil { EMPLEADO, ADMINISTRADOR, OPERARIO };
const char* NOMBRE_PERFIL[] = {"EMP", "ADM", "OPE"};

struct Usuario {
  char clave[LARGO_MAX + 1];
  char hist[N_HIST][LARGO_MAX + 1];
  byte perfil;
  byte usos;
  byte horaIni, horaFin;
  byte uid[4];
};

const Usuario USUARIOS_INICIALES[] = {
  {"1111", {"", "", ""}, EMPLEADO,       0,  8, 17, {0x5E, 0x1E, 0x7E, 0x83}},
  {"1111", {"", "", ""}, ADMINISTRADOR,  0,  6, 22, {0xB3, 0xEF, 0x7F, 0xE4}},
  {"1111", {"", "", ""}, OPERARIO,       0,  6, 14, {0x05, 0x30, 0x2E, 0xB3}},
};
const byte N_INICIALES = sizeof(USUARIOS_INICIALES) / sizeof(USUARIOS_INICIALES[0]);

Usuario usuarios[MAX_USUARIOS];
byte nUsuarios = 0;
bool adentro[MAX_USUARIOS];

struct IngresoEE {
  byte valido;
  byte hora, minuto;
  byte fuera;
};

#define EE_MAGIC         0xA8
#define EE_DIR_MAGIC     0
#define EE_DIR_N         1
#define EE_DIR_USUARIOS  2
#define EE_TAM_REGISTRO  (sizeof(Usuario) + sizeof(IngresoEE))

enum Estado {
  INICIO = 0,
  VALIDACION,
  ACCESO,
  CAMBIO_CLAVE,
  MONITOR,
  PMV_ALTO,
  PMV_BAJO,
  ALARMA,
  BLOQUEO,
  ADMIN
};
const int NUM_ESTADOS = 10;
const int NUM_TRANSICIONES = 22;
const char* NOMBRE_ESTADO[] = {"IDLE", "VALI", "OPEN", "CLAV", "MON ", "PMV+", "PMV-", "ALR ", "BLOQ", "ADM "};

enum Entrada {
  IN_NINGUNA = 0,
  IN_CLAVE_LISTA,
  IN_CLAVE_OK,
  IN_INTENTOS_MAX,
  IN_TIMEOUT,
  IN_USOS_MAX,
  IN_PUERTA_ABIERTA,
  IN_INTRUSION,
  IN_CLAVE_NUEVA_OK,
  IN_TECLA_HASH,
  IN_FUERA_HORARIO,
  IN_ADMIN,
  IN_ADMIN_ABRIR,
  IN_ADMIN_SALIR
};

enum Causa { CAUSA_NINGUNA, CAUSA_INTENTOS, CAUSA_INTRUSION, CAUSA_PUERTA, CAUSA_TEMP, CAUSA_HORARIO };

enum AdmPaso {
  AP_INICIO, AP_MENU,
  AP_ADD_PERFIL, AP_ADD_INI, AP_ADD_FIN, AP_ADD_TARJETA, AP_ADD_CLAVE, AP_ADD_CONF,
  AP_MOD_ELEGIR, AP_MOD_OPCION, AP_MOD_INI, AP_MOD_FIN, AP_MOD_PERFIL, AP_MOD_CLAVE, AP_MOD_CONF
};

Entrada entrada   = IN_NINGUNA;
Entrada pendiente = IN_NINGUNA;
Causa   causa     = CAUSA_NINGUNA;

char buf[LARGO_MAX + 1];
byte nBuf = 0;
char claveNueva[LARGO_MAX + 1];
byte pasoCambio = 0;
byte intentos = 0;
int  usuarioActual = -1;
int  usuarioTarjeta = -1;
unsigned long tTarjeta = 0;
byte apPaso = 0;
byte apPerfil = 0, apIni = 0, apFin = 0, apSel = 0;
byte apUid[4];
int  personas = 0;
bool puertaAbierta = false;
float hallReposo = 512;
int  hallCampo  = 0;
bool huboApertura = false;
unsigned long puertaDesde = 0;

unsigned long tAmbiente = 0;
bool enMenu = false;
unsigned long tMenuAct = 0;

const char* mensaje = "";
unsigned long tMensaje = 0;
unsigned long tPlazo = 0, plazoMs = 0;
unsigned long pitidoDesde = 0, pitidoMs = 0;
bool evTimeout = false;

char teclas[4][4] = {{'1','2','3','A'},{'4','5','6','B'},{'7','8','9','C'},{'*','0','#','D'}};
Keypad teclado = Keypad(makeKeymap(teclas), (byte*)FILAS, (byte*)COLS, 4, 4);
LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);
Servo servo;
unsigned long servoMovidoEn = 0;
int servoAngulo = -1;

#define T_SERVO_ACTIVO 700UL
void moverServo(int angulo) {
  if (!servo.attached()) servo.attach(PIN_SERVO);
  servo.write(angulo);
  servoMovidoEn = millis();
  servoAngulo = angulo;
}

void servoSegunPMV(float p) {
  int g = SERVO_CENTRO;
  if (p > UMBRAL_PMV_ALTO)      g = SERVO_PMV_ALTO;
  else if (p < UMBRAL_PMV_BAJO) g = SERVO_PMV_BAJO;
  if (g != servoAngulo) moverServo(g);
}

void soltarServoSiQuieto() {
  if (servo.attached() && millis() - servoMovidoEn > T_SERVO_ACTIVO) servo.detach();
}
DHT dht(PIN_DHT, DHT11);

class Monitoreo;
Monitoreo *g_monitoreo = nullptr;
void cbLectura();
void cbFinMonitor();
void cbFinPmvAlto();
void cbFinPmvBajo();

class Monitoreo {
 public:
  Monitoreo()
    : _tLectura(T_LECTURA_MS, true, cbLectura),
      _tMonitor(T_MONITOR_MS, false, cbFinMonitor),
      _tPmvAlto(T_PMV_ALTO_MS, false, cbFinPmvAlto),
      _tPmvBajo(T_PMV_BAJO_MS, false, cbFinPmvBajo) {
    g_monitoreo = this;
  }

  void begin() {
    digitalWrite(PIN_VENT, VENT_OFF);
    pinMode(PIN_VENT, OUTPUT);
    apagarVentilador();
    dht.begin();
  }

  float calcularPMV(float temp, float hum, int gente) {
    return 0.3f * (temp - 24.0f) + 0.02f * (hum - 50.0f) + 0.1f * gente;
  }

  void leerAmbiente() {
    if (leerSensor()) regularVentilador();
  }

  void actualizarLectura() {
    if (!leerSensor()) {
      if (_fallos < 255) _fallos++;
      return;
    }
    _fallos = 0;
    Serial.print(F("Tem=")); Serial.print(_temp, 1);
    Serial.print(F(" Hum=")); Serial.print(_hum, 0);
    Serial.print(F(" Luz=")); Serial.print(_luz);
    Serial.print(F(" PMV=")); Serial.println(_pmv, 2);
    if (_temp > TEMP_ALARMA) { if (_altas < 255) _altas++; }
    else _altas = 0;
    ajustarActuadoresSegunPMV();
  }

  void iniciarLecturas()    { reiniciarTarea(_tLectura); actualizarLectura(); }
  void actualizarLecturas() { _tLectura.Update(); }
  void detenerLecturas()    { _tLectura.Stop(); }

  float getTemperatura() { return _temp; }
  float getHumedad()     { return _hum; }
  float getPMV()         { return _pmv; }
  int   getLuz()         { return _luz; }
  bool  hayLectura()     { return _pmvValido; }
  bool  sensorCaido()    { return _fallos >= 3; }
  bool  tempAlta()       { return _altas >= LECTURAS_ALARMA; }

  void entrarMonitor() {
    _finMonitor = false;
    reiniciarTarea(_tMonitor);
    iniciarLecturas();
  }
  void actualizarMonitor() { _tLectura.Update(); _tMonitor.Update(); }
  void salirMonitor()      { _tLectura.Stop();   _tMonitor.Stop(); }

  void entrarPmvAlto()     { _finPmvAlto = false; reiniciarTarea(_tPmvAlto); encenderVentilador(); }
  void actualizarPmvAlto() { _tPmvAlto.Update(); }
  void salirPmvAlto()      { _tPmvAlto.Stop(); }

  void entrarPmvBajo()     { _finPmvBajo = false; reiniciarTarea(_tPmvBajo); _frioAvisado = true; }
  void actualizarPmvBajo() { _tPmvBajo.Update(); }
  void salirPmvBajo()      { _tPmvBajo.Stop(); }

  bool pmvAlto()    { return _pmvValido && _pmv > UMBRAL_PMV_ALTO; }
  bool pmvBajo()    { return _pmvValido && _pmv < UMBRAL_PMV_BAJO; }
  bool tiempoMonitorCumplido() { return _finMonitor; }
  bool tiempoPmvAltoCumplido() { return _finPmvAlto; }
  bool tiempoPmvBajoCumplido() { return _finPmvBajo; }

  void encenderVentilador() { digitalWrite(PIN_VENT, VENT_ON);  _ventiladorOn = true; }
  void apagarVentilador()   { digitalWrite(PIN_VENT, VENT_OFF); _ventiladorOn = false; }
  void regularVentilador() {
    if (!_pmvValido) return;
    if (_pmv > UMBRAL_PMV_ALTO) { if (!_ventiladorOn) encenderVentilador(); }
    else if (_ventiladorOn)     apagarVentilador();
  }
  bool ventiladorEncendido() { return _ventiladorOn; }
  bool frioAvisado()         { return _frioAvisado; }

  void reiniciar(bool apagarVent = true) {
    _tLectura.Stop(); _tMonitor.Stop(); _tPmvAlto.Stop(); _tPmvBajo.Stop();
    if (apagarVent) apagarVentilador();
    _frioAvisado = false;
    _finMonitor = _finPmvAlto = _finPmvBajo = false;
    _pmvValido = false;
    _fallos = 0;
    _altas = 0;
  }

  void tareaLectura()     { actualizarLectura(); }
  void marcarFinMonitor() { _finMonitor = true; }
  void marcarFinPmvAlto() { _finPmvAlto = true; }
  void marcarFinPmvBajo() { _finPmvBajo = true; }

 private:
  AsyncTask _tLectura, _tMonitor, _tPmvAlto, _tPmvBajo;

  float _temp = 0, _hum = 0, _pmv = 0;
  int   _luz = 0;
  bool  _pmvValido = false;
  byte  _fallos = 0;
  byte  _altas = 0;
  bool  _finMonitor = false, _finPmvAlto = false, _finPmvBajo = false;
  bool  _ventiladorOn = false, _frioAvisado = false;

  bool leerSensor() {
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (isnan(t) || isnan(h)) return false;
    _temp = t;
    _hum  = h;
    _luz  = map(analogRead(PIN_LDR), 0, 1023, 0, 99);
    _pmv  = calcularPMV(_temp, _hum, personas);
    _pmvValido = true;
    servoSegunPMV(_pmv);
    return true;
  }

  void ajustarActuadoresSegunPMV() {
    if (_ventiladorOn   && _pmv <= UMBRAL_PMV_ALTO) apagarVentilador();
    if (_frioAvisado    && _pmv >= UMBRAL_PMV_BAJO) _frioAvisado = false;
  }

  static void reiniciarTarea(AsyncTask &t) { t.Stop(); t.Reset(); t.Start(); }
};

void cbLectura()    { if (g_monitoreo) g_monitoreo->tareaLectura(); }
void cbFinMonitor() { if (g_monitoreo) g_monitoreo->marcarFinMonitor(); }
void cbFinPmvAlto() { if (g_monitoreo) g_monitoreo->marcarFinPmvAlto(); }
void cbFinPmvBajo() { if (g_monitoreo) g_monitoreo->marcarFinPmvBajo(); }

Monitoreo monitoreo;

void cbTimeout();
void tareaPantalla();
void tareaSalidas();

StateMachine maquina(NUM_ESTADOS, NUM_TRANSICIONES);
AsyncTask tTimeout(1000, false, cbTimeout);
AsyncTask tPantalla(200, true, tareaPantalla);
AsyncTask tSalidas(20, true, tareaSalidas);

Estado estadoActual() { return (Estado)maquina.GetState(); }

byte horaActual() {
  return (HORA_INICIAL + (millis() / 1000UL) / SEG_POR_HORA) % 24;
}

byte minutoActual() {
  return ((millis() / 1000UL) % SEG_POR_HORA) * 60UL / SEG_POR_HORA;
}

void decir(const char* m)    { mensaje = m; tMensaje = millis(); }
bool hayMensaje()            { return mensaje[0] && millis() - tMensaje < T_MENSAJE_MS; }
void pitido(unsigned int ms) { pitidoDesde = millis(); pitidoMs = ms; }
void pitidoError()           { pitido(T_PITIDO_ERROR_MS); }
void limpiarBuf()            { nBuf = 0; buf[0] = '\0'; }

void restarPersona() {
  if (personas > 0) personas--;
  if (personas == 0) memset(adentro, 0, sizeof(adentro));
}
void claveOculta(char* m)    { memset(m, '*', nBuf); m[nBuf] = '\0'; }

bool parpadeo(unsigned int tOn, unsigned int tOff) {
  return (millis() % (tOn + tOff)) < tOn;
}

bool alarmaPorTemp() { return causa == CAUSA_TEMP; }

bool tocaCambioClave(int u) { return usuarios[u].usos + 1 >= USOS_CAMBIO_CLAVE; }

bool claveRepetida(const Usuario &u, const char* c) {
  if (strcmp(u.clave, c) == 0) return true;
  for (byte h = 0; h < N_HIST; h++)
    if (u.hist[h][0] && strcmp(u.hist[h], c) == 0) return true;
  return false;
}

void hex2(byte b) { if (b < 0x10) Serial.print('0'); Serial.print(b, HEX); }

void imprimirUID(const byte *u) {
  Serial.print(F("TARJETA UID = "));
  for (byte i = 0; i < 4; i++) { hex2(u[i]); if (i < 3) Serial.print(' '); }
  Serial.print(F("   ->   {"));
  for (byte i = 0; i < 4; i++) { Serial.print(F("0x")); hex2(u[i]); if (i < 3) Serial.print(F(", ")); }
  Serial.println('}');
}

int dirEE(byte i)      { return EE_DIR_USUARIOS + i * EE_TAM_REGISTRO; }
int dirIngreso(byte i) { return dirEE(i) + sizeof(Usuario); }

void guardarUsuarioEE(byte i) {
  EEPROM.put(dirEE(i), usuarios[i]);
}

void escribirUsuarioNuevoEE(byte i) {
  EEPROM.put(dirIngreso(i), IngresoEE());
  guardarUsuarioEE(i);
}

void sembrarUsuariosIniciales() {
  for (byte i = 0; i < N_INICIALES; i++) {
    usuarios[i] = USUARIOS_INICIALES[i];
    escribirUsuarioNuevoEE(i);
  }
  nUsuarios = N_INICIALES;
  EEPROM.update(EE_DIR_N, nUsuarios);
  EEPROM.update(EE_DIR_MAGIC, EE_MAGIC);
  Serial.println(F("EEPROM vacia: cargados 3 usuarios iniciales (clave 1111)"));
}

void cargarUsuariosEEPROM() {
  nUsuarios = (EEPROM.read(EE_DIR_MAGIC) == EE_MAGIC) ? EEPROM.read(EE_DIR_N) : 0;
  if (nUsuarios == 0 || nUsuarios > MAX_USUARIOS) { sembrarUsuariosIniciales(); return; }
  for (byte i = 0; i < nUsuarios; i++) {
    Usuario &u = usuarios[i];
    EEPROM.get(dirEE(i), u);
    u.clave[LARGO_MAX] = '\0';
    for (byte h = 0; h < N_HIST; h++) u.hist[h][LARGO_MAX] = '\0';
    if (u.perfil > OPERARIO) u.perfil = EMPLEADO;
  }
  Serial.print(F("Usuarios en EEPROM: ")); Serial.println(nUsuarios);
}

int buscarTarjeta(const byte *uid) {
  for (byte i = 0; i < nUsuarios; i++)
    if (memcmp(usuarios[i].uid, uid, 4) == 0) return i;
  return -1;
}

byte contarAdmins() {
  byte n = 0;
  for (byte i = 0; i < nUsuarios; i++) if (usuarios[i].perfil == ADMINISTRADOR) n++;
  return n;
}

void registrarIngreso(int u, bool fuera) {
  IngresoEE e;
  e.valido = 1;
  e.hora = horaActual();
  e.minuto = minutoActual();
  e.fuera = fuera ? 1 : 0;
  EEPROM.put(dirIngreso(u), e);
  Serial.print(F("INGRESO GUARDADO,perfil=")); Serial.print(NOMBRE_PERFIL[usuarios[u].perfil]);
  Serial.print(F(",hora=")); Serial.print(e.hora); Serial.print(':');
  if (e.minuto < 10) Serial.print('0');
  Serial.print(e.minuto);
  Serial.println(fuera ? F(",FUERA DE HORARIO") : F(",en horario"));
}

void imprimirUltimoIngreso(int u) {
  IngresoEE e;
  EEPROM.get(dirIngreso(u), e);
  Serial.print(F("Ultimo ingreso ")); Serial.print(NOMBRE_PERFIL[usuarios[u].perfil]); Serial.print(F(": "));
  if (e.valido != 1) { Serial.println(F("ninguno")); return; }
  Serial.print(e.hora); Serial.print(':');
  if (e.minuto < 10) Serial.print('0');
  Serial.print(e.minuto);
  Serial.println(e.fuera ? F(" (fuera de horario)") : F(" (en horario)"));
}

bool leerTarjeta(byte *uid) {
  static unsigned long tPoll = 0;
  if (millis() - tPoll < T_POLL_RFID_MS) return false;
  tPoll = millis();
  if (!rfid.PICC_IsNewCardPresent()) return false;
  if (!rfid.PICC_ReadCardSerial())   return false;
  for (byte i = 0; i < 4; i++) uid[i] = (i < rfid.uid.size) ? rfid.uid.uidByte[i] : 0;
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  imprimirUID(uid);
  return true;
}

void revisarTarjeta() {
  if (usuarioTarjeta >= 0) {
    if (millis() - tTarjeta > T_TARJETA_MS) {
      usuarioTarjeta = -1;
      limpiarBuf();
      decir("Tarjeta vencida");
    }
    return;
  }
  byte uid[4];
  if (!leerTarjeta(uid)) return;
  int u = buscarTarjeta(uid);
  if (u < 0) {
    decir("Tarjeta invalida");
    pitidoError();
    Serial.println(F("Tarjeta NO registrada"));
    return;
  }
  if (adentro[u]) {
    adentro[u] = false;
    if (personas > 0) personas--;
    static char adios[17];
    snprintf(adios, sizeof(adios), "Saliendo %s", NOMBRE_PERFIL[usuarios[u].perfil]);
    decir(adios);
    pitido(150);
    Serial.print(F("SALIDA,perfil=")); Serial.println(NOMBRE_PERFIL[usuarios[u].perfil]);
    return;
  }
  imprimirUltimoIngreso(u);
  usuarioTarjeta = u;
  tTarjeta = millis();
  decir("Tarjeta OK");
}

const char* textoCausa() {
  switch (causa) {
    case CAUSA_INTENTOS:  return "3 intentos";
    case CAUSA_INTRUSION: return "INTRUSION";
    case CAUSA_PUERTA:    return "Puerta abierta";
    case CAUSA_TEMP:      return "TEMP ALTA";
    case CAUSA_HORARIO:   return "Fuera de horario";
    default:              return "";
  }
}

float menuTemp = 0, menuHum = 0, menuPMV = 0;
int   menuLuz = 0;
int   menuHora = 0;
char  menuEstado[6] = "IDLE";
byte  menuUsuario = 0;
char  menuPerfil[8] = "1 EMP";
char  menuUltimo[12] = "Sin ingreso";

LiquidLine m_port1(0, 0, "MENU DEL SISTEMA");
LiquidLine m_port2(0, 1, "A>sig B<ant #sal");
LiquidScreen m_portada(m_port1, m_port2);

LiquidLine m_temp(0, 0, "Temp: ", menuTemp, " C");
LiquidLine m_hum(0, 1, "Humedad: ", menuHum, " %");
LiquidScreen m_ambiente(m_temp, m_hum);

LiquidLine m_pmv(0, 0, "PMV: ", menuPMV);
LiquidLine m_luz(0, 1, "Luz: ", menuLuz, " %");
LiquidScreen m_confort(m_pmv, m_luz);

LiquidLine m_pers(0, 0, "Personas: ", personas);
LiquidScreen m_personas(m_pers);

LiquidLine m_est(0, 0, "Estado: ", menuEstado);
LiquidLine m_hora(0, 1, "Hora:", menuHora, "h Int:", intentos);
LiquidScreen m_estado(m_est, m_hora);

LiquidLine m_usr(0, 0, "Usuario: ", menuPerfil);
LiquidLine m_ult(0, 1, "Ult: ", menuUltimo);
LiquidScreen m_ingreso(m_usr, m_ult);

LiquidMenu menu(lcd);

void actualizarTextoIngreso() {
  IngresoEE e;
  EEPROM.get(dirIngreso(menuUsuario), e);
  snprintf(menuPerfil, sizeof(menuPerfil), "%d %s", menuUsuario + 1, NOMBRE_PERFIL[usuarios[menuUsuario].perfil]);
  if (e.valido != 1) snprintf(menuUltimo, sizeof(menuUltimo), "Sin ingreso");
  else snprintf(menuUltimo, sizeof(menuUltimo), "%02d:%02d %s", e.hora, e.minuto, e.fuera ? "FUERA" : "OK");
}


void configurarMenu() {
  m_temp.set_decimalPlaces(1);
  m_hum.set_decimalPlaces(0);
  m_pmv.set_decimalPlaces(2);


  menu.add_screen(m_portada);
  menu.add_screen(m_ambiente);
  menu.add_screen(m_confort);
  menu.add_screen(m_personas);
  menu.add_screen(m_estado);
  menu.add_screen(m_ingreso);
}

void refrescarDatosMenu() {
  menuTemp = monitoreo.getTemperatura();
  menuHum  = monitoreo.getHumedad();
  menuPMV  = monitoreo.getPMV();
  menuLuz  = monitoreo.getLuz();
  menuHora = horaActual();
  strcpy(menuEstado, NOMBRE_ESTADO[estadoActual()]);
  static byte giro = 0;
  if (++giro >= 2) { giro = 0; menuUsuario = (menuUsuario + 1) % nUsuarios; }
  actualizarTextoIngreso();
}

void abrirMenu() {
  enMenu = true;
  tMenuAct = millis();
  refrescarDatosMenu();
  menu.change_screen(1);
  menu.update();
}

void cerrarMenu() {
  enMenu = false;
  lcd.clear();
}

void teclaMenu(char t) {
  tMenuAct = millis();
  switch (t) {
    case 'A': menu.next_screen();     break;
    case 'B': menu.previous_screen(); break;
    case '#': cerrarMenu();           break;
  }
}

void actualizarMenu() {
  if (millis() - tMenuAct > T_MENU_INACTIVO_MS) { cerrarMenu(); return; }
  static unsigned long tRef = 0;
  if (millis() - tRef < T_MENU_REFRESCO_MS) return;
  tRef = millis();
  refrescarDatosMenu();
  menu.update();
}

void cbTimeout() { evTimeout = true; }

void iniciarTimeout(unsigned long ms) {
  tTimeout.Stop();
  tTimeout.SetIntervalMillis(ms);
  evTimeout = false;
  plazoMs = ms;
  tPlazo = millis();
  tTimeout.Start();
}

void detenerTimeout() { tTimeout.Stop(); evTimeout = false; plazoMs = 0; }

bool capturarDigitos(char t, byte largoMax, byte largoMin) {
  if (t >= '0' && t <= '9' && nBuf < largoMax) {
    buf[nBuf++] = t; buf[nBuf] = '\0';
  } else if (t == '*') {
    limpiarBuf();
  } else if (t == '#') {
    if (nBuf >= largoMin) return true;
    if (largoMin > 1) decir("Minimo 4 digitos");
  }
  return false;
}

bool capturarClave(char t)  { return capturarDigitos(t, LARGO_MAX, LARGO_MIN); }
bool capturarNumero(char t) { return capturarDigitos(t, 2, 1); }

void calibrarHall() {
  long suma = 0;
  for (int i = 0; i < 50; i++) { suma += analogRead(PIN_PUERTA); delay(5); }
  hallReposo = suma / 50.0;
  Serial.print(F("Hall reposo = ")); Serial.println(hallReposo);
}

bool puertaSinCampo() {
  int val = analogRead(PIN_PUERTA);
  hallCampo = val - (int)hallReposo;
  bool abierta = abs(hallCampo) > HALL_UMBRAL;
  if (!abierta) hallReposo += HALL_ADAPTA * (val - hallReposo);
  return abierta;
}

void actualizarPuerta() {
  static unsigned long tMuestra = 0;
  if (millis() - tMuestra < 5) return;
  tMuestra = millis();
  static bool cruda = false;
  static unsigned long t = 0;
  bool v = puertaSinCampo();
  if (v != cruda) { cruda = v; t = millis(); }
  if (millis() - t > 50) puertaAbierta = v;
}

void tareaSalidas() {
  bool rojo = false, azul = false, verde = false, bz = false;
  switch (estadoActual()) {
    case VALIDACION: rojo = (plazoMs > 0) && parpadeo(200, 200); break;
    case ACCESO:     verde = true; break;
    case PMV_ALTO:   rojo = parpadeo(100, 500); break;
    case PMV_BAJO:   azul = parpadeo(100, 400); break;
    case ALARMA:     rojo = bz = parpadeo(100, 100); break;
    case BLOQUEO:    rojo = parpadeo(500, 500); break;
    case ADMIN:      azul = true; break;
    default: break;
  }
  if (millis() - pitidoDesde < pitidoMs) bz = true;
  digitalWrite(PIN_LED_ROJO,  rojo  ? LED_ON : LED_OFF);
  digitalWrite(PIN_LED_AZUL,  azul  ? LED_ON : LED_OFF);
  digitalWrite(PIN_LED_VERDE, verde ? LED_ON : LED_OFF);
  digitalWrite(PIN_BUZZER, bz ? BUZZER_ON : BUZZER_OFF);
}

void linea(byte fila, const char* txt) {
  char b[17];
  snprintf(b, sizeof(b), "%-16s", txt);
  lcd.setCursor(0, fila);
  lcd.print(b);
}

void textoTemperatura(char* out) {
  char tt[7], hh[5];
  dtostrf(monitoreo.getTemperatura(), 4, 1, tt);
  dtostrf(monitoreo.getHumedad(), 2, 0, hh);
  snprintf(out, 17, "Tem:%sC H:%s%%", tt, hh);
}

void pmvConSigno(char* out) {
  char pp[8];
  float p = monitoreo.getPMV();
  dtostrf(fabs(p), 3, 1, pp);
  snprintf(out, 9, "%c%s", p < 0 ? '-' : '+', pp);
}

void textoPMV(char* out, const char* extra) {
  char pp[9];
  pmvConSigno(pp);
  snprintf(out, 17, "PMV:%s %s", pp, extra);
}

void pantallaAmbiente(Estado e) {
  char l0[17], l1[17], temp[17];
  bool hay = monitoreo.hayLectura() && !monitoreo.sensorCaido();
  bool msg = hayMensaje();
  if (hay) textoTemperatura(temp);
  else     strcpy(temp, monitoreo.sensorCaido() ? "ERROR SENSOR" : "Midiendo...");

  if (e == ACCESO) {
    if (huboApertura) {
      snprintf(l0, sizeof(l0), "ABIERTA Hall%+d", hallCampo);
    } else {
      long r = (long)plazoMs - (long)(millis() - tPlazo);
      if (r > 0) snprintf(l0, sizeof(l0), "Abra%2lds Hall%+d", r / 1000 + 1, hallCampo);
      else       snprintf(l0, sizeof(l0), "Abra    Hall%+d", hallCampo);
    }
    byte fase = (millis() / 2000) % (huboApertura ? 2 : 3);
    if (msg) snprintf(l1, sizeof(l1), "%s", mensaje);
    else if (!huboApertura && fase == 0) strcpy(l1, "Abra la puerta");
    else if (hay && fase == (huboApertura ? 1 : 2)) {
      const char* estado = monitoreo.pmvAlto() ? "Calor" : (monitoreo.pmvBajo() ? "Frio" : "Normal");
      textoPMV(l1, estado);
    }
    else strcpy(l1, temp);
  } else {
    if (hay) {
      char tt[5];
      dtostrf(monitoreo.getTemperatura(), 2, 0, tt);
      snprintf(l0, sizeof(l0), "Tem:%sC Hall%+d", tt, hallCampo);
    } else {
      snprintf(l0, sizeof(l0), "%s", temp);
    }
    if (msg) snprintf(l1, sizeof(l1), "%s", mensaje);
    else if (!hay) strcpy(l1, "PMV: --");
    else if (e == PMV_ALTO) textoPMV(l1, "Vent ON");
    else if (e == PMV_BAJO) textoPMV(l1, "Frio");
    else {
      char hh[5], pp[9];
      dtostrf(monitoreo.getHumedad(), 2, 0, hh);
      pmvConSigno(pp);
      snprintf(l1, sizeof(l1), "H:%s%% PMV:%s", hh, pp);
    }
  }
  linea(0, l0);
  linea(1, l1);
}

void pantallaAdmin() {
  char l0[17], l1[17], m[LARGO_MAX + 1];
  claveOculta(m);
  l0[0] = '\0';
  l1[0] = '\0';
  switch (apPaso) {
    case AP_INICIO:
      strcpy(l0, "ADM: 1.Ingresar");
      strcpy(l1, "2.Menu  *.Salir");
      break;
    case AP_MENU:
      strcpy(l0, "1.Agreg 2.Modif");
      strcpy(l1, "*.Atras");
      break;
    case AP_ADD_PERFIL:
    case AP_MOD_PERFIL:
      strcpy(l0, apPaso == AP_ADD_PERFIL ? "Perfil del nuevo" : "Nuevo perfil:");
      strcpy(l1, "1EMP 2ADM 3OPE");
      break;
    case AP_ADD_INI:
    case AP_MOD_INI:
      strcpy(l0, "Hora de inicio:");
      snprintf(l1, sizeof(l1), "0-23: %s", buf);
      break;
    case AP_ADD_FIN:
    case AP_MOD_FIN:
      strcpy(l0, "Hora de fin:");
      snprintf(l1, sizeof(l1), "1-24: %s", buf);
      break;
    case AP_ADD_TARJETA:
      strcpy(l0, "Pase tarjeta");
      strcpy(l1, "Nueva *:cancelar");
      break;
    case AP_ADD_CLAVE:
    case AP_MOD_CLAVE:
      strcpy(l0, "Clave nueva:");
      snprintf(l1, sizeof(l1), "%s", m);
      break;
    case AP_ADD_CONF:
    case AP_MOD_CONF:
      strcpy(l0, "Confirme clave:");
      snprintf(l1, sizeof(l1), "%s", m);
      break;
    case AP_MOD_ELEGIR: {
      const Usuario &u = usuarios[apSel];
      strcpy(l0, "Elegir C/D  #ok");
      snprintf(l1, sizeof(l1), "%d %s %02d-%02d %02X%02X", apSel + 1, NOMBRE_PERFIL[u.perfil],
               u.horaIni, u.horaFin, u.uid[0], u.uid[1]);
      break;
    }
    case AP_MOD_OPCION:
      strcpy(l0, "1.Horario 2.Perf");
      strcpy(l1, "3.Clave  *.Atras");
      break;
    default: break;
  }
  if (hayMensaje()) snprintf(l1, sizeof(l1), "%s", mensaje);
  linea(0, l0);
  linea(1, l1);
}

void tareaPantalla() {
  if (enMenu) return;
  char l0[17], l1[17], c[6];
  Estado e = estadoActual();
  if (e == ADMIN) { pantallaAdmin(); return; }
  if (e == ACCESO || e == MONITOR || e == PMV_ALTO || e == PMV_BAJO) { pantallaAmbiente(e); return; }

  bool conCuenta = (e == ACCESO || e == CAMBIO_CLAVE || e == BLOQUEO || (e == ALARMA && !alarmaPorTemp()));
  strcpy(c, "   ");
  if (conCuenta && plazoMs > 0) {
    long r = (long)plazoMs - (long)(millis() - tPlazo);
    if (r > 0) snprintf(c, sizeof(c), "%2lds", r / 1000 + 1);
  }
  snprintf(l0, sizeof(l0), "%s %s %02dh P%d", NOMBRE_ESTADO[e], c, horaActual(), personas);

  if (hayMensaje()) {
    snprintf(l1, sizeof(l1), "%s", mensaje);
  } else if (nBuf > 0) {
    char m[LARGO_MAX + 1];
    claveOculta(m);
    const char* pre = (e == CAMBIO_CLAVE) ? (pasoCambio ? "Conf.: " : "Nueva: ") : "Clave: ";
    snprintf(l1, sizeof(l1), "%s%s", pre, m);
  } else if (e == INICIO) {
    snprintf(l1, sizeof(l1), "%s", usuarioTarjeta < 0 ? "Pase su tarjeta" : "Digite su clave");
  } else if (e == VALIDACION) {
    snprintf(l1, sizeof(l1), "Intento %d de %d", intentos, MAX_INTENTOS);
  } else if (e == CAMBIO_CLAVE) {
    snprintf(l1, sizeof(l1), "%s", pasoCambio ? "Confirme clave" : "Nueva clave:");
  } else if (e == ALARMA) {
    snprintf(l1, sizeof(l1), "%s", alarmaPorTemp() ? "Temp alta  #:fin" : textoCausa());
  } else if (e == BLOQUEO) {
    snprintf(l1, sizeof(l1), "Teclado OFF");
  } else {
    snprintf(l1, sizeof(l1), " ");
  }
  linea(0, l0);
  linea(1, l1);
}

void entrarInicio() {
  detenerTimeout();
  limpiarBuf();
  usuarioActual = -1;
  if (intentos == 0) usuarioTarjeta = -1;
  monitoreo.reiniciar(false);
}

void entrarValidacion() {
  detenerTimeout();
  int u = -1;
  if (usuarioTarjeta >= 0 && strcmp(usuarios[usuarioTarjeta].clave, buf) == 0)
    u = usuarioTarjeta;
  limpiarBuf();
  usuarioActual = u;

  if (u >= 0) {
    byte h = horaActual();
    if (h >= usuarios[u].horaIni && h < usuarios[u].horaFin) {
      registrarIngreso(u, false);
      if (usuarios[u].perfil == ADMINISTRADOR) pendiente = IN_ADMIN;
      else pendiente = tocaCambioClave(u) ? IN_USOS_MAX : IN_CLAVE_OK;
      return;
    }
    registrarIngreso(u, true);
    causa = CAUSA_HORARIO;
    pendiente = IN_FUERA_HORARIO;
    return;
  }

  intentos++;
  decir("Clave incorrecta");
  pitidoError();
  if (intentos >= MAX_INTENTOS) {
    causa = CAUSA_INTENTOS;
    pendiente = IN_INTENTOS_MAX;
  } else {
    iniciarTimeout(T_ERROR_MS);
  }
}

void entrarAdmin() {
  detenerTimeout();
  intentos = 0;
  limpiarBuf();
  memset(claveNueva, 0, sizeof(claveNueva));
  apPaso = AP_INICIO;
  pitido(150);
  iniciarTimeout(T_ADMIN_MS);
  Serial.println(F("ADMIN: menu abierto"));
}
void salirAdmin() {
  limpiarBuf();
  memset(claveNueva, 0, sizeof(claveNueva));
}

void adminAtras() {
  limpiarBuf();
  memset(claveNueva, 0, sizeof(claveNueva));
  switch (apPaso) {
    case AP_INICIO:     entrada = IN_ADMIN_SALIR; decir("Saliendo"); break;
    case AP_MENU:       apPaso = AP_INICIO;       break;
    case AP_MOD_OPCION: apPaso = AP_MOD_ELEGIR;   break;
    case AP_MOD_INI:
    case AP_MOD_FIN:
    case AP_MOD_PERFIL:
    case AP_MOD_CLAVE:
    case AP_MOD_CONF:   apPaso = AP_MOD_OPCION;   break;
    default:            apPaso = AP_MENU;         break;
  }
}

void adminCrearUsuario() {
  byte i = nUsuarios;
  Usuario &u = usuarios[i];
  u = Usuario();
  strcpy(u.clave, claveNueva);
  u.perfil  = apPerfil;
  u.horaIni = apIni;
  u.horaFin = apFin;
  memcpy(u.uid, apUid, 4);
  escribirUsuarioNuevoEE(i);
  EEPROM.update(EE_DIR_N, i + 1);
  nUsuarios = i + 1;
  memset(claveNueva, 0, sizeof(claveNueva));
  limpiarBuf();
  decir("Usuario creado");
  pitido(150);
  apPaso = AP_MENU;
  Serial.print(F("ADMIN: usuario creado, perfil=")); Serial.print(NOMBRE_PERFIL[u.perfil]);
  Serial.print(F(", horario ")); Serial.print(u.horaIni); Serial.print('-'); Serial.println(u.horaFin);
}

void adminAplicarClave() {
  Usuario &u = usuarios[apSel];
  strcpy(u.clave, claveNueva);
  for (byte h = 0; h < N_HIST; h++) u.hist[h][0] = '\0';
  u.usos = 0;
  guardarUsuarioEE(apSel);
  memset(claveNueva, 0, sizeof(claveNueva));
  limpiarBuf();
  decir("Clave guardada");
  pitido(150);
  apPaso = AP_MOD_OPCION;
  Serial.print(F("ADMIN: clave cambiada, usuario ")); Serial.println(apSel + 1);
}

void adminTecla(char t) {
  if (t == '*' && nBuf == 0) { adminAtras(); return; }
  int  v;
  byte p;
  switch (apPaso) {

    case AP_INICIO:
      if (t == '1')      entrada = tocaCambioClave(usuarioActual) ? IN_USOS_MAX : IN_ADMIN_ABRIR;
      else if (t == '2') apPaso = AP_MENU;
      break;

    case AP_MENU:
      if (t == '1') {
        if (nUsuarios >= MAX_USUARIOS) { decir("Memoria llena"); pitidoError(); }
        else { limpiarBuf(); apPaso = AP_ADD_PERFIL; }
      } else if (t == '2') {
        apSel = 0;
        apPaso = AP_MOD_ELEGIR;
      }
      break;

    case AP_ADD_PERFIL:
    case AP_MOD_PERFIL:
      if (t >= '1' && t <= '3') {
        p = t - '1';
        if (apPaso == AP_ADD_PERFIL) {
          apPerfil = p;
          limpiarBuf();
          apPaso = AP_ADD_INI;
        } else {
          Usuario &u = usuarios[apSel];
          if (u.perfil == ADMINISTRADOR && p != ADMINISTRADOR && contarAdmins() <= 1) {
            decir("Unico admin"); pitidoError();
          } else {
            u.perfil = p;
            guardarUsuarioEE(apSel);
            decir("Perfil guardado"); pitido(150);
            apPaso = AP_MOD_OPCION;
          }
        }
      }
      break;

    case AP_ADD_INI:
    case AP_MOD_INI:
      if (capturarNumero(t)) {
        v = atoi(buf);
        limpiarBuf();
        if (v > 23) { decir("Hora invalida"); pitidoError(); }
        else { apIni = v; apPaso = (apPaso == AP_ADD_INI) ? AP_ADD_FIN : AP_MOD_FIN; }
      }
      break;

    case AP_ADD_FIN:
    case AP_MOD_FIN:
      if (capturarNumero(t)) {
        v = atoi(buf);
        limpiarBuf();
        if (v < 1 || v > 24 || v <= apIni) { decir("Fin invalido"); pitidoError(); }
        else {
          apFin = v;
          if (apPaso == AP_ADD_FIN) {
            apPaso = AP_ADD_TARJETA;
          } else {
            usuarios[apSel].horaIni = apIni;
            usuarios[apSel].horaFin = apFin;
            guardarUsuarioEE(apSel);
            decir("Horario guardado"); pitido(150);
            apPaso = AP_MOD_OPCION;
          }
        }
      }
      break;

    case AP_ADD_TARJETA:
      break;

    case AP_ADD_CLAVE:
    case AP_MOD_CLAVE:
      if (capturarClave(t)) {
        strcpy(claveNueva, buf);
        limpiarBuf();
        apPaso = (apPaso == AP_ADD_CLAVE) ? AP_ADD_CONF : AP_MOD_CONF;
      }
      break;

    case AP_ADD_CONF:
    case AP_MOD_CONF:
      if (capturarClave(t)) {
        if (strcmp(buf, claveNueva) != 0) {
          decir("No coincide"); pitidoError();
          limpiarBuf();
          memset(claveNueva, 0, sizeof(claveNueva));
          apPaso = (apPaso == AP_ADD_CONF) ? AP_ADD_CLAVE : AP_MOD_CLAVE;
        } else {
          limpiarBuf();
          if (apPaso == AP_ADD_CONF) adminCrearUsuario(); else adminAplicarClave();
        }
      }
      break;

    case AP_MOD_ELEGIR:
      if (t == 'C')      apSel = (apSel + 1) % nUsuarios;
      else if (t == 'D') apSel = (apSel + nUsuarios - 1) % nUsuarios;
      else if (t == '#') apPaso = AP_MOD_OPCION;
      break;

    case AP_MOD_OPCION:
      limpiarBuf();
      if (t == '1')      apPaso = AP_MOD_INI;
      else if (t == '2') apPaso = AP_MOD_PERFIL;
      else if (t == '3') apPaso = AP_MOD_CLAVE;
      break;
  }
}

void adminPoll() {
  if (apPaso != AP_ADD_TARJETA) return;
  byte uid[4];
  if (!leerTarjeta(uid)) return;
  iniciarTimeout(T_ADMIN_MS);
  int d = buscarTarjeta(uid);
  if (d >= 0) {
    static char m[17];
    snprintf(m, sizeof(m), "Ya existe: %s", NOMBRE_PERFIL[usuarios[d].perfil]);
    decir(m);
    pitidoError();
    return;
  }
  memcpy(apUid, uid, 4);
  limpiarBuf();
  decir("Tarjeta nueva OK");
  pitido(150);
  apPaso = AP_ADD_CLAVE;
}

void entrarAcceso() {
  detenerTimeout();
  intentos = 0;
  usuarios[usuarioActual].usos++;
  guardarUsuarioEE(usuarioActual);
  huboApertura = false;
  monitoreo.iniciarLecturas();
  pitido(150);
  static char saludo[17];
  snprintf(saludo, sizeof(saludo), "Hola %s", NOMBRE_PERFIL[usuarios[usuarioActual].perfil]);
  decir(saludo);
  iniciarTimeout(T_APERTURA_MS);
  Serial.print(F("ACCESO,perfil="));
  Serial.print(NOMBRE_PERFIL[usuarios[usuarioActual].perfil]);
  Serial.print(F(",hora="));
  Serial.println(horaActual());
}
void salirAcceso() { monitoreo.detenerLecturas(); }

void entrarCambioClave() {
  detenerTimeout();
  limpiarBuf();
  pasoCambio = 0;
  decir("Cambie su clave");
  iniciarTimeout(T_CAMBIO_MS);
}
void salirCambioClave() {
  limpiarBuf();
  memset(claveNueva, 0, sizeof(claveNueva));
}

void procesarClaveNueva() {
  Usuario &u = usuarios[usuarioActual];
  if (pasoCambio == 0) {
    if (claveRepetida(u, buf))   { decir("Clave ya usada"); limpiarBuf(); pitidoError(); return; }
    strcpy(claveNueva, buf);
    limpiarBuf();
    pasoCambio = 1;
  } else {
    if (strcmp(buf, claveNueva) != 0) {
      decir("No coincide"); pasoCambio = 0; limpiarBuf(); pitidoError(); return;
    }
    for (byte h = N_HIST - 1; h > 0; h--) strcpy(u.hist[h], u.hist[h - 1]);
    strcpy(u.hist[0], u.clave);
    strcpy(u.clave, claveNueva);
    u.usos = 0;
    guardarUsuarioEE(usuarioActual);
    limpiarBuf();
    decir("Clave cambiada");
    pitido(150);
    entrada = IN_CLAVE_NUEVA_OK;
  }
}

void entrarMonitor()  { detenerTimeout(); monitoreo.entrarMonitor(); }
void salirMonitor()   { monitoreo.salirMonitor(); }
void entrarPmvAlto()  { monitoreo.entrarPmvAlto(); }
void salirPmvAlto()   { monitoreo.salirPmvAlto(); }
void entrarPmvBajo()  { monitoreo.entrarPmvBajo(); }
void salirPmvBajo()   { monitoreo.salirPmvBajo(); }

void entrarAlarma() {
  detenerTimeout();
  monitoreo.reiniciar();
  if (!alarmaPorTemp()) iniciarTimeout(T_ALARMA_MS);
  Serial.print(F("ALARMA,"));
  Serial.println(textoCausa());
}

void entrarBloqueo() {
  detenerTimeout();
  iniciarTimeout(T_BLOQUEO_MS);
}
void salirBloqueo() {
  intentos = 0;
  causa = CAUSA_NINGUNA;
}

void generarEntrada() {
  entrada = IN_NINGUNA;
  char t;

  switch (estadoActual()) {

    case INICIO:
      if (puertaAbierta && usuarioTarjeta < 0 && nBuf == 0 && millis() - servoMovidoEn > T_HALL_IGNORAR) {
        causa = CAUSA_INTRUSION; entrada = IN_INTRUSION; break;
      }
      if (millis() - tAmbiente >= T_AMBIENTE_MS) {
        tAmbiente = millis();
        monitoreo.leerAmbiente();
      }
      revisarTarjeta();

      if (enMenu && usuarioTarjeta >= 0) cerrarMenu();
      if (enMenu) {
        t = teclado.getKey();
        if (t) teclaMenu(t);
        if (enMenu) actualizarMenu();
        break;
      }

      t = teclado.getKey();
      if (t == 'A') {
        restarPersona();
        decir("Salio 1 persona");
      } else if (t == 'B' && usuarioTarjeta < 0 && nBuf == 0) {
        abrirMenu();
      } else if (t && usuarioTarjeta < 0) {
        decir("Pase su tarjeta");
      } else if (t) {
        tTarjeta = millis();
        if (capturarClave(t)) entrada = IN_CLAVE_LISTA;
      }
      break;

    case VALIDACION:
      if (pendiente != IN_NINGUNA) { entrada = pendiente; pendiente = IN_NINGUNA; }
      else if (evTimeout) entrada = IN_TIMEOUT;
      break;

    case ACCESO:
      monitoreo.actualizarLecturas();
      if (millis() - servoMovidoEn > T_SERVO_ACTIVO && puertaAbierta) {
        if (!huboApertura) {
          huboApertura = true;
          puertaDesde = millis();
          if (!adentro[usuarioActual]) { adentro[usuarioActual] = true; personas++; }
          decir("Puerta abierta");
          Serial.println(F("PUERTA ABIERTA"));
        }
        if (millis() - puertaDesde > T_PUERTA_MAX_MS) {
          causa = CAUSA_PUERTA;
          entrada = IN_PUERTA_ABIERTA;
        }
      } else if (millis() - servoMovidoEn > T_SERVO_ACTIVO && huboApertura) {
        decir("Puerta cerrada");
        Serial.println(F("PUERTA CERRADA"));
        entrada = IN_TIMEOUT;
      } else if (evTimeout && !huboApertura) {
        decir("Puerta sin abrir");
        entrada = IN_TIMEOUT;
      }
      break;

    case CAMBIO_CLAVE:
      if (evTimeout) { decir("Tiempo agotado"); entrada = IN_TIMEOUT; break; }
      t = teclado.getKey();
      if (t && capturarClave(t)) procesarClaveNueva();
      break;

    case MONITOR:  monitoreo.actualizarMonitor(); break;
    case PMV_ALTO: monitoreo.actualizarPmvAlto(); break;
    case PMV_BAJO: monitoreo.actualizarPmvBajo(); break;

    case ALARMA:
      if (alarmaPorTemp()) {
        if (teclado.getKey() == '#') entrada = IN_TECLA_HASH;
      } else if (evTimeout) {
        entrada = IN_TIMEOUT;
      }
      break;

    case ADMIN:
      if (evTimeout) { entrada = IN_TIMEOUT; break; }
      t = teclado.getKey();
      if (t) { iniciarTimeout(T_ADMIN_MS); adminTecla(t); }
      else   adminPoll();
      break;

    case BLOQUEO:
      if (evTimeout) entrada = IN_TIMEOUT;
      break;
  }
}

void configurarMaquina() {
  maquina.AddTransition(INICIO, VALIDACION, []() { return entrada == IN_CLAVE_LISTA; });
  maquina.AddTransition(INICIO, ALARMA,     []() { return entrada == IN_INTRUSION; });

  maquina.AddTransition(VALIDACION, ACCESO, []() { return entrada == IN_CLAVE_OK; });
  maquina.AddTransition(VALIDACION, CAMBIO_CLAVE, []() { return entrada == IN_USOS_MAX; });
  maquina.AddTransition(VALIDACION, INICIO, []() { return entrada == IN_TIMEOUT; });
  maquina.AddTransition(VALIDACION, ALARMA, []() { return entrada == IN_INTENTOS_MAX || entrada == IN_FUERA_HORARIO; });
  maquina.AddTransition(VALIDACION, ADMIN,  []() { return entrada == IN_ADMIN; });

  maquina.AddTransition(ADMIN, ACCESO, []() { return entrada == IN_ADMIN_ABRIR; });
  maquina.AddTransition(ADMIN, CAMBIO_CLAVE, []() { return entrada == IN_USOS_MAX; });
  maquina.AddTransition(ADMIN, INICIO, []() { return entrada == IN_ADMIN_SALIR || entrada == IN_TIMEOUT; });

  maquina.AddTransition(ACCESO, MONITOR,      []() { return entrada == IN_TIMEOUT; });
  maquina.AddTransition(ACCESO, ALARMA,       []() { return entrada == IN_PUERTA_ABIERTA; });

  maquina.AddTransition(CAMBIO_CLAVE, ACCESO, []() { return entrada == IN_CLAVE_NUEVA_OK || entrada == IN_TIMEOUT; });

  maquina.AddTransition(MONITOR, ALARMA, []() {
    if (monitoreo.tiempoMonitorCumplido() && monitoreo.tempAlta()) { causa = CAUSA_TEMP; return true; }
    return false;
  });
  maquina.AddTransition(MONITOR, PMV_ALTO, []() {
    return monitoreo.tiempoMonitorCumplido() && monitoreo.pmvAlto() && !monitoreo.ventiladorEncendido();
  });
  maquina.AddTransition(MONITOR, PMV_BAJO, []() {
    return monitoreo.tiempoMonitorCumplido() && monitoreo.pmvBajo() && !monitoreo.frioAvisado();
  });
  maquina.AddTransition(MONITOR, INICIO, []() { return monitoreo.tiempoMonitorCumplido(); });

  maquina.AddTransition(PMV_ALTO, MONITOR, []() { return monitoreo.tiempoPmvAltoCumplido(); });
  maquina.AddTransition(PMV_BAJO, MONITOR, []() { return monitoreo.tiempoPmvBajoCumplido(); });

  maquina.AddTransition(ALARMA, BLOQUEO, []() { return entrada == IN_TIMEOUT; });
  maquina.AddTransition(ALARMA, INICIO,  []() { return entrada == IN_TECLA_HASH; });

  maquina.AddTransition(BLOQUEO, INICIO, []() { return entrada == IN_TIMEOUT; });

  maquina.SetOnEntering(INICIO,       entrarInicio);
  maquina.SetOnEntering(VALIDACION,   entrarValidacion);
  maquina.SetOnEntering(ACCESO,       entrarAcceso);
  maquina.SetOnEntering(CAMBIO_CLAVE, entrarCambioClave);
  maquina.SetOnEntering(MONITOR,      entrarMonitor);
  maquina.SetOnEntering(PMV_ALTO,     entrarPmvAlto);
  maquina.SetOnEntering(PMV_BAJO,     entrarPmvBajo);
  maquina.SetOnEntering(ALARMA,       entrarAlarma);
  maquina.SetOnEntering(BLOQUEO,      entrarBloqueo);
  maquina.SetOnEntering(ADMIN,        entrarAdmin);

  maquina.SetOnLeaving(ACCESO,       salirAcceso);
  maquina.SetOnLeaving(CAMBIO_CLAVE, salirCambioClave);
  maquina.SetOnLeaving(MONITOR,      salirMonitor);
  maquina.SetOnLeaving(PMV_ALTO,     salirPmvAlto);
  maquina.SetOnLeaving(PMV_BAJO,     salirPmvBajo);
  maquina.SetOnLeaving(BLOQUEO,      salirBloqueo);
  maquina.SetOnLeaving(ADMIN,        salirAdmin);

  maquina.SetState(INICIO, false, true);
}

void setup() {
  Serial.begin(9600);
  digitalWrite(PIN_BUZZER, BUZZER_OFF);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_ROJO, OUTPUT);
  pinMode(PIN_LED_AZUL, OUTPUT);
  pinMode(PIN_LED_VERDE, OUTPUT);
  digitalWrite(PIN_LED_ROJO, LED_OFF);
  digitalWrite(PIN_LED_AZUL, LED_OFF);
  digitalWrite(PIN_LED_VERDE, LED_OFF);
  pinMode(PIN_PUERTA, INPUT);

  cargarUsuariosEEPROM();
  SPI.begin();
  rfid.PCD_Init();
  byte verRfid = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  Serial.print(F("RC522 version=0x")); Serial.println(verRfid, HEX);
  if (verRfid == 0x00 || verRfid == 0xFF) Serial.println(F("AVISO: no hay comunicacion con el RC522 (revisar cableado y 3.3V)"));
  moverServo(SERVO_INICIO);
  monitoreo.begin();
  delay(800);
  calibrarHall();
  lcd.begin(16, 2);
  configurarMenu();

  tPantalla.Start();
  tSalidas.Start();

  configurarMaquina();
}

void loop() {
  if (enMenu && estadoActual() != INICIO) cerrarMenu();

  tTimeout.Update();
  tPantalla.Update();
  tSalidas.Update();

  soltarServoSiQuieto();
  actualizarPuerta();
  generarEntrada();
  maquina.Update();
}
