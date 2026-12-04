/**
 * @file ControlAcceso.ino
 * @brief Sistema de control de acceso con monitoreo ambiental.
 *
 * @details
 * Controla una puerta mediante tarjeta RFID (MFRC522) y clave numerica
 * digitada en un teclado matricial 4x4. El comportamiento se modela como una
 * maquina de estados (`StateMachineLib`) cuyas entradas se generan en
 * `generarEntrada()` y cuyas transiciones se declaran en `configurarMaquina()`.
 *
 * Estados: `INICIO`, `VALIDACION`, `ACCESO`, `CAMBIO_CLAVE`, `MONITOR`,
 * `PMV_ALTO`, `PMV_BAJO`, `ALARMA`, `BLOQUEO` y `ADMIN`.
 *
 * Funciones principales:
 *
 * * Tres perfiles de usuario: empleado, administrador y operario, cada uno con
 *   horario de acceso propio.
 * * Cambio obligatorio de clave cada `USOS_CAMBIO_CLAVE` ingresos, con
 *   historial de claves para evitar repeticiones.
 * * Deteccion de apertura de puerta con sensor Hall e intrusion.
 * * Monitoreo de temperatura, humedad y luz (DHT11 y LDR), calculo del PMV
 *   (voto medio previsto) y control de ventilador y servo.
 * * Alarma por temperatura alta, bloqueo tras intentos fallidos y menu de
 *   consulta en el LCD.
 * * Menu de administracion para agregar y modificar usuarios, guardados en la
 *   EEPROM.
 *
 * @par Hardware
 *	* Arduino Mega 2560.
 *	* LCD 16x2, teclado 4x4, lector RC522, servo, ventilador (rele), LED RGB,
 *	  buzzer, sensor Hall, DHT11 y LDR.
 */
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

/**
 * @name Seguridad y claves
 * @{
 */
#define MAX_INTENTOS        3  /**< Intentos de clave permitidos antes de la alarma. */
#define USOS_CAMBIO_CLAVE   4  /**< Ingresos tras los cuales se exige cambiar la clave. */
#define LARGO_MIN           4  /**< Longitud minima de la clave. */
#define LARGO_MAX           6  /**< Longitud maxima de la clave. */
#define N_HIST              3  /**< Claves anteriores recordadas por usuario. */
/**
 * @}
 */

/**
 * @name Tiempos y limites del sistema (ms)
 * @{
 */
#define T_ERROR_MS          2000UL  /**< Duracion del aviso por clave incorrecta. */
#define T_APERTURA_MS      10000UL  /**< Plazo para abrir la puerta tras validar. */
#define T_PUERTA_MAX_MS    10000UL  /**< Tiempo maximo con la puerta abierta antes de la alarma. */
#define T_HALL_IGNORAR      1500UL  /**< Tiempo que se ignora el Hall tras mover el servo. */
#define T_CAMBIO_MS        30000UL  /**< Plazo para completar el cambio de clave. */
#define T_ALARMA_MS        10000UL  /**< Duracion de la alarma (excepto por temperatura). */
#define T_BLOQUEO_MS       30000UL  /**< Duracion del bloqueo del teclado. */
#define T_MONITOR_MS        6000UL  /**< Duracion del estado `MONITOR`. */
#define T_PMV_ALTO_MS       5000UL  /**< Duracion del estado `PMV_ALTO`. */
#define T_PMV_BAJO_MS       5000UL  /**< Duracion del estado `PMV_BAJO`. */
#define T_LECTURA_MS        1000UL  /**< Periodo de lectura de los sensores. */
#define T_TARJETA_MS       15000UL  /**< Vigencia de una tarjeta leida mientras se espera la clave. */
#define T_ADMIN_MS         60000UL  /**< Inactividad maxima en el menu de administracion. */
#define MAX_USUARIOS            8  /**< Capacidad maxima de usuarios registrados. */
#define T_MENU_INACTIVO_MS 30000UL  /**< Inactividad tras la cual se cierra el menu de consulta. */
#define T_MENU_REFRESCO_MS  1000UL  /**< Periodo de refresco del menu de consulta. */
#define T_AMBIENTE_MS       2000UL  /**< Periodo de lectura ambiental en `INICIO`. */
#define T_MENSAJE_MS        2000UL  /**< Tiempo que permanece visible un mensaje temporal. */
#define T_POLL_RFID_MS       100UL  /**< Periodo de sondeo del lector RFID. */
/**
 * @}
 */

/**
 * @name Umbrales de ambiente y reloj simulado
 * @{
 */
#define UMBRAL_PMV_ALTO     0.5  /**< PMV por encima del cual hay calor. */
#define UMBRAL_PMV_BAJO    -0.7  /**< PMV por debajo del cual hay frio. */
#define TEMP_ALARMA        30.0  /**< Temperatura (C) que activa la alarma si persiste. */
#define LECTURAS_ALARMA     3  /**< Lecturas consecutivas sobre `TEMP_ALARMA` para alarmar. */
#define SEG_POR_HORA        60  /**< Segundos reales que representan una hora simulada. */
#define HORA_INICIAL        8  /**< Hora simulada al encender el sistema. */
/**
 * @}
 */

/**
 * @name Posiciones del servo (grados)
 * @{
 */
#define SERVO_INICIO        0  /**< Posicion inicial del servo. */
#define SERVO_CENTRO       90  /**< Posicion del servo con PMV normal. */
#define SERVO_PMV_ALTO    180  /**< Posicion del servo con PMV alto. */
#define SERVO_PMV_BAJO      0  /**< Posicion del servo con PMV bajo. */
/**
 * @}
 */

/**
 * @brief Pines de las filas del teclado 4x4.
 */
const byte FILAS[4] = {36, 38, 40, 42};
/**
 * @brief Pines de las columnas del teclado 4x4.
 */
const byte COLS[4]  = {44, 46, 48, 34};

/**
 * @name Pines del LCD
 * @{
 */
#define LCD_RS             12  /**< Pin RS del LCD. */
#define LCD_EN             11  /**< Pin EN del LCD. */
#define LCD_D4              5  /**< Pin D4 del LCD. */
#define LCD_D5              4  /**< Pin D5 del LCD. */
#define LCD_D6              3  /**< Pin D6 del LCD. */
#define LCD_D7              2  /**< Pin D7 del LCD. */
/**
 * @}
 */

/**
 * @name Sensores y buzzer
 * @{
 */
#define PIN_PUERTA         A0  /**< Entrada analogica del sensor Hall de la puerta. */
#define HALL_UMBRAL        40  /**< Desviacion respecto al reposo que indica puerta abierta. */
#define HALL_ADAPTA    0.0002  /**< Factor de adaptacion lenta del valor de reposo del Hall. */
#define PIN_LDR            A2  /**< Entrada analogica del sensor de luz. */
#define PIN_DHT            A3  /**< Pin de datos del DHT11. */
#define PIN_BUZZER          6  /**< Pin del buzzer. */
#define BUZZER_ON        HIGH  /**< Nivel que enciende el buzzer. */
#define BUZZER_OFF        LOW  /**< Nivel que apaga el buzzer. */
#define T_PITIDO_ERROR_MS 400  /**< Duracion del pitido de error. */
/**
 * @}
 */

/**
 * @name Pines del lector RFID
 * @{
 */
#define PIN_RFID_SS        53  /**< Pin SS (seleccion de esclavo) del RC522. */
#define PIN_RFID_RST       49  /**< Pin de reinicio del RC522. */
/**
 * @}
 */

/**
 * @name LED RGB
 * @{
 */
#define PIN_LED_ROJO       24  /**< Pin del LED rojo. */
#define PIN_LED_VERDE      26  /**< Pin del LED verde. */
#define PIN_LED_AZUL       22  /**< Pin del LED azul. */
#define LED_ON             HIGH  /**< Nivel que enciende un LED. */
#define LED_OFF            LOW  /**< Nivel que apaga un LED. */
/**
 * @}
 */

/**
 * @name Actuadores: servo y ventilador
 * @{
 */
#define PIN_SERVO          13  /**< Pin de senal del servo. */
#define PIN_VENT           28  /**< Pin de control del rele del ventilador. */
#define VENT_ON            LOW  /**< Nivel que enciende el ventilador (rele activo en bajo). */
#define VENT_OFF           HIGH  /**< Nivel que apaga el ventilador. */
/**
 * @}
 */

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Perfiles de usuario del sistema.
 *
 * @details
 * * `EMPLEADO`: ingresa dentro de su horario.
 * * `ADMINISTRADOR`: accede ademas al menu de administracion.
 * * `OPERARIO`: ingresa dentro de su horario.
 */
enum Perfil { EMPLEADO, ADMINISTRADOR, OPERARIO };
/**
 * @brief Abreviaturas de cada `Perfil`, indexadas por su valor.
 */
const char* NOMBRE_PERFIL[] = {"EMP", "ADM", "OPE"};

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Registro de un usuario, guardado tal cual en la EEPROM.
 *
 * @details
 * Incluye la clave vigente, el historial de claves anteriores, el perfil,
 * el contador de usos desde el ultimo cambio de clave, el horario permitido
 * y el UID de su tarjeta.
 */
struct Usuario {
  char clave[LARGO_MAX + 1];  /**< Clave vigente (cadena de digitos). */
  char hist[N_HIST][LARGO_MAX + 1];  /**< Claves anteriores, la mas reciente primero. */
  byte perfil;  /**< Valor de `Perfil`. */
  byte usos;  /**< Ingresos desde el ultimo cambio de clave. */
  byte horaIni, horaFin;  /**< Horario permitido: `[horaIni, horaFin)`. */
  byte uid[4];  /**< UID de 4 bytes de la tarjeta RFID. */
};

const Usuario USUARIOS_INICIALES[] = {  /**< Usuarios sembrados cuando la EEPROM esta vacia. */
  {"1111", {"", "", ""}, EMPLEADO,       0,  8, 17, {0x5E, 0x1E, 0x7E, 0x83}},
  {"1111", {"", "", ""}, ADMINISTRADOR,  0,  6, 22, {0xB3, 0xEF, 0x7F, 0xE4}},
  {"1111", {"", "", ""}, OPERARIO,       0,  6, 14, {0x05, 0x30, 0x2E, 0xB3}},
};
const byte N_INICIALES = sizeof(USUARIOS_INICIALES) / sizeof(USUARIOS_INICIALES[0]);  /**< Cantidad de usuarios iniciales. */

Usuario usuarios[MAX_USUARIOS];  /**< Usuarios cargados en RAM. */
byte nUsuarios = 0;  /**< Cantidad de usuarios registrados. */
bool adentro[MAX_USUARIOS];  /**< `true` si el usuario esta dentro del recinto. */

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Registro del ultimo ingreso de un usuario, guardado en la EEPROM.
 */
struct IngresoEE {
  byte valido;  /**< 1 si el registro contiene un ingreso. */
  byte hora, minuto;  /**< Hora y minuto simulados del ingreso. */
  byte fuera;  /**< 1 si fue fuera del horario permitido. */
};

/**
 * @name Mapa de la EEPROM
 * @{Disposicion: `[magic][n][registro 0][registro 1]...`, donde cada
 * registro es un `Usuario` seguido de su `IngresoEE`.
 *
 */
#define EE_MAGIC         0xA8  /**< Marca que indica EEPROM inicializada. */
#define EE_DIR_MAGIC     0  /**< Direccion de la marca `EE_MAGIC`. */
#define EE_DIR_N         1  /**< Direccion del contador de usuarios. */
#define EE_DIR_USUARIOS  2  /**< Direccion del primer registro de usuario. */
#define EE_TAM_REGISTRO  (sizeof(Usuario) + sizeof(IngresoEE))  /**< Bytes por registro (`Usuario` mas `IngresoEE`). */
/**
 * @}
 */

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Estados de la maquina de estados.
 *
 * @details
 * Su valor indexa `NOMBRE_ESTADO`.
 */
enum Estado {
  INICIO = 0,  /**< Espera tarjeta y clave; lee el ambiente. */
  VALIDACION,  /**< Comprueba clave y horario. */
  ACCESO,  /**< Puerta habilitada; espera su apertura y cierre. */
  CAMBIO_CLAVE,  /**< Cambio obligatorio de clave. */
  MONITOR,  /**< Evalua el ambiente tras el acceso. */
  PMV_ALTO,  /**< Calor: ventilador encendido. */
  PMV_BAJO,  /**< Frio: aviso. */
  ALARMA,  /**< Alarma por intentos, intrusion, puerta, temperatura u horario. */
  BLOQUEO,  /**< Teclado bloqueado. */
  ADMIN  /**< Menu de administracion. */
};
const int NUM_ESTADOS = 10;  /**< Cantidad de estados. */
const int NUM_TRANSICIONES = 22;  /**< Cantidad de transiciones declaradas. */
const char* NOMBRE_ESTADO[] = {"IDLE", "VALI", "OPEN", "CLAV", "MON ", "PMV+", "PMV-", "ALR ", "BLOQ", "ADM "};  /**< Nombres de 4 caracteres para el LCD. */

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Eventos que evaluan las transiciones de la maquina de estados.
 *
 * @details
 * `generarEntrada()` asigna uno por iteracion; `IN_NINGUNA` indica que no
 * ocurrio nada.
 */
enum Entrada {
  IN_NINGUNA = 0,  /**< Sin evento. */
  IN_CLAVE_LISTA,  /**< Clave completa, confirmada con `#`. */
  IN_CLAVE_OK,  /**< Clave valida; abrir acceso. */
  IN_INTENTOS_MAX,  /**< Se agotaron los intentos. */
  IN_TIMEOUT,  /**< Vencio el temporizador del estado. */
  IN_USOS_MAX,  /**< Toca cambiar la clave. */
  IN_PUERTA_ABIERTA,  /**< Puerta abierta demasiado tiempo. */
  IN_INTRUSION,  /**< Puerta abierta sin autorizacion. */
  IN_CLAVE_NUEVA_OK,  /**< Clave nueva guardada. */
  IN_TECLA_HASH,  /**< Se pulso `#` para terminar la alarma por temperatura. */
  IN_FUERA_HORARIO,  /**< Ingreso fuera del horario permitido. */
  IN_ADMIN,  /**< Administrador validado. */
  IN_ADMIN_ABRIR,  /**< El administrador pide abrir la puerta. */
  IN_ADMIN_SALIR  /**< El administrador sale de su menu. */
};

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Motivo de la alarma o bloqueo en curso.
 *
 * @details
 * `textoCausa()` lo convierte en texto para el LCD.
 */
enum Causa { CAUSA_NINGUNA, CAUSA_INTENTOS, CAUSA_INTRUSION, CAUSA_PUERTA, CAUSA_TEMP, CAUSA_HORARIO };

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Pasos del menu de administracion.
 *
 * @details
 * * `AP_INICIO`, `AP_MENU`: pantallas de inicio y menu principal.
 * * `AP_ADD_*`: flujo para agregar un usuario (perfil, horario, tarjeta,
 *   clave y confirmacion).
 * * `AP_MOD_*`: flujo para modificar un usuario (elegir, opcion, horario,
 *   perfil, clave y confirmacion).
 */
enum AdmPaso {
  AP_INICIO, AP_MENU,
  AP_ADD_PERFIL, AP_ADD_INI, AP_ADD_FIN, AP_ADD_TARJETA, AP_ADD_CLAVE, AP_ADD_CONF,
  AP_MOD_ELEGIR, AP_MOD_OPCION, AP_MOD_INI, AP_MOD_FIN, AP_MOD_PERFIL, AP_MOD_CLAVE, AP_MOD_CONF
};

Entrada entrada   = IN_NINGUNA;  /**< Entrada que evaluan las transiciones. */
Entrada pendiente = IN_NINGUNA;  /**< Entrada diferida, generada al entrar en `VALIDACION`. */
Causa   causa     = CAUSA_NINGUNA;  /**< Causa de la alarma o bloqueo. */

char buf[LARGO_MAX + 1];  /**< Digitos capturados del teclado. */
byte nBuf = 0;  /**< Cantidad de digitos en `buf`. */
char claveNueva[LARGO_MAX + 1];  /**< Clave nueva en proceso de confirmacion. */
byte pasoCambio = 0;  /**< Paso del cambio de clave: 0 = nueva, 1 = confirmar. */
byte intentos = 0;  /**< Intentos de clave fallidos. */
int  usuarioActual = -1;  /**< Indice del usuario validado (-1 si ninguno). */
int  usuarioTarjeta = -1;  /**< Indice del usuario cuya tarjeta se leyo (-1 si ninguno). */
unsigned long tTarjeta = 0;  /**< Instante de lectura (o ultima tecla) de la tarjeta. */
byte apPaso = 0;  /**< Paso actual del menu de administracion (`AdmPaso`). */
byte apPerfil = 0, apIni = 0, apFin = 0, apSel = 0;  /**< Datos del usuario en edicion y usuario seleccionado. */
byte apUid[4];  /**< UID de la tarjeta del usuario nuevo. */
int  personas = 0;  /**< Personas dentro del recinto. */
bool puertaAbierta = false;  /**< Estado filtrado de la puerta. */
float hallReposo = 512;  /**< Valor del Hall con la puerta cerrada. */
int  hallCampo  = 0;  /**< Desviacion actual del Hall respecto al reposo. */
bool huboApertura = false;  /**< La puerta se abrio durante el acceso actual. */
unsigned long puertaDesde = 0;  /**< Instante en que se detecto la apertura. */

unsigned long tAmbiente = 0;  /**< Instante de la ultima lectura ambiental en `INICIO`. */
bool enMenu = false;  /**< El menu de consulta esta abierto. */
unsigned long tMenuAct = 0;  /**< Instante de la ultima actividad en el menu. */

const char* mensaje = "";  /**< Mensaje temporal para la segunda linea del LCD. */
unsigned long tMensaje = 0;  /**< Instante en que se mostro `mensaje`. */
unsigned long tPlazo = 0, plazoMs = 0;  /**< Inicio y duracion del plazo vigente de `tTimeout`. */
unsigned long pitidoDesde = 0, pitidoMs = 0;  /**< Inicio y duracion del pitido en curso. */
bool evTimeout = false;  /**< El temporizador `tTimeout` vencio. */

char teclas[4][4] = {{'1','2','3','A'},{'4','5','6','B'},{'7','8','9','C'},{'*','0','#','D'}};  /**< Mapa de teclas del teclado. */
Keypad teclado = Keypad(makeKeymap(teclas), (byte*)FILAS, (byte*)COLS, 4, 4);  /**< Teclado matricial 4x4. */
LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);  /**< Pantalla LCD 16x2. */
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);  /**< Lector de tarjetas RC522. */
Servo servo;  /**< Servo que refleja el estado del PMV. */
unsigned long servoMovidoEn = 0;  /**< Instante del ultimo movimiento del servo. */
int servoAngulo = -1;  /**< Ultimo angulo ordenado (-1 si ninguno). */

#define T_SERVO_ACTIVO 700UL  /**< Tiempo que el servo permanece alimentado tras moverse. */
/**
 * @brief Mueve el servo a un angulo.
 *
 * @details
 * Lo conecta si estaba suelto y registra el instante del movimiento.
 *
 * @param [in] angulo  Posicion deseada en grados.
 *
 * @par Returns
 *	Nothing.
 */
void moverServo(int angulo) {
  if (!servo.attached()) servo.attach(PIN_SERVO);
  servo.write(angulo);
  servoMovidoEn = millis();
  servoAngulo = angulo;
}

/**
 * @brief Posiciona el servo segun el PMV.
 *
 * @details
 * Usa `SERVO_PMV_ALTO`, `SERVO_PMV_BAJO` o `SERVO_CENTRO` y solo se mueve
 * si el angulo cambia.
 *
 * @param [in] p  PMV actual.
 *
 * @par Returns
 *	Nothing.
 */
void servoSegunPMV(float p) {
  int g = SERVO_CENTRO;
  if (p > UMBRAL_PMV_ALTO)      g = SERVO_PMV_ALTO;
  else if (p < UMBRAL_PMV_BAJO) g = SERVO_PMV_BAJO;
  if (g != servoAngulo) moverServo(g);
}

/**
 * @brief Desconecta el servo cuando termino de moverse.
 *
 * @details
 * Evita vibracion y consumo pasados `T_SERVO_ACTIVO` ms.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void soltarServoSiQuieto() {
  if (servo.attached() && millis() - servoMovidoEn > T_SERVO_ACTIVO) servo.detach();
}
DHT dht(PIN_DHT, DHT11);  /**< Sensor de temperatura y humedad. */

class Monitoreo;
Monitoreo *g_monitoreo = nullptr;  /**< Instancia usada por los callbacks de las tareas. */
void cbLectura();
void cbFinMonitor();
void cbFinPmvAlto();
void cbFinPmvBajo();

/**
 * @headerfile ControlAcceso.ino "ControlAcceso.ino"
 * @brief Gestiona sensores, PMV, ventilador y temporizadores del ambiente.
 *
 * @details
 * Agrupa la lectura del DHT11 y del LDR, el calculo del PMV, el control del
 * ventilador y las tareas asincronas de cada estado de monitoreo
 * (`MONITOR`, `PMV_ALTO` y `PMV_BAJO`).
 */
class Monitoreo {
 public:
  /**
   * @name Constructors & Destructor
   * @{
   */
  /**
   * @brief Constructor.
   *
   * @details
   * Crea las tareas asincronas y registra la instancia en `g_monitoreo`.
   */
  Monitoreo()
    : _tLectura(T_LECTURA_MS, true, cbLectura),
      _tMonitor(T_MONITOR_MS, false, cbFinMonitor),
      _tPmvAlto(T_PMV_ALTO_MS, false, cbFinPmvAlto),
      _tPmvBajo(T_PMV_BAJO_MS, false, cbFinPmvBajo) {
    g_monitoreo = this;
  }

  /**
   * @}
   */
  /**
   * @name Public Member Functions
   * @{
   */
  /**
   * @brief Inicializa el ventilador (apagado) y el sensor DHT.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void begin() {
    digitalWrite(PIN_VENT, VENT_OFF);
    pinMode(PIN_VENT, OUTPUT);
    apagarVentilador();
    dht.begin();
  }

  /**
   * @brief Calcula el PMV (voto medio previsto).
   *
   * @details
   * Formula: `0.3 * (temp - 24) + 0.02 * (hum - 50) + 0.1 * gente`.
   *
   * @param [in] temp  Temperatura en grados Celsius.
   * @param [in] hum  Humedad relativa en porcentaje.
   * @param [in] gente  Personas dentro del recinto.
   *
   * @return PMV calculado.
   */
  float calcularPMV(float temp, float hum, int gente) {
    return 0.3f * (temp - 24.0f) + 0.02f * (hum - 50.0f) + 0.1f * gente;
  }

  /**
   * @brief Lee el sensor y regula el ventilador.
   *
   * @details
   * Se usa en `INICIO`, fuera de las tareas periodicas.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void leerAmbiente() {
    if (leerSensor()) regularVentilador();
  }

  /**
   * @brief Procesa una lectura completa del ambiente.
   *
   * @details
   * Cuenta fallos del sensor y lecturas altas consecutivas, imprime los
   * valores por el puerto serie y ajusta los actuadores.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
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

  /**
   * @brief Reinicia la tarea de lectura y lee de inmediato.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void iniciarLecturas()    { reiniciarTarea(_tLectura); actualizarLectura(); }
  /**
   * @brief Atiende la tarea de lectura periodica.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void actualizarLecturas() { _tLectura.Update(); }
  /**
   * @brief Detiene la tarea de lectura periodica.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void detenerLecturas()    { _tLectura.Stop(); }

  /**
   * @brief Obtiene la ultima temperatura leida.
   *
   * @par Parameters
   *	None.
   *
   * @return Temperatura en grados Celsius.
   */
  float getTemperatura() { return _temp; }
  /**
   * @brief Obtiene la ultima humedad leida.
   *
   * @par Parameters
   *	None.
   *
   * @return Humedad relativa en porcentaje.
   */
  float getHumedad()     { return _hum; }
  /**
   * @brief Obtiene el ultimo PMV calculado.
   *
   * @par Parameters
   *	None.
   *
   * @return PMV.
   */
  float getPMV()         { return _pmv; }
  /**
   * @brief Obtiene el ultimo nivel de luz.
   *
   * @par Parameters
   *	None.
   *
   * @return Luz de 0 a 99.
   */
  int   getLuz()         { return _luz; }
  /**
   * @brief Indica si ya hay una lectura valida.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si hay lectura valida.
   */
  bool  hayLectura()     { return _pmvValido; }
  /**
   * @brief Indica si el DHT fallo varias veces seguidas.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` tras 3 fallos consecutivos.
   */
  bool  sensorCaido()    { return _fallos >= 3; }
  /**
   * @brief Indica temperatura alta sostenida.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` tras `LECTURAS_ALARMA` lecturas sobre `TEMP_ALARMA`.
   */
  bool  tempAlta()       { return _altas >= LECTURAS_ALARMA; }

  /**
   * @brief Prepara el estado `MONITOR`: arranca su temporizador y las lecturas.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void entrarMonitor() {
    _finMonitor = false;
    reiniciarTarea(_tMonitor);
    iniciarLecturas();
  }
  /**
   * @brief Atiende las tareas de `MONITOR`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void actualizarMonitor() { _tLectura.Update(); _tMonitor.Update(); }
  /**
   * @brief Detiene las tareas de `MONITOR`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void salirMonitor()      { _tLectura.Stop();   _tMonitor.Stop(); }

  /**
   * @brief Prepara `PMV_ALTO`: arranca su temporizador y enciende el ventilador.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void entrarPmvAlto()     { _finPmvAlto = false; reiniciarTarea(_tPmvAlto); encenderVentilador(); }
  /**
   * @brief Atiende el temporizador de `PMV_ALTO`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void actualizarPmvAlto() { _tPmvAlto.Update(); }
  /**
   * @brief Detiene el temporizador de `PMV_ALTO`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void salirPmvAlto()      { _tPmvAlto.Stop(); }

  /**
   * @brief Prepara `PMV_BAJO`: arranca su temporizador y marca el frio como avisado.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void entrarPmvBajo()     { _finPmvBajo = false; reiniciarTarea(_tPmvBajo); _frioAvisado = true; }
  /**
   * @brief Atiende el temporizador de `PMV_BAJO`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void actualizarPmvBajo() { _tPmvBajo.Update(); }
  /**
   * @brief Detiene el temporizador de `PMV_BAJO`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void salirPmvBajo()      { _tPmvBajo.Stop(); }

  /**
   * @brief Indica si el PMV supera `UMBRAL_PMV_ALTO`.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si hay calor.
   */
  bool pmvAlto()    { return _pmvValido && _pmv > UMBRAL_PMV_ALTO; }
  /**
   * @brief Indica si el PMV esta bajo `UMBRAL_PMV_BAJO`.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si hay frio.
   */
  bool pmvBajo()    { return _pmvValido && _pmv < UMBRAL_PMV_BAJO; }
  /**
   * @brief Indica si vencio el tiempo de `MONITOR`.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si vencio.
   */
  bool tiempoMonitorCumplido() { return _finMonitor; }
  /**
   * @brief Indica si vencio el tiempo de `PMV_ALTO`.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si vencio.
   */
  bool tiempoPmvAltoCumplido() { return _finPmvAlto; }
  /**
   * @brief Indica si vencio el tiempo de `PMV_BAJO`.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si vencio.
   */
  bool tiempoPmvBajoCumplido() { return _finPmvBajo; }

  /**
   * @brief Enciende el ventilador.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void encenderVentilador() { digitalWrite(PIN_VENT, VENT_ON);  _ventiladorOn = true; }
  /**
   * @brief Apaga el ventilador.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void apagarVentilador()   { digitalWrite(PIN_VENT, VENT_OFF); _ventiladorOn = false; }
  /**
   * @brief Enciende o apaga el ventilador segun el PMV.
   *
   * @details
   * No hace nada si aun no hay lectura valida.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void regularVentilador() {
    if (!_pmvValido) return;
    if (_pmv > UMBRAL_PMV_ALTO) { if (!_ventiladorOn) encenderVentilador(); }
    else if (_ventiladorOn)     apagarVentilador();
  }
  /**
   * @brief Indica si el ventilador esta encendido.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si esta encendido.
   */
  bool ventiladorEncendido() { return _ventiladorOn; }
  /**
   * @brief Indica si el frio ya fue avisado.
   *
   * @par Parameters
   *	None.
   *
   * @return `true` si ya se aviso.
   */
  bool frioAvisado()         { return _frioAvisado; }

  /**
   * @brief Detiene las tareas y borra el estado del monitoreo.
   *
   * @param [in] apagarVent  Si es `true`, apaga tambien el ventilador.
   *
   * @par Returns
   *	Nothing.
   */
  void reiniciar(bool apagarVent = true) {
    _tLectura.Stop(); _tMonitor.Stop(); _tPmvAlto.Stop(); _tPmvBajo.Stop();
    if (apagarVent) apagarVentilador();
    _frioAvisado = false;
    _finMonitor = _finPmvAlto = _finPmvBajo = false;
    _pmvValido = false;
    _fallos = 0;
    _altas = 0;
  }

  /**
   * @brief Ejecuta la lectura periodica (invocado por `cbLectura()`).
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void tareaLectura()     { actualizarLectura(); }
  /**
   * @brief Marca el fin del tiempo de `MONITOR`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void marcarFinMonitor() { _finMonitor = true; }
  /**
   * @brief Marca el fin del tiempo de `PMV_ALTO`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void marcarFinPmvAlto() { _finPmvAlto = true; }
  /**
   * @brief Marca el fin del tiempo de `PMV_BAJO`.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void marcarFinPmvBajo() { _finPmvBajo = true; }

 /**
  * @}
  */
 private:
 /**
  * @name Private Members
  * @{
  */
  AsyncTask _tLectura, _tMonitor, _tPmvAlto, _tPmvBajo;  /**< Tareas de lectura, `MONITOR`, `PMV_ALTO` y `PMV_BAJO`. */

  float _temp = 0, _hum = 0, _pmv = 0;  /**< Ultima temperatura, humedad y PMV. */
  int   _luz = 0;  /**< Ultimo nivel de luz (0 a 99). */
  bool  _pmvValido = false;  /**< Hay una lectura valida. */
  byte  _fallos = 0;  /**< Fallos consecutivos del sensor. */
  byte  _altas = 0;  /**< Lecturas consecutivas sobre `TEMP_ALARMA`. */
  bool  _finMonitor = false, _finPmvAlto = false, _finPmvBajo = false;  /**< Banderas de fin de tiempo de cada estado. */
  bool  _ventiladorOn = false, _frioAvisado = false;  /**< Ventilador encendido y frio ya avisado. */

  /**
   * @brief Lee DHT y LDR, calcula el PMV y mueve el servo.
   *
   * @par Parameters
   *	None.
   *
   * @retval true Lectura correcta.
   * @retval false El DHT no respondio.
   */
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

  /**
   * @brief Apaga el ventilador y limpia el aviso de frio cuando el PMV se normaliza.
   *
   * @par Parameters
   *	None.
   *
   * @par Returns
   *	Nothing.
   */
  void ajustarActuadoresSegunPMV() {
    if (_ventiladorOn   && _pmv <= UMBRAL_PMV_ALTO) apagarVentilador();
    if (_frioAvisado    && _pmv >= UMBRAL_PMV_BAJO) _frioAvisado = false;
  }

  /**
   * @brief Detiene, reinicia y arranca una tarea.
   *
   * @param [in] t  Tarea a reiniciar.
   *
   * @par Returns
   *	Nothing.
   */
  static void reiniciarTarea(AsyncTask &t) { t.Stop(); t.Reset(); t.Start(); }
  /**
   * @}
   */
};

/**
 * @brief Callback de la tarea de lectura periodica.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void cbLectura()    { if (g_monitoreo) g_monitoreo->tareaLectura(); }
/**
 * @brief Callback del fin del tiempo de `MONITOR`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void cbFinMonitor() { if (g_monitoreo) g_monitoreo->marcarFinMonitor(); }
/**
 * @brief Callback del fin del tiempo de `PMV_ALTO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void cbFinPmvAlto() { if (g_monitoreo) g_monitoreo->marcarFinPmvAlto(); }
/**
 * @brief Callback del fin del tiempo de `PMV_BAJO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void cbFinPmvBajo() { if (g_monitoreo) g_monitoreo->marcarFinPmvBajo(); }

Monitoreo monitoreo;  /**< Gestor del ambiente. */

void cbTimeout();
void tareaPantalla();
void tareaSalidas();

/**
 * @brief Maquina de estados del sistema.
 */
StateMachine maquina(NUM_ESTADOS, NUM_TRANSICIONES);  /**< Maquina de estados del sistema. */
AsyncTask tTimeout(1000, false, cbTimeout);  /**< Temporizador de plazos del estado actual. */
AsyncTask tPantalla(200, true, tareaPantalla);  /**< Refresco del LCD cada 200 ms. */
AsyncTask tSalidas(20, true, tareaSalidas);  /**< Actualizacion de LED y buzzer cada 20 ms. */

/**
 * @brief Obtiene el estado actual.
 *
 * @par Parameters
 *	None.
 *
 * @return Estado vigente.
 */
Estado estadoActual() { return (Estado)maquina.GetState(); }

/**
 * @brief Calcula la hora simulada.
 *
 * @details
 * Cada `SEG_POR_HORA` segundos reales equivalen a una hora, a partir de
 * `HORA_INICIAL`.
 *
 * @par Parameters
 *	None.
 *
 * @return Hora de 0 a 23.
 */
byte horaActual() {
  return (HORA_INICIAL + (millis() / 1000UL) / SEG_POR_HORA) % 24;
}

/**
 * @brief Calcula el minuto simulado.
 *
 * @par Parameters
 *	None.
 *
 * @return Minuto de 0 a 59.
 */
byte minutoActual() {
  return ((millis() / 1000UL) % SEG_POR_HORA) * 60UL / SEG_POR_HORA;
}

/**
 * @brief Muestra un mensaje temporal en el LCD.
 *
 * @details
 * El texto debe seguir vivo mientras se muestre; si se arma con `snprintf`,
 * usar un bufer estatico.
 *
 * @param [in] m  Texto de hasta 16 caracteres.
 *
 * @par Returns
 *	Nothing.
 */
void decir(const char* m)    { mensaje = m; tMensaje = millis(); }
/**
 * @brief Indica si hay un mensaje vigente.
 *
 * @par Parameters
 *	None.
 *
 * @return `true` durante `T_MENSAJE_MS`.
 */
bool hayMensaje()            { return mensaje[0] && millis() - tMensaje < T_MENSAJE_MS; }
/**
 * @brief Inicia un pitido sin bloquear.
 *
 * @param [in] ms  Duracion en milisegundos.
 *
 * @par Returns
 *	Nothing.
 */
void pitido(unsigned int ms) { pitidoDesde = millis(); pitidoMs = ms; }
/**
 * @brief Emite el pitido de error.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void pitidoError()           { pitido(T_PITIDO_ERROR_MS); }
/**
 * @brief Vacia el bufer de digitos.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void limpiarBuf()            { nBuf = 0; buf[0] = '\0'; }

/**
 * @brief Resta una persona dentro del recinto.
 *
 * @details
 * Si quedan cero, borra la marca de presencia de todos los usuarios.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void restarPersona() {
  if (personas > 0) personas--;
  if (personas == 0) memset(adentro, 0, sizeof(adentro));
}
/**
 * @brief Genera asteriscos con la longitud del bufer.
 *
 * @param [in] m  Destino; requiere `LARGO_MAX + 1` bytes.
 *
 * @par Returns
 *	Nothing.
 */
void claveOculta(char* m)    { memset(m, '*', nBuf); m[nBuf] = '\0'; }

/**
 * @brief Calcula un patron de parpadeo periodico.
 *
 * @param [in] tOn  Tiempo encendido en milisegundos.
 * @param [in] tOff  Tiempo apagado en milisegundos.
 *
 * @return `true` durante la fase encendida.
 */
bool parpadeo(unsigned int tOn, unsigned int tOff) {
  return (millis() % (tOn + tOff)) < tOn;
}

/**
 * @brief Indica si la causa actual es temperatura.
 *
 * @par Parameters
 *	None.
 *
 * @return `true` si es `CAUSA_TEMP`.
 */
bool alarmaPorTemp() { return causa == CAUSA_TEMP; }

/**
 * @brief Indica si el proximo uso obliga a cambiar la clave.
 *
 * @param [in] u  Indice del usuario.
 *
 * @return `true` si `usos + 1` alcanza `USOS_CAMBIO_CLAVE`.
 */
bool tocaCambioClave(int u) { return usuarios[u].usos + 1 >= USOS_CAMBIO_CLAVE; }

/**
 * @brief Comprueba si una clave coincide con la vigente o el historial.
 *
 * @param [in] u  Usuario a revisar.
 * @param [in] c  Clave candidata.
 *
 * @return `true` si ya fue usada.
 */
bool claveRepetida(const Usuario &u, const char* c) {
  if (strcmp(u.clave, c) == 0) return true;
  for (byte h = 0; h < N_HIST; h++)
    if (u.hist[h][0] && strcmp(u.hist[h], c) == 0) return true;
  return false;
}

/**
 * @brief Imprime un byte en hexadecimal con dos digitos.
 *
 * @param [in] b  Byte a imprimir.
 *
 * @par Returns
 *	Nothing.
 */
void hex2(byte b) { if (b < 0x10) Serial.print('0'); Serial.print(b, HEX); }

/**
 * @brief Imprime un UID por el puerto serie.
 *
 * @details
 * Usa dos formatos: texto y listado listo para copiar al codigo.
 *
 * @param [in] u  UID de 4 bytes.
 *
 * @par Returns
 *	Nothing.
 */
void imprimirUID(const byte *u) {
  Serial.print(F("TARJETA UID = "));
  for (byte i = 0; i < 4; i++) { hex2(u[i]); if (i < 3) Serial.print(' '); }
  Serial.print(F("   ->   {"));
  for (byte i = 0; i < 4; i++) { Serial.print(F("0x")); hex2(u[i]); if (i < 3) Serial.print(F(", ")); }
  Serial.println('}');
}

/**
 * @brief Calcula la direccion EEPROM de un usuario.
 *
 * @param [in] i  Indice del usuario.
 *
 * @return Direccion del registro `Usuario`.
 */
int dirEE(byte i)      { return EE_DIR_USUARIOS + i * EE_TAM_REGISTRO; }
/**
 * @brief Calcula la direccion EEPROM del ultimo ingreso de un usuario.
 *
 * @param [in] i  Indice del usuario.
 *
 * @return Direccion del registro `IngresoEE`.
 */
int dirIngreso(byte i) { return dirEE(i) + sizeof(Usuario); }

/**
 * @brief Guarda un usuario en la EEPROM.
 *
 * @param [in] i  Indice del usuario.
 *
 * @par Returns
 *	Nothing.
 */
void guardarUsuarioEE(byte i) {
  EEPROM.put(dirEE(i), usuarios[i]);
}

/**
 * @brief Guarda un usuario nuevo con un ingreso vacio.
 *
 * @param [in] i  Indice del usuario.
 *
 * @par Returns
 *	Nothing.
 */
void escribirUsuarioNuevoEE(byte i) {
  EEPROM.put(dirIngreso(i), IngresoEE());
  guardarUsuarioEE(i);
}

/**
 * @brief Carga los usuarios iniciales en RAM y EEPROM.
 *
 * @details
 * Se usa cuando la EEPROM no esta inicializada o es invalida.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Carga los usuarios desde la EEPROM.
 *
 * @details
 * Si no hay datos validos, siembra los iniciales. Asegura el fin de cada
 * cadena y corrige perfiles invalidos.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Busca un usuario por el UID de su tarjeta.
 *
 * @param [in] uid  UID de 4 bytes.
 *
 * @retval -1 Tarjeta no registrada.
 * @retval i Indice del usuario.
 */
int buscarTarjeta(const byte *uid) {
  for (byte i = 0; i < nUsuarios; i++)
    if (memcmp(usuarios[i].uid, uid, 4) == 0) return i;
  return -1;
}

/**
 * @brief Cuenta los administradores.
 *
 * @par Parameters
 *	None.
 *
 * @return Cantidad de administradores.
 */
byte contarAdmins() {
  byte n = 0;
  for (byte i = 0; i < nUsuarios; i++) if (usuarios[i].perfil == ADMINISTRADOR) n++;
  return n;
}

/**
 * @brief Guarda el ultimo ingreso de un usuario y lo reporta por el puerto serie.
 *
 * @param [in] u  Indice del usuario.
 * @param [in] fuera  `true` si el ingreso fue fuera de horario.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Imprime el ultimo ingreso guardado de un usuario.
 *
 * @param [in] u  Indice del usuario.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Lee una tarjeta nueva del RC522.
 *
 * @details
 * Sondea cada `T_POLL_RFID_MS` ms, copia el UID y deja la tarjeta en alto.
 *
 * @param [in] uid  Destino de 4 bytes.
 *
 * @retval true Se leyo una tarjeta.
 * @retval false No hay tarjeta nueva.
 */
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

/**
 * @brief Atiende las tarjetas en `INICIO`.
 *
 * @details
 * Vence la tarjeta pendiente tras `T_TARJETA_MS`, rechaza las desconocidas,
 * registra la salida de quien esta dentro y acepta la tarjeta de quien entra.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Obtiene el texto de la causa actual.
 *
 * @par Parameters
 *	None.
 *
 * @return Texto para el LCD.
 */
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

/**
 * @brief Datos mostrados en el menu de consulta.
 *
 * @details
 * Se copian desde el sistema en `refrescarDatosMenu()`.
 */
float menuTemp = 0, menuHum = 0, menuPMV = 0;  /**< Temperatura mostrada en el menu. */
int   menuLuz = 0;  /**< Luz mostrada en el menu. */
int   menuHora = 0;  /**< Hora mostrada en el menu. */
char  menuEstado[6] = "IDLE";  /**< Nombre del estado mostrado en el menu. */
byte  menuUsuario = 0;  /**< Usuario cuyo ultimo ingreso muestra el menu. */
char  menuPerfil[8] = "1 EMP";  /**< Texto del usuario mostrado. */
char  menuUltimo[12] = "Sin ingreso";  /**< Texto del ultimo ingreso mostrado. */

/**
 * @brief Lineas y pantallas del menu de consulta.
 *
 * @details
 * Seis pantallas: portada, ambiente, confort, personas, estado e ingreso.
 * Se navega con `A` (siguiente), `B` (anterior) y `#` (salir).
 */
LiquidLine m_port1(0, 0, "MENU DEL SISTEMA");
LiquidLine m_port2(0, 1, "A>sig B<ant #sal");
LiquidScreen m_portada(m_port1, m_port2);  /**< Pantalla de portada del menu. */

LiquidLine m_temp(0, 0, "Temp: ", menuTemp, " C");
LiquidLine m_hum(0, 1, "Humedad: ", menuHum, " %");
LiquidScreen m_ambiente(m_temp, m_hum);  /**< Pantalla de temperatura y humedad. */

LiquidLine m_pmv(0, 0, "PMV: ", menuPMV);
LiquidLine m_luz(0, 1, "Luz: ", menuLuz, " %");
LiquidScreen m_confort(m_pmv, m_luz);  /**< Pantalla de PMV y luz. */

LiquidLine m_pers(0, 0, "Personas: ", personas);
LiquidScreen m_personas(m_pers);  /**< Pantalla de personas dentro. */

LiquidLine m_est(0, 0, "Estado: ", menuEstado);
LiquidLine m_hora(0, 1, "Hora:", menuHora, "h Int:", intentos);
LiquidScreen m_estado(m_est, m_hora);  /**< Pantalla de estado, hora e intentos. */

LiquidLine m_usr(0, 0, "Usuario: ", menuPerfil);
LiquidLine m_ult(0, 1, "Ult: ", menuUltimo);
LiquidScreen m_ingreso(m_usr, m_ult);  /**< Pantalla del ultimo ingreso por usuario. */

LiquidMenu menu(lcd);  /**< Menu de consulta. */

/**
 * @brief Formatea el usuario y su ultimo ingreso para el menu.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void actualizarTextoIngreso() {
  IngresoEE e;
  EEPROM.get(dirIngreso(menuUsuario), e);
  snprintf(menuPerfil, sizeof(menuPerfil), "%d %s", menuUsuario + 1, NOMBRE_PERFIL[usuarios[menuUsuario].perfil]);
  if (e.valido != 1) snprintf(menuUltimo, sizeof(menuUltimo), "Sin ingreso");
  else snprintf(menuUltimo, sizeof(menuUltimo), "%02d:%02d %s", e.hora, e.minuto, e.fuera ? "FUERA" : "OK");
}


/**
 * @brief Configura decimales y registra las pantallas del menu.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Copia al menu los datos actuales del sistema.
 *
 * @details
 * Rota cada dos refrescos el usuario cuyo ingreso se muestra.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Abre el menu de consulta en la pantalla de ambiente.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void abrirMenu() {
  enMenu = true;
  tMenuAct = millis();
  refrescarDatosMenu();
  menu.change_screen(1);
  menu.update();
}

/**
 * @brief Cierra el menu y limpia el LCD.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void cerrarMenu() {
  enMenu = false;
  lcd.clear();
}

/**
 * @brief Procesa una tecla en el menu.
 *
 * @details
 * `A` avanza, `B` retrocede y `#` sale.
 *
 * @param [in] t  Tecla pulsada.
 *
 * @par Returns
 *	Nothing.
 */
void teclaMenu(char t) {
  tMenuAct = millis();
  switch (t) {
    case 'A': menu.next_screen();     break;
    case 'B': menu.previous_screen(); break;
    case '#': cerrarMenu();           break;
  }
}

/**
 * @brief Cierra el menu por inactividad o lo refresca cada `T_MENU_REFRESCO_MS`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void actualizarMenu() {
  if (millis() - tMenuAct > T_MENU_INACTIVO_MS) { cerrarMenu(); return; }
  static unsigned long tRef = 0;
  if (millis() - tRef < T_MENU_REFRESCO_MS) return;
  tRef = millis();
  refrescarDatosMenu();
  menu.update();
}

/**
 * @brief Callback del temporizador: marca `evTimeout`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void cbTimeout() { evTimeout = true; }

/**
 * @brief Inicia el temporizador del estado.
 *
 * @param [in] ms  Plazo en milisegundos.
 *
 * @par Returns
 *	Nothing.
 */
void iniciarTimeout(unsigned long ms) {
  tTimeout.Stop();
  tTimeout.SetIntervalMillis(ms);
  evTimeout = false;
  plazoMs = ms;
  tPlazo = millis();
  tTimeout.Start();
}

/**
 * @brief Detiene el temporizador y limpia `evTimeout`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void detenerTimeout() { tTimeout.Stop(); evTimeout = false; plazoMs = 0; }

/**
 * @brief Captura digitos del teclado en `buf`.
 *
 * @details
 * `*` borra y `#` confirma si hay suficientes digitos.
 *
 * @param [in] t  Tecla pulsada.
 * @param [in] largoMax  Cantidad maxima de digitos.
 * @param [in] largoMin  Cantidad minima para confirmar.
 *
 * @retval true Entrada confirmada con `#`.
 * @retval false Captura en curso.
 */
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

/**
 * @brief Captura una clave de `LARGO_MIN` a `LARGO_MAX` digitos.
 *
 * @param [in] t  Tecla pulsada.
 *
 * @return `true` si se confirmo.
 */
bool capturarClave(char t)  { return capturarDigitos(t, LARGO_MAX, LARGO_MIN); }
/**
 * @brief Captura un numero de uno o dos digitos.
 *
 * @param [in] t  Tecla pulsada.
 *
 * @return `true` si se confirmo.
 */
bool capturarNumero(char t) { return capturarDigitos(t, 2, 1); }

/**
 * @brief Calibra el reposo del Hall promediando 50 muestras.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void calibrarHall() {
  long suma = 0;
  for (int i = 0; i < 50; i++) { suma += analogRead(PIN_PUERTA); delay(5); }
  hallReposo = suma / 50.0;
  Serial.print(F("Hall reposo = ")); Serial.println(hallReposo);
}

/**
 * @brief Mide el Hall y decide si la puerta esta abierta.
 *
 * @details
 * Guarda la desviacion en `hallCampo`. Con la puerta cerrada adapta
 * lentamente el valor de reposo.
 *
 * @par Parameters
 *	None.
 *
 * @return `true` si la desviacion supera `HALL_UMBRAL`.
 */
bool puertaSinCampo() {
  int val = analogRead(PIN_PUERTA);
  hallCampo = val - (int)hallReposo;
  bool abierta = abs(hallCampo) > HALL_UMBRAL;
  if (!abierta) hallReposo += HALL_ADAPTA * (val - hallReposo);
  return abierta;
}

/**
 * @brief Actualiza `puertaAbierta`.
 *
 * @details
 * Muestrea cada 5 ms y exige 50 ms estables para cambiar (antirrebote).
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Actualiza LED y buzzer segun el estado.
 *
 * @details
 * Cada estado tiene un patron: validacion (rojo rapido), acceso (verde),
 * PMV alto (rojo), PMV bajo (azul), alarma (rojo y buzzer), bloqueo (rojo
 * lento) y administracion (azul).
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Escribe una linea del LCD rellena a 16 caracteres.
 *
 * @param [in] fila  Fila, 0 o 1.
 * @param [in] txt  Texto a mostrar.
 *
 * @par Returns
 *	Nothing.
 */
void linea(byte fila, const char* txt) {
  char b[17];
  snprintf(b, sizeof(b), "%-16s", txt);
  lcd.setCursor(0, fila);
  lcd.print(b);
}

/**
 * @brief Formatea temperatura y humedad.
 *
 * @param [in] out  Destino de al menos 17 bytes.
 *
 * @par Returns
 *	Nothing.
 */
void textoTemperatura(char* out) {
  char tt[7], hh[5];
  dtostrf(monitoreo.getTemperatura(), 4, 1, tt);
  dtostrf(monitoreo.getHumedad(), 2, 0, hh);
  snprintf(out, 17, "Tem:%sC H:%s%%", tt, hh);
}

/**
 * @brief Formatea el PMV con signo.
 *
 * @param [in] out  Destino de al menos 9 bytes.
 *
 * @par Returns
 *	Nothing.
 */
void pmvConSigno(char* out) {
  char pp[8];
  float p = monitoreo.getPMV();
  dtostrf(fabs(p), 3, 1, pp);
  snprintf(out, 9, "%c%s", p < 0 ? '-' : '+', pp);
}

/**
 * @brief Formatea el PMV con un texto adicional.
 *
 * @param [in] out  Destino de al menos 17 bytes.
 * @param [in] extra  Texto que sigue al PMV.
 *
 * @par Returns
 *	Nothing.
 */
void textoPMV(char* out, const char* extra) {
  char pp[9];
  pmvConSigno(pp);
  snprintf(out, 17, "PMV:%s %s", pp, extra);
}

/**
 * @brief Dibuja la pantalla de los estados con lectura ambiental.
 *
 * @details
 * En `ACCESO` muestra la cuenta para abrir y el estado de la puerta.
 *
 * @param [in] e  Estado actual.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Dibuja la pantalla del menu de administracion segun `apPaso`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Refresca el LCD segun el estado.
 *
 * @details
 * No actua mientras el menu de consulta esta abierto.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Accion de entrada de `INICIO`: limpia captura y reinicia el monitoreo.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarInicio() {
  detenerTimeout();
  limpiarBuf();
  usuarioActual = -1;
  if (intentos == 0) usuarioTarjeta = -1;
  monitoreo.reiniciar(false);
}

/**
 * @brief Accion de entrada de `VALIDACION`.
 *
 * @details
 * Compara la clave con la del usuario de la tarjeta y verifica su horario.
 * Deja en `pendiente` la entrada resultante; si falla, cuenta el intento.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Accion de entrada de `ADMIN`: abre el menu de administracion.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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
/**
 * @brief Accion de salida de `ADMIN`: borra claves temporales.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirAdmin() {
  limpiarBuf();
  memset(claveNueva, 0, sizeof(claveNueva));
}

/**
 * @brief Retrocede un paso en el menu de administracion.
 *
 * @details
 * Desde `AP_INICIO` genera `IN_ADMIN_SALIR`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Crea el usuario nuevo en RAM y EEPROM.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Aplica la nueva clave al usuario seleccionado y borra su historial.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Procesa una tecla segun el paso del menu de administracion.
 *
 * @param [in] t  Tecla pulsada.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Lee la tarjeta del usuario nuevo en `AP_ADD_TARJETA`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Accion de entrada de `ACCESO`.
 *
 * @details
 * Cuenta el uso, inicia las lecturas y concede `T_APERTURA_MS` para abrir.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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
/**
 * @brief Accion de salida de `ACCESO`: detiene las lecturas.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirAcceso() { monitoreo.detenerLecturas(); }

/**
 * @brief Accion de entrada de `CAMBIO_CLAVE`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarCambioClave() {
  detenerTimeout();
  limpiarBuf();
  pasoCambio = 0;
  decir("Cambie su clave");
  iniciarTimeout(T_CAMBIO_MS);
}
/**
 * @brief Accion de salida de `CAMBIO_CLAVE`: borra claves temporales.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirCambioClave() {
  limpiarBuf();
  memset(claveNueva, 0, sizeof(claveNueva));
}

/**
 * @brief Procesa la clave nueva en dos pasos: captura y confirmacion.
 *
 * @details
 * Rechaza claves repetidas, desplaza el historial y guarda en la EEPROM.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Accion de entrada de `MONITOR`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarMonitor()  { detenerTimeout(); monitoreo.entrarMonitor(); }
/**
 * @brief Accion de salida de `MONITOR`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirMonitor()   { monitoreo.salirMonitor(); }
/**
 * @brief Accion de entrada de `PMV_ALTO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarPmvAlto()  { monitoreo.entrarPmvAlto(); }
/**
 * @brief Accion de salida de `PMV_ALTO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirPmvAlto()   { monitoreo.salirPmvAlto(); }
/**
 * @brief Accion de entrada de `PMV_BAJO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarPmvBajo()  { monitoreo.entrarPmvBajo(); }
/**
 * @brief Accion de salida de `PMV_BAJO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirPmvBajo()   { monitoreo.salirPmvBajo(); }

/**
 * @brief Accion de entrada de `ALARMA`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarAlarma() {
  detenerTimeout();
  monitoreo.reiniciar();
  if (!alarmaPorTemp()) iniciarTimeout(T_ALARMA_MS);
  Serial.print(F("ALARMA,"));
  Serial.println(textoCausa());
}

/**
 * @brief Accion de entrada de `BLOQUEO`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void entrarBloqueo() {
  detenerTimeout();
  iniciarTimeout(T_BLOQUEO_MS);
}
/**
 * @brief Accion de salida de `BLOQUEO`: restablece intentos y causa.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
void salirBloqueo() {
  intentos = 0;
  causa = CAUSA_NINGUNA;
}

/**
 * @brief Genera la entrada de la maquina segun el estado actual.
 *
 * @details
 * Atiende teclado, tarjeta, puerta y temporizadores, y asigna `entrada`.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Declara las transiciones y acciones de la maquina de estados.
 *
 * @details
 * Registra `NUM_TRANSICIONES` transiciones, las acciones de entrada y
 * salida, y fija `INICIO` como estado inicial.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Inicializa puertos, EEPROM, RFID, servo, sensores, LCD y la maquina.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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

/**
 * @brief Ciclo principal cooperativo.
 *
 * @details
 * Atiende temporizadores, servo y puerta, genera la entrada y avanza la
 * maquina.
 *
 * @par Parameters
 *	None.
 *
 * @par Returns
 *	Nothing.
 */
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