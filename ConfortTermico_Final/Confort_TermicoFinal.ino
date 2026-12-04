/**
 * @file Confort_TermicoFinal.ino
 * @brief Control de acceso (RFID + clave) y confort térmico (PMV, ISO 7730) con Arduino Mega 2560.
 * @version 9.0
 * @date 2026
 * @author Juan Sebastián Urrea Piedrahita, Andres Santiago Castillo Riascos, Daniel Alejandro Cometa - Arquitectura Computacional, Universidad del Cauca
 *
 * @mainpage Sistema de control de acceso y confort térmico
 *
 * @section descripcion Descripción
 * El sistema controla el ingreso a un salón y regula su confort térmico:
 * 1. El usuario acerca su tarjeta RFID.
 * 2. Escribe su clave de 4 dígitos en el teclado (se ve como `****`).
 * 3. Si la clave es correcta se enciende el LED verde y suena el buzzer: la
 *    puerta queda autorizada. Con 3 claves incorrectas el sistema se bloquea 30 s.
 * 4. El sensor Hall detecta la puerta (se simula pasando un imán). Si se abre
 *    después de tarjeta y clave es un ingreso autorizado; si se abre sin ellas,
 *    es intrusión y suena la ALARMA.
 * 5. Dentro, el sistema mide temperatura, humedad y luz cada segundo y calcula
 *    el PMV (voto medio previsto: -3 mucho frío, 0 neutro, +3 mucho calor).
 * 6. Según el PMV, el servo de la rejilla y el ventilador:
 *    - PMV normal (-0.3 a +0.3): servo en 0°.
 *    - PMV > +0.3: servo a +90° y ventilador encendido.
 *    - PMV < -0.3: servo a -90°.
 *    - Temperatura > 30 °C en tres lecturas seguidas: ALARMA.
 * 7. El administrador puede crear, modificar (cambiar la clave) y borrar usuarios.
 * @section arquitectura Arquitectura del programa
 * - Máquina de estados con la librería StateMachineLib (::maquina). Los 11
 *   estados (::Estado) y sus transiciones se registran en configurarMaquina().
 *   La variable ::estado guarda el estado actual.
 * - Todo cambio de estado pasa por cambiarEstado(): pide la transición
 *   (::estadoPedido) y maquina.Update() la ejecuta. La librería llama a la
 *   acción de salida (salirDelEstado()) y a la de entrada (entrarAlEstado()).
 * - Tareas no bloqueantes con la librería AsyncTaskLib (sensores, parpadeo,
 *   mensaje, servo y prueba del relé). atenderTareas() llama a Update() de cada una.
 * - El Timer1 interrumpe cada 1 ms. La rutina de interrupción (ISR) lleva el
 *   reloj del sistema (::ticksMs, tiempoMs()) y lee el sensor Hall con antirrebote.
 * - Pantalla: LCD con la librería LiquidCrystal de Adafruit, manejada por
 *   LiquidMenu (una pantalla de dos líneas). mostrar() cambia el texto y redibuja.
 * - loop() primero atiende las tareas y después llama a la función atender...()
 *   del estado actual. No se usa delay(): el Arduino nunca se queda "congelado".
 * - Los usuarios se guardan en la EEPROM y no se pierden al apagar.
 *
 * @dot
 * digraph Flujo {
 *   rankdir=TB; node [shape=box, style=rounded, fontname=Helvetica, fontsize=10];
 *   setup [label="setup()\npines, Serial, SPI, RFID, LCD, EEPROM,\nservo a 0°, calibración Hall,\nconfigurarTimer1(), configurarMaquina(),\nprueba del relé"];
 *   isr [shape=box, style="rounded,filled", fillcolor="#f8cecc", label="ISR TIMER1_COMPB_vect (cada 1 ms)\nticksMs++ (reloj del sistema),\nlee el sensor Hall con antirrebote"];
 *   tareas [label="atenderTareas()\nUpdate() de cada AsyncTask:\nsensores, parpadeo, mensaje, servo, relé"];
 *   msg [shape=diamond, label="¿mensaje\nen pantalla?"];
 *   estado [label="switch (estado)\natender...() del estado actual\ncambiarEstado() -> maquina.Update()"];
 *   setup -> tareas -> msg;
 *   isr -> estado [style=dashed, label="tiempoMs(), puerta"];
 *   msg -> tareas [label="sí"];
 *   msg -> estado [label="no"];
 *   estado -> tareas [label="siguiente vuelta de loop()"];
 * }
 * @enddot
 *
 * @section estados_sec Máquina de estados
 * | Estado            | Qué hace                                                     |
 * |-------------------|--------------------------------------------------------------|
 * | ESPERANDO_TARJETA | Espera una tarjeta RFID. Vigila la puerta.                   |
 * | ESPERANDO_CLAVE   | Pide la clave de 4 dígitos. Vigila la puerta.                |
 * | BLOQUEADO         | 30 s con LED rojo, pitido y cuenta regresiva. Vigila la puerta. |
 * | MONITOREO         | Lee sensores, calcula el PMV y decide si climatizar.         |
 * | VENTILADOR_ACTIVO | Ventilador encendido y servo a +90° (PMV alto).              |
 * | SERVO_ACTIVO      | Servo a -90° (PMV bajo).                                     |
 * | ALARMA            | Intrusión o temperatura alta: buzzer y LED rojo.             |
 * | REGISTRO_TARJETA  | (Administrador) espera la tarjeta nueva.                     |
 * | REGISTRO_CLAVE    | (Administrador) pide la clave del usuario nuevo.             |
 * | BORRAR_USUARIO    | (Administrador) elige un usuario y lo borra.                 |
 * | CAMBIAR_CLAVE     | (Administrador) elige un usuario y le cambia la clave.       |
 *
 * @dot
 * digraph Estados {
 *   rankdir=LR; compound=true; newrank=true; nodesep=0.5; ranksep=1.0;
 *   node [shape=ellipse, fontname=Helvetica, fontsize=10];
 *   edge [fontname=Helvetica, fontsize=8];
 *   subgraph cluster_vig { label="Puerta vigilada: si se abre, ALARMA por intrusión"; style="dashed,rounded"; color="#b85450"; fontcolor="#b85450";
 *     T [label="ESPERANDO_TARJETA"]; C [label="ESPERANDO_CLAVE"]; B [label="BLOQUEADO"]; }
 *   subgraph cluster_ses { label="Sesión iniciada: la tecla D cierra la sesión"; style="dashed,rounded"; color="#555555";
 *     M [label="MONITOREO"]; V [label="VENTILADOR_ACTIVO"]; S [label="SERVO_ACTIVO"]; }
 *   A [label="ALARMA"]; RT [label="REGISTRO_TARJETA"]; RC [label="REGISTRO_CLAVE"];
 *   BU [label="BORRAR_USUARIO"]; CC [label="CAMBIAR_CLAVE"];
 *   { rank=same; C; B; } { rank=same; V; S; } { rank=same; RT; RC; BU; CC; }
 *   T -> T [label="tarjeta no autorizada"];
 *   T -> C [label="tarjeta registrada"];
 *   C -> M [label="clave correcta"];
 *   C -> B [label="3 claves incorrectas"];
 *   C -> T [label="tecla D"];
 *   B -> T [label="pasan 30 s"];
 *   M -> V [label="PMV > 0.3 (servo +90°)"];
 *   M -> S [label="PMV < -0.3 (servo -90°)"];
 *   V -> M [label="PMV <= 0.3 (servo 0°)"];
 *   S -> M [label="PMV >= -0.3 (servo 0°)"];
 *   M -> RT [label="tecla A (admin)"];
 *   RT -> RC [label="tarjeta nueva"];
 *   RT -> M [label="tecla D"];
 *   RC -> M [label="clave guardada o D"];
 *   M -> BU [label="tecla B (admin)"];
 *   BU -> M [label="borrado o D"];
 *   M -> CC [label="tecla C (admin)"];
 *   CC -> M [label="clave cambiada o D"];
 *   M -> T [ltail=cluster_ses, label="tecla D", constraint=false];
 *   edge [color="#b85450", fontcolor="#b85450"];
 *   B -> A [ltail=cluster_vig, label="intrusión (Hall)"];
 *   M -> A [label="3 lecturas > 30 °C"];
 *   V -> A [label="3 lecturas > 30 °C"];
 *   A -> T [label="tecla #, o sola a los 3 s (intrusión)"];
 *   A -> B [label="si interrumpió un bloqueo", constraint=false];
 * }
 * @enddot
 *
 * @section hardware Conexiones (Arduino Mega 2560)
 * | Componente                | Pines                                        |
 * |---------------------------|----------------------------------------------|
 * | LCD 16x2                  | RS 12, E 11, D4 5, D5 4, D6 3, D7 2          |
 * | Teclado 4x4               | Filas 30, 32, 34, 36; columnas 38, 40, 42, 44 |
 * | Lector RFID RC522 (SPI)   | SDA 53, RST 49, SCK 52, MOSI 51, MISO 50 (3.3 V) |
 * | DHT11                     | DATA 6                                       |
 * | LM35                      | A0                                           |
 * | Fotorresistencia (módulo) | A1                                           |
 * | Sensor Hall (módulo)      | D0 al pin 22 (A0 del módulo sin conectar)    |
 * | LED RGB cátodo común      | R 24, G 26, B 28                             |
 * | Buzzer                    | 23                                           |
 * | Relé del ventilador       | IN 25; ventilador por COM y NO               |
 * | Servo de la rejilla       | Señal 8 (0° normal, +90° calor, -90° frío)   |
 *
 * @section pmv_sec Cálculo del PMV
 * Se usa el modelo de Fanger de la norma ISO 7730 (calcularPMV()):
 * - Temperatura del aire: DHT11 (si falla, LM35).
 * - Temperatura radiante: LM35, promedio de 16 lecturas.
 * - Humedad: DHT11 (si falla, 50 %).
 * - Actividad 1.0 met, ropa 0.8 clo, aire a 0.3 m/s (::ACTIVIDAD_MET, ::ROPA_CLO, ::VELOCIDAD_AIRE).
 * - Con luz fuerte (sol) se suma ::AJUSTE_SOL al PMV.
 *
 * Rango de confort: de ::LIMITE_PMV_BAJO (-0.3) a ::LIMITE_PMV_ALTO (+0.3),
 * entre las categorías A (±0.2) y B (±0.5) de la ISO 7730. Con 50 % de humedad
 * el ventilador y el servo a +90° se activan desde unos 26.3 °C y el servo a -90° por debajo de 24.6 °C.
 * No se climatiza con la puerta abierta ni con poca luz (modo ahorro).
 *
 * @section tareas_sec Tareas (AsyncTaskLib) e interrupción del Timer1
 * | Tarea                          | Periodo              | Función que la ejecuta | Qué hace                                  |
 * |--------------------------------|----------------------|------------------------|-------------------------------------------|
 * | Sensor Hall                    | 1 ms (en la ISR)     | TIMER1_COMPB_vect      | Antirrebote de 50 ms; detecta la apertura |
 * | ::asyncSensores                | 1 s, periódica       | tareaSensores()        | Sensores y PMV (DHT11 cada 2 s)           |
 * | ::asyncParpadeo                | 250 a 500 ms, periódica | cambiarParpadeo()   | Parpadeo de los LED y pitido del bloqueo  |
 * | ::asyncMensaje                 | 1.5 a 3 s, una vez   | finMensaje()           | Quita el mensaje temporal del LCD         |
 * | ::asyncServo                   | 0.7 s, una vez       | soltarServo()          | Suelta el servo después de moverlo        |
 * | ::asyncPruebaRele              | 2 s, una vez         | finPruebaRele()        | Termina la prueba del ventilador          |
 *
 * Las tareas son objetos AsyncTask: periódicas (AutoReset) o de una sola vez.
 * Timer1 en modo CTC, preescalador 64, OCR1A = 249: 16 MHz / 64 / 250 = 1 kHz.
 * Se usa la comparación B porque la librería Servo define la interrupción de la
 * comparación A del Timer1 (con un solo servo usa el Timer5).
 *
 * @section uso Uso
 * - Encender la placa con el imán pegado al sensor Hall (puerta cerrada): así se calibra.
 * - Si el servo gira al lado contrario: intercambiar ::SERVO_CALOR y ::SERVO_FRIO.
 * - Al encender, el ventilador gira 2 s como prueba del relé.
 * - Administrador de fábrica: tarjeta 50025CFA, clave 1234.
 * - Después de tarjeta y clave, pasar el imán por el sensor Hall = puerta abierta autorizada.
 * - En MONITOREO: D cierra la sesión. Solo el administrador:
 *   A crea un usuario (tarjeta y clave), B borra un usuario (número 2 en adelante)
 *   y C cambia la clave de un usuario (número 1 en adelante).
 * - En ALARMA: # la apaga. La de intrusión se apaga sola a los 3 s si la puerta está cerrada.
 * - Monitor serie a 9600 baudios: lecturas, PMV, estado de la puerta y UID de las tarjetas.
 * @section pruebas Plan de pruebas
 * | #  | Prueba                                   | Resultado esperado                              |
 * |----|------------------------------------------|-------------------------------------------------|
 * | 1  | Encender la placa                        | Ventilador 2 s; LCD "Acerque su tarjeta RFID"   |
 * | 2  | Tarjeta no registrada                    | "Tarjeta NO autorizada", LED rojo 2 s           |
 * | 3  | Tarjeta del administrador y clave 1234   | LED verde, buzzer, "OK Admin A:Crear"           |
 * | 4  | Clave incorrecta                         | "CLAVE INCORRECTA Intento 1/3"                  |
 * | 5  | Tres claves incorrectas                  | BLOQUEADO con cuenta regresiva de 30 s          |
 * | 6  | Abrir la puerta durante el bloqueo       | "ALR INTRUSION 3s"; luego sigue el bloqueo      |
 * | 7  | Pasar un imán esperando tarjeta          | "ALR INTRUSION", se apaga sola a los 3 s        |
 * | 8  | Calentar el sensor (PMV > 0.3)           | Ventilador ON y servo +90°, "PMV ALTO! FAN ON"  |
 * | 9  | Dejar enfriar (PMV <= 0.3)               | Ventilador OFF y servo 0° en la siguiente lectura |
 * | 10 | Enfriar el sensor (PMV < -0.3)           | Servo -90°, "PMV BAJO! SERVO"                   |
 * | 11 | Más de 30 °C en tres lecturas            | "ALR TEMP ALTA", se apaga con #                 |
 * | 12 | Administrador: A, tarjeta nueva, clave   | "Tarjeta guardada"; persiste al reiniciar       |
 * | 13 | Desconectar el DHT11                     | Sigue con el LM35 y 50 % de humedad             |
 * | 14 | Pasar el imán después de tarjeta y clave | "Puerta abierta / Ingreso autoriz.", sin alarma |
 * | 15 | Administrador: C, número, clave nueva    | "Clave cambiada"; el usuario entra con la nueva |
 * | 16 | Administrador: B, número, #              | "Usuario borrado"; su tarjeta ya no entra       |
 *
 * @section historial Historial de versiones
 * - 1.0: versión inicial con tabla de PMV y límites de -1.0 a 1.0.
 * - 2.0: PMV con el modelo completo de Fanger; calibración del sensor Hall;
 *        prueba del relé; el ventilador sigue mientras el PMV esté alto.
 * - 3.0: LM35 como temperatura radiante; cuenta regresiva del bloqueo;
 *        alarma por intrusión durante el bloqueo.
 * - 4.0: rango de confort de -0.3 a +0.3.
 * - 5.0: ventilador y servo se revisan en cada lectura; Hall con antirrebote
 *        de 50 ms; intrusión también esperando tarjeta o clave.
 * - 6.0: la alarma de intrusión se apaga sola a los 3 s; PMV cada 1 s;
 *        sin la pausa de 500 ms del DHT11.
 * - 7.0: el servo es la rejilla del clima (0°, +90° con calor, -90° con frío);
 *        la puerta la detecta el sensor Hall; el administrador puede modificar
 *        y borrar usuarios (estados BORRAR_USUARIO y CAMBIAR_CLAVE).
 * @section referencias Referencias
 * - ISO 7730:2005. Ergonomía del ambiente térmico: cálculo de los índices PMV y PPD.
 * - Librerías: StateMachineLib y AsyncTaskLib (Luis Llamas), MFRC522 (Miguel Balboa),
 *   Keypad (Mark Stanley), LiquidCrystal (Adafruit), LiquidMenu (Vasil Kalchev),
 *   DHT sensor library (Adafruit), Servo, SPI y EEPROM.
 */

#include <StateMachineLib.h>         // Máquina de estados (Luis Llamas)
#include <AsyncTaskLib.h>            // Tareas no bloqueantes (Luis Llamas)
#include <SPI.h>
#include <MFRC522.h>                 // Lector RFID (Miguel Balboa)
#include <Keypad.h>                  // Teclado 4x4 (Mark Stanley)
#include <Adafruit_LiquidCrystal.h>  // LCD 16x2 (Adafruit)
#include <LiquidMenu.h>              // Pantallas del LCD (Vasil Kalchev)
#include <DHT.h>                     // DHT11 (Adafruit DHT sensor library)
#include <Servo.h>                   // Servo: en ESP32 lo da ServoESP32; en el Mega, la librería Servo de Arduino
#include <EEPROM.h>

// =====================================================================
// 1. PINES (a qué pin del Arduino está conectado cada componente)
// =====================================================================

/**
 * @defgroup config Configuración y pines
 * @brief Pines del Arduino Mega y ajustes del hardware.
 * @{
 */

const int LED_ROJO  = 24;   ///< LED RGB, color rojo
const int LED_VERDE = 26;   ///< LED RGB, color verde
const int LED_AZUL  = 28;   ///< LED RGB, color azul

/// Nivel que enciende el LED. El LED RGB es de cátodo común: HIGH enciende.
/// Si fuera de ánodo común, se intercambian este valor y ::LED_APAGADO.
const int LED_ENCENDIDO = HIGH;
const int LED_APAGADO   = LOW;    ///< Nivel que apaga el LED

const int PIN_BUZZER = 23;     ///< Buzzer
const int PIN_HALL   = 22;     ///< Sensor Hall (salida D0 del módulo): puerta abierta o cerrada
const int PIN_RELE   = 25;     ///< Entrada IN del relé del ventilador
const int PIN_SERVO  = 8;      ///< Señal del servo de la rejilla del clima
const int PIN_DHT11    = 6;    ///< Sensor de temperatura y humedad DHT11
const int PIN_LM35   = A0;     ///< LM35: temperatura radiante y respaldo del DHT11
const int PIN_LDR    = A1;     ///< Sensor de luz (fotorresistencia)
const int PIN_RFID_SDA = 53;   ///< SDA (SS) del lector RC522
const int PIN_RFID_RST = 49;   ///< RST del lector RC522

/// true: al encender, el nivel que tenga el sensor Hall se toma como "puerta
/// cerrada". Por eso hay que encender la placa con el imán pegado al sensor.
const bool CALIBRAR_HALL = true;
int hallPuertaCerrada = HIGH;                 ///< Nivel del Hall con la puerta cerrada (se mide en setup())
const unsigned long TIEMPO_ANTIREBOTE = 50;   ///< ms que debe durar un cambio del Hall para contarlo

/// Nivel que enciende el relé. Los módulos azules suelen activarse con LOW y
/// el relé Keyes con HIGH. Si el ventilador hace lo contrario, cambie este valor.
const int RELE_ENCENDIDO = HIGH;
const int RELE_APAGADO = (RELE_ENCENDIDO == HIGH) ? LOW : HIGH;   ///< Nivel que apaga el relé

/// false si NO hay sensor Hall conectado (o para pruebas): la puerta se
/// considera siempre cerrada y sí se climatiza.
const bool USAR_SENSOR_PUERTA = true;

/** @} */

// =====================================================================
// 2. OBJETOS (uno por cada componente que usa una librería)
// =====================================================================

/**
 * @defgroup objetos Objetos de hardware
 * @brief Un objeto por cada componente que usa una librería.
 * @{
 */

DHT sensorDHT11(PIN_DHT11, DHT11);                ///< DHT11 (librería DHT de Adafruit)
MFRC522 lectorRFID(PIN_RFID_SDA, PIN_RFID_RST);   ///< Lector RFID RC522
Servo servomotor;                                 ///< Servo de la rejilla del clima
Adafruit_LiquidCrystal pantalla(12, 11, 5, 4, 3, 2);   ///< LCD 16x2: RS, E, D4, D5, D6, D7

char textoLinea1[17] = "";                        ///< Texto de la fila 1 del LCD (16 caracteres)
char textoLinea2[17] = "";                        ///< Texto de la fila 2 del LCD (16 caracteres)
LiquidLine lineaSuperior(0, 0, textoLinea1);      ///< Fila 1 del LCD (LiquidMenu)
LiquidLine lineaInferior(0, 1, textoLinea2);      ///< Fila 2 del LCD (LiquidMenu)
LiquidScreen pantallaTexto(lineaSuperior, lineaInferior);   ///< Pantalla de dos líneas
LiquidMenu menu(pantalla, pantallaTexto);         ///< Menú que dibuja la pantalla en el LCD

const byte FILAS = 4;      ///< Filas del teclado
const byte COLUMNAS = 4;   ///< Columnas del teclado
/// Distribución de las teclas del teclado 4x4
char teclas[FILAS][COLUMNAS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
byte pinesFilas[FILAS]       = {30, 32, 34, 36};   ///< Pines de las filas
byte pinesColumnas[COLUMNAS] = {38, 40, 42, 44};   ///< Pines de las columnas
Keypad teclado = Keypad(makeKeymap(teclas), pinesFilas, pinesColumnas, FILAS, COLUMNAS);   ///< Teclado 4x4

/** @} */

// =====================================================================
// 3. USUARIOS (se guardan en la EEPROM para que no se borren al apagar)
// =====================================================================

/**
 * @defgroup usuarios Usuarios y EEPROM
 * @brief Tarjetas, claves y límites de confort de cada usuario.
 *
 * Distribución de la EEPROM: byte 0 = marca (::EEPROM_MARCA), byte 1 = cantidad
 * de usuarios, desde el byte 2 = los usuarios (estructura ::Usuario).
 * @{
 */

/**
 * @brief Datos de un usuario, tal como se guardan en la EEPROM.
 *
 * Los dos límites permiten que la misma temperatura active el ventilador
 * para una persona y no para otra.
 */
struct Usuario {
  char uid[15];      ///< UID de la tarjeta en texto hexadecimal (4 bytes = 8 letras, 7 bytes = 14)
  char clave[5];     ///< Clave de 4 dígitos
  char perfil[14];   ///< Nombre del perfil
  float pmvBajo;     ///< Por debajo de este PMV el servo va a -90° (frío)
  float pmvAlto;     ///< Por encima de este PMV se enciende el ventilador (calor)
};

const int MAX_USUARIOS = 10;                 ///< Cuántos usuarios caben en total
const byte EEPROM_MARCA = 0x5E;              ///< Si el byte 0 tiene este valor, la EEPROM ya fue inicializada
const byte EEPROM_MARCA_ANTERIOR = 0x5D;     ///< Marca de la versión 1: se conservan las tarjetas y se corrigen los límites
const float LIMITE_PMV_BAJO = -0.3;          ///< Por debajo: servo a -90° (frío)
const float LIMITE_PMV_ALTO = 0.3;           ///< Por encima: ventilador y servo a +90°. Entre las categorías A (±0.2) y B (±0.5) de la ISO 7730
const unsigned long TIEMPO_MINIMO_ACTUADOR = 4000;  ///< Tiempo mínimo en VENTILADOR_ACTIVO o SERVO_ACTIVO (ms)
const int INDICE_ADMIN = 0;                  ///< El usuario número 0 es el administrador

const int CANTIDAD_INICIAL = 1;              ///< Usuarios de fábrica
/// Usuario de fábrica: solo el administrador. Se escribe en la EEPROM la primera
/// vez y es el único que puede registrar tarjetas nuevas.
const Usuario USUARIOS_INICIALES[CANTIDAD_INICIAL] = {
  // uid         clave   perfil            pmvBajo  pmvAlto
  {"50025CFA",  "1234", "Administrador",   LIMITE_PMV_BAJO, LIMITE_PMV_ALTO}
};

Usuario usuarios[MAX_USUARIOS];   ///< Copia de trabajo de los usuarios en la RAM
int cantidadUsuarios = 0;         ///< Usuarios registrados

int usuarioActual = -1;          ///< Posición del usuario en ::usuarios (-1 = ninguno)
String claveEscrita = "";        ///< Dígitos que la persona lleva escritos
int intentosFallidos = 0;        ///< Claves incorrectas seguidas
String motivoAlarma = "TEMP ALTA";                   ///< Motivo que muestra la pantalla de ALARMA ("INTRUSION" o "TEMP ALTA")
const unsigned long TIEMPO_ALARMA_INTRUSION = 3000;  ///< La alarma de intrusión se quita sola a los 3 s
int ultimoSegundoAlarma = -1;                 ///< Último valor dibujado de la cuenta regresiva de la alarma
unsigned long momentoInicioBloqueo = 0;       ///< Cuándo empezó el bloqueo (sigue aunque haya alarma)
bool alarmaDuranteBloqueo = false;            ///< true si la alarma interrumpió un bloqueo
unsigned long momentoUltimoSegundo = 0;       ///< Última vez que se dibujó la cuenta regresiva del bloqueo
String uidNuevo = "";            ///< UID de la tarjeta que se está registrando
String numeroEscrito = "";       ///< Número de usuario que escribe el administrador
int usuarioElegido = -1;         ///< Usuario elegido para borrar o modificar (-1 = aún no)

/** @} */

// =====================================================================
// 4. SENSORES Y CÁLCULO DEL PMV
// =====================================================================

/**
 * @defgroup sensores Sensores, puerta y PMV
 * @brief DHT11, LM35, fotorresistencia, sensor Hall y cálculo del PMV.
 * @{
 */

const int LUZ_OSCURO = 250;      ///< Luz menor: salón a oscuras, modo ahorro (medido en el laboratorio)
const int LUZ_SOL = 800;         ///< Luz mayor: sol fuerte
const float AJUSTE_SOL = 0.2;    ///< Lo que se suma al PMV con sol fuerte

float temperatura = 0;           ///< Temperatura del aire, °C (DHT11)
float temperaturaRadiante = 0;   ///< Temperatura radiante, °C (LM35)
float humedad = 0;               ///< Humedad relativa, %
int luz = 0;                     ///< Lectura del LDR (0 a 1023)
float pmv = 0;                   ///< Último PMV calculado
int lecturasCalientes = 0;       ///< Lecturas seguidas por encima de 30 °C
bool hayLecturaNueva = false;    ///< true cuando el estado actual aún no revisó la última lectura

const float ACTIVIDAD_MET = 1.0;   ///< Actividad metabólica (met): sentado, trabajo ligero
const float ROPA_CLO = 0.8;        ///< Aislamiento de la ropa (clo): ropa de oficina
const float VELOCIDAD_AIRE = 0.3;  ///< Velocidad del aire (m/s)

/** @} */

// =====================================================================
// 5. ESTADOS Y TEMPORIZADORES
// =====================================================================

/**
 * @defgroup estados Máquina de estados
 * @brief Estados del sistema y cambio entre ellos (ver el diagrama en la página principal).
 * @{
 */

/** @brief Estados del sistema. */
enum Estado {
  ESPERANDO_TARJETA,   ///< Espera una tarjeta RFID
  ESPERANDO_CLAVE,     ///< Pide la clave del usuario
  BLOQUEADO,           ///< Bloqueo de 30 s por 3 claves incorrectas
  MONITOREO,           ///< Sesión iniciada: mide y decide si climatizar
  ALARMA,              ///< Intrusión o temperatura alta
  VENTILADOR_ACTIVO,   ///< Ventilador encendido (PMV alto)
  SERVO_ACTIVO,        ///< Compuerta abierta (PMV bajo)
  REGISTRO_TARJETA,    ///< Espera la tarjeta nueva (administrador)
  REGISTRO_CLAVE,      ///< Pide la clave de 4 dígitos del usuario nuevo
  BORRAR_USUARIO,      ///< (Administrador) elige un usuario y lo borra
  CAMBIAR_CLAVE        ///< (Administrador) elige un usuario y le cambia la clave
};

Estado estado = ESPERANDO_TARJETA;   ///< Estado actual

const int NUM_ESTADOS = 11;          ///< Cantidad de estados de ::Estado
const int NUM_TRANSICIONES = 27;     ///< Transiciones registradas en configurarMaquina()
StateMachine maquina(NUM_ESTADOS, NUM_TRANSICIONES);   ///< Máquina de estados (StateMachineLib)

const int SIN_PEDIDO = -1;           ///< Valor de ::estadoPedido cuando no se pide ningún cambio
int estadoPedido = SIN_PEDIDO;       ///< Estado al que cambiarEstado() pide ir; lo leen las condiciones de las transiciones

const unsigned long TIEMPO_ENTRE_LECTURAS = 1000;   ///< PMV cada 1 s (DHT11 cada 2 s)
const unsigned long TIEMPO_BLOQUEO        = 30000;  ///< Duración del bloqueo (ms)

// Cada variable guarda el valor de tiempoMs() (reloj del Timer1) en un momento
// importante. Para saber cuánto tiempo pasó se calcula: tiempoMs() - momento
unsigned long momentoEntradaEstado = 0;   ///< Cuándo se entró al estado actual

/** @} */

// =====================================================================
// 5b. INTERRUPCIÓN DEL TIMER1 Y TAREAS
// =====================================================================

/**
 * @defgroup tareas Tareas (AsyncTaskLib) e interrupción del Timer1
 * @brief Las tareas son objetos AsyncTask; el Timer1 interrumpe cada 1 ms para
 *        llevar el reloj del sistema y leer el sensor Hall.
 *
 * Cada tarea (sensores, parpadeo, mensaje, servo y prueba del relé) es un
 * AsyncTask: periódica (AutoReset) o de una sola vez. atenderTareas() llama a
 * su Update() en cada vuelta de loop() y la librería ejecuta la función de la
 * tarea cuando se cumple su tiempo. El programa no usa delay().
 *
 * La interrupción solo cuenta el tiempo y filtra el sensor Hall, así dura
 * microsegundos; el trabajo pesado (LCD, DHT11, monitor serie) se hace en loop().
 *
 * Configuración: Timer1 en modo CTC, preescalador 64, OCR1A = 249:
 * 16 MHz / 64 / 250 = 1000 interrupciones por segundo. Se usa el vector de
 * comparación B (TIMER1_COMPB_vect) porque la librería Servo define el de
 * comparación A; con un solo servo, Servo usa el Timer5 y no toca el Timer1.
 * @{
 */

// Funciones que ejecutan las tareas (definidas en la sección 9)
void tareaSensores();
void cambiarParpadeo();
void finMensaje();
void soltarServo();
void finPruebaRele();

AsyncTask asyncSensores(1000, true, tareaSensores);       ///< Leer sensores y calcular el PMV (cada 1 s, periódica)
AsyncTask asyncParpadeo(500, true, cambiarParpadeo);      ///< Cambiar el LED que parpadea (cada 250 a 500 ms, periódica)
AsyncTask asyncMensaje(2000, false, finMensaje);          ///< Quitar el mensaje temporal del LCD (una vez)
AsyncTask asyncServo(700, false, soltarServo);            ///< Soltar el servo después de moverlo (una vez)
AsyncTask asyncPruebaRele(2000, false, finPruebaRele);    ///< Terminar la prueba del relé al encender (una vez)

volatile unsigned long ticksMs = 0;       ///< ms desde el arranque, contados por la ISR

volatile bool puertaAbiertaFiltrada = false;  ///< Estado de la puerta ya filtrado (lo actualiza la ISR)
volatile bool puertaSeAbrio = false;          ///< La ISR lo pone en true cuando la puerta se abre
volatile bool cambioPuertaPendiente = false;  ///< La ISR avisa a loop() que informe el cambio por serie
volatile bool puertaCandidata = false;        ///< Última lectura del Hall, aún sin confirmar
volatile unsigned int msPuertaEstable = 0;    ///< ms que lleva estable la lectura del Hall

/**
 * @brief Interrupción del Timer1 (comparación B), cada 1 ms.
 *
 * 1. Suma 1 a ::ticksMs (reloj del sistema).
 * 2. Lee el sensor Hall: la puerta cambia de estado solo si la lectura se
 *    mantiene ::TIEMPO_ANTIREBOTE ms seguidos. Al abrirse marca ::puertaSeAbrio.
 */
ISR(TIMER1_COMPB_vect) {
  ticksMs++;

  bool lectura = digitalRead(PIN_HALL) != hallPuertaCerrada;   // imán lejos = abierta
  if (lectura != puertaCandidata) {
    puertaCandidata = lectura;
    msPuertaEstable = 0;
  } else if (msPuertaEstable < TIEMPO_ANTIREBOTE) {
    msPuertaEstable++;
    if (msPuertaEstable == TIEMPO_ANTIREBOTE && puertaAbiertaFiltrada != puertaCandidata) {
      puertaAbiertaFiltrada = puertaCandidata;
      if (puertaAbiertaFiltrada) puertaSeAbrio = true;   // lo revisan los estados vigilados
      cambioPuertaPendiente = true;
    }
  }
}

/**
 * @brief Configura el Timer1 para interrumpir cada 1 ms (1 kHz).
 *
 * Modo CTC (WGM12), preescalador 64 (CS11 y CS10), OCR1A = OCR1B = 249.
 * Habilita solo la interrupción de comparación B (OCIE1B).
 */
void configurarTimer1() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 249;                                         // TOP: 250 cuentas = 1 ms
  OCR1B = 249;                                         // la comparación B coincide con el TOP
  TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);   // CTC, preescalador 64
  TIMSK1 |= (1 << OCIE1B);                             // interrupción de comparación B
  interrupts();
}

/**
 * @brief Tiempo desde el arranque, contado por la interrupción (reemplaza a millis()).
 * @return Milisegundos
 */
unsigned long tiempoMs() {
  noInterrupts();                // ticksMs tiene 4 bytes: se lee sin que la ISR lo cambie a medias
  unsigned long t = ticksMs;
  interrupts();
  return t;
}

/**
 * @brief Empieza (o reinicia) a contar una tarea con un periodo nuevo.
 *
 * Que sea periódica o de una sola vez lo define su declaración (AutoReset).
 * @param tarea   Tarea (objeto AsyncTask)
 * @param periodo ms hasta que se cumpla
 */
void iniciarTarea(AsyncTask &tarea, unsigned long periodo) {
  tarea.Stop();
  tarea.SetIntervalMillis(periodo);
  tarea.Start();
}

/** @} */

/**
 * @defgroup actuadores Pantalla, LED, buzzer, relé y servo
 * @brief Salidas del sistema.
 * @{
 */

bool mensajeActivo = false;              ///< true mientras hay un mensaje temporal en el LCD

bool parpadeoActivo = false;             ///< true si hay un LED parpadeando
int ledQueParpadea = LED_ROJO;           ///< LED que parpadea

// Servo del clima (rejilla). La posición central del servo (90 en el código)
// es su "0 grados": desde ahí se mueve +90° con calor y -90° con frío.
//   PMV normal -> 0°    (write 90)
//   PMV alto   -> +90°  (write 180), junto con el ventilador
//   PMV bajo   -> -90°  (write 0)
// Si el servo gira al lado contrario del esperado, intercambie SERVO_CALOR y SERVO_FRIO.
const int SERVO_NEUTRO = 90;    ///< 0°: PMV dentro del rango
const int SERVO_CALOR = 180;    ///< +90°: PMV alto
const int SERVO_FRIO = 0;       ///< -90°: PMV bajo
const unsigned long TIEMPO_SOLTAR_SERVO = 700;   ///< ms que se espera antes de soltar el servo (detach)
int posicionServo = SERVO_NEUTRO;                ///< Última posición enviada al servo
bool servoPorSoltar = false;                     ///< true si hay que soltar el servo pronto

/** @} */

// =====================================================================
// 6. FUNCIONES PARA PANTALLA, LEDS Y SENSORES
// =====================================================================

/** @addtogroup actuadores
 *  @{
 */

/**
 * @brief Escribe dos líneas en el LCD (borra la pantalla antes).
 *
 * Copia los textos en ::textoLinea1 y ::textoLinea2 (máximo 16 caracteres,
 * lo que cabe en el LCD) y LiquidMenu redibuja la pantalla.
 * @param linea1 Texto de la fila 1
 * @param linea2 Texto de la fila 2
 */
void mostrar(String linea1, String linea2) {
  linea1.toCharArray(textoLinea1, sizeof(textoLinea1));
  linea2.toCharArray(textoLinea2, sizeof(textoLinea2));
  menu.update();
}

/**
 * @brief Muestra un mensaje temporal.
 *
 * Mientras dura, loop() no atiende teclas ni tarjetas para que se alcance a leer.
 * La tarea ::asyncMensaje avisa cuando termina y finMensaje() lo quita.
 * @param linea1       Texto de la fila 1
 * @param linea2       Texto de la fila 2
 * @param milisegundos Duración del mensaje
 */
void mostrarMensaje(String linea1, String linea2, unsigned long milisegundos) {
  mostrar(linea1, linea2);
  mensajeActivo = true;
  iniciarTarea(asyncMensaje, milisegundos);   // AsyncTask avisa cuando termina
}

/** @brief Apaga los LED, el buzzer, el ventilador y el parpadeo. */
void apagarTodo() {
  digitalWrite(LED_ROJO, LED_APAGADO);
  digitalWrite(LED_VERDE, LED_APAGADO);
  digitalWrite(LED_AZUL, LED_APAGADO);
  noTone(PIN_BUZZER);
  ventilador(false);
  parpadeoActivo = false;
  asyncParpadeo.Stop();
}

/**
 * @brief Empieza a parpadear un LED: programa la tarea ::asyncParpadeo.
 * @param led       Pin del LED
 * @param intervalo Tiempo encendido y apagado (ms)
 */
void empezarParpadeo(int led, unsigned long intervalo) {
  ledQueParpadea = led;
  parpadeoActivo = true;
  iniciarTarea(asyncParpadeo, intervalo);
}

/** @} */

/** @addtogroup sensores
 *  @{
 */

/**
 * @brief Informa por el monitor serie cada cambio de la puerta.
 *
 * La ISR del Timer1 detecta el cambio y levanta ::cambioPuertaPendiente;
 * el texto se imprime aquí porque Serial no debe usarse dentro de una interrupción.
 */
void informarCambioPuerta() {
  if (!cambioPuertaPendiente) return;
  cambioPuertaPendiente = false;
  Serial.println(String("Puerta: ") + (puertaAbiertaFiltrada ? "ABIERTA" : "CERRADA") +
                 " (DO=" + String(digitalRead(PIN_HALL)) + ")");
}

/**
 * @brief Indica si la puerta está abierta (el imán se alejó del sensor Hall).
 * @return true si está abierta; siempre false si ::USAR_SENSOR_PUERTA es false
 */
bool puertaEstaAbierta() {
  if (!USAR_SENSOR_PUERTA) {
    return false;                          // sin sensor: siempre "cerrada"
  }
  return puertaAbiertaFiltrada;
}

/** @} */

/** @addtogroup actuadores
 *  @{
 */

/**
 * @brief Enciende o apaga el ventilador por el relé.
 * @param encendido true para encender
 */
void ventilador(bool encendido) {
  digitalWrite(PIN_RELE, encendido ? RELE_ENCENDIDO : RELE_APAGADO);
}

/**
 * @brief Mueve el servo del clima a una posición y programa soltarlo.
 *
 * Lo suelta (detach) ::TIEMPO_SOLTAR_SERVO ms después, cuando ya llegó, para
 * que no tiemble ni gaste corriente: lo avisa la tarea ::asyncServo y lo hace soltarServo().
 * @param posicion ::SERVO_NEUTRO, ::SERVO_CALOR o ::SERVO_FRIO
 */
void moverServo(int posicion) {
  servomotor.attach(PIN_SERVO);
  servomotor.write(posicion);
  posicionServo = posicion;
  servoPorSoltar = true;
  iniciarTarea(asyncServo, TIEMPO_SOLTAR_SERVO);
  Serial.println(posicion == SERVO_CALOR ? "Servo: +90 grados (calor)" :
                 posicion == SERVO_FRIO  ? "Servo: -90 grados (frio)" :
                                           "Servo: 0 grados (normal)");
}

/** @} */

/** @addtogroup sensores
 *  @{
 */

/**
 * @brief Voto medio previsto (PMV) con el modelo de Fanger de la norma ISO 7730.
 *
 * Usa ::ACTIVIDAD_MET, ::ROPA_CLO y ::VELOCIDAD_AIRE. La temperatura de la
 * superficie de la ropa se halla por iteración (máximo 150 pasos).
 * @param ta  Temperatura del aire (°C), del DHT11
 * @param tr  Temperatura radiante media (°C), del LM35
 * @param hum Humedad relativa (%)
 * @return PMV: -3 mucho frío, 0 neutro, +3 mucho calor
 */
float calcularPMV(float ta, float tr, float hum) {
  float pa = hum * 10.0 * exp(16.6536 - 4030.183 / (ta + 235.0));  // presión de vapor (Pa)
  float icl = 0.155 * ROPA_CLO;                                    // aislamiento (m2 K/W)
  float m = ACTIVIDAD_MET * 58.15;                                 // calor metabólico (W/m2)
  float fcl = (icl <= 0.078) ? 1.0 + 1.29 * icl : 1.05 + 0.645 * icl;  // área de la ropa
  float hcf = 12.1 * sqrt(VELOCIDAD_AIRE);                         // convección forzada
  float taa = ta + 273.0;
  float tra = tr + 273.0;

  // Temperatura de la superficie de la ropa: se busca por iteración
  float tcla = taa + (35.5 - ta) / (3.5 * icl + 0.1);
  float p1 = icl * fcl;
  float p2 = p1 * 3.96;
  float p3 = p1 * 100.0;
  float p4 = p1 * taa;
  float p5 = 308.7 - 0.028 * m + p2 * pow(tra / 100.0, 4);
  float xn = tcla / 100.0;
  float xf = tcla / 50.0;
  float hc = hcf;
  for (int i = 0; i < 150 && fabs(xn - xf) > 0.00015; i++) {
    xf = (xf + xn) / 2.0;
    float hcn = 2.38 * pow(fabs(100.0 * xf - taa), 0.25);          // convección natural
    hc = (hcf > hcn) ? hcf : hcn;
    xn = (p5 + p4 * hc - p2 * pow(xf, 4)) / (100.0 + p3 * hc);
  }
  float tcl = 100.0 * xn - 273.0;

  // Pérdidas de calor del cuerpo
  float hl1 = 3.05 * 0.001 * (5733.0 - 6.99 * m - pa);            // difusión por la piel
  float hl2 = (m > 58.15) ? 0.42 * (m - 58.15) : 0.0;              // sudor
  float hl3 = 1.7 * 0.00001 * m * (5867.0 - pa);                   // respiración latente
  float hl4 = 0.0014 * m * (34.0 - ta);                            // respiración seca
  float hl5 = 3.96 * fcl * (pow(xn, 4) - pow(tra / 100.0, 4));     // radiación
  float hl6 = fcl * hc * (tcl - ta);                               // convección
  float ts = 0.303 * exp(-0.036 * m) + 0.028;

  return ts * (m - hl1 - hl2 - hl3 - hl4 - hl5 - hl6);
}

/**
 * @brief Lee los sensores, calcula el PMV y actualiza la pantalla.
 *
 * - DHT11 una vez de cada dos llamadas (cada 2 s): no admite lecturas más seguidas.
 * - LM35: promedio de 16 lecturas, con décimas de grado. Si su valor no está
 *   entre 5 y 60 °C (desconectado) se usa la temperatura del aire.
 * - Si el DHT11 falla: temperatura del LM35 y 50 % de humedad.
 * - Con luz fuerte suma ::AJUSTE_SOL al PMV.
 * - Cuenta las lecturas seguidas por encima de 30 °C (::lecturasCalientes).
 * - Informa por el monitor serie y, si no hay mensaje, redibuja el LCD.
 */
void leerSensores() {
  // La librería DHT de Adafruit devuelve NAN si la lectura falla
  // El DHT11 no admite lecturas cada segundo: se lee una vez de cada dos.
  // Entre lecturas se usa su último valor; el LM35 sí se lee siempre.
  static bool tocaDHT = true;
  static float ultimaTemp = 0, ultimaHum = 0;
  static bool ultimaLecturaOk = false;
  if (tocaDHT) {
    ultimaTemp = sensorDHT11.readTemperature();   // lee el sensor
    ultimaHum = sensorDHT11.readHumidity();       // usa la misma lectura
    ultimaLecturaOk = !isnan(ultimaTemp) && !isnan(ultimaHum);
  }
  tocaDHT = !tocaDHT;

  // LM35: promedio de 16 lecturas para tener décimas de grado
  long suma = 0;
  for (int i = 0; i < 16; i++) {
    suma += analogRead(PIN_LM35);
  }
  float lm35 = (suma / 16.0) * 500.0 / 1023.0;   // 10 mV por grado, referencia 5 V
  bool lm35Valido = (lm35 > 5 && lm35 < 60);    // descarta un LM35 desconectado

  float t;
  float h;

  if (ultimaLecturaOk) {
    t = ultimaTemp;
    h = ultimaHum;
  } else {
    // Si el DHT11 falla, usamos el LM35 para la temperatura
    // y suponemos 50 % de humedad
    t = lm35;
    h = 50.0;
  }

  temperatura = t;
  humedad = h;
  temperaturaRadiante = lm35Valido ? lm35 : t;
  luz = analogRead(PIN_LDR);

  pmv = calcularPMV(temperatura, temperaturaRadiante, humedad);
  if (luz > LUZ_SOL) {
    pmv = pmv + AJUSTE_SOL;   // con sol fuerte se siente más calor
  }

  // Contamos lecturas seguidas por encima de 30 °C
  if (temperatura > 30) {
    lecturasCalientes++;
  } else {
    lecturasCalientes = 0;
  }
  hayLecturaNueva = true;

  // Informe por el monitor serie
  String modo = "NORMAL";
  if (luz < LUZ_OSCURO) modo = "AHORRO";
  if (luz > LUZ_SOL) modo = "SOL";
  String puerta = puertaEstaAbierta() ? "ABIERTA" : "CERRADA";
  Serial.println("T:" + String(temperatura, 1) + " Tr:" + String(temperaturaRadiante, 1) +
                 " H:" + String(humedad, 0) +
                 " PMV:" + String(pmv, 2) + " Luz:" + String(luz) +
                 " Modo:" + modo + " Puerta:" + puerta +
                 " (DO=" + String(digitalRead(PIN_HALL)) + ")");

  // Si hay un mensaje en pantalla, no lo tapamos
  if (mensajeActivo) return;

  // Actualizamos la pantalla según el estado
  if (estado == MONITOREO) {
    // La línea 1 siempre muestra PMV y temperatura, aunque la puerta esté abierta
    String linea1 = "PMV:" + String(pmv, 2) + " T:" + String(temperatura, 1);
    String linea2;
    if (puertaEstaAbierta()) {
      linea2 = "PUERTA ABIERTA";            // no se climatiza
    } else if (luz < LUZ_OSCURO) {
      linea2 = "AHORRO Luz:" + String(luz); // salón a oscuras, no se climatiza
    } else {
      String extra = (luz > LUZ_SOL) ? " SOL" : "";
      linea2 = "H:" + String(humedad, 0) + "% L:" + String(luz) + extra;
    }
    mostrar(linea1, linea2);
  } else if (estado == VENTILADOR_ACTIVO) {
    mostrar("PMV ALTO!", "PMV:" + String(pmv, 2) + " FAN ON");
  } else if (estado == SERVO_ACTIVO) {
    mostrar("PMV BAJO!", "PMV:" + String(pmv, 2) + " SERVO");
  }
}

/** @} */

// =====================================================================
// 7. ENTRAR Y SALIR DE UN ESTADO
// =====================================================================
// Cada estado tiene cosas que se hacen UNA sola vez al llegar (entrar)
// y cosas que se deshacen al irse (salir). Todo pasa por cambiarEstado().

/** @addtogroup estados
 *  @{
 */

int segundosDeBloqueo();   // definida más abajo (sección 8)
bool revisarIntrusion();   // definida más abajo (sección 8)
void dibujarAlarma();      // definida más abajo (sección 8)
void borrarUsuario(int i); // definida más abajo (sección 8)
String nombreLibre();      // definida más abajo (sección 8)
void moverServo(int posicion);   // definida más arriba (sección 6)

/**
 * @brief Acciones que se hacen una sola vez al llegar a un estado.
 * @param nuevo Estado al que se entra
 */
void entrarAlEstado(Estado nuevo) {
  switch (nuevo) {

    case ESPERANDO_TARJETA:
      apagarTodo();
      mostrar("Acerque su", "tarjeta RFID");
      break;

    case ESPERANDO_CLAVE:
      claveEscrita = "";
      mostrar("Hola " + String(usuarios[usuarioActual].perfil), "Clave:");
      break;

    case BLOQUEADO:
      apagarTodo();
      empezarParpadeo(LED_ROJO, 500);
      momentoUltimoSegundo = 0;               // fuerza a dibujar la cuenta ya
      mostrar("BLOQUEADO!", "Espere " + String(segundosDeBloqueo()) + " s");
      break;

    case MONITOREO:
      apagarTodo();
      hayLecturaNueva = false;
      iniciarTarea(asyncSensores, TIEMPO_ENTRE_LECTURAS);   // primera lectura en 1 s
      break;

    case ALARMA:
      apagarTodo();
      tone(PIN_BUZZER, 1000);
      empezarParpadeo(LED_ROJO, 300);
      ultimoSegundoAlarma = -1;
      dibujarAlarma();
      break;

    case VENTILADOR_ACTIVO:
      apagarTodo();
      ventilador(true);                    // enciende el ventilador
      moverServo(SERVO_CALOR);             // rejilla a +90°
      empezarParpadeo(LED_ROJO, 300);
      mostrar("PMV ALTO!", "Ventilador ON");
      iniciarTarea(asyncSensores, TIEMPO_ENTRE_LECTURAS);   // primera lectura en 1 s
      break;

    case SERVO_ACTIVO:
      apagarTodo();
      moverServo(SERVO_FRIO);              // rejilla a -90°
      empezarParpadeo(LED_AZUL, 250);
      mostrar("PMV BAJO!", "Servo ON");
      iniciarTarea(asyncSensores, TIEMPO_ENTRE_LECTURAS);   // primera lectura en 1 s
      break;

    case REGISTRO_TARJETA:
      apagarTodo();
      mostrar("Acerque tarjeta", "nueva");
      break;

    case REGISTRO_CLAVE:
      claveEscrita = "";
      mostrar("Clave nueva", "Clave:");
      break;

    case BORRAR_USUARIO:
      numeroEscrito = "";
      usuarioElegido = -1;
      mostrar("Borrar usuario", "Num 2-" + String(cantidadUsuarios) + ":");
      break;

    case CAMBIAR_CLAVE:
      numeroEscrito = "";
      claveEscrita = "";
      usuarioElegido = -1;
      mostrar("Cambiar clave", "Num 1-" + String(cantidadUsuarios) + ":");
      break;
  }
}

/**
 * @brief Acciones que deshacen lo del estado al salir de él.
 * @param viejo Estado del que se sale
 */
void salirDelEstado(Estado viejo) {
  switch (viejo) {

    case ALARMA:
      noTone(PIN_BUZZER);
      lecturasCalientes = 0;
      break;

    case VENTILADOR_ACTIVO:
      ventilador(false);                   // apaga el ventilador
      moverServo(SERVO_NEUTRO);            // rejilla vuelve a 0°
      break;

    case SERVO_ACTIVO:
      moverServo(SERVO_NEUTRO);            // rejilla vuelve a 0°
      break;

    default:
      break;                               // los demás no necesitan limpieza
  }
}

/**
 * @brief Acción de entrada común a todos los estados (la llama la máquina).
 *
 * Guarda el estado, borra ::puertaSeAbrio para que solo cuente lo que pase en
 * el estado nuevo, guarda el momento de entrada y llama a entrarAlEstado().
 * @param nuevo Estado al que se entra
 */
void entrar(Estado nuevo) {
  estado = nuevo;
  puertaSeAbrio = false;           // solo cuenta lo que pase en el estado nuevo
  momentoEntradaEstado = tiempoMs();
  entrarAlEstado(nuevo);
}

/**
 * @brief Registra en ::maquina las transiciones y las acciones de entrada y salida.
 *
 * Cada transición se cumple cuando cambiarEstado() pide su estado de llegada
 * (::estadoPedido). Las transiciones son las del diagrama de la página principal.
 */
void configurarMaquina() {
  // Transiciones: (estado de salida, estado de llegada, condición)
  maquina.AddTransition(ESPERANDO_TARJETA, ESPERANDO_CLAVE,   []() { return estadoPedido == ESPERANDO_CLAVE; });
  maquina.AddTransition(ESPERANDO_TARJETA, ALARMA,            []() { return estadoPedido == ALARMA; });

  maquina.AddTransition(ESPERANDO_CLAVE,   MONITOREO,         []() { return estadoPedido == MONITOREO; });
  maquina.AddTransition(ESPERANDO_CLAVE,   BLOQUEADO,         []() { return estadoPedido == BLOQUEADO; });
  maquina.AddTransition(ESPERANDO_CLAVE,   ESPERANDO_TARJETA, []() { return estadoPedido == ESPERANDO_TARJETA; });
  maquina.AddTransition(ESPERANDO_CLAVE,   ALARMA,            []() { return estadoPedido == ALARMA; });

  maquina.AddTransition(BLOQUEADO,         ESPERANDO_TARJETA, []() { return estadoPedido == ESPERANDO_TARJETA; });
  maquina.AddTransition(BLOQUEADO,         ALARMA,            []() { return estadoPedido == ALARMA; });

  maquina.AddTransition(MONITOREO,         VENTILADOR_ACTIVO, []() { return estadoPedido == VENTILADOR_ACTIVO; });
  maquina.AddTransition(MONITOREO,         SERVO_ACTIVO,      []() { return estadoPedido == SERVO_ACTIVO; });
  maquina.AddTransition(MONITOREO,         ALARMA,            []() { return estadoPedido == ALARMA; });
  maquina.AddTransition(MONITOREO,         ESPERANDO_TARJETA, []() { return estadoPedido == ESPERANDO_TARJETA; });
  maquina.AddTransition(MONITOREO,         REGISTRO_TARJETA,  []() { return estadoPedido == REGISTRO_TARJETA; });
  maquina.AddTransition(MONITOREO,         BORRAR_USUARIO,    []() { return estadoPedido == BORRAR_USUARIO; });
  maquina.AddTransition(MONITOREO,         CAMBIAR_CLAVE,     []() { return estadoPedido == CAMBIAR_CLAVE; });

  maquina.AddTransition(VENTILADOR_ACTIVO, MONITOREO,         []() { return estadoPedido == MONITOREO; });
  maquina.AddTransition(VENTILADOR_ACTIVO, ALARMA,            []() { return estadoPedido == ALARMA; });
  maquina.AddTransition(VENTILADOR_ACTIVO, ESPERANDO_TARJETA, []() { return estadoPedido == ESPERANDO_TARJETA; });

  maquina.AddTransition(SERVO_ACTIVO,      MONITOREO,         []() { return estadoPedido == MONITOREO; });
  maquina.AddTransition(SERVO_ACTIVO,      ESPERANDO_TARJETA, []() { return estadoPedido == ESPERANDO_TARJETA; });

  maquina.AddTransition(ALARMA,            ESPERANDO_TARJETA, []() { return estadoPedido == ESPERANDO_TARJETA; });
  maquina.AddTransition(ALARMA,            BLOQUEADO,         []() { return estadoPedido == BLOQUEADO; });

  maquina.AddTransition(REGISTRO_TARJETA,  REGISTRO_CLAVE,    []() { return estadoPedido == REGISTRO_CLAVE; });
  maquina.AddTransition(REGISTRO_TARJETA,  MONITOREO,         []() { return estadoPedido == MONITOREO; });
  maquina.AddTransition(REGISTRO_CLAVE,    MONITOREO,         []() { return estadoPedido == MONITOREO; });
  maquina.AddTransition(BORRAR_USUARIO,    MONITOREO,         []() { return estadoPedido == MONITOREO; });
  maquina.AddTransition(CAMBIAR_CLAVE,     MONITOREO,         []() { return estadoPedido == MONITOREO; });

  // Acciones al entrar a cada estado
  maquina.SetOnEntering(ESPERANDO_TARJETA, []() { entrar(ESPERANDO_TARJETA); });
  maquina.SetOnEntering(ESPERANDO_CLAVE,   []() { entrar(ESPERANDO_CLAVE); });
  maquina.SetOnEntering(BLOQUEADO,         []() { entrar(BLOQUEADO); });
  maquina.SetOnEntering(MONITOREO,         []() { entrar(MONITOREO); });
  maquina.SetOnEntering(ALARMA,            []() { entrar(ALARMA); });
  maquina.SetOnEntering(VENTILADOR_ACTIVO, []() { entrar(VENTILADOR_ACTIVO); });
  maquina.SetOnEntering(SERVO_ACTIVO,      []() { entrar(SERVO_ACTIVO); });
  maquina.SetOnEntering(REGISTRO_TARJETA,  []() { entrar(REGISTRO_TARJETA); });
  maquina.SetOnEntering(REGISTRO_CLAVE,    []() { entrar(REGISTRO_CLAVE); });
  maquina.SetOnEntering(BORRAR_USUARIO,    []() { entrar(BORRAR_USUARIO); });
  maquina.SetOnEntering(CAMBIAR_CLAVE,     []() { entrar(CAMBIAR_CLAVE); });

  // Acciones al salir (solo los estados que deben deshacer algo)
  maquina.SetOnLeaving(ALARMA,             []() { salirDelEstado(ALARMA); });
  maquina.SetOnLeaving(VENTILADOR_ACTIVO,  []() { salirDelEstado(VENTILADOR_ACTIVO); });
  maquina.SetOnLeaving(SERVO_ACTIVO,       []() { salirDelEstado(SERVO_ACTIVO); });
}

/**
 * @brief Cambia de estado a través de la máquina de estados.
 *
 * Pide el estado nuevo (::estadoPedido) y llama a maquina.Update(): la librería
 * busca la transición que sale del estado actual, ejecuta la acción de salida
 * (salirDelEstado()) y la de entrada (entrar()).
 * @param nuevo Estado al que se pasa
 */
void cambiarEstado(Estado nuevo) {
  estadoPedido = nuevo;
  bool hecho = maquina.Update();
  estadoPedido = SIN_PEDIDO;
  if (!hecho) {
    Serial.println("Transicion no definida: " + String((int)estado) + " -> " + String((int)nuevo));
  }
}

/** @} */

// =====================================================================
// 8. QUÉ HACE CADA ESTADO (se llama una vez por vuelta de loop)
// =====================================================================

/** @addtogroup usuarios
 *  @{
 */

/**
 * @brief Convierte el UID de la tarjeta leída a texto hexadecimal en mayúsculas.
 *
 * Ejemplo: bytes {0x3B, 0xCA, 0xCC, 0x05} dan "3BCACC05".
 * @return UID en texto
 */
String leerUidComoTexto() {
  String uid = "";
  for (byte i = 0; i < lectorRFID.uid.size; i++) {
    if (lectorRFID.uid.uidByte[i] < 0x10) {
      uid = uid + "0";                     // mantiene siempre 2 caracteres por byte
    }
    uid = uid + String(lectorRFID.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();
  return uid;
}

/**
 * @brief Busca un usuario por el UID de su tarjeta.
 * @param uid UID en texto
 * @return Posición en ::usuarios, o -1 si no existe
 */
int buscarUsuario(String uid) {
  for (int i = 0; i < cantidadUsuarios; i++) {
    if (uid == usuarios[i].uid) {
      return i;
    }
  }
  return -1;
}

/**
 * @brief Dirección de la EEPROM donde empieza un usuario.
 * @param i Número del usuario
 * @return Dirección en bytes
 */
int direccionUsuario(int i) {
  return 2 + i * sizeof(Usuario);
}

/**
 * @brief Carga los usuarios de la EEPROM a la RAM (se llama en setup()).
 *
 * - EEPROM nueva: escribe el administrador de fábrica.
 * - EEPROM de la versión 1 (::EEPROM_MARCA_ANTERIOR): conserva tarjetas y claves.
 * - Si algún usuario tiene límites distintos de ::LIMITE_PMV_BAJO y
 *   ::LIMITE_PMV_ALTO, los actualiza sin borrar su tarjeta.
 */
void cargarUsuarios() {
  if (EEPROM.read(0) == EEPROM_MARCA_ANTERIOR) {
    // EEPROM de la versión anterior: se conservan las tarjetas y claves,
    // solo se cambian los límites de confort
    int cantidad = EEPROM.read(1);
    if (cantidad > MAX_USUARIOS) cantidad = MAX_USUARIOS;
    for (int i = 0; i < cantidad; i++) {
      Usuario u;
      EEPROM.get(direccionUsuario(i), u);
      u.pmvBajo = LIMITE_PMV_BAJO;
      u.pmvAlto = LIMITE_PMV_ALTO;
      EEPROM.put(direccionUsuario(i), u);
    }
    EEPROM.write(0, EEPROM_MARCA);
    Serial.println("EEPROM: limites de confort actualizados (" + String(LIMITE_PMV_BAJO, 1) +
                   " a " + String(LIMITE_PMV_ALTO, 1) + ")");
  }
  if (EEPROM.read(0) != EEPROM_MARCA) {
    for (int i = 0; i < CANTIDAD_INICIAL; i++) {
      EEPROM.put(direccionUsuario(i), USUARIOS_INICIALES[i]);
    }
    EEPROM.write(1, CANTIDAD_INICIAL);
    EEPROM.write(0, EEPROM_MARCA);
  }

  cantidadUsuarios = EEPROM.read(1);
  if (cantidadUsuarios > MAX_USUARIOS) {
    cantidadUsuarios = MAX_USUARIOS;       // protección por si la EEPROM tiene basura
  }
  for (int i = 0; i < cantidadUsuarios; i++) {
    EEPROM.get(direccionUsuario(i), usuarios[i]);
    // Todos los usuarios usan los límites de las constantes; si la EEPROM
    // tiene otros (de una versión anterior), se actualizan sin borrar la tarjeta
    if (usuarios[i].pmvBajo != LIMITE_PMV_BAJO || usuarios[i].pmvAlto != LIMITE_PMV_ALTO) {
      usuarios[i].pmvBajo = LIMITE_PMV_BAJO;
      usuarios[i].pmvAlto = LIMITE_PMV_ALTO;
      EEPROM.put(direccionUsuario(i), usuarios[i]);
    }
  }
  Serial.println("Ventilador con PMV > " + String(LIMITE_PMV_ALTO, 1) +
                 ", servo con PMV < " + String(LIMITE_PMV_BAJO, 1));
}

/**
 * @brief Agrega un usuario nuevo y lo guarda en la EEPROM.
 *
 * El perfil se llama "Usuario N" y usa ::LIMITE_PMV_BAJO y ::LIMITE_PMV_ALTO.
 * @param uid   UID de la tarjeta en texto
 * @param clave Clave de 4 dígitos
 */
void guardarUsuarioNuevo(String uid, String clave) {
  Usuario nuevo;
  uid.toCharArray(nuevo.uid, sizeof(nuevo.uid));
  clave.toCharArray(nuevo.clave, sizeof(nuevo.clave));
  String nombre = nombreLibre();   // no repite nombres aunque se hayan borrado usuarios
  nombre.toCharArray(nuevo.perfil, sizeof(nuevo.perfil));
  nuevo.pmvBajo = LIMITE_PMV_BAJO;
  nuevo.pmvAlto = LIMITE_PMV_ALTO;

  usuarios[cantidadUsuarios] = nuevo;
  EEPROM.put(direccionUsuario(cantidadUsuarios), nuevo);
  cantidadUsuarios++;
  EEPROM.write(1, cantidadUsuarios);
}

/**
 * @brief Borra un usuario: corre los siguientes una posición y guarda la EEPROM.
 * @param i Posición del usuario (nunca 0, el administrador)
 */
void borrarUsuario(int i) {
  if (i <= INDICE_ADMIN || i >= cantidadUsuarios) return;
  Serial.println("Usuario borrado: " + String(usuarios[i].perfil) + " (" + String(usuarios[i].uid) + ")");
  for (int j = i; j < cantidadUsuarios - 1; j++) {
    usuarios[j] = usuarios[j + 1];
    EEPROM.put(direccionUsuario(j), usuarios[j]);
  }
  cantidadUsuarios--;
  EEPROM.write(1, cantidadUsuarios);
}

/**
 * @brief Busca un nombre "Usuario N" que no esté en uso.
 * @return Nombre libre, desde "Usuario 2"
 */
String nombreLibre() {
  for (int n = 2; n < 100; n++) {
    String nombre = "Usuario " + String(n);
    bool usado = false;
    for (int i = 0; i < cantidadUsuarios; i++) {
      if (nombre == usuarios[i].perfil) usado = true;
    }
    if (!usado) return nombre;
  }
  return "Usuario";
}

/** @} */

/**
 * @defgroup acciones Acciones de cada estado
 * @brief Funciones atender...() que loop() llama según el estado actual.
 * @{
 */

/**
 * @brief Maneja una tecla mientras se escribe una clave.
 *
 * '*' borra lo escrito; '0' a '9' agrega un dígito (máximo 4, se ven como '*').
 * @param tecla  Tecla presionada
 * @param titulo Texto de la fila 1 que se vuelve a mostrar al borrar
 */
void procesarTeclaClave(char tecla, String titulo) {
  if (tecla == '*') {
    claveEscrita = "";
    mostrar(titulo, "Clave:");
    return;
  }
  if (tecla >= '0' && tecla <= '9' && claveEscrita.length() < 4) {
    claveEscrita = claveEscrita + tecla;
    String asteriscos = "";
    for (unsigned int i = 0; i < claveEscrita.length(); i++) {
      asteriscos = asteriscos + "*";
    }
    mostrar(titulo, "Clave:" + asteriscos);
  }
}

/**
 * @brief ESPERANDO_TARJETA: vigila la puerta y lee el RFID.
 *
 * Tarjeta registrada: pasa a ESPERANDO_CLAVE. Tarjeta desconocida: LED rojo y
 * mensaje "Tarjeta NO autorizada" 2 s.
 */
void atenderEsperandoTarjeta() {
  if (revisarIntrusion()) return;          // puerta abierta sin autorización

  // Si no hay tarjeta nueva, no hacemos nada
  if (!lectorRFID.PICC_IsNewCardPresent()) return;
  if (!lectorRFID.PICC_ReadCardSerial()) return;

  String uid = leerUidComoTexto();
  lectorRFID.PICC_HaltA();                 // le dice a la tarjeta que ya la leímos
  Serial.println("RFID: " + uid);          // útil para registrar tarjetas nuevas

  int posicion = buscarUsuario(uid);
  if (posicion >= 0) {
    usuarioActual = posicion;
    cambiarEstado(ESPERANDO_CLAVE);
  } else {
    // Tarjeta desconocida: LED rojo y mensaje por 2 segundos
    apagarTodo();
    digitalWrite(LED_ROJO, LED_ENCENDIDO);
    mostrarMensaje("Tarjeta NO", "autorizada", 2000);
  }
}

/**
 * @brief ESPERANDO_CLAVE: segundo factor de acceso.
 *
 * - '#': clave correcta pasa a MONITOREO (LED verde y buzzer: puerta
 *   autorizada); incorrecta suma un intento y con 3 pasa a BLOQUEADO.
 * - 'D': cancela y vuelve a ESPERANDO_TARJETA.
 * - '*' y dígitos: ver procesarTeclaClave().
 */
void atenderEsperandoClave() {
  if (revisarIntrusion()) return;          // puerta abierta sin autorización

  char tecla = teclado.getKey();
  if (tecla == NO_KEY) return;             // nadie presionó nada

  if (tecla == 'D') {                      // D = cancelar
    cambiarEstado(ESPERANDO_TARJETA);
    return;
  }

  if (tecla == '#') {                      // # = confirmar la clave
    if (claveEscrita == usuarios[usuarioActual].clave) {
      // Clave correcta: acceso permitido
      intentosFallidos = 0;
      cambiarEstado(MONITOREO);
      digitalWrite(LED_VERDE, LED_ENCENDIDO);
      tone(PIN_BUZZER, 2000, 500);
      Serial.println("Acceso autorizado: ya se puede abrir la puerta");
      if (usuarioActual == INDICE_ADMIN) {
        // El administrador ve las opciones de usuarios
        mostrarMensaje("OK Admin A:Crear", "B:Borrar C:Clave", 3000);
      } else {
        mostrarMensaje("ACCESO OK", usuarios[usuarioActual].perfil, 2000);
      }
    } else {
      // Clave incorrecta
      intentosFallidos++;
      if (intentosFallidos >= 3) {
        momentoInicioBloqueo = tiempoMs();   // el bloqueo empieza ahora
        alarmaDuranteBloqueo = false;
        cambiarEstado(BLOQUEADO);
      } else {
        claveEscrita = "";
        digitalWrite(LED_AZUL, LED_ENCENDIDO);
        mostrarMensaje("CLAVE INCORRECTA", "Intento " + String(intentosFallidos) + "/3", 2000);
      }
    }
    return;
  }

  // Cualquier otra tecla: '*' borra y los dígitos se agregan
  procesarTeclaClave(tecla, "Hola " + String(usuarios[usuarioActual].perfil));
}

/**
 * @brief REGISTRO_TARJETA: espera la tarjeta nueva (solo administrador).
 *
 * Tarjeta nueva: pasa a REGISTRO_CLAVE. Tarjeta ya registrada: aviso.
 * 'D' cancela y vuelve a MONITOREO.
 */
void atenderRegistroTarjeta() {
  if (teclado.getKey() == 'D') {           // D = cancelar y volver al monitoreo
    cambiarEstado(MONITOREO);
    return;
  }

  if (!lectorRFID.PICC_IsNewCardPresent()) return;
  if (!lectorRFID.PICC_ReadCardSerial()) return;

  String uid = leerUidComoTexto();
  lectorRFID.PICC_HaltA();
  Serial.println("RFID (registro): " + uid);

  if (buscarUsuario(uid) >= 0) {
    // Esa tarjeta ya existe: avisamos y seguimos esperando otra
    mostrarMensaje("Tarjeta ya", "registrada", 2000);
  } else {
    uidNuevo = uid;
    cambiarEstado(REGISTRO_CLAVE);
  }
}

/**
 * @brief REGISTRO_CLAVE: pide la clave de 4 dígitos del usuario nuevo.
 *
 * '#' guarda (si tiene 4 dígitos) y vuelve a MONITOREO; 'D' cancela.
 */
void atenderRegistroClave() {
  char tecla = teclado.getKey();
  if (tecla == NO_KEY) return;

  if (tecla == 'D') {                      // D = cancelar y volver al monitoreo
    cambiarEstado(MONITOREO);
    return;
  }

  if (tecla == '#') {                      // # = guardar
    if (claveEscrita.length() != 4) {
      claveEscrita = "";
      mostrarMensaje("La clave debe", "tener 4 digitos", 2000);
      return;
    }
    guardarUsuarioNuevo(uidNuevo, claveEscrita);
    cambiarEstado(MONITOREO);
    digitalWrite(LED_VERDE, LED_ENCENDIDO);
    tone(PIN_BUZZER, 2000, 500);
    mostrarMensaje("Tarjeta guardada", usuarios[cantidadUsuarios - 1].perfil, 2000);
    return;
  }

  procesarTeclaClave(tecla, "Clave nueva");
}

/**
 * @brief Maneja una tecla mientras se escribe un número de usuario.
 *
 * '*' borra; '0' a '9' agrega un dígito (máximo 2).
 * @param tecla  Tecla presionada
 * @param titulo Texto de la fila 1
 * @param rango  Texto del rango permitido, por ejemplo "Num 2-5:"
 */
void procesarTeclaNumero(char tecla, String titulo, String rango) {
  if (tecla == '*') numeroEscrito = "";
  else if (tecla >= '0' && tecla <= '9' && numeroEscrito.length() < 2) numeroEscrito = numeroEscrito + tecla;
  else return;
  mostrar(titulo, rango + numeroEscrito);
}

/**
 * @brief BORRAR_USUARIO: el administrador borra un usuario.
 *
 * 1. Escribe el número del usuario (2 a ::cantidadUsuarios; el 1 es el
 *    administrador y no se puede borrar) y '#'.
 * 2. Confirma con '#'. 'D' cancela en cualquier momento.
 */
void atenderBorrarUsuario() {
  char tecla = teclado.getKey();
  if (tecla == NO_KEY) return;
  if (tecla == 'D') {                      // D = cancelar
    cambiarEstado(MONITOREO);
    return;
  }
  String rango = "Num 2-" + String(cantidadUsuarios) + ":";

  if (usuarioElegido < 0) {                // paso 1: número
    if (tecla != '#') {
      procesarTeclaNumero(tecla, "Borrar usuario", rango);
      return;
    }
    int n = numeroEscrito.toInt();
    numeroEscrito = "";
    if (n < 2 || n > cantidadUsuarios) {
      mostrarMensaje("Numero invalido", rango, 1500);
      return;
    }
    usuarioElegido = n - 1;
    mostrar(String(usuarios[usuarioElegido].perfil), "Borrar? #Si D:No");
    return;
  }

  if (tecla == '#') {                      // paso 2: confirmar
    borrarUsuario(usuarioElegido);
    cambiarEstado(MONITOREO);
    tone(PIN_BUZZER, 2000, 300);
    mostrarMensaje("Usuario", "borrado", 2000);
  }
}

/**
 * @brief CAMBIAR_CLAVE: el administrador cambia la clave de un usuario.
 *
 * 1. Escribe el número del usuario (1 a ::cantidadUsuarios) y '#'.
 * 2. Escribe la clave nueva de 4 dígitos y '#'. 'D' cancela.
 */
void atenderCambiarClave() {
  char tecla = teclado.getKey();
  if (tecla == NO_KEY) return;
  if (tecla == 'D') {                      // D = cancelar
    cambiarEstado(MONITOREO);
    return;
  }
  String rango = "Num 1-" + String(cantidadUsuarios) + ":";

  if (usuarioElegido < 0) {                // paso 1: número
    if (tecla != '#') {
      procesarTeclaNumero(tecla, "Cambiar clave", rango);
      return;
    }
    int n = numeroEscrito.toInt();
    numeroEscrito = "";
    if (n < 1 || n > cantidadUsuarios) {
      mostrarMensaje("Numero invalido", rango, 1500);
      return;
    }
    usuarioElegido = n - 1;
    claveEscrita = "";
    mostrar(String(usuarios[usuarioElegido].perfil), "Clave:");
    return;
  }

  if (tecla == '#') {                      // paso 2: guardar la clave nueva
    if (claveEscrita.length() != 4) {
      claveEscrita = "";
      mostrarMensaje("La clave debe", "tener 4 digitos", 2000);
      return;
    }
    claveEscrita.toCharArray(usuarios[usuarioElegido].clave, sizeof(usuarios[usuarioElegido].clave));
    EEPROM.put(direccionUsuario(usuarioElegido), usuarios[usuarioElegido]);
    cambiarEstado(MONITOREO);
    tone(PIN_BUZZER, 2000, 300);
    mostrarMensaje("Clave cambiada", "", 2000);
    return;
  }
  procesarTeclaClave(tecla, String(usuarios[usuarioElegido].perfil));
}

/**
 * @brief Revisa si hubo intrusión: la puerta se abrió sin tarjeta y clave.
 *
 * Se llama en ESPERANDO_TARJETA, ESPERANDO_CLAVE y BLOQUEADO.
 * @return true si activó la ALARMA por intrusión
 */
bool revisarIntrusion() {
  if (!USAR_SENSOR_PUERTA || !puertaSeAbrio) return false;
  puertaSeAbrio = false;
  motivoAlarma = "INTRUSION";
  alarmaDuranteBloqueo = (estado == BLOQUEADO);
  cambiarEstado(ALARMA);
  return true;
}

/**
 * @brief Segundos que faltan para terminar el bloqueo.
 * @return Segundos, redondeados hacia arriba (0 si ya terminó)
 */
int segundosDeBloqueo() {
  unsigned long pasado = tiempoMs() - momentoInicioBloqueo;
  if (pasado >= TIEMPO_BLOQUEO) return 0;
  return (TIEMPO_BLOQUEO - pasado + 999) / 1000;
}

/**
 * @brief BLOQUEADO: espera 30 s con cuenta regresiva y vigila la puerta.
 *
 * Al terminar borra los intentos y vuelve a ESPERANDO_TARJETA.
 */
void atenderBloqueado() {
  // Durante el bloqueo el sensor Hall vigila la puerta: si se abre, intrusión
  if (revisarIntrusion()) return;

  // Cuando pasan 30 segundos, volvemos a pedir la tarjeta
  if (tiempoMs() - momentoInicioBloqueo >= TIEMPO_BLOQUEO) {
    intentosFallidos = 0;
    alarmaDuranteBloqueo = false;
    cambiarEstado(ESPERANDO_TARJETA);
    return;
  }

  // Cuenta regresiva: se actualiza una vez por segundo
  if (momentoUltimoSegundo == 0 || tiempoMs() - momentoUltimoSegundo >= 1000) {
    momentoUltimoSegundo = tiempoMs();
    mostrar("BLOQUEADO!", "Espere " + String(segundosDeBloqueo()) + " s");
  }
}

/**
 * @brief MONITOREO: decide qué hacer con cada lectura nueva de los sensores.
 *
 * Orden de prioridad:
 * 1. 3 lecturas seguidas > 30 °C: ALARMA "TEMP ALTA".
 * 2. Puerta abierta o poca luz: no se climatiza (lo informa por serie).
 * 3. PMV > pmvAlto: VENTILADOR_ACTIVO. PMV < pmvBajo: SERVO_ACTIVO.
 *
 * Teclas: 'D' cierra la sesión; 'A' (solo administrador) registra una tarjeta.
 */
void atenderMonitoreo() {
  char tecla = teclado.getKey();

  // D cierra la sesión
  if (tecla == 'D') {
    cambiarEstado(ESPERANDO_TARJETA);
    return;
  }

  // A crea, B borra y C modifica usuarios: solo el administrador
  if (tecla == 'A' && usuarioActual == INDICE_ADMIN) {
    if (cantidadUsuarios >= MAX_USUARIOS) {
      mostrarMensaje("Memoria llena", "Max " + String(MAX_USUARIOS) + " usuarios", 2000);
    } else {
      cambiarEstado(REGISTRO_TARJETA);
    }
    return;
  }
  if (tecla == 'B' && usuarioActual == INDICE_ADMIN) {
    if (cantidadUsuarios < 2) {
      mostrarMensaje("No hay usuarios", "para borrar", 2000);
    } else {
      cambiarEstado(BORRAR_USUARIO);
    }
    return;
  }
  if (tecla == 'C' && usuarioActual == INDICE_ADMIN) {
    cambiarEstado(CAMBIAR_CLAVE);
    return;
  }

  // Puerta abierta con sesión iniciada: es un ingreso autorizado, no intrusión
  if (puertaSeAbrio) {
    puertaSeAbrio = false;
    Serial.println("Puerta abierta: ingreso autorizado");
    mostrarMensaje("Puerta abierta", "Ingreso autoriz.", 1500);
    return;
  }

  // Solo decidimos algo cuando hay una lectura nueva de los sensores
  if (!hayLecturaNueva) return;
  hayLecturaNueva = false;

  Usuario u = usuarios[usuarioActual];

  if (lecturasCalientes >= 3) {            // la seguridad se revisa primero
    motivoAlarma = "TEMP ALTA";
    cambiarEstado(ALARMA);
  } else if (puertaEstaAbierta()) {
    // con la puerta abierta no se climatiza
    if (pmv > u.pmvAlto || pmv < u.pmvBajo) Serial.println("PMV fuera de rango, pero la puerta esta abierta: no se climatiza");
  } else if (luz < LUZ_OSCURO) {
    // salón a oscuras: modo ahorro, no se climatiza
    if (pmv > u.pmvAlto || pmv < u.pmvBajo) Serial.println("PMV fuera de rango, pero hay poca luz (modo ahorro): no se climatiza");
  } else if (pmv > u.pmvAlto) {
    cambiarEstado(VENTILADOR_ACTIVO);
  } else if (pmv < u.pmvBajo) {
    cambiarEstado(SERVO_ACTIVO);
  }
}

/**
 * @brief Segundos que le faltan a la alarma de intrusión para quitarse sola.
 * @return Segundos, redondeados hacia arriba (0 si ya pasaron los 3 s)
 */
int segundosDeAlarma() {
  unsigned long pasado = tiempoMs() - momentoEntradaEstado;
  if (pasado >= TIEMPO_ALARMA_INTRUSION) return 0;
  return (TIEMPO_ALARMA_INTRUSION - pasado + 999) / 1000;
}

/**
 * @brief Dibuja la pantalla de alarma.
 *
 * - Intrusión: "ALR INTRUSION 3s" / "# para salir" (o "Cierre la puerta").
 * - Temperatura: "ALR TEMP ALTA" / "# para salir".
 */
void dibujarAlarma() {
  String linea1 = "ALR " + motivoAlarma;
  String linea2 = "# para salir";
  if (motivoAlarma == "INTRUSION") {
    linea1 = linea1 + " " + String(segundosDeAlarma()) + "s";
    if (segundosDeAlarma() == 0 && puertaEstaAbierta()) linea2 = "Cierre la puerta";
  }
  mostrar(linea1, linea2);
}

/**
 * @brief Termina la alarma y avisa en pantalla cómo se quitó.
 *
 * Si la alarma interrumpió un bloqueo que no ha terminado, vuelve a BLOQUEADO
 * con el tiempo que faltaba; si no, vuelve a ESPERANDO_TARJETA.
 * @param automatica true si se quitó sola (3 s), false si fue con '#'
 */
void terminarAlarma(bool automatica) {
  if (alarmaDuranteBloqueo && segundosDeBloqueo() > 0) {
    cambiarEstado(BLOQUEADO);              // el bloqueo sigue con el tiempo que faltaba
  } else {
    alarmaDuranteBloqueo = false;
    intentosFallidos = 0;
    cambiarEstado(ESPERANDO_TARJETA);
  }
  if (automatica) mostrarMensaje("Alarma apagada", "automaticamente", 2000);
  else mostrarMensaje("Alarma apagada", "con la tecla #", 2000);
}

/**
 * @brief ALARMA: cuenta regresiva y salida.
 *
 * - Intrusión: con la puerta cerrada se quita sola a los 3 s o antes con '#'.
 *   Con la puerta abierta sigue y pide cerrarla.
 * - Temperatura alta: solo se quita con '#'.
 */
void atenderAlarma() {
  char tecla = teclado.getKey();
  bool intrusion = (motivoAlarma == "INTRUSION");

  if (intrusion) {
    // Cuenta regresiva en pantalla (se redibuja una vez por segundo)
    int quedan = segundosDeAlarma();
    bool cambioPuerta = (quedan == 0 && puertaEstaAbierta()) != (ultimoSegundoAlarma == -2);
    if (quedan != ultimoSegundoAlarma || cambioPuerta) {
      ultimoSegundoAlarma = (quedan == 0 && puertaEstaAbierta()) ? -2 : quedan;
      dibujarAlarma();
    }
    if (puertaEstaAbierta()) {
      if (tecla == '#') mostrarMensaje("Cierre la", "puerta primero", 1500);
      return;                              // con la puerta abierta la alarma sigue
    }
    if (tecla == '#') {
      terminarAlarma(false);
    } else if (quedan == 0) {
      terminarAlarma(true);                // a los 3 s se quita sola
    }
    return;
  }

  // Alarma de temperatura: solo con #
  if (tecla == '#') terminarAlarma(false);
}

/**
 * @brief VENTILADOR_ACTIVO: ventilador encendido y rejilla a +90° mientras el PMV siga alto.
 *
 * En cada lectura nueva, pasados ::TIEMPO_MINIMO_ACTUADOR ms, vuelve a
 * MONITOREO (se apaga y la rejilla vuelve a 0°) si el PMV ya no supera pmvAlto, si se abrió la
 * puerta o si hay poca luz. 'D' cierra la sesión. Revisa la alarma de temperatura.
 */
void atenderVentilador() {
  // D cierra la sesión de inmediato (salirDelEstado apaga el ventilador)
  if (teclado.getKey() == 'D') {
    cambiarEstado(ESPERANDO_TARJETA);
    return;
  }
  // La seguridad va primero
  if (lecturasCalientes >= 3) {
    motivoAlarma = "TEMP ALTA";
    cambiarEstado(ALARMA);
    return;
  }
  // En cada lectura nueva, pasados 4 s como mínimo: si el PMV
  // ya volvió al rango, se apaga de inmediato
  if (hayLecturaNueva && tiempoMs() - momentoEntradaEstado >= TIEMPO_MINIMO_ACTUADOR) {
    hayLecturaNueva = false;
    bool sigueCalor = pmv > usuarios[usuarioActual].pmvAlto;
    if (!sigueCalor || puertaEstaAbierta() || luz < LUZ_OSCURO) {
      cambiarEstado(MONITOREO);
    }
  }
}

/**
 * @brief SERVO_ACTIVO: rejilla a -90° mientras siga el frío.
 *
 * En cada lectura nueva, pasados ::TIEMPO_MINIMO_ACTUADOR ms, vuelve a
 * MONITOREO (y la rejilla vuelve a 0°) si el PMV ya no está por debajo de
 * pmvBajo, si se abrió la puerta o si hay poca luz. 'D' cierra la sesión.
 */
void atenderServo() {
  if (teclado.getKey() == 'D') {
    cambiarEstado(ESPERANDO_TARJETA);
    return;
  }
  // En cada lectura nueva, pasados 4 s como mínimo: si ya no hace frío la
  // rejilla vuelve a 0°; si sigue el frío se queda en -90° (sin repetir el movimiento)
  if (hayLecturaNueva && tiempoMs() - momentoEntradaEstado >= TIEMPO_MINIMO_ACTUADOR) {
    hayLecturaNueva = false;
    bool sigueFrio = pmv < usuarios[usuarioActual].pmvBajo;
    if (!sigueFrio || puertaEstaAbierta() || luz < LUZ_OSCURO) {
      cambiarEstado(MONITOREO);
    }
  }
}

/** @} */

// =====================================================================
// 9. TAREAS QUE SE REVISAN SIEMPRE (parpadeo, mensajes, sensores)
// =====================================================================

/** @addtogroup tareas
 *  @{
 */

/**
 * @brief Tarea ::asyncParpadeo: cambia el LED que parpadea.
 *
 * En BLOQUEADO, cada vez que el LED se enciende suena un pitido de 1500 Hz.
 */
void cambiarParpadeo() {
  if (!parpadeoActivo) return;

  // Cambiamos el LED: si estaba encendido se apaga y viceversa
  bool estabaEncendido = (digitalRead(ledQueParpadea) == LED_ENCENDIDO);
  if (estabaEncendido) {
    digitalWrite(ledQueParpadea, LED_APAGADO);
  } else {
    digitalWrite(ledQueParpadea, LED_ENCENDIDO);
    // En el bloqueo, cada vez que el LED se enciende suena un pitido
    if (estado == BLOQUEADO) {
      tone(PIN_BUZZER, 1500, 300);
    }
  }
}

/**
 * @brief Tarea ::asyncMensaje: quita el mensaje temporal.
 *
 * Apaga los LED fijos del mensaje y vuelve a dibujar la pantalla del estado.
 */
void finMensaje() {
  if (!mensajeActivo) return;

  // El mensaje terminó: apagamos LEDs y volvemos a la pantalla normal del estado
  mensajeActivo = false;
  digitalWrite(LED_ROJO, LED_APAGADO);
  digitalWrite(LED_VERDE, LED_APAGADO);
  digitalWrite(LED_AZUL, LED_APAGADO);

  if (estado == ESPERANDO_TARJETA) {
    mostrar("Acerque su", "tarjeta RFID");
  } else if (estado == ESPERANDO_CLAVE) {
    mostrar("Hola " + String(usuarios[usuarioActual].perfil), "Clave:");
  } else if (estado == REGISTRO_TARJETA) {
    mostrar("Acerque tarjeta", "nueva");
  } else if (estado == REGISTRO_CLAVE) {
    mostrar("Clave nueva", "Clave:");
  } else if (estado == BORRAR_USUARIO) {
    mostrar("Borrar usuario", "Num 2-" + String(cantidadUsuarios) + ":");
  } else if (estado == CAMBIAR_CLAVE) {
    if (usuarioElegido < 0) mostrar("Cambiar clave", "Num 1-" + String(cantidadUsuarios) + ":");
    else mostrar(String(usuarios[usuarioElegido].perfil), "Clave:");
  } else if (estado == ALARMA) {
    ultimoSegundoAlarma = -1;
    dibujarAlarma();
  } else if (estado == BLOQUEADO) {
    momentoUltimoSegundo = 0;
    mostrar("BLOQUEADO!", "Espere " + String(segundosDeBloqueo()) + " s");
  }
}

/**
 * @brief Tarea ::asyncServo: suelta el servo (detach) después de moverlo.
 *
 * Así alcanza a llegar a su posición y después deja de hacer fuerza.
 */
void soltarServo() {
  if (!servoPorSoltar) return;
  servomotor.detach();
  servoPorSoltar = false;
}

bool pruebaReleActiva = false;       ///< true durante la prueba del relé al encender

/** @brief Tarea ::asyncPruebaRele: apaga el ventilador a los 2 s de encender. */
void finPruebaRele() {
  if (!pruebaReleActiva) return;
  pruebaReleActiva = false;
  if (estado != VENTILADOR_ACTIVO) ventilador(false);
}

/**
 * @brief Tarea ::asyncSensores: lee los sensores cada ::TIEMPO_ENTRE_LECTURAS ms.
 *
 * Solo en MONITOREO, VENTILADOR_ACTIVO y SERVO_ACTIVO (con sesión iniciada).
 */
void tareaSensores() {
  bool debeLeer = (estado == MONITOREO || estado == VENTILADOR_ACTIVO || estado == SERVO_ACTIVO);
  if (debeLeer) leerSensores();
}

/**
 * @brief Despachador: actualiza cada AsyncTask y ejecuta las que ya se cumplieron.
 *
 * Se llama en cada vuelta de loop(). El trabajo de cada tarea (LCD, DHT11,
 * servo, Serial) se hace aquí y no dentro de la interrupción.
 */
void atenderTareas() {
  informarCambioPuerta();
  asyncPruebaRele.Update();
  asyncParpadeo.Update();
  asyncMensaje.Update();
  asyncSensores.Update();
  asyncServo.Update();
}

/** @} */

// =====================================================================
// 10. SETUP Y LOOP
// =====================================================================

/**
 * @defgroup principal Programa principal
 * @brief setup() y loop().
 * @{
 */

/**
 * @brief Inicialización del sistema.
 *
 * Configura los pines (el relé apagado antes de activarlo como salida), Serial,
 * SPI, RFID, LCD (LiquidMenu) y DHT11; carga los usuarios; deja el servo en 0°;
 * calibra el sensor Hall (100 lecturas con la puerta cerrada); arranca la
 * interrupción del Timer1 (configurarTimer1()); registra la máquina de estados
 * (configurarMaquina()); entra a ESPERANDO_TARJETA y hace la prueba del relé
 * (ventilador 2 s).
 */
void setup() {
  pinMode(LED_ROJO, OUTPUT);
  pinMode(LED_VERDE, OUTPUT);
  pinMode(LED_AZUL, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  ventilador(false);                       // nivel de apagado antes de activar el pin
  pinMode(PIN_RELE, OUTPUT);
  pinMode(PIN_HALL, INPUT_PULLUP);

  Serial.begin(9600);
  SPI.begin();
  lectorRFID.PCD_Init();
  pantalla.begin(16, 2);
  menu.init();                             // LiquidMenu toma el control del LCD
  sensorDHT11.begin();
  cargarUsuarios();

  // Al encender, la rejilla queda en su posición normal (0°)
  moverServo(SERVO_NEUTRO);

  Serial.println("=== SISTEMA CONFORT TERMICO ===");

  // Calibración del sensor Hall: 100 lecturas con la puerta cerrada
  if (CALIBRAR_HALL) {
    int altos = 0;
    for (int i = 0; i < 100; i++) {
      altos += digitalRead(PIN_HALL);
      delayMicroseconds(1000);
    }
    hallPuertaCerrada = (altos >= 50) ? HIGH : LOW;
  }
  Serial.println(String("Hall: puerta cerrada = ") + (hallPuertaCerrada == HIGH ? "HIGH" : "LOW"));

  // Desde aquí el tiempo y las tareas los maneja la interrupción del Timer1
  configurarTimer1();

  // Máquina de estados: arranca en ESPERANDO_TARJETA
  configurarMaquina();
  maquina.SetState(ESPERANDO_TARJETA, false, false);
  entrar(ESPERANDO_TARJETA);

  // Prueba del relé (después de entrarAlEstado, que apaga todo)
  Serial.println("Prueba del rele: el ventilador debe girar 2 s");
  ventilador(true);
  pruebaReleActiva = true;
  iniciarTarea(asyncPruebaRele, 2000);
}

/**
 * @brief Ciclo principal, sin delay().
 *
 * 1. Ejecuta las tareas cuya bandera levantó la interrupción (atenderTareas()).
 * 2. Si hay un mensaje en pantalla, no atiende teclas ni tarjetas.
 * 3. Llama a la función atender...() del estado actual.
 */
void loop() {
  // 1. Tareas cuya bandera levantó la interrupción del Timer1
  atenderTareas();

  // 2. Mientras un mensaje está en pantalla, no atendemos teclas ni tarjetas
  if (mensajeActivo) return;

  // 3. Atendemos el estado actual
  switch (estado) {
    case ESPERANDO_TARJETA:  atenderEsperandoTarjeta(); break;
    case ESPERANDO_CLAVE:    atenderEsperandoClave();   break;
    case BLOQUEADO:          atenderBloqueado();        break;
    case MONITOREO:          atenderMonitoreo();        break;
    case ALARMA:             atenderAlarma();           break;
    case VENTILADOR_ACTIVO:  atenderVentilador();       break;
    case SERVO_ACTIVO:       atenderServo();            break;
    case REGISTRO_TARJETA:   atenderRegistroTarjeta();  break;
    case REGISTRO_CLAVE:     atenderRegistroClave();    break;
    case BORRAR_USUARIO:     atenderBorrarUsuario();    break;
    case CAMBIAR_CLAVE:      atenderCambiarClave();     break;
  }
}

/** @} */
