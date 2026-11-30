#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>              // [NUEVO] I2C para la pantalla OLED
#include <Adafruit_GFX.h>      // [NUEVO] gráficos de la pantalla
#include <Adafruit_SSD1306.h>  // [NUEVO] driver de la pantalla OLED
#include <DHT.h>               // [NUEVO] sensor DHT11

// Resultado de un giro del disco (va arriba para que Arduino lo reconozca)
struct ResultadoGiro {
  long pulsos;       // pulsos que avanzó
  bool completado;   // true si llegó al compartimento
  // [QUITADO] el campo "error" de la Etapa 3: ya no se manda a la API
};

//  Wi-Fi y API 
const char* WIFI_SSID = "INFINITUM4EB1";
const char* WIFI_PASS = "n7vUCup7my";
const String API_URL  = "http://192.168.1.99:3000/iot/api";
const unsigned long INTERVALO_COMANDO = 5000;            // [CAMBIO] antes se llamaba INTERVALO_GET (mismo valor, 5 s)
const unsigned long INTERVALO_LECTURA = 30UL * 60000;    // [NUEVO] manda temperatura y humedad cada 30 min
const unsigned long INTERVALO_WIFI    = 30000;           // [NUEVO] reintenta el Wi-Fi cada 30 s

// Pines 
const int PIN_DHT    = 10;   // [NUEVO] DHT11
const int PIN_BOTON  = 9;    // [NUEVO] botón (a GND)
const int PIN_SW     = 39;   // [NUEVO] rotary encoder: botón
const int PIN_DT     = 37;   // [NUEVO] rotary encoder: DT
const int PIN_CLK    = 18;   // [NUEVO] rotary encoder: CLK
const int PIN_SDA    = 33;   // [NUEVO] pantalla OLED (I2C)
const int PIN_SCL    = 35;   // [NUEVO] pantalla OLED (I2C)
const int PIN_BUZZER = 17;   // [NUEVO] buzzer
const int PIN_SERVO  = 14;   // [NUEVO] servo (compuerta)

const int PIN_PWM  = 4;      // TB6612 PWMA
const int PIN_IN1  = 1;      // TB6612 AIN1
const int PIN_IN2  = 2;      // TB6612 AIN2
const int PIN_ENCA = 6;      // encoder del motor A
const int PIN_ENCB = 8;      // encoder del motor B

// [NUEVO] Rangos para conservar los medicamentos 
const float TEMP_MIN = 15.0;
const float TEMP_MAX = 30.0;
const float HUM_MAX  = 60.0;

//  [NUEVO] Pantalla OLED 128x64 
const int ANCHO = 128, ALTO = 64;
Adafruit_SSD1306 pantalla(ANCHO, ALTO, &Wire, -1);
bool hayPantalla = false;

// [NUEVO] DHT11 
DHT dht(PIN_DHT, DHT11);
float temperatura = NAN, humedad = NAN;

// PWM del motor 
const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

//  Mecánica 
// [CAMBIO] antes eran 3 constantes (PULSOS_MOTOR=1800, RELACION=5); ahora es una sola (mismo valor: 9000)
const long PULSOS_VUELTA  = 1800L * 5;   // 9000 por vuelta del disco
const int  COMPARTIMENTOS = 22;          // 0 = vacío (inicial), 1..21 = pastillas

// ontrol del motor 
const int   VEL_MAX    = 220;
const int   VEL_MIN    = 45;
const float KP         = 0.8;
const int   TOLERANCIA = 3;
const unsigned long TIEMPO_ESTABLE = 150;
const unsigned long TIMEOUT_MS     = 5000;
// [QUITADO] PERMITIR_REVERSA: el disco ahora siempre gira hacia adelante

// Encoder del motor 
volatile long cuentas = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrEncoder() {
  bool a = digitalRead(PIN_ENCA);
  bool b = digitalRead(PIN_ENCB);
  portENTER_CRITICAL_ISR(&mux);
  if (a == b) cuentas++;
  else        cuentas--;
  portEXIT_CRITICAL_ISR(&mux);
}

long leerCuentas() {
  portENTER_CRITICAL(&mux);
  long c = cuentas;
  portEXIT_CRITICAL(&mux);
  return c;
}

// Motor 
void pwmWrite(int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM, duty);
#else
  ledcWrite(0, duty);
#endif
}

void motor(int vel) {
  vel = constrain(vel, -255, 255);
  if (vel > 0)      { digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);  }
  else if (vel < 0) { digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH); }
  else              { digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, HIGH); }
  pwmWrite(abs(vel));
}

// [NUEVO] Buzzer: un sonido distinto para cada situación 
void beep(int duracion) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(duracion);
  digitalWrite(PIN_BUZZER, LOW);
}

void sonidoClick()   { beep(30); }
void sonidoLlego()   { beep(120); delay(60); beep(120); }
void sonidoError()   { for (int i = 0; i < 3; i++) { beep(250); delay(100); } }
void sonidoModo()    { for (int i = 0; i < 3; i++) { beep(80); delay(80); } }
void sonidoAlarma()  { for (int i = 0; i < 5; i++) { beep(150); delay(150); } }   // hora de la toma
void sonidoAlerta()  { for (int i = 0; i < 2; i++) { beep(500); delay(200); } }   // temperatura, humedad o stock

//  [NUEVO] Servo (PWM de 50 Hz con LEDC) 
const int SERVO_FREQ = 50;
const int SERVO_RES  = 14;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
const int SERVO_CERRADO = 90;       // grados
const int SERVO_ABIERTO = 0;        // grados
int anguloServo = SERVO_CERRADO;

void servoEscribir(int grados) {
  grados = constrain(grados, 0, 180);
  long us = map(grados, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  long duty = us * ((1L << SERVO_RES) - 1) / 20000;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(2, duty);
#endif
  anguloServo = grados;
  Serial.printf("Servo -> %d grados\n", grados);
}

// [NUEVO] Abre la compuerta (0°), espera y la vuelve a cerrar (90°)
void soltarPastilla() {
  servoEscribir(SERVO_ABIERTO);
  delay(800);
  servoEscribir(SERVO_CERRADO);
}

long objetivoDelPaso(long paso) {
  return (paso * PULSOS_VUELTA + COMPARTIMENTOS / 2) / COMPARTIMENTOS;
}

// [QUITADO] imprimirPulsos(): ahora los pulsos se imprimen dentro de girarMotor()

// Estado 
long pasoTotal = 0;          // divisiones avanzadas desde el cero
int  seleccion = 1;          // [NUEVO] compartimento elegido con el rotary encoder
String estado = "Listo";     // [NUEVO] texto que se muestra en la pantalla
bool modoRellenar = false;   // [NUEVO] true mientras se rellena el disco

int compartimentoActual() {
  return ((pasoTotal % COMPARTIMENTOS) + COMPARTIMENTOS) % COMPARTIMENTOS;
}

bool hayWiFi() { return WiFi.status() == WL_CONNECTED; }   // [NUEVO]

// [NUEVO] Pantalla OLED 
void dibujarPantalla() {
  if (!hayPantalla) return;
  pantalla.clearDisplay();
  pantalla.setTextColor(SSD1306_WHITE);
  pantalla.setCursor(0, 0);

  if (modoRellenar) {
    pantalla.setTextSize(1);
    pantalla.println("== MODO RELLENAR ==");
    pantalla.println("Pon la pastilla en:");
    pantalla.setTextSize(3);
    pantalla.print(" "); pantalla.println(compartimentoActual());
    pantalla.setTextSize(1);
    pantalla.println("Boton/clic: siguiente");
    pantalla.print("Clic largo: salir");
    pantalla.display();
    return;
  }

  pantalla.setTextSize(1);
  pantalla.print("Pastillero  WiFi:"); pantalla.println(hayWiFi() ? "OK" : "--");
  pantalla.print("Temp: ");
  if (isnan(temperatura)) pantalla.println("--"); else { pantalla.print(temperatura, 1); pantalla.println(" C"); }
  pantalla.print("Hum:  ");
  if (isnan(humedad)) pantalla.println("--"); else { pantalla.print(humedad, 0); pantalla.println(" %"); }
  pantalla.print("Actual: "); pantalla.println(compartimentoActual());
  pantalla.setTextSize(2);
  pantalla.print("Ir a "); pantalla.println(seleccion);
  pantalla.setTextSize(1);
  pantalla.print(estado);
  pantalla.display();
}


// [CAMBIO] antes esperaba 15 s y se llamaba antes de cada petición;
//          ahora espera 10 s una sola vez al arrancar y activa la reconexión automática
void conectarWiFi() {
  Serial.print("Conectando a Wi-Fi");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (!hayWiFi() && millis() - t0 < 10000) {
    delay(500);
    Serial.print(".");
  }
  if (hayWiFi()) {
    Serial.print("\nConectado. IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nSin Wi-Fi. Funciona local y reintenta despues.");
  }
}

// [NUEVO] Si se cae el Wi-Fi, reintenta cada 30 s sin detener el pastillero
void revisarWiFi() {
  static unsigned long ultimoIntento = 0;
  if (hayWiFi() || millis() - ultimoIntento < INTERVALO_WIFI) return;
  ultimoIntento = millis();
  Serial.println("Reintentando Wi-Fi...");
  WiFi.reconnect();
}

// [NUEVO] Un solo POST genérico para todos los endpoints (antes el POST estaba dentro de enviarEvento)
int postAPI(const String& ruta, const String& json, String& respuesta) {
  if (!hayWiFi()) return -1;
  HTTPClient http;
  http.setTimeout(3000);
  http.begin(API_URL + ruta);
  http.addHeader("Content-Type", "application/json");
  int codigo = http.POST(json);
  respuesta = (codigo > 0) ? http.getString() : "";
  http.end();
  Serial.printf("POST %s %s -> %d %s\n", ruta.c_str(), json.c_str(), codigo, respuesta.c_str());
  return codigo;
}

// [NUEVO] Lee un número entero de un JSON sencillo, por ejemplo "id_horario":4
long valorJSON(const String& json, const String& campo) {
  int pos = json.indexOf("\"" + campo + "\":");
  if (pos < 0) return 0;
  return json.substring(pos + campo.length() + 3).toInt();   // "null" da 0
}

// GET /comandoMotor. Regresa true si hay que dispensar.
// [CAMBIO] antes regresaba solo el compartimento; ahora también lee id_horario
//          (para saber si es una toma programada) y tiene timeout de 3 s
bool consultarComando(int& idCompartimento, int& idHorario) {
  HTTPClient http;
  http.setTimeout(3000);
  http.begin(API_URL + "/comandoMotor");
  int codigo = http.GET();
  String respuesta = (codigo == 200) ? http.getString() : "";
  http.end();

  if (codigo != 200) {
    Serial.printf("GET comandoMotor fallo. Codigo: %d\n", codigo);
    return false;
  }
  if (respuesta.indexOf("\"girar\":true") < 0) return false;

  Serial.println("GET comandoMotor -> " + respuesta);
  idCompartimento = valorJSON(respuesta, "id_compartimento");
  idHorario = valorJSON(respuesta, "id_horario");
  return true;
}


void enviarDispensacion(int idCompartimento, const ResultadoGiro& r, int idHorario) {
  String json = "{\"id_compartimento\":" + String(idCompartimento) +
                ",\"pulsos\":" + String(labs(r.pulsos)) +
                ",\"resultado\":\"" + (r.completado ? "completado" : "error") + "\"" +
                ",\"id_horario\":" + String(idHorario) + "}";
  String respuesta;
  int codigo = postAPI("/insertDispensacion", json, respuesta);
  if (codigo != 201) {
    Serial.println("!! No se pudo registrar la dispensacion.");
    return;
  }
  if (respuesta.indexOf("contenedor_vacio") >= 0) { estado = "Pastillero vacio"; sonidoAlerta(); }
  else if (respuesta.indexOf("stock_bajo") >= 0)  { estado = "Quedan pocas"; sonidoAlerta(); }
}

// [NUEVO] POST /insertLectura con la temperatura y humedad del DHT11.
//         Si está fuera de rango, avisa en la pantalla y con el buzzer.
void enviarLectura() {
  if (isnan(temperatura) || isnan(humedad)) {
    Serial.println("!! Sin lectura valida del DHT11, no se envia.");
    return;
  }
  bool fueraDeRango = temperatura < TEMP_MIN || temperatura > TEMP_MAX || humedad > HUM_MAX;
  if (fueraDeRango) {
    estado = (humedad > HUM_MAX) ? "ALERTA: humedad" : "ALERTA: temperatura";
    Serial.println("!! " + estado);
    sonidoAlerta();
  }
  String json = "{\"id_compartimento\":1,\"temperatura\":" + String(temperatura, 1) +
                ",\"humedad\":" + String(humedad, 0) + "}";
  String respuesta;
  postAPI("/insertLectura", json, respuesta);
  dibujarPantalla();
}

// [NUEVO] POST /rellenar: los compartimentos 1..hasta quedan llenos
void enviarRelleno(int hasta) {
  if (hasta < 1) return;
  String respuesta;
  postAPI("/rellenar", "{\"hasta\":" + String(hasta) + "}", respuesta);
}


void enviarEntrada(const char* dispositivo, const char* accion, int idCompartimento) {
  String comp = (idCompartimento >= 1 && idCompartimento < COMPARTIMENTOS) ? String(idCompartimento) : "null";
  String json = String("{\"dispositivo\":\"") + dispositivo +
                "\",\"accion\":\"" + accion +
                "\",\"id_compartimento\":" + comp + "}";
  String respuesta;
  postAPI("/insertEntrada", json, respuesta);
}

ResultadoGiro girarMotor(long n) {
  long inicio = leerCuentas();
  pasoTotal += n;
  long objetivo = objetivoDelPaso(pasoTotal);
  unsigned long tInicio = millis(), tEnTolerancia = 0, tPrint = 0;
  unsigned long limite = TIMEOUT_MS * max(1L, n);

  Serial.printf(">> Girando %ld divisiones. Objetivo: %ld\n", n, objetivo);
  estado = "Girando...";       // [NUEVO]
  dibujarPantalla();           // [NUEVO]

  while (true) {
    long c = leerCuentas();
    long error = objetivo - c;

    if (abs(error) <= TOLERANCIA || error < 0) {
      motor(0);
      if (tEnTolerancia == 0) tEnTolerancia = millis();
      else if (millis() - tEnTolerancia >= TIEMPO_ESTABLE) break;
    } else {
      tEnTolerancia = 0;
      int vel = constrain((int)(KP * error), -VEL_MAX, VEL_MAX);
      if (vel < VEL_MIN) vel = VEL_MIN;
      motor(vel);
    }

    if (millis() - tInicio > limite) {
      motor(0);
      pasoTotal -= n;
      Serial.println("!! Timeout: el motor no llego. Revisa encoder o sube VEL_MIN.");
      estado = "ERROR: motor";   // [NUEVO]
      sonidoError();             // [NUEVO]
      return { leerCuentas() - inicio, false };
    }

    if (millis() - tPrint >= 100) {
      Serial.printf("   Pulsos: %ld\n", c);
      tPrint = millis();
    }
    delay(1);
  }

  long fin = leerCuentas();
  Serial.printf(">> Llego al compartimento %d. Pulsos: %ld  error: %ld\n",
                compartimentoActual(), fin, fin - objetivo);
  estado = "Listo";            // [NUEVO]
  sonidoLlego();               // [NUEVO]
  return { fin - inicio, true };
}


ResultadoGiro irAlCompartimento(int destino, bool dispensar) {
  long pasos = (destino - compartimentoActual() + COMPARTIMENTOS) % COMPARTIMENTOS;
  Serial.printf(">> Del %d al %d: %ld divisiones\n", compartimentoActual(), destino, pasos);

  ResultadoGiro r = { 0, true };
  if (pasos == 0) Serial.println(">> Ya esta ahi.");
  else            r = girarMotor(pasos);

  if (r.completado && dispensar && destino != 0) soltarPastilla();   // [NUEVO]
  return r;
}

// [NUEVO] Dispensa y lo registra en la API (idHorario = 0 si es manual)
void dispensar(int destino, int idHorario) {
  if (destino < 1 || destino >= COMPARTIMENTOS) {
    Serial.printf("!! Compartimento %d invalido (1-21).\n", destino);
    return;
  }
  ResultadoGiro r = irAlCompartimento(destino, true);
  enviarDispensacion(destino, r, idHorario);
  dibujarPantalla();
}

// [NUEVO] Modo rellenar 
void entrarModoRellenar() {
  modoRellenar = true;
  servoEscribir(SERVO_CERRADO);
  Serial.println("\n=== MODO RELLENAR ===");
  Serial.println("Pon la pastilla y presiona el boton (o clic del rotary / 'n') para el siguiente.");
  Serial.println("Clic largo del rotary o 'r' para salir.");
  sonidoModo();
  irAlCompartimento(1, false);
  Serial.printf(">> Rellena el compartimento %d\n", compartimentoActual());
  dibujarPantalla();
}

void salirModoRellenar() {
  int hasta = compartimentoActual();   // el último que se rellenó
  modoRellenar = false;
  Serial.printf("=== FIN MODO RELLENAR (1 a %d llenos): regresando al 0 ===\n", hasta);
  sonidoModo();
  enviarRelleno(hasta);
  irAlCompartimento(0, false);
  dibujarPantalla();
}

void siguienteRellenar() {
  if (compartimentoActual() >= COMPARTIMENTOS - 1) {
    Serial.println(">> Pastillero lleno (21 pastillas).");
    salirModoRellenar();
    return;
  }
  girarMotor(1);
  Serial.printf(">> Rellena el compartimento %d\n", compartimentoActual());
  dibujarPantalla();
}


void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  Serial.println("\n=== Pastillero Inteligente - Equipo 6 ===");

  // Motor y encoder
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_PWM, 0);
#endif
  pinMode(PIN_ENCA, INPUT_PULLUP);
  pinMode(PIN_ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCA), isrEncoder, CHANGE);
  motor(0);

  // [NUEVO] Botón y rotary encoder
  pinMode(PIN_BOTON, INPUT_PULLUP);
  pinMode(PIN_SW, INPUT_PULLUP);
  pinMode(PIN_DT, INPUT_PULLUP);
  pinMode(PIN_CLK, INPUT_PULLUP);

  // [NUEVO] Buzzer: un pitido al encender
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  beep(100);

  // [NUEVO] Servo: inicia cerrado (90°)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_SERVO, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(2, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(PIN_SERVO, 2);
#endif
  servoEscribir(SERVO_CERRADO);

  // [NUEVO] DHT11
  dht.begin();

  // [NUEVO] Pantalla OLED
  Wire.begin(PIN_SDA, PIN_SCL);
  hayPantalla = pantalla.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  Serial.println(hayPantalla ? "Pantalla OK" : "!! Pantalla NO encontrada (revisa SDA/SCL o direccion 0x3C)");
  estado = "Conectando WiFi";
  dibujarPantalla();

  conectarWiFi();
  estado = "Listo";


  Serial.println("Pon el disco en la division vacia antes de encender (o manda 'z').");
  Serial.println("Controles:");
  Serial.println("  Rotary: girar = elegir compartimento (0-21), clic = ir y soltar, clic largo = modo rellenar");
  Serial.println("  Boton:  avanzar 1 division y soltar pastilla");
  Serial.println("  Serial: numero 0-21 + Enter = ir a ese compartimento (0 = inicial, no dispensa)");
  Serial.println("          'r' = modo rellenar, 'n' = siguiente (rellenar), 'l' = mandar lectura");
  Serial.println("          'z' = cero aqui, 'b' = buzzer, 's' = servo, 'p' = soltar pastilla");
  dibujarPantalla();
}


void loop() {
  revisarWiFi();   // [NUEVO]

  // --- [NUEVO] DHT11: se lee cada 2 s para la pantalla ---
  static unsigned long tDHT = 0;
  if (!modoRellenar && millis() - tDHT >= 2000) {
    tDHT = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { temperatura = t; humedad = h; }
    dibujarPantalla();
  }

  // --- [NUEVO] DHT11: se manda a la API cada 30 min (la primera a los 10 s) ---
  static unsigned long tLectura = 0;
  static bool primeraLectura = true;
  if (!modoRellenar && ((primeraLectura && millis() > 10000) || millis() - tLectura >= INTERVALO_LECTURA)) {
    primeraLectura = false;
    tLectura = millis();
    enviarLectura();
  }


  static unsigned long tComando = 0;
  if (!modoRellenar && hayWiFi() && millis() - tComando >= INTERVALO_COMANDO) {
    tComando = millis();
    int idCompartimento = 0, idHorario = 0;
    if (consultarComando(idCompartimento, idHorario)) {
      if (idHorario > 0) {
        estado = "Hora de tu medicina";
        dibujarPantalla();
        sonidoAlarma();
      }
      dispensar(idCompartimento, idHorario);
    }
  }

  // --- [NUEVO] Rotary encoder: girar = elegir compartimento ---
  static int clkAnterior = digitalRead(PIN_CLK);
  int clk = digitalRead(PIN_CLK);
  if (!modoRellenar && clk != clkAnterior && clk == LOW) {
    if (digitalRead(PIN_DT) != clk) seleccion++;
    else                            seleccion--;
    if (seleccion > COMPARTIMENTOS - 1) seleccion = 0;
    if (seleccion < 0) seleccion = COMPARTIMENTOS - 1;
    dibujarPantalla();
  }
  clkAnterior = clk;

  // --- [NUEVO] Rotary encoder: clic corto / clic largo (>= 1 s) ---
  static bool swAnterior = HIGH;
  static unsigned long tSWpresion = 0;
  static bool largoHecho = false;
  bool sw = digitalRead(PIN_SW);
  if (sw == LOW && swAnterior == HIGH) {
    tSWpresion = millis();
    largoHecho = false;
  }
  if (sw == LOW && !largoHecho && millis() - tSWpresion >= 1000) {
    largoHecho = true;
    if (modoRellenar) {
      enviarEntrada("rotary_encoder", "salir_rellenar", compartimentoActual());   // [NUEVO] se guarda en evento_entrada
      salirModoRellenar();
    } else {
      enviarEntrada("rotary_encoder", "entrar_rellenar", 0);                      // [NUEVO] se guarda en evento_entrada
      entrarModoRellenar();
    }
  }
  if (sw == HIGH && swAnterior == LOW && !largoHecho && millis() - tSWpresion > 30) {
    sonidoClick();
    if (modoRellenar) {
      siguienteRellenar();
      enviarEntrada("rotary_encoder", "siguiente_rellenar", compartimentoActual());  // [NUEVO] se guarda en evento_entrada
    } else if (seleccion == 0) {
      irAlCompartimento(0, false);
      dibujarPantalla();
    } else {
      Serial.printf("Rotary clic -> dispensar compartimento %d\n", seleccion);
      enviarEntrada("rotary_encoder", "dispensar_manual", seleccion);                // [NUEVO] se guarda en evento_entrada
      dispensar(seleccion, 0);
    }
  }
  swAnterior = sw;


  static bool botonAnterior = HIGH;
  static unsigned long tBoton = 0;
  bool boton = digitalRead(PIN_BOTON);
  if (boton == LOW && botonAnterior == HIGH && millis() - tBoton > 250) {
    tBoton = millis();
    sonidoClick();
    if (modoRellenar) {
      siguienteRellenar();
      enviarEntrada("boton", "siguiente_rellenar", compartimentoActual());   // [NUEVO] se guarda en evento_entrada
    } else {
      int siguiente = (compartimentoActual() + 1) % COMPARTIMENTOS;
      if (siguiente == 0) {
        irAlCompartimento(0, false);   // después del 21 regresa al 0 sin soltar
        dibujarPantalla();
      } else {
        Serial.printf("Boton -> dispensar compartimento %d\n", siguiente);
        enviarEntrada("boton", "dispensar_manual", siguiente);             // [NUEVO] se guarda en evento_entrada
        dispensar(siguiente, 0);
      }
    }
  }
  botonAnterior = boton;


  static String numero = "";
  while (Serial.available()) {
    char ch = Serial.read();
    if (isDigit(ch)) {
      numero += ch;
    } else if (ch == '\n' || ch == '\r') {
      if (numero.length() > 0) {
        int destino = numero.toInt();
        numero = "";
        if (modoRellenar)      Serial.println("!! Estas en modo rellenar. Usa 'n' o 'r'.");
        else if (destino == 0) { irAlCompartimento(0, false); dibujarPantalla(); }
        else                   dispensar(destino, 0);
      }
    } else if (ch == 'r' || ch == 'R') {
      if (modoRellenar) salirModoRellenar();
      else              entrarModoRellenar();
    } else if ((ch == 'n' || ch == 'N') && modoRellenar) {
      siguienteRellenar();
    } else if (ch == 'l' || ch == 'L') {
      enviarLectura();
    } else if (ch == 'z' || ch == 'Z') {
      portENTER_CRITICAL(&mux);
      cuentas = 0;
      portEXIT_CRITICAL(&mux);
      pasoTotal = 0;
      Serial.println(">> Cero establecido (compartimento 0).");
      dibujarPantalla();
    } else if (ch == 'b' || ch == 'B') {
      sonidoClick(); delay(400);
      sonidoLlego(); delay(400);
      sonidoAlarma(); delay(400);
      sonidoAlerta();
    } else if (ch == 's' || ch == 'S') {
      servoEscribir(anguloServo == SERVO_CERRADO ? SERVO_ABIERTO : SERVO_CERRADO);
    } else if (ch == 'p' || ch == 'P') {
      soltarPastilla();
    }
  }
}
