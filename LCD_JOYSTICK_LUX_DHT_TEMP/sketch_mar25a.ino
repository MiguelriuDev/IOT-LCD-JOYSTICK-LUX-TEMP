#include <LiquidCrystal_I2C.h>
#include <Wire.h>
#include <DHTesp.h>

#define PIN_FOTORRESISTOR 34
#define PIN_TERMISTOR 35

#define SDA 13
#define SCL 14

LiquidCrystal_I2C lcd(0x3f,16,2);

#define PIN_BOTON_JOYSTICK 25
#define PIN_JOYSTICK_VRX 33

#define DHT_PIN 19

DHTesp dht;

enum ModoPantalla {
  PANTALLA_TEMPERATURA = 0,
  PANTALLA_LUZ = 1,
  PANTALLA_DHT = 2
};

static ModoPantalla modoPantalla = PANTALLA_TEMPERATURA;

static const int LUZ_ADC_MIN = 4095;
static const int LUZ_ADC_MAX = 0;

static const float VCC = 3.3f;
static const float RESISTENCIA_FIJA_KOHM = 10.0f;

static const float NTC_R0_OHM = 10000.0f;
static const float NTC_T0_K = 298.15f;
static const float NTC_BETA = 3950.0f;

static uint32_t lastToggleMs = 0;
static int lastSwReading = HIGH;
static int stableSwState = HIGH;
static uint32_t lastDebounceMs = 0;

static uint32_t lastLcdUpdateMs = 0;

static uint32_t lastDhtRead = 0;
static TempAndHumidity dhtCache;
static bool dhtOk = false;

static uint32_t lastXToggleMs = 0;
static bool xEnZonaNeutra = true;

static const int JOY_ADC_MIN = 0;
static const int JOY_ADC_MAX = 4095;
static const int JOY_CENTRO = (JOY_ADC_MAX - JOY_ADC_MIN) / 2;
static const int JOY_UMBRAL = 900;
static const uint32_t JOY_COOLDOWN_MS = 250;

struct Lecturas {
  float temperaturaC;
  int luzPorcentaje;
  float dhtTemp;
  float dhtHumidity; 
};

static float adcATension(int lecturaAdc) {
  return (lecturaAdc * 3.3f) / 4095.0f;
}

static int luzAPorcentaje(int lecturaAdc) {
  long porcentaje = map(lecturaAdc, LUZ_ADC_MIN, LUZ_ADC_MAX, 0, 100);
  return constrain(porcentaje, 0, 100);
}

static float tensionATemperaturaC(float tension) {
  if (tension <= 0.0f || tension >= VCC) return NAN;

  float rtKohm = (RESISTENCIA_FIJA_KOHM * tension) / (VCC - tension);
  float rtOhm = rtKohm * 1000.0f;
  if (rtOhm <= 0.0f) return NAN;

  float invT = (1.0f / NTC_T0_K) + (1.0f / NTC_BETA) * logf(rtOhm / NTC_R0_OHM);
  float tK = 1.0f / invT;
  return tK - 273.15f;
}

static bool clickBoton(uint32_t ahoraMs) {
  int lectura = digitalRead(PIN_BOTON_JOYSTICK);

  if (lectura != lastSwReading) {
    lastDebounceMs = ahoraMs;
    lastSwReading = lectura;
  }

  if ((ahoraMs - lastDebounceMs) <= 30) return false;
  if (lectura == stableSwState) return false;

  stableSwState = lectura;
  if (stableSwState != LOW) return false;

  if ((ahoraMs - lastToggleMs) <= 200) return false;

  lastToggleMs = ahoraMs;
  return true;
}

static void alternarPantalla() {
  modoPantalla = (ModoPantalla)((modoPantalla + 1) % 3);
  lcd.clear();
}

static bool gestoEjeX(uint32_t ahoraMs) {
  int x = analogRead(PIN_JOYSTICK_VRX);

  bool enNeutro = (x >= (JOY_CENTRO - (JOY_UMBRAL / 2))) &&
                  (x <= (JOY_CENTRO + (JOY_UMBRAL / 2)));

  if (enNeutro) {
    xEnZonaNeutra = true;
    return false;
  }

  if (!xEnZonaNeutra) return false;
  if ((ahoraMs - lastXToggleMs) <= JOY_COOLDOWN_MS) return false;

  bool gesto = (x <= (JOY_CENTRO - JOY_UMBRAL)) ||
               (x >= (JOY_CENTRO + JOY_UMBRAL));

  if (!gesto) return false;

  xEnZonaNeutra = false;
  lastXToggleMs = ahoraMs;
  return true;
}

static Lecturas leerSensores(uint32_t now) {
  Lecturas l;

  int lecturaLuz = analogRead(PIN_FOTORRESISTOR);
  l.luzPorcentaje = luzAPorcentaje(lecturaLuz);

  float tension = adcATension(analogRead(PIN_TERMISTOR));
  l.temperaturaC = tensionATemperaturaC(tension);

  if ((now - lastDhtRead) > 2000) {
    dhtCache = dht.getTempAndHumidity();
    dhtOk = (dht.getStatus() == 0);
    lastDhtRead = now;
  }

  if (dhtOk) {
    l.dhtTemp = dhtCache.temperature;
    l.dhtHumidity = dhtCache.humidity;
  } else {
    l.dhtTemp = NAN;
    l.dhtHumidity = NAN;
  }

  return l;
}

static void printValor(float v, const char* unidad) {
  if (isnan(v)) {
    lcd.print("Error   ");
  } else {
    lcd.print(v, 1);
    lcd.print(unidad);
    lcd.print("   ");
  }
}

static void actualizarLCD(const Lecturas& l) {
  lcd.setCursor(0,0);

  if (modoPantalla == PANTALLA_TEMPERATURA) {
    lcd.print("Temperatura   ");
    lcd.setCursor(0,1);
    lcd.print("T:");
    printValor(l.temperaturaC, "C");
  }
  else if (modoPantalla == PANTALLA_LUZ) {
    lcd.print("Luz           ");
    lcd.setCursor(0,1);
    lcd.print("L:");
    lcd.print(l.luzPorcentaje);
    lcd.print("%   ");
  }
  else if (modoPantalla == PANTALLA_DHT) {
    lcd.print("DHT           ");
    lcd.setCursor(0,1);

    if (isnan(l.dhtTemp) || isnan(l.dhtHumidity)) {
      lcd.print("Error DHT     ");
    } else {
      lcd.print(l.dhtTemp,1);
      lcd.print("C H:");
      lcd.print(l.dhtHumidity,0);
      lcd.print("%");
    }
  }
}

static void enviarSerial(const Lecturas& l) {
  Serial.print("NTC=");
  Serial.print(l.temperaturaC, 2);
  Serial.print("C | LUZ=");
  Serial.print(l.luzPorcentaje);
  Serial.print("% | DHT T=");
  Serial.print(l.dhtTemp);
  Serial.print("C H=");
  Serial.println(l.dhtHumidity);
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BOTON_JOYSTICK, INPUT_PULLUP);

  Wire.begin(SDA, SCL);
  lcd.init();
  lcd.backlight();
  lcd.clear();

  dht.setup(DHT_PIN, DHTesp::DHT11);
}

void loop() {
  uint32_t now = millis();

  if (clickBoton(now) || gestoEjeX(now)) {
    alternarPantalla();
  }

  if ((now - lastLcdUpdateMs) >= 200) {
    lastLcdUpdateMs = now;

    Lecturas lecturas = leerSensores(now);
    actualizarLCD(lecturas);
    enviarSerial(lecturas);
  }
}