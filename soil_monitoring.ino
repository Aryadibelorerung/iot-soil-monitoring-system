#define BLYNK_TEMPLATE_ID "xxxxxxxxxxxx"
#define BLYNK_TEMPLATE_NAME "Monitoring"
#define BLYNK_AUTH_TOKEN "xxxxxxxxxxxxx"

#include <WiFiManager.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <PID_v1.h>
#include <Wire.h>
#include "RTClib.h"
#include <LiquidCrystal_I2C.h>

// Blynk
BlynkTimer timer;

// RTC
RTC_DS3231 rtc;

// LCD
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Pin dan Konstanta
#define SOIL_SENSOR_PIN 32
#define RELAY_PIN 23
#define LED_MERAH_PIN  25
#define LED_HIJAU_PIN  26
#define BUZZER_PIN     27
#define DMSpin         13
#define indikator      2
#define adcPin         34

double setpointMin = 70;
double setpointMax = 90;
double setpoint;
double input;
double output;
double Kp = 2, Ki = 5, Kd = 1;

PID myPID(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

float pH = 7.0;
float lastReading = 7.0;

unsigned long buzzerLastMillis = 0;
const unsigned long buzzerInterval = 5000;
bool buzzerState = false;

int th, bl, hr, jm, mn, dt;

unsigned long previousLcdMillis = 0;
const unsigned long lcdInterval = 1000;

// --- millis() variables for pH ---
unsigned long phStartMillis = 0;
unsigned long phReadDelay = 10000; // 10 detik untuk capture data
unsigned long phReadyDelay = 3000; // 3 detik untuk ready
bool phCapture = false;
bool phReady = true;

// Fungsi kirim ke Blynk
void sendToBlynk() {
  Blynk.virtualWrite(V0, lastReading);
  Blynk.virtualWrite(V1, input);
  Blynk.virtualWrite(V2, (String)hr + "/" + bl + "/" + th + "-" + jm + ":" + mn + ":" + dt);
  Serial.println("Kirim Data Ke Blynk");
}

int adcToPercent(int adcValue) {
  int percent = map(adcValue, 1023, 450, 0, 100);
  return constrain(percent, 0, 100);
}

void setup() {
  Serial.begin(115200);

  // I/O
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED_MERAH_PIN, OUTPUT);
  pinMode(LED_HIJAU_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(DMSpin, OUTPUT);
  pinMode(indikator, OUTPUT);

  digitalWrite(RELAY_PIN, LOW);
  digitalWrite(LED_MERAH_PIN, LOW);
  digitalWrite(LED_HIJAU_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(DMSpin, HIGH);
  digitalWrite(indikator, LOW);

  Wire.begin();
  lcd.begin(16, 2);
  lcd.backlight();

//  if (!rtc.begin()) {
//    Serial.println("RTC tidak terdeteksi!");
//    while (1);
//  }
  rtc.begin();
//  rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));

  WiFiManager wifiManager;
  wifiManager.autoConnect("AutoConnectAP");

  Blynk.begin(BLYNK_AUTH_TOKEN, WiFi.SSID().c_str(), WiFi.psk().c_str());

  timer.setInterval(5000L, sendToBlynk);
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(0, 255);

  analogReadResolution(10);
}

void loop() {
  timer.run();
  DateTime now = rtc.now();
  th = now.year(); bl = now.month(); hr = now.day(); jm = now.hour(); mn = now.minute(); dt = now.second();

  // ---------------- pH Sensor Management with millis() ----------------
  unsigned long currentMillis = millis();

  if (phReady) {
    // Start reading process
    digitalWrite(DMSpin, LOW);
    digitalWrite(indikator, HIGH);
    phStartMillis = currentMillis;
    phCapture = true;
    phReady = false;
  }

  if (phCapture && (currentMillis - phStartMillis >= phReadDelay)) {
    // Capture ADC
    int ADC = analogRead(adcPin);
    pH = (-0.0333 * ADC) + 9.8340;
    if (pH != lastReading) lastReading = pH;
    if (lastReading > 8.0) lastReading = 0.0;

    Serial.print("ADC=");
    Serial.print(ADC);
    Serial.print(" pH=");
    Serial.println(lastReading, 1);

    digitalWrite(DMSpin, HIGH);
    digitalWrite(indikator, LOW);

    phCapture = false;
    phStartMillis = currentMillis;
  }

  if (!phReady && !phCapture && (currentMillis - phStartMillis >= phReadyDelay)) {
    phReady = true;
  }

  // ---------------- Logika Buzzer dan LED ----------------
  if (lastReading < 5.0) {
    if (currentMillis - buzzerLastMillis >= buzzerInterval) {
      buzzerLastMillis = currentMillis;
      buzzerState = !buzzerState;
      digitalWrite(BUZZER_PIN, buzzerState);
      Blynk.logEvent("ph_rendah", "Periksa Keadaan Tanah");
      Serial.println("Kirim Notif pH Rendah");
    }
  } else {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerState = false;
  }

  // ---------------- Sensor kelembapan ----------------
  int adcValue = analogRead(SOIL_SENSOR_PIN);
  Serial.println((String)"ADC SOIL"+adcValue);
  input = adcToPercent(adcValue);

  if (lastReading < 5.0 || input < setpointMin) {
    digitalWrite(LED_MERAH_PIN, HIGH);
    digitalWrite(LED_HIJAU_PIN, LOW);
  } else {
    digitalWrite(LED_MERAH_PIN, LOW);
    digitalWrite(LED_HIJAU_PIN, HIGH);
  }

  if (input < setpointMin) {
    setpoint = setpointMin;
    myPID.Compute();
    digitalWrite(RELAY_PIN, (output > 128) ? HIGH : LOW);
  } else if (input > setpointMax) {
    digitalWrite(RELAY_PIN, LOW);
  } else {
    digitalWrite(RELAY_PIN, LOW);
  }

  // ---------------- Tampilkan di LCD ----------------
  if (currentMillis - previousLcdMillis >= lcdInterval) {
    previousLcdMillis = currentMillis;
    lcd.begin(16, 2);
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("pH=");
    lcd.print(lastReading, 1);
    lcd.print(" RH=");
    lcd.print((int)input);
    lcd.print(" %   ");

    lcd.setCursor(0, 1);
    lcd.print("JAM = ");
    if (jm < 10) lcd.print("0");
    lcd.print(jm); lcd.print(":");
    if (mn < 10) lcd.print("0");
    lcd.print(mn); lcd.print(":");
    if (dt < 10) lcd.print("0");
    lcd.print(dt);
    lcd.print("     ");
    
  }
}
