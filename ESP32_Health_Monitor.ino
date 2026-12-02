/*

  ESP32 HEALTH MONITOR

  DS18B20 + MAX30102 + AD8232 + 16x2 I2C LCD

  ThingSpeak + Blynk + Temperature Buzzer



  LCD PAGES:

  1. Temperature

  2. Heart Rate

  3. SpO2

  4. System Status

  5. ECG Heart Rate



  THINGSPEAK:

  Field 1 = Temperature

  Field 2 = Heart Rate (MAX30102)

  Field 3 = SpO2

  Field 4 = ECG Heart Rate (AD8232)



  Only valid readings are shown and uploaded.

  When a reading is not valid, the LCD shows "--" and the field

  is left out of the ThingSpeak update.

*/



// ---------------- BLYNK SETTINGS ----------------

#define BLYNK_TEMPLATE_ID "TMPL3CUVE437j"

#define BLYNK_TEMPLATE_NAME "health monitoringzerosix"

#define BLYNK_AUTH_TOKEN "YOUR_BLYNK_AUTH_TOKEN"



// ---------------- LIBRARIES ----------------

#include <WiFi.h>

#include <HTTPClient.h>

#include <Wire.h>

#include <LiquidCrystal_I2C.h>

#include <OneWire.h>

#include <DallasTemperature.h>

#include <BlynkSimpleEsp32.h>

#include "MAX30105.h"

#include "heartRate.h"

#include <math.h>



// ---------------- WIFI SETTINGS ----------------

const char* WIFI_SSID = "YOUR_WIFI_SSID";

const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";



const char* THINGSPEAK_API_KEY = "YOUR_THINGSPEAK_API_KEY";



const unsigned long THINGSPEAK_INTERVAL = 20000;



// ---------------- PIN DEFINITIONS ----------------

#define DS18B20_PIN       4

#define BUZZER_PIN        25



#define I2C_SDA           21

#define I2C_SCL           22



#define ECG_OUTPUT_PIN    34

#define ECG_LO_PLUS_PIN   32

#define ECG_LO_MINUS_PIN  33



// ---------------- SETTINGS ----------------

const float TEMP_LIMIT = 32.0;

const float LOW_HR_LIMIT = 70.0;



const int LOW_HR_REQUIRED_COUNT = 3;



const long FINGER_IR_THRESHOLD = 20000;



// Accepted beat interval (ms) and BPM range

const unsigned long BEAT_MIN_INTERVAL = 250;

const unsigned long BEAT_MAX_INTERVAL = 2000;

const float BPM_MIN = 40;

const float BPM_MAX = 180;



const unsigned long TEMP_INTERVAL = 1000;

const unsigned long PRINT_INTERVAL = 2000;

const unsigned long LCD_PAGE_INTERVAL = 3000;

const unsigned long ECG_SAMPLE_INTERVAL = 5;

const unsigned long BUZZER_INTERVAL = 500;



const float ECG_MIN_AMPLITUDE = 80.0;

const int ECG_HR_SAMPLES = 4;



// ---------------- OBJECTS ----------------

OneWire oneWire(DS18B20_PIN);

DallasTemperature ds18b20(&oneWire);



LiquidCrystal_I2C lcd(0x27, 16, 2);



MAX30105 max30102;



// ---------------- TEMPERATURE ----------------

float temperatureC = 0;

bool temperatureValid = false;



bool buzzerState = false;

unsigned long lastBuzzerToggle = 0;



// ---------------- MAX30102 ----------------

long redValue = 0;

long irValue = 0;



bool fingerDetected = false;



float heartRate = 0;

bool heartRateValid = false;



float hrHistory[4] = {0, 0, 0, 0};



int hrHistoryIndex = 0;

int hrHistoryCount = 0;



unsigned long lastPulseBeat = 0;



// ---------------- SPO2 ----------------

float spo2 = 0;

bool spo2Valid = false;



float previousSpO2 = 0;



const int SPO2_BUFFER_SIZE = 100;



uint32_t redBuffer[SPO2_BUFFER_SIZE];

uint32_t irBuffer[SPO2_BUFFER_SIZE];



int spo2BufferIndex = 0;



// ---------------- ECG ----------------

int ecgRaw = 0;



bool ecgLeadsOff = true;



float ecgBpm = 0;

bool ecgValid = false;



float ecgPeak = 0;

float ecgTrough = 0;



bool ecgInit = false;

bool ecgAbove = false;



unsigned long ecgLastBeat = 0;



float ecgHistory[ECG_HR_SAMPLES] = {0, 0, 0, 0};



int ecgHistoryIndex = 0;

int ecgHistoryCount = 0;



// ---------------- BLYNK ALERT ----------------

int lowHRCount = 0;

bool lowHRAlertSent = false;



// ---------------- TIMERS ----------------

unsigned long lastTempRead = 0;

unsigned long lastPrint = 0;

unsigned long lastLCD = 0;

unsigned long lastThingSpeak = 0;

unsigned long lastECGSample = 0;



int lcdPage = 0;



// ---------------- FUNCTION DECLARATIONS ----------------

float calculateAverage(float values[], int count);



void connectWiFi();

void readTemperature();

void checkTemperatureBuzzer();

void readMAX30102();

void calculateSpO2();

void readECG();

void resetECG();

void checkLowHeartRate();

void updateLCD();

void printSensorData();

void sendToThingSpeak();



// =====================================================

// SETUP

// =====================================================

void setup() {



  Serial.begin(115200);



  delay(1000);



  Serial.println();

  Serial.println("==================================");

  Serial.println("       ESP32 HEALTH MONITOR");

  Serial.println("==================================");



  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);



  pinMode(ECG_OUTPUT_PIN, INPUT);

  pinMode(ECG_LO_PLUS_PIN, INPUT);

  pinMode(ECG_LO_MINUS_PIN, INPUT);



  analogReadResolution(12);



  // I2C

  Wire.begin(I2C_SDA, I2C_SCL);



  // LCD

  lcd.init();

  lcd.backlight();

  lcd.clear();



  lcd.setCursor(0, 0);

  lcd.print("Health Monitor");



  lcd.setCursor(0, 1);

  lcd.print("Starting...");



  delay(1500);



  // DS18B20

  ds18b20.begin();

  ds18b20.setWaitForConversion(false);

  ds18b20.requestTemperatures();



  Serial.println("DS18B20 initialized.");



  // MAX30102

  Serial.println("Initializing MAX30102...");



  if (!max30102.begin(Wire, I2C_SPEED_FAST)) {



    Serial.println("MAX30102 not detected.");



    lcd.clear();

    lcd.setCursor(0, 0);

    lcd.print("MAX30102 ERROR");



    lcd.setCursor(0, 1);

    lcd.print("Check wiring");



    while (true) {

      digitalWrite(BUZZER_PIN, LOW);

      delay(1000);

    }

  }



  max30102.setup(0x1F, 4, 2, 100, 411, 4096);



  max30102.setPulseAmplitudeRed(0x24);

  max30102.setPulseAmplitudeIR(0x24);

  max30102.setPulseAmplitudeGreen(0);



  Serial.println("MAX30102 initialized.");



  // Wi-Fi

  connectWiFi();



  // Blynk

  if (WiFi.status() == WL_CONNECTED) {



    Serial.println("Connecting to Blynk...");



    Blynk.config(BLYNK_AUTH_TOKEN);

    Blynk.connect(10000);

  }



  resetECG();



  lcd.clear();



  lcd.setCursor(0, 0);

  lcd.print("System Ready");



  lcd.setCursor(0, 1);

  lcd.print("Place finger");



  delay(1500);



  Serial.println("System ready.");

}



// =====================================================

// MAIN LOOP

// =====================================================

void loop() {



  if (WiFi.status() == WL_CONNECTED && Blynk.connected()) {

    Blynk.run();

  }



  readTemperature();



  checkTemperatureBuzzer();



  readMAX30102();



  readECG();



  checkLowHeartRate();



  // LCD

  if (millis() - lastLCD >= LCD_PAGE_INTERVAL) {



    lastLCD = millis();



    updateLCD();

  }



  // Serial Monitor

  if (millis() - lastPrint >= PRINT_INTERVAL) {



    lastPrint = millis();



    printSensorData();

  }



  // ThingSpeak

  if (millis() - lastThingSpeak >= THINGSPEAK_INTERVAL) {



    lastThingSpeak = millis();



    sendToThingSpeak();

  }



  delay(1);

}



// =====================================================

// WIFI CONNECTION

// =====================================================

void connectWiFi() {



  Serial.print("Connecting to Wi-Fi");



  WiFi.mode(WIFI_STA);



  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);



  int attempts = 0;



  while (WiFi.status() != WL_CONNECTED && attempts < 30) {



    delay(500);



    Serial.print(".");



    attempts++;

  }



  Serial.println();



  if (WiFi.status() == WL_CONNECTED) {



    Serial.print("Wi-Fi connected. IP: ");

    Serial.println(WiFi.localIP());



  } else {



    Serial.println("Wi-Fi connection failed.");

  }

}



// =====================================================

// TEMPERATURE

// =====================================================

void readTemperature() {



  if (millis() - lastTempRead < TEMP_INTERVAL) return;



  lastTempRead = millis();



  float t = ds18b20.getTempCByIndex(0);



  ds18b20.requestTemperatures();



  if (t == DEVICE_DISCONNECTED_C || t < -55 || t > 125) {



    temperatureValid = false;



    return;

  }



  temperatureC = t;



  temperatureValid = true;

}



// =====================================================

// BUZZER (intermittent beep at or above the limit)

// =====================================================

void checkTemperatureBuzzer() {



  // Invalid reading or below limit: buzzer off

  if (!temperatureValid || temperatureC < TEMP_LIMIT) {



    buzzerState = false;



    digitalWrite(BUZZER_PIN, LOW);



    return;

  }



  // Temperature at or above limit: toggle without blocking the program

  if (millis() - lastBuzzerToggle >= BUZZER_INTERVAL) {



    lastBuzzerToggle = millis();



    buzzerState = !buzzerState;



    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);

  }

}



// =====================================================

// MAX30102 HEART RATE

// =====================================================

void readMAX30102() {



  max30102.check();



  while (max30102.available()) {



    redValue = max30102.getRed();

    irValue = max30102.getIR();



    max30102.nextSample();



    fingerDetected = (irValue >= FINGER_IR_THRESHOLD);



    if (!fingerDetected) {



      heartRateValid = false;

      spo2Valid = false;



      heartRate = 0;

      spo2 = 0;

      previousSpO2 = 0;



      spo2BufferIndex = 0;

      hrHistoryIndex = 0;

      hrHistoryCount = 0;



      lastPulseBeat = 0;



      continue;

    }



    // Heart rate detection

    if (checkForBeat(irValue)) {



      unsigned long now = millis();



      if (lastPulseBeat > 0) {



        unsigned long interval = now - lastPulseBeat;



        if (interval >= BEAT_MIN_INTERVAL && interval <= BEAT_MAX_INTERVAL) {



          float bpm = 60000.0 / interval;



          if (bpm >= BPM_MIN && bpm <= BPM_MAX) {



            hrHistory[hrHistoryIndex] = bpm;



            hrHistoryIndex = (hrHistoryIndex + 1) % 4;



            if (hrHistoryCount < 4) {

              hrHistoryCount++;

            }



            heartRate = calculateAverage(hrHistory, hrHistoryCount);



            heartRateValid = true;

          }

        }

      }



      lastPulseBeat = now;

    }



    // SpO2 buffer

    redBuffer[spo2BufferIndex] = (uint32_t)redValue;

    irBuffer[spo2BufferIndex] = (uint32_t)irValue;



    spo2BufferIndex++;



    if (spo2BufferIndex >= SPO2_BUFFER_SIZE) {



      calculateSpO2();



      spo2BufferIndex = 0;

    }

  }



  if (lastPulseBeat > 0 && millis() - lastPulseBeat > 5000) {



    heartRateValid = false;

  }

}



// =====================================================

// SPO2 ESTIMATE

// =====================================================

void calculateSpO2() {



  double redDC = 0;

  double irDC = 0;



  for (int i = 0; i < SPO2_BUFFER_SIZE; i++) {



    redDC += redBuffer[i];

    irDC += irBuffer[i];

  }



  redDC /= SPO2_BUFFER_SIZE;

  irDC /= SPO2_BUFFER_SIZE;



  if (redDC <= 0 || irDC <= 0) {



    spo2Valid = false;

    return;

  }



  double redACSum = 0;

  double irACSum = 0;



  for (int i = 0; i < SPO2_BUFFER_SIZE; i++) {



    double rd = redBuffer[i] - redDC;

    double id = irBuffer[i] - irDC;



    redACSum += rd * rd;

    irACSum += id * id;

  }



  double redAC = sqrt(redACSum / SPO2_BUFFER_SIZE);

  double irAC = sqrt(irACSum / SPO2_BUFFER_SIZE);



  if (redAC <= 0 || irAC <= 0) {



    spo2Valid = false;

    return;

  }



  double ratio = (redAC / redDC) / (irAC / irDC);



  double estimate = 110.0 - (25.0 * ratio);



  if (estimate > 100) estimate = 100;

  if (estimate < 70) estimate = 70;



  if (previousSpO2 == 0) {



    previousSpO2 = estimate;



  } else {



    previousSpO2 = (previousSpO2 * 0.7) + (estimate * 0.3);

  }



  spo2 = previousSpO2;



  spo2Valid = true;

}



// =====================================================

// ECG RESET

// =====================================================

void resetECG() {



  ecgValid = false;

  ecgBpm = 0;



  ecgInit = false;

  ecgAbove = false;



  ecgLastBeat = 0;



  ecgHistoryIndex = 0;

  ecgHistoryCount = 0;



  for (int i = 0; i < ECG_HR_SAMPLES; i++) {



    ecgHistory[i] = 0;

  }

}



// =====================================================

// AD8232 ECG

// =====================================================

void readECG() {



  if (millis() - lastECGSample < ECG_SAMPLE_INTERVAL) return;



  lastECGSample = millis();



  ecgRaw = analogRead(ECG_OUTPUT_PIN);



  bool loPlus = digitalRead(ECG_LO_PLUS_PIN);

  bool loMinus = digitalRead(ECG_LO_MINUS_PIN);



  // Electrode off: discard ECG data

  if (loPlus == HIGH || loMinus == HIGH) {



    ecgLeadsOff = true;



    resetECG();



    return;

  }



  ecgLeadsOff = false;



  if (!ecgInit) {



    ecgPeak = ecgRaw;

    ecgTrough = ecgRaw;



    ecgInit = true;



    return;

  }



  ecgPeak -= (ecgPeak - ecgTrough) * 0.01;



  if (ecgRaw > ecgPeak) {

    ecgPeak = ecgRaw;

  }



  ecgTrough += (ecgPeak - ecgTrough) * 0.01;



  if (ecgRaw < ecgTrough) {

    ecgTrough = ecgRaw;

  }



  float amplitude = ecgPeak - ecgTrough;



  if (ecgValid && millis() - ecgLastBeat > 5000) {



    ecgValid = false;

    ecgHistoryCount = 0;

  }



  if (amplitude < ECG_MIN_AMPLITUDE) {



    ecgAbove = false;



    return;

  }



  float upperThreshold = ecgTrough + amplitude * 0.70;

  float lowerThreshold = ecgTrough + amplitude * 0.45;



  if (!ecgAbove && ecgRaw > upperThreshold) {



    ecgAbove = true;



    unsigned long now = millis();



    if (ecgLastBeat > 0) {



      unsigned long interval = now - ecgLastBeat;



      if (interval >= BEAT_MIN_INTERVAL && interval <= BEAT_MAX_INTERVAL) {



        float bpm = 60000.0 / interval;



        if (bpm >= BPM_MIN && bpm <= BPM_MAX) {



          ecgHistory[ecgHistoryIndex] = bpm;



          ecgHistoryIndex =

            (ecgHistoryIndex + 1) % ECG_HR_SAMPLES;



          if (ecgHistoryCount < ECG_HR_SAMPLES) {

            ecgHistoryCount++;

          }



          ecgBpm = calculateAverage(ecgHistory, ecgHistoryCount);



          ecgValid = true;

        }

      }

    }



    ecgLastBeat = now;



  } else if (ecgAbove && ecgRaw < lowerThreshold) {



    ecgAbove = false;

  }

}



// =====================================================

// BLYNK LOW HEART RATE ALERT

// ACTUAL SENSOR READING ONLY

// =====================================================

void checkLowHeartRate() {



  if (!heartRateValid) {



    lowHRCount = 0;



    return;

  }



  if (heartRate < LOW_HR_LIMIT) {



    if (lowHRCount < LOW_HR_REQUIRED_COUNT) {



      lowHRCount++;

    }



    if (lowHRCount >= LOW_HR_REQUIRED_COUNT &&

        !lowHRAlertSent) {



      Serial.println("Low heart-rate alert.");



      if (Blynk.connected()) {



        Blynk.logEvent(

          "heart_rate_low",

          String("Heart Rate Low: ") +

          String(heartRate, 0) +

          " BPM"

        );

      }



      lowHRAlertSent = true;

    }



  } else {



    lowHRCount = 0;

    lowHRAlertSent = false;

  }

}



// =====================================================

// AVERAGE

// =====================================================

float calculateAverage(float values[], int count) {



  if (count <= 0) return 0;



  float total = 0;



  for (int i = 0; i < count; i++) {



    total += values[i];

  }



  return total / count;

}



// =====================================================

// LCD DISPLAY

// =====================================================

void updateLCD() {



  lcd.clear();



  // PAGE 1 - TEMPERATURE

  if (lcdPage == 0) {



    lcd.setCursor(0, 0);

    lcd.print("TEMPERATURE");



    lcd.setCursor(0, 1);



    if (temperatureValid) {



      lcd.print(temperatureC, 1);

      lcd.write((uint8_t)223);

      lcd.print("C");



      if (temperatureC >= TEMP_LIMIT) {



        lcd.setCursor(10, 1);

        lcd.print("ALERT!");

      }



    } else {



      lcd.print("Sensor Error");

    }

  }



  // PAGE 2 - HEART RATE

  else if (lcdPage == 1) {



    lcd.setCursor(0, 0);

    lcd.print("HEART RATE");



    lcd.setCursor(0, 1);



    if (heartRateValid) {



      lcd.print(heartRate, 0);

      lcd.print(" BPM");



      if (heartRate < LOW_HR_LIMIT) {



        lcd.setCursor(12, 1);

        lcd.print("LOW");

      }



    } else {



      lcd.print("-- BPM");

    }

  }



  // PAGE 3 - SPO2

  else if (lcdPage == 2) {



    lcd.setCursor(0, 0);

    lcd.print("SpO2");



    lcd.setCursor(0, 1);



    if (spo2Valid) {



      lcd.print(spo2, 1);

      lcd.print(" %");



    } else {



      lcd.print("-- %");

    }

  }



  // PAGE 4 - SYSTEM STATUS

  else if (lcdPage == 3) {



    lcd.setCursor(0, 0);

    lcd.print("SYSTEM STATUS");



    lcd.setCursor(0, 1);



    if (!heartRateValid) {



      lcd.print("Check finger");



    } else if (heartRate < LOW_HR_LIMIT) {



      lcd.print("HR LOW");



    } else {



      lcd.print("HR detected");

    }

  }



  // PAGE 5 - ECG HEART RATE

  else if (lcdPage == 4) {



    lcd.setCursor(0, 0);

    lcd.print("ECG HEART RATE");



    lcd.setCursor(0, 1);



    if (ecgLeadsOff) {



      lcd.print("Leads off");



    } else if (ecgValid) {



      lcd.print(ecgBpm, 0);

      lcd.print(" BPM");



    } else {



      lcd.print("-- BPM");

    }

  }



  lcdPage++;



  if (lcdPage > 4) {

    lcdPage = 0;

  }

}



// =====================================================

// THINGSPEAK UPLOAD (valid readings only)

// =====================================================

void sendToThingSpeak() {



  if (WiFi.status() != WL_CONNECTED) {



    Serial.println("WiFi disconnected. Upload skipped.");



    return;

  }



  // Build URL with valid fields only

  String url =

    String("http://api.thingspeak.com/update?api_key=") +

    THINGSPEAK_API_KEY;



  int fieldCount = 0;



  // Field 1 - Temperature

  if (temperatureValid) {



    url += "&field1=" + String(temperatureC, 2);

    fieldCount++;

  }



  // Field 2 - Heart Rate (MAX30102)

  if (heartRateValid) {



    url += "&field2=" + String(heartRate, 1);

    fieldCount++;

  }



  // Field 3 - SpO2

  if (spo2Valid) {



    url += "&field3=" + String(spo2, 1);

    fieldCount++;

  }



  // Field 4 - ECG Heart Rate (AD8232)

  if (ecgValid) {



    url += "&field4=" + String(ecgBpm, 1);

    fieldCount++;

  }



  Serial.println();

  Serial.println("THINGSPEAK UPLOAD");



  Serial.print("Temperature: ");

  if (temperatureValid) {

    Serial.println(temperatureC, 2);

  } else {

    Serial.println("Not sent");

  }



  Serial.print("Heart Rate: ");

  if (heartRateValid) {

    Serial.println(heartRate, 1);

  } else {

    Serial.println("Not sent");

  }



  Serial.print("SpO2: ");

  if (spo2Valid) {

    Serial.println(spo2, 1);

  } else {

    Serial.println("Not sent");

  }



  Serial.print("ECG Heart Rate: ");

  if (ecgValid) {

    Serial.println(ecgBpm, 1);

  } else {

    Serial.println("Not sent");

  }



  if (fieldCount == 0) {



    Serial.println("No valid readings. Upload skipped.");



    return;

  }



  HTTPClient http;



  http.setTimeout(10000);



  http.begin(url);



  int httpCode = http.GET();



  Serial.print("HTTP Response: ");

  Serial.println(httpCode);



  if (httpCode > 0) {



    String response = http.getString();



    Serial.print("ThingSpeak Entry ID: ");

    Serial.println(response);



    if (response.toInt() > 0) {



      Serial.println("Upload successful.");



    } else {



      Serial.println("Update rejected. Check API key and channel.");

    }



  } else {



    Serial.print("Upload error: ");

    Serial.println(http.errorToString(httpCode));

  }



  http.end();

}



// =====================================================

// SERIAL MONITOR

// =====================================================

void printSensorData() {



  Serial.println();

  Serial.println("----------------------------------------");



  Serial.print("Temperature : ");



  if (temperatureValid) {



    Serial.print(temperatureC, 2);

    Serial.println(" C");



  } else {



    Serial.println("Sensor Error");

  }



  Serial.print("Buzzer      : ");



  Serial.println(

    (temperatureValid && temperatureC >= TEMP_LIMIT)

    ? "ALERT" : "OFF"

  );



  if (temperatureValid && temperatureC >= TEMP_LIMIT) {



    Serial.println("WARNING: HIGH TEMPERATURE!");

  }



  Serial.print("Heart Rate  : ");



  if (heartRateValid) {



    Serial.print(heartRate, 1);

    Serial.println(" BPM");



  } else {



    Serial.println("-- (no valid reading)");

  }



  Serial.print("MAX30102 RED: ");

  Serial.println(redValue);



  Serial.print("MAX30102 IR : ");

  Serial.println(irValue);



  Serial.print("Finger      : ");



  Serial.println(

    fingerDetected ? "DETECTED" : "NOT DETECTED"

  );



  Serial.print("SpO2        : ");



  if (spo2Valid) {



    Serial.print(spo2, 1);

    Serial.println(" %");



  } else {



    Serial.println("-- (no valid reading)");

  }



  Serial.print("ECG         : ");



  if (ecgLeadsOff) {



    Serial.println("Leads off");



  } else if (ecgValid) {



    Serial.print(ecgBpm, 1);

    Serial.println(" BPM");



  } else {



    Serial.println("-- (no valid reading)");

  }



  Serial.print("ECG raw     : ");

  Serial.println(ecgRaw);



  Serial.print("LO+         : ");

  Serial.println(digitalRead(ECG_LO_PLUS_PIN));



  Serial.print("LO-         : ");

  Serial.println(digitalRead(ECG_LO_MINUS_PIN));



  Serial.println("----------------------------------------");

}
