#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "HX711.h"
// =====================================================================
//  KONFIGURASI WIFI & MQTT BROKER GRATIS (HIVEMQ)
// =====================================================================
const char* WIFI_SSID   = "BNN PURBALINGGA";      // <-- Ganti dengan nama WiFi / Hotspot
const char* WIFI_PASS   = "Aditiaaaa";  // <-- Ganti dengan password WiFi
const char* MQTT_BROKER = "broker.hivemq.com";
const int   MQTT_PORT   = 1883;                 // 1883 = TCP (non-TLS)
const char* MQTT_USER   = "";                   // <-- user broker
const char* MQTT_PASS   = "";                   // <-- password broker
const char* DEVICE_ID   = "ESP32-INFUS01";
const char* TOPIC_TELEMETRY = "infusense/ESP32-INFUS01/telemetry";
const char* TOPIC_COMMAND   = "infusense/ESP32-INFUS01/command";

WiFiClient espClient;
PubSubClient mqtt(espClient);
unsigned long lastWifiAttempt = 0;
unsigned long lastMqttAttempt = 0;
bool forceTelemetry = false;  // Kirim data seketika saat ada perubahan/perintah
// =====================================================================
//  PIN
// =====================================================================
const int PIN_PHOTODIODE = 34;  // OUT sensor photodiode (GPIO 34 = input only)
const int PIN_SERVO      = 12;  // sinyal servo
const int DT_PIN         = 16;  // HX711 DT
const int SCK_PIN        = 4;   // HX711 SCK
const int SDA_PIN        = 21;  // LCD I2C
const int SCL_PIN        = 22;  // LCD I2C
const int TARE_PIN       = 27;  // tombol tare

// Pin Indikator LED & Buzzer
const int PIN_LED_HIJAU  = 17;  // LED Hijau (penuh s.d. 30%)
const int PIN_LED_KUNING = 18;  // LED Kuning (< 30% s.d. 15%)
const int PIN_LED_MERAH  = 19;  // LED Merah (< 15%)
const int PIN_BUZZER     = 23;  // Buzzer (< 10%)
// =====================================================================
//  PENGATURAN SERVO (0 - 180 DERAJAT)
// =====================================================================
const int SUDUT_BUKA_PENUH  = 0;    // selang terbuka penuh (0 derajat)
const int SUDUT_TUTUP_PENUH = 180;  // selang terjepit rapat (180 derajat)
// =====================================================================
//  PENGATURAN KONTROL TETESAN (TUNED: STABIL & PRESISI)
// =====================================================================
const int  TOLERANSI_TPM = 3;           // toleransi +/- 3 TPM dari target dianggap Stabil
const unsigned long KONTROL_MS = 2200;  // jeda minimal antar koreksi (2,2 detik)

// =====================================================================
//  PENGATURAN PHOTODIODE
// =====================================================================
const unsigned long DEBOUNCE_MS     = 200;    // jeda minimal antar tetes
const unsigned long TIMEOUT_MIN_MS  = 8000;   // batas minimal "aliran berhenti"
const int IV_N = 3;                           // rata-rata 3 interval tetes terakhir

// =====================================================================
//  PENGATURAN LOAD CELL
// =====================================================================
const float MAX_GRAM   = 5000.0;  // kapasitas 5 kg
const float EMA_ALPHA  = 0.70;    // respons berat cepat
const float ZERO_BAND  = 2.0;     // di bawah ini ditampilkan 0 g
const float JUMP_RESET = 20.0;    // langsung lompat jika perubahan > 20 g
const int   BUF_N      = 5;       // buffer 5 sampel

// =====================================================================
//  OBJEK
// =====================================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);
HX711 scale;
Preferences prefs;
Servo servoInfus;

// ---------- parameter yang bisa diubah via Serial/Web & tersimpan ----------
int   targetTPM       = 20;     // target tetes per menit
float faktorTetes     = 20.0;   // 20 tetes/mL (makro) atau 60 tetes/mL (mikro)
float batasHabis      = 50.0;   // alarm jika berat total < nilai ini (gram), 0 = nonaktif
float kapasitasCairan = 500.0;  // kapasitas cairan penuh (gram/mL), default 500 mL

// ---------- status servo ----------
int  servoPos    = SUDUT_TUTUP_PENUH;
int  servoTarget = SUDUT_TUTUP_PENUH;
bool autoMode    = false;       // default MANUAL agar tidak jalan otomatis sendiri
const char* statusStr = "Manual";
unsigned long lastKontrol = 0;
unsigned long lastServoMoveMs = 0;

// ---------- data photodiode (diisi oleh ISR) ----------
volatile unsigned long totalTetes = 0;
volatile unsigned long waktuTetesTerakhir = 0;
volatile unsigned long intervalTetes = 0;
volatile bool adaTetesBaru = false;

unsigned long ivBuf[IV_N];
int ivCount = 0;
int ivIdx   = 0;

// ---------- data load cell ----------
float calFactor    = 0;
long  baseOffset   = 0;
long  tareOffset   = 0;
bool  baseSet      = false;
long  rawBuf[BUF_N];
int   rawCount     = 0;
int   rawIdx       = 0;
unsigned long lastSampleMs = 0;
float smooth       = 0;
bool  firstReading = true;
float beratTampil  = 0;
float gross        = 0;
float persenCairan = 0;
long  rawNet       = 0;
bool  overload     = false;
bool  armed        = false;
bool  alarmHabis   = false;
long  lastSpread   = 0;

// =====================================================================
//  HELPER VALIDASI ANGKA
// =====================================================================
bool isValidNumber(const String& str) {
  if (str.length() == 0) return false;
  for (unsigned int i = 0; i < str.length(); i++) {
    if (!isDigit(str.charAt(i))) return false;
  }
  return true;
}

// =====================================================================
//  ISR PHOTODIODE
// =====================================================================
void IRAM_ATTR deteksiTetesISR() {
  unsigned long sekarang = millis();
  unsigned long selisih = sekarang - waktuTetesTerakhir;
  if (selisih >= DEBOUNCE_MS) {
    if (waktuTetesTerakhir > 0) intervalTetes = selisih;
    waktuTetesTerakhir = sekarang;
    totalTetes++;
    adaTetesBaru = true;
  }
}

unsigned long bacaWaktuTetes() {
  noInterrupts();
  unsigned long t = waktuTetesTerakhir;
  interrupts();
  return t;
}

unsigned long timeoutAktif() {
  unsigned long t = TIMEOUT_MIN_MS;
  if (targetTPM > 0) {
    unsigned long t3 = 180000UL / (unsigned long)targetTPM;
    if (t3 > t) t = t3;
  }
  return t;
}

void prosesTetes() {
  unsigned long total, interval;
  bool baru;
  noInterrupts();
  total = totalTetes;
  interval = intervalTetes;
  baru = adaTetesBaru;
  adaTetesBaru = false;
  interrupts();

  if (!baru) return;
  if (interval == 0) return;
  if (interval > timeoutAktif()) {
    ivCount = 0;
    ivIdx = 0;
    return;
  }
  ivBuf[ivIdx] = interval;
  ivIdx = (ivIdx + 1) % IV_N;
  if (ivCount < IV_N) ivCount++;

  Serial.print("Tetes ke-");
  Serial.print(total);
  Serial.print(" | interval ");
  Serial.print(interval);
  Serial.println(" ms");
}

float getTPM() {
  if (ivCount == 0) return 0;
  unsigned long sum = 0;
  for (int i = 0; i < ivCount; i++) sum += ivBuf[i];
  float avg = (float)sum / ivCount;
  float tpm = 60000.0 / avg;

  unsigned long sejak = millis() - bacaWaktuTetes();
  if (sejak > avg * 1.3) {
    float tpmMax = 60000.0 / (float)sejak;
    if (tpmMax < tpm) tpm = tpmMax;
  }
  return tpm;
}

// =====================================================================
//  SERVO (LANGSUNG, HALUS & TERKENDALI)
// =====================================================================
void setServoAngle(int angle) {
  angle = constrain(angle, SUDUT_BUKA_PENUH, SUDUT_TUTUP_PENUH);
  servoTarget = angle;
  if (servoPos != servoTarget) {
    servoPos = servoTarget;
    servoInfus.write(servoPos);
    lastServoMoveMs = millis();
    forceTelemetry = true;
  }
}

void updateServo() {
  if (servoPos == servoTarget) return;
  servoPos = constrain(servoTarget, SUDUT_BUKA_PENUH, SUDUT_TUTUP_PENUH);
  servoInfus.write(servoPos);
  lastServoMoveMs = millis();
  forceTelemetry = true;
}

void kontrolTetesan() {
  if (!autoMode) { statusStr = "Manual"; return; }

  if (alarmHabis) {
    setServoAngle(SUDUT_TUTUP_PENUH);
    statusStr = "HABIS";
    return;
  }

  unsigned long now = millis();
  if (now - lastKontrol < KONTROL_MS) return;

  unsigned long last = bacaWaktuTetes();
  unsigned long tout = timeoutAktif();
  float tpm = 0;
  bool henti = false;

  if (last == 0 || (now - last > tout)) {
    tpm = 0;
    henti = true;
  } else {
    // Wajib menunggu minimal 1 tetesan baru jatuh SETELAH servo terakhir bergerak
    // agar sistem tidak mengoreksi dua kali sebelum efek gerakan servo terbaca.
    if (lastServoMoveMs > 0 && last <= lastServoMoveMs) {
      return;
    }
    if (ivCount >= 1) {
      tpm = getTPM();
    } else {
      statusStr = "Menunggu";
      return;
    }
  }

  lastKontrol = now;

  int selisih = (int)roundf(tpm) - targetTPM;

  // Toleransi +/- 3 TPM dari target dianggap Stabil (servo diam total)
  if (!henti && abs(selisih) <= TOLERANSI_TPM) {
    statusStr = "Stabil";
    return;
  }

  int absErr = abs(selisih);
  int langkah = 1;

  if (henti) {
    // Jika aliran berhenti total: buka bertahap agar tidak kebablasan ke zona banjir
    langkah = (servoPos < 150) ? 15 : 4;
  } else if (servoPos >= 165) {
    // Zona jepit presisi (165 - 180 derajat): perubahan 1 derajat sangat sensitif
    if (absErr <= 8)       langkah = 1;
    else if (absErr <= 25) langkah = 2;
    else                   langkah = 3;
  } else if (servoPos >= 145) {
    // Zona transisi (145 - 164 derajat)
    if (absErr <= 10)      langkah = 2;
    else if (absErr <= 30) langkah = 4;
    else                   langkah = 6;
  } else {
    // Zona longgar (0 - 144 derajat): aliran masih deras, butuh langkah besar
    langkah = map(absErr, 4, 150, 8, 20);
    langkah = constrain(langkah, 8, 20);
  }

  int sudutBaru = servoTarget;
  if (selisih > 0) {
    sudutBaru += langkah;
    statusStr = "Cepat";
    Serial.print("[ADJUST] Terlalu cepat (+");
    Serial.print(selisih);
    Serial.print(" TPM). Menjepit ke sudut: ");
  } else {
    sudutBaru -= langkah;
    statusStr = henti ? "HENTI" : "Lambat";
    Serial.print("[ADJUST] Terlalu lambat (");
    Serial.print(selisih);
    Serial.print(" TPM). Melonggarkan ke sudut: ");
  }

  sudutBaru = constrain(sudutBaru, SUDUT_BUKA_PENUH, SUDUT_TUTUP_PENUH);
  int deltaSudut = abs(sudutBaru - servoPos);

  Serial.println(sudutBaru);
  setServoAngle(sudutBaru);

  // Jika perubahan sudut cukup besar (>= 8 derajat), bersihkan rata-rata tetesan lama
  if (deltaSudut >= 8) {
    ivCount = 0;
    ivIdx = 0;
  }

  if (henti && servoPos <= SUDUT_BUKA_PENUH) {
    statusStr = "Cek selg";
    Serial.println("[PERINGATAN] Servo terbuka penuh tapi tidak ada tetesan.");
  }
}

// =====================================================================
//  LOAD CELL (NON-BLOCKING MQTT SAFE)
// =====================================================================
void resetFilterBuffer(long initialRaw) {
  for (int i = 0; i < BUF_N; i++) rawBuf[i] = initialRaw;
  rawCount = BUF_N;
  rawIdx = 0;
  smooth = 0;
  beratTampil = 0;
  firstReading = true;
}

bool readRawBlocking(long &result, int n) {
  long v[48];
  int count = 0;
  if (n > 48) n = 48;
  for (int i = 0; i < n; i++) {
    unsigned long t0 = millis();
    while (!scale.is_ready()) {
      if (mqtt.connected()) mqtt.loop();
      if (millis() - t0 > 600) break;
      delay(1);
    }
    if (!scale.is_ready()) return false;
    v[count++] = scale.read();
  }
  if (count < 5) return false;
  for (int i = 1; i < count; i++) {
    long key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  int trim = max(1, count / 5);
  long long sum = 0;
  int used = 0;
  for (int i = trim; i < count - trim; i++) { sum += v[i]; used++; }
  lastSpread = v[count - 1 - trim] - v[trim];
  result = (long)(sum / used);
  return true;
}

bool ambilDariBuffer(long &result) {
  if (rawCount < 5) return false;
  long v[BUF_N];
  for (int i = 0; i < rawCount; i++) v[i] = rawBuf[i];
  for (int i = 1; i < rawCount; i++) {
    long key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  long long sum = 0;
  int used = 0;
  for (int i = 1; i < rawCount - 1; i++) { sum += v[i]; used++; }
  result = (long)(sum / used);
  return true;
}

void hitungBerat() {
  long raw;
  if (!ambilDariBuffer(raw)) return;

  if (!baseSet) {
    baseOffset = raw;
    tareOffset = raw;
    baseSet = true;
  }

  rawNet = raw - tareOffset;
  if (calFactor == 0) return;

  float net = (float)(raw - tareOffset) / calFactor;
  gross = (float)(raw - baseOffset) / calFactor;
  overload = gross > (MAX_GRAM + 50);

  if (firstReading || fabs(net - smooth) > JUMP_RESET) {
    smooth = net;
    firstReading = false;
  } else {
    smooth = EMA_ALPHA * net + (1.0 - EMA_ALPHA) * smooth;
  }
  beratTampil = (fabs(smooth) < ZERO_BAND) ? 0 : smooth;

  bool prevAlarm = alarmHabis;
  if (batasHabis > 0) {
    if (!armed && gross > batasHabis + 100) armed = true;
    if (armed && gross < batasHabis) alarmHabis = true;
    if (gross > batasHabis + 100) alarmHabis = false;
  } else {
    alarmHabis = false;
  }
  if (prevAlarm != alarmHabis) forceTelemetry = true;

  float beratCairan = gross - batasHabis;
  if (beratCairan < 0) beratCairan = 0;
  if (kapasitasCairan > 0) {
    persenCairan = constrain((beratCairan / kapasitasCairan) * 100.0, 0.0, 100.0);
  } else {
    persenCairan = 0;
  }
}

void sampleScale() {
  if (!scale.is_ready()) return;
  long r = scale.read();
  lastSampleMs = millis();
  if (millis() - lastServoMoveMs < 200) return;
  rawBuf[rawIdx] = r;
  rawIdx = (rawIdx + 1) % BUF_N;
  if (rawCount < BUF_N) rawCount++;
  hitungBerat();
}

bool weightOk() {
  return (millis() - lastSampleMs) < 2000;
}

// =====================================================================
//  INDIKATOR LED (HIJAU, KUNING, MERAH) & BUZZER
// =====================================================================
const char* ledState = "off";   // "off" | "hijau" | "kuning" | "merah"
bool buzzerOn = false;

void setIndikator(bool hijau, bool kuning, bool merah, bool buzzer) {
  digitalWrite(PIN_LED_HIJAU,  hijau  ? HIGH : LOW);
  digitalWrite(PIN_LED_KUNING, kuning ? HIGH : LOW);
  digitalWrite(PIN_LED_MERAH,  merah  ? HIGH : LOW);
  digitalWrite(PIN_BUZZER,     buzzer ? HIGH : LOW);
  ledState = hijau ? "hijau" : (kuning ? "kuning" : (merah ? "merah" : "off"));
  buzzerOn = buzzer;
}

void updateIndikator() {
  if (calFactor == 0 || !weightOk()) {
    setIndikator(false, false, false, false);
    return;
  }

  bool adaKantong = armed || (gross > batasHabis + 10.0);
  if (!adaKantong) {
    setIndikator(false, false, false, false);
    return;
  }

  if (persenCairan >= 30.0) {
    setIndikator(true, false, false, false);
  } else if (persenCairan >= 15.0) {
    setIndikator(false, true, false, false);
  } else {
    setIndikator(false, false, true, persenCairan < 10.0);
  }
}

bool doTare() {
  long raw;
  if (!readRawBlocking(raw, 12)) return false;
  tareOffset = raw;
  resetFilterBuffer(raw);
  forceTelemetry = true;
  return true;
}

bool doCalibrate(float knownGram) {
  if (knownGram <= 0) return false;
  long raw;
  if (!readRawBlocking(raw, 15)) return false;
  long netRaw = raw - tareOffset;
  float f = (float)netRaw / knownGram;
  if (fabs(f) < 1.0) return false;
  if (lastSpread > labs(netRaw) / 15) {
    Serial.print("Terlalu berisik/belum stabil, spread = ");
    Serial.println(lastSpread);
    return false;
  }
  calFactor = f;
  prefs.putFloat("cal", calFactor);
  resetFilterBuffer(raw);
  hitungBerat();
  forceTelemetry = true;
  return true;
}

// =====================================================================
//  LCD (UPDATE TIAP 250 MS)
// =====================================================================
void lcdLine(uint8_t row, const char* s) {
  char b[24];
  snprintf(b, sizeof(b), "%-16.16s", s);
  lcd.setCursor(0, row);
  lcd.print(b);
}

void updateLCD() {
  static unsigned long t = 0;
  if (millis() - t < 250) return;
  t = millis();

  char b[40];
  snprintf(b, sizeof(b), "TPM:%4.1f/%d S%3d", getTPM(), targetTPM, servoPos);
  lcdLine(0, b);

  if (alarmHabis)            lcdLine(1, "CAIRAN HABIS!");
  else if (!weightOk())      lcdLine(1, "HX711 ERROR");
  else if (calFactor == 0)   lcdLine(1, "Blm kalibrasi");
  else if (overload)         lcdLine(1, "OVERLOAD! maks5kg");
  else {
    snprintf(b, sizeof(b), "%5.0fg %s", beratTampil, statusStr);
    lcdLine(1, b);
  }
}

// =====================================================================
//  TOMBOL TARE
// =====================================================================
void handleButton() {
  static bool lastState = HIGH;
  static unsigned long lastChange = 0;
  bool state = digitalRead(TARE_PIN);

  if (state != lastState && millis() - lastChange > 50) {
    lastChange = millis();
    lastState = state;
    if (state == LOW) {
      lcdLine(0, "Tare...");
      lcdLine(1, "");
      bool ok = doTare();
      lcdLine(1, ok ? "Selesai: 0 g" : "Gagal!");
      Serial.println(ok ? "Tare OK" : "Tare GAGAL");
    }
  }
}

// =====================================================================
//  PERINTAH SERIAL & MQTT
// =====================================================================
void tampilkanBantuan() {
  Serial.println("=== PERINTAH ===");
  Serial.println("  s20     -> set target 20 tetes/menit");
  Serial.println("  f20     -> faktor tetes 20 (makro) / f60 (mikro)");
  Serial.println("  0..180  -> gerakkan servo manual langsung (contoh: 90)");
  Serial.println("  a60     -> servo manual ke sudut 60 (0 - 180)");
  Serial.println("  o       -> aktifkan mode otomatis");
  Serial.println("  t       -> tare");
  Serial.println("  k500    -> kalibrasi load cell dgn beban 500 g");
  Serial.println("  z       -> set nol sebenarnya (timbangan kosong)");
  Serial.println("  h50     -> alarm cairan habis bila berat total < 50 g");
  Serial.println("  c500    -> set kapasitas cairan infus penuh (default 500 g/mL)");
  Serial.println("  r       -> lihat nilai raw load cell");
}

void prosesPerintahTeks(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (isValidNumber(cmd)) {
    int angle = cmd.toInt();
    if (angle >= SUDUT_BUKA_PENUH && angle <= SUDUT_TUTUP_PENUH) {
      autoMode = false;
      prefs.putBool("auto", false);
      setServoAngle(angle);
      forceTelemetry = true;
      Serial.print("Mode MANUAL. Servo ke sudut ");
      Serial.println(angle);
    } else {
      Serial.println("Sudut di luar jangkauan! Masukkan angka 0 - 180.");
    }
    return;
  }

  char c = tolower(cmd[0]);
  String arg = cmd.substring(1);

  if (c == 's') {
    int v = arg.toInt();
    if (v >= 1 && v <= 200) {
      targetTPM = v;
      prefs.putInt("tpm", targetTPM);
      lastKontrol = 0;
      forceTelemetry = true;
      Serial.print("Target diset: ");
      Serial.print(targetTPM);
      Serial.println(" tetes/menit");
    }
  }
  else if (c == 'f') {
    float v = arg.toFloat();
    if (v == 20 || v == 60 || v == 15 || v == 10) {
      faktorTetes = v;
      prefs.putFloat("fk", faktorTetes);
      forceTelemetry = true;
      Serial.print("Faktor tetes: ");
      Serial.println(faktorTetes, 0);
    }
  }
  else if (c == 'a') {
    if (!isValidNumber(arg)) {
      Serial.println("Format salah. Ketik angka 0 - 180 (contoh: a90 atau 90).");
      return;
    }
    int v = arg.toInt();
    if (v >= SUDUT_BUKA_PENUH && v <= SUDUT_TUTUP_PENUH) {
      autoMode = false;
      prefs.putBool("auto", false);
      setServoAngle(v);
      forceTelemetry = true;
      Serial.print("Mode MANUAL. Servo ke sudut ");
      Serial.println(v);
    }
  }
  else if (c == 'o') {
    autoMode = true;
    prefs.putBool("auto", true);
    lastKontrol = 0;
    forceTelemetry = true;
    Serial.println("Mode OTOMATIS aktif");
  }
  else if (c == 't') {
    Serial.println(doTare() ? "Tare OK" : "Tare GAGAL");
  }
  else if (c == 'k') {
    float g = arg.toFloat();
    if (doCalibrate(g)) {
      Serial.print("Kalibrasi OK, faktor = ");
      Serial.println(calFactor, 4);
    } else {
      Serial.println("Kalibrasi GAGAL.");
    }
  }
  else if (c == 'z') {
    long raw;
    if (readRawBlocking(raw, 12)) {
      baseOffset = raw;
      tareOffset = raw;
      baseSet = true;
      resetFilterBuffer(raw);
      forceTelemetry = true;
      Serial.println("Nol sebenarnya diset");
    }
  }
  else if (c == 'h') {
    batasHabis = arg.toFloat();
    prefs.putFloat("hbs", batasHabis);
    armed = false;
    alarmHabis = false;
    forceTelemetry = true;
    Serial.print("Batas habis: ");
    Serial.println(batasHabis, 0);
  }
  else if (c == 'c') {
    float cap = arg.toFloat();
    if (cap > 0) {
      kapasitasCairan = cap;
      prefs.putFloat("kap", kapasitasCairan);
      forceTelemetry = true;
      Serial.print("Kapasitas cairan penuh: ");
      Serial.print(kapasitasCairan, 0);
      Serial.println(" g/mL");
    }
  }
  else if (c == 'r') {
    long raw;
    if (readRawBlocking(raw, 9)) {
      Serial.print("Raw: "); Serial.print(raw);
      Serial.print(" | Tare: "); Serial.print(tareOffset);
      Serial.print(" | Spread: "); Serial.println(lastSpread);
    }
  }
  else {
    tampilkanBantuan();
  }
}

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  prosesPerintahTeks(cmd);
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  StaticJsonDocument<1024> doc;
  DeserializationError err = deserializeJson(doc, payload, length);

  if (err) {
    String rawCmd = "";
    for (unsigned int i = 0; i < length; i++) rawCmd += (char)payload[i];
    prosesPerintahTeks(rawCmd);
    return;
  }

  bool adaPerubahan = false;

  if (doc.containsKey("target_tpm")) {
    int v = doc["target_tpm"];
    if (v >= 1 && v <= 200) {
      targetTPM = v;
      prefs.putInt("tpm", targetTPM);
      lastKontrol = 0;
      adaPerubahan = true;
      Serial.print("[MQTT] Target TPM -> ");
      Serial.println(targetTPM);
    }
  }

  if (doc.containsKey("faktor_tetes")) {
    float v = doc["faktor_tetes"];
    if (v == 10 || v == 15 || v == 20 || v == 60) {
      faktorTetes = v;
      prefs.putFloat("fk", faktorTetes);
      adaPerubahan = true;
    }
  }

  if (doc.containsKey("batas_habis")) {
    float v = doc["batas_habis"];
    if (v >= 0) {
      batasHabis = v;
      prefs.putFloat("hbs", batasHabis);
      armed = false;
      alarmHabis = false;
      adaPerubahan = true;
    }
  }

  if (doc.containsKey("kapasitas_cairan")) {
    float v = doc["kapasitas_cairan"];
    if (v > 0) {
      kapasitasCairan = v;
      prefs.putFloat("kap", kapasitasCairan);
      adaPerubahan = true;
    }
  }

  if (doc.containsKey("servo_target")) {
    bool explicitAuto = doc.containsKey("auto_mode") && doc["auto_mode"].as<bool>();
    if (!explicitAuto) {
      if (autoMode) {
        autoMode = false;
        prefs.putBool("auto", false);
      }
      int targetAngle = (int)doc["servo_target"];
      setServoAngle(targetAngle);
      adaPerubahan = true;
      Serial.print("[MQTT] Servo Manual -> ");
      Serial.println(servoPos);
    }
  } else if (doc.containsKey("auto_mode")) {
    bool newAuto = doc["auto_mode"];
    if (newAuto != autoMode) {
      autoMode = newAuto;
      prefs.putBool("auto", autoMode);
      if (autoMode) lastKontrol = 0;
      adaPerubahan = true;
      Serial.print("[MQTT] Auto Mode -> ");
      Serial.println(autoMode ? "ON" : "OFF");
    }
  }

  String action = doc["action"] | "";
  if (action == "TARE") {
    doTare();
    adaPerubahan = true;
  } else if (action == "ZERO") {
    long raw;
    if (readRawBlocking(raw, 12)) {
      baseOffset = raw;
      tareOffset = raw;
      baseSet = true;
      resetFilterBuffer(raw);
      adaPerubahan = true;
    }
  } else if (action == "CALIBRATE") {
    float g = doc["calibrate_gram"] | 0.0;
    doCalibrate(g);
    adaPerubahan = true;
  } else if (action == "EMERGENCY_CLOSE") {
    autoMode = false;
    prefs.putBool("auto", false);
    setServoAngle(SUDUT_TUTUP_PENUH);
    adaPerubahan = true;
    Serial.println("[MQTT] TUTUP PENUH DARURAT!");
  }

  if (adaPerubahan) {
    forceTelemetry = true;
  }
}

// =====================================================================
//  KONEKSI WIFI & MQTT NON-BLOCKING STABIL
// =====================================================================
void maintainWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastWifiAttempt > 10000) {
    lastWifiAttempt = now;
    Serial.println("[WiFi] Terputus, mencoba hubungkan ulang...");
    WiFi.reconnect();
  }
}

void maintainMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (!mqtt.connected()) {
    unsigned long now = millis();
    if (now - lastMqttAttempt > 3000) {
      lastMqttAttempt = now;
      char clientId[24];
      snprintf(clientId, sizeof(clientId), "infus01%08lx", (unsigned long)esp_random());
      Serial.print("[MQTT] Menghubungkan ke broker (");
      Serial.print(clientId);
      Serial.print(")...");
      bool ok = (strlen(MQTT_USER) > 0)
        ? mqtt.connect(clientId, MQTT_USER, MQTT_PASS)
        : mqtt.connect(clientId);
      if (ok) {
        Serial.println(" TERHUBUNG!");
        mqtt.subscribe(TOPIC_COMMAND, 1);
        forceTelemetry = true;
      } else {
        Serial.print(" gagal, rc=");
        Serial.println(mqtt.state());
      }
    }
  } else {
    mqtt.loop();
  }
}

// =====================================================================
//  PUBLISH TELEMETRY KE DASHBOARD (600 MS + INSTANT ACK)
// =====================================================================
void publishTelemetryMQTT() {
  static unsigned long lastPub = 0;
  unsigned long now = millis();

  if (!mqtt.connected()) return;

  bool waktunyaRutin = (now - lastPub >= 600);
  bool waktunyaInstan = (forceTelemetry && (now - lastPub >= 120));
  if (!waktunyaRutin && !waktunyaInstan) return;

  lastPub = now;
  forceTelemetry = false;

  float tpm = getTPM();
  float mlJam = (tpm * 60.0) / faktorTetes;

  StaticJsonDocument<1024> doc;
  doc["device_id"]        = DEVICE_ID;
  doc["actual_tpm"]       = roundf(tpm * 10.0) / 10.0;
  doc["target_tpm"]       = targetTPM;
  doc["ml_jam"]           = roundf(mlJam * 10.0) / 10.0;
  doc["interval_ms"]      = intervalTetes;
  doc["total_tetes"]      = totalTetes;
  doc["servo_pos"]        = servoPos;
  doc["servo_target"]     = servoTarget;
  doc["auto_mode"]        = autoMode;
  doc["status_str"]       = statusStr;
  doc["berat_tampil"]     = roundf(beratTampil * 10.0) / 10.0;
  doc["gross"]            = roundf(gross * 10.0) / 10.0;
  doc["persen_cairan"]    = roundf(persenCairan * 10.0) / 10.0;
  doc["kapasitas_cairan"] = kapasitasCairan;
  doc["raw_net"]          = rawNet;
  doc["cal_factor"]       = calFactor;
  doc["batas_habis"]      = batasHabis;
  doc["faktor_tetes"]     = faktorTetes;
  doc["weight_ok"]        = weightOk();
  doc["overload"]         = overload;
  doc["alarm_habis"]      = alarmHabis;
  doc["armed"]            = armed;
  doc["led"]              = ledState;
  doc["buzzer"]           = buzzerOn;
  doc["uptime_ms"]        = now;

  char jsonBuffer[1024];
  size_t len = serializeJson(doc, jsonBuffer, sizeof(jsonBuffer));
  if (len > 0) {
    mqtt.publish(TOPIC_TELEMETRY, (const uint8_t*)jsonBuffer, len, false);
  }
}

void logSerial() {
  static unsigned long t = 0;
  if (millis() - t < 1000) return;
  t = millis();
  float tpm = getTPM();
  float mlJam = (tpm * 60.0) / faktorTetes;
  Serial.print("TPM ");
  Serial.print(tpm, 1);
  Serial.print("/");
  Serial.print(targetTPM);
  Serial.print(" | ");
  Serial.print(mlJam, 1);
  Serial.print(" mL/jam | Servo ");
  Serial.print(servoPos);
  Serial.print(" | Berat ");
  if (calFactor == 0) {
    Serial.print("raw ");
    Serial.print(rawNet);
  } else {
    Serial.print(beratTampil, 1);
    Serial.print(" g (");
    Serial.print(persenCairan, 0);
    Serial.print("%)");
  }
  Serial.print(" | ");
  Serial.print(statusStr);
  Serial.print(" | WiFi: ");
  Serial.print(WiFi.status() == WL_CONNECTED ? "OK" : "OFF");
  Serial.print(" | MQTT: ");
  Serial.println(mqtt.connected() ? "OK" : "OFF");
}

// =====================================================================
//  SETUP & LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  Wire.begin(SDA_PIN, SCL_PIN);
  pinMode(TARE_PIN, INPUT_PULLUP);
  pinMode(PIN_PHOTODIODE, INPUT);

  pinMode(PIN_LED_HIJAU, OUTPUT);
  pinMode(PIN_LED_KUNING, OUTPUT);
  pinMode(PIN_LED_MERAH, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  setIndikator(false, false, false, false);

  lcd.init();
  lcd.backlight();
  lcdLine(0, "Infus Otomatis");
  lcdLine(1, "Inisialisasi...");

  prefs.begin("infus", false);
  calFactor       = prefs.getFloat("cal", 0);
  targetTPM       = prefs.getInt("tpm", 20);
  faktorTetes     = prefs.getFloat("fk", 20.0);
  batasHabis      = prefs.getFloat("hbs", 50.0);
  kapasitasCairan = prefs.getFloat("kap", 500.0);
  autoMode        = prefs.getBool("auto", false);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  servoInfus.setPeriodHertz(50);
  servoInfus.attach(PIN_SERVO, 500, 2400);
  setServoAngle(SUDUT_TUTUP_PENUH);

  lastWifiAttempt = millis();
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  scale.begin(DT_PIN, SCK_PIN);
  delay(2000);

  long raw;
  if (readRawBlocking(raw, 12)) {
    baseOffset = raw;
    tareOffset = raw;
    baseSet = true;
    resetFilterBuffer(raw);
  } else {
    lcdLine(0, "HX711 ERROR!");
    lcdLine(1, "Cek kabel DT/SCK");
    Serial.println("HX711 tidak terdeteksi.");
    delay(1500);
  }

  attachInterrupt(digitalPinToInterrupt(PIN_PHOTODIODE), deteksiTetesISR, FALLING);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(10);
  mqtt.setBufferSize(1024);
  mqtt.setCallback(onMqttMessage);

  lcd.clear();
  Serial.println("=== INFUS OTOMATIS SIAP ===");
}

void loop() {
  maintainWiFi();
  maintainMQTT();
  handleButton();
  handleSerial();
  sampleScale();
  updateIndikator();
  prosesTetes();
  kontrolTetesan();
  updateServo();
  updateLCD();
  maintainMQTT();
  publishTelemetryMQTT();
  logSerial();
}