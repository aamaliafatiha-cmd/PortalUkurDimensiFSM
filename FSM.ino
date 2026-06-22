#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <NewPing.h>

const int trigPin1 = 12, echoPin1 = 11; // Tinggi
const int trigPin2 = 10, echoPin2 = 9;  // Lebar Kanan
const int trigPin3 = 8,  echoPin3 = 7;  // Lebar Kiri
const int trigPin4 = 6,  echoPin4 = 5;  // Panjang Depan
const int trigPin5 = 4,  echoPin5 = 3;  // Panjang Belakang

// Dimensi Fisik Portal Kedudukan Sensor (cm)
const float P_PORTAL = 76.0;
const float L_PORTAL = 20.0;
const float T_PORTAL = 17.5;

// Target Batas Regulasi Baku Kendaraan Standar (cm)
const float MAX_P = 23.5; 
const float MAX_L = 6.5;  
const float MAX_T = 10.5; 

// Toleransi Standar Deviasi Global Sistem (cm)
const float STANDAR_DEVIASI = 0.70;

// Konfigurasi Kompensasi Suara Aktual
const float TEMP_CELSIUS = 30.0;
const float SOUND_SPEED = 331.3 + (0.606 * TEMP_CELSIUS);
const float US_PER_CM = 1000000.0 / (SOUND_SPEED * 100.0) * 2.0;

// Nilai Kalibrasi Fisik (Zero-Offset Correction)
const float KOR_P = -0.32;  
const float KOR_L = -2.40;  
const float KOR_T = -0.80;  

// Parameter Waktu & Batas Deteksi FSM
const float DETECT_THRESHOLD = 66.5;
const unsigned long LOCK_TIME = 3000;
const unsigned long HOLD_TIME = 5000;

LiquidCrystal_I2C lcd(0x27, 16, 2);
enum SensorIndex { S_T = 0, S_L_R, S_L_L, S_P_F, S_P_B, S_COUNT };

NewPing sonar[S_COUNT] = {
  NewPing(trigPin1, echoPin1, 100),
  NewPing(trigPin2, echoPin2, 100),
  NewPing(trigPin3, echoPin3, 100),
  NewPing(trigPin4, echoPin4, 100),
  NewPing(trigPin5, echoPin5, 100)
};

enum SystemState { STATE_IDLE, STATE_LOCKING, STATE_MEASURE, STATE_HOLD };
SystemState currentState = STATE_IDLE;

float hasilP = 0.0, hasilL = 0.0, hasilT = 0.0;
unsigned long lockStartMillis = 0, holdStartMillis = 0;

void setup() {
  Serial.begin(9600);
  Wire.begin();
  lcd.begin(16, 2);
  lcd.backlight();
  lcd.clear();
  lcd.print(F("PORTAL DIMENSI"));
  
  delay(1500);
  
  // Inisialisasi Header PLX-DAQ Excel
  Serial.println(F("CLEARDATA"));
  Serial.println(F("LABEL,Time,Date,Panjang,Lebar,Tinggi,Status,ErrorP,ErrorL,ErrorT"));
  lcd.clear();
}

void loop() {
  unsigned long now = millis();

  // Eksekusi Logika Utama Finite State Machine (FSM)
  switch (currentState) {
    case STATE_IDLE: 
      displayIdle();
      if (isObjectPresent()) {
        lockStartMillis = now;
        currentState = STATE_LOCKING;
      }
      break;

    case STATE_LOCKING:
      displayLocking();
      if (!isObjectPresent()) {
        currentState = STATE_IDLE;
        break;
      }
      if (now - lockStartMillis >= LOCK_TIME) {
        currentState = STATE_MEASURE;
      }
      break;

    case STATE_MEASURE:
      performMeasurement();
      holdStartMillis = millis();
      currentState = STATE_HOLD;
      break;

    case STATE_HOLD:
      if (now - holdStartMillis >= HOLD_TIME) {
        currentState = STATE_IDLE;
      }
      break;
  }
  delay(30);
}

// Deteksi Keberadaan Objek di Area Portal
bool isObjectPresent() {
  unsigned int uS_F = sonar[S_P_F].ping_median(5); delay(40);
  unsigned int uS_B = sonar[S_P_B].ping_median(5);
  
  float dFront = (uS_F == 0) ? 99.0 : (uS_F / US_PER_CM);
  float dBack = (uS_B == 0) ? 99.0 : (uS_B / US_PER_CM);
  
  return ((dFront + dBack) < DETECT_THRESHOLD);
}

// Algoritma Utama: Trimmed Mean Filter (Memotong 20% Noise Ekstrem Atas & Bawah)
float readStableFilter(byte idx) {
  const byte SAMPLES = 15; 
  float samples[SAMPLES];
  byte count = 0;
  
  for (byte i = 0; i < SAMPLES; i++) {
    unsigned int uS = sonar[idx].ping();
    if (uS > 0 && uS < 5800) samples[count++] = uS / US_PER_CM;
    delay(40);
  }
  
  if (count < 5) return 99.0;
  
  // Sorting Data (Ascending)
  for (byte i = 0; i < count - 1; i++) {
    for (byte j = i + 1; j < count; j++) {
      if (samples[j] < samples[i]) {
        float temp = samples[i];
        samples[i] = samples[j];
        samples[j] = temp;
      }
    }
  }
  
  // Trimming Data (Potong Outliers)
  byte trimAmount = count * 0.20; 
  float sum = 0; byte finalCount = 0;
  for (byte i = trimAmount; i < (count - trimAmount); i++) {
    sum += samples[i]; finalCount++;
  }
  return (finalCount > 0) ? (sum / finalCount) : 99.0;
}

// Pengolahan Data Dimensi Murni & Evaluasi Regulasi Baku
void performMeasurement() {
  lcd.clear();
  lcd.print(F("MEASURING..."));
  
  float dTop = readStableFilter(S_T); delay(40);
  float dRight = readStableFilter(S_L_R); delay(40);
  float dLeft = readStableFilter(S_L_L); delay(40);
  float dFront = readStableFilter(S_P_F); delay(40);
  float dBack = readStableFilter(S_P_B);
  
  // Kalkulasi Rumus Geometri Ruang Portal
  float rawP = P_PORTAL - (dFront + dBack);
  float rawL = L_PORTAL - (dRight + dLeft);
  float rawT = T_PORTAL - dTop;
  
  // Injeksi Nilai Kalibrasi Fisik
  hasilP = rawP + KOR_P;
  hasilL = rawL + KOR_L;
  hasilT = rawT + KOR_T;

  // Plausibility Check (Batas Masuk Akal Alat)
  if (hasilP < 10.0 || hasilP > 60.0) hasilP = 0.0;
  if (hasilL < 3.0  || hasilL > 25.0) hasilL = 0.0;
  if (hasilT < 4.0  || hasilT > 25.0) hasilT = 0.0;
  
  if (hasilP > 0.0 && hasilL > 0.0 && hasilT > 0.0) {
    
    // Validasi Hukum Metrologi Berdasarkan Batas Maksimal + Standar Deviasi
    bool pOK = (hasilP <= (MAX_P + STANDAR_DEVIASI)); 
    bool lOK = (hasilL <= (MAX_L + STANDAR_DEVIASI)); 
    bool tOK = (hasilT <= (MAX_T + STANDAR_DEVIASI)); 
    
    // Status Keputusan Otomatis: 1 = AMAN, 2 = LANGGAR
    byte status = (pOK && lOK && tOK) ? 1 : 2; 
    
    // Menghitung Selisih Nilai Error Absolut dari Target Acuan
    float errP = abs(hasilP - MAX_P);
    float errL = abs(hasilL - MAX_L);
    float errT = abs(hasilT - MAX_T);
    
    displayResult(status);
    sendToExcel(status, errP, errL, errT); // Kirim Data ke PLX-DAQ Excel
    
    Serial.print(F("DATA REAL: P=")); Serial.print(hasilP, 2);
    Serial.print(F(" L=")); Serial.print(hasilL, 2);
    Serial.print(F(" T=")); Serial.print(hasilT, 2);
    Serial.print(F(" | "));
    Serial.println(status == 1 ? F("AMAN") : F("LANGGAR"));

  } else {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("INVALID"));
    lcd.setCursor(0, 1); lcd.print(F("TRY AGAIN"));
  }
}

void displayIdle() {
  lcd.setCursor(0, 0); lcd.print(F("READY           "));
  lcd.setCursor(0, 1); lcd.print(F("                "));
}

void displayLocking() {
  lcd.setCursor(0, 0); lcd.print(F("STABILIZING...  "));
  lcd.setCursor(0, 1); lcd.print(F("                "));
}

void displayResult(byte status) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("P:")); lcd.print(hasilP, 1);
  lcd.setCursor(8, 0); lcd.print(F("L:")); lcd.print(hasilL, 1);
  lcd.setCursor(0, 1); lcd.print(F("T:")); lcd.print(hasilT, 1);
  lcd.setCursor(8, 1); lcd.print(status == 1 ? F("  AMAN") : F("LANGGAR"));
}

void sendToExcel(byte status, float errP, float errL, float errT) {
  Serial.print(F("DATA,TIME,DATE,"));
  Serial.print(hasilP, 2); Serial.print(F(","));
  Serial.print(hasilL, 2); Serial.print(F(","));
  Serial.print(hasilT, 2); Serial.print(F(","));
  Serial.print(status == 1 ? F("AMAN") : F("LANGGAR")); Serial.print(F(","));
  Serial.print(errP, 2); Serial.print(F(","));
  Serial.print(errL, 2); Serial.print(F(","));
  Serial.println(errT, 2);
}