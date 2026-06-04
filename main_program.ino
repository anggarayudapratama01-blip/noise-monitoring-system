#include <EEPROM.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>

// ========================= HARDWARE =========================
const int micPin = A0;       
const int servoPin = 9;      
const int buzzerPin = 8;     
LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo gateServo;
	
const unsigned long windowMs = 500; 
const float VCC = 5.0;
const float ADC_MAX = 1023.0;
const float VREF_FOR_DB = 0.001;

// ========================= CALIBRATION ======================
float calibA = 1.0;
float calibB = 0.0;
const int EEPROM_ADDR = 0;
struct CalData { float a; float b; };

// ========================= SERVO & THRESHOLD ================
int servoState = -1;  
const int SERVO_CLOSED = 0;   
const int SERVO_OPEN = 90;    
const float HYST_HIGH = 80.0; 

// ========================= SETUP ============================
void setup() {
  Serial.begin(115200);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  readCalibrationFromEEPROM();

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.print("System Ready");
  
  gateServo.attach(servoPin);
  gateServo.write(SERVO_OPEN);
  servoState = 1; 

  delay(1500);
  lcd.clear();
}

// ========================= LOOP =============================
void loop() {
  // 1. Sensor mengukur suara
  float dBraw = measure_dBraw_once();
  float dBcal = calibA * dBraw + calibB;

  // Jika hasil pembacaan minus (karena koding mulai dari 0), set ke 0
  if (dBcal < 0) dBcal = 0;

  lcd.setCursor(0,0);
  lcd.print("Suara: ");
  lcd.print(dBcal, 1);
  lcd.print(" dB  ");

  lcd.setCursor(0,1);
  lcd.print("Status: Aman   ");

  // 2. Logika ketika bising terdeteksi
  if (dBcal > HYST_HIGH) {
      lcd.setCursor(0,1);
      lcd.print("STATUS: BISING!");
      
      gateServo.write(SERVO_CLOSED);
      servoState = 0;

      // BUZZER NYALA 10 DETIK
      digitalWrite(buzzerPin, HIGH);
      Serial.println("Bising! Buzzer ON (10s)");
      delay(10000); 

      // BUZZER MATI
      digitalWrite(buzzerPin, LOW);
      Serial.println("Buzzer OFF. Jeda 5s...");
      lcd.setCursor(0,1);
      lcd.print("Jeda Reset...   ");
      
      // TUNGGU 5 DETIK (Total 15 detik sensor berhenti)
      delay(5000); 

      // === RESET PERHITUNGAN MULAI DARI 0 ===
      dBcal = 0; 
      dBraw = 0;
      
      // Membuka servo kembali
      gateServo.write(SERVO_OPEN);
      servoState = 1;
      
      // Membuang sisa pembacaan analog yang mungkin masih nyangkut
      for(int i=0; i<10; i++) { analogRead(micPin); delay(10); }

      Serial.println("Reset Berhasil. Mulai mengukur dari 0.");
      lcd.clear();
  }

  handleSerialInput();
  delay(100); 
}

// ========================= FUNGSI PENDUKUNG =================
float measure_dBraw_once() {
  unsigned long start = millis();
  unsigned long samples = 0;
  long sum = 0;
  
  // Tahap 1: Ambil data rata-rata baru
  while (millis() - start < windowMs) {
    int s = analogRead(micPin);
    sum += s;
    samples++;
  }
  if (samples == 0) return 0.0;
  float mean = (float)sum / samples;

  // Tahap 2: Hitung RMS dari data yang baru saja diambil
  start = millis();
  unsigned long cnt = 0;
  double sumSq = 0.0;
  while (millis() - start < windowMs) {
    int s = analogRead(micPin);
    double ac = (double)s - mean;
    sumSq += ac * ac;
    cnt++;
  }
  
  if (cnt == 0) return 0.0;
  double rmsCounts = sqrt(sumSq / cnt);
  double Vrms = rmsCounts * (VCC / ADC_MAX);
  
  // Proteksi agar log tidak error jika sangat sepi
  if (Vrms <= 0.0000001) return 0.0; 

  return 20.0 * log10(Vrms / VREF_FOR_DB);
}

// (Fungsi handleSerialInput, write/read EEPROM tetap sama seperti sebelumnya)
void handleSerialInput() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim(); line.toUpperCase();
  if (line.startsWith("CAL ")) {
    float knownDB = line.substring(4).toFloat();
    if (knownDB > 0) {
      float m1 = measure_dBraw_once();
      calibB = knownDB - calibA * m1;
      writeCalibrationToEEPROM();
      Serial.println("Kalibrasi Berhasil!");
    }
  } else if (line == "RESETCAL") {
    calibA = 1.0; calibB = 0.0;
    writeCalibrationToEEPROM();
    Serial.println("Kalibrasi Reset!");
  }
}

void writeCalibrationToEEPROM() {
  CalData d = {calibA, calibB};
  EEPROM.put(EEPROM_ADDR, d);
}

void readCalibrationFromEEPROM() {
  CalData d;
  EEPROM.get(EEPROM_ADDR, d);
  if (isnan(d.a)) { calibA = 1.0; calibB = 0.0; } 
  else { calibA = d.a; calibB = d.b; }
}
