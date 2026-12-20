#define ENCODER_OPTIMIZE_INTERRUPTS

#include <LiquidCrystal.h>
#include <Encoder.h>

// --- INISIALISASI PIN SESUAI MODUL PRAKTIKUM ---
Encoder encModule(24, 25); // PB. Enc (Rotary Encoder)
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int PIN_RPWM      = 2;
const int PIN_LPWM      = 3;
const int PIN_BACKLIGHT = 10;
const int PIN_BTN_ENC   = 26; // Push button pada rotary encoder
const int PIN_VOLT      = A1;
const int PIN_LCD_BTN   = A0;

// --- PIN ENCODER MOTOR (LOGIKA D FLIP-FLOP) ---
const int PIN_ENC_CLK   = 50; // Channel A (Clock)
const int PIN_ENC_D     = 52; // Channel B (Data)
const float PPR         = 600.0; // Sesuaikan dengan PPR encoder motor Anda

// --- VARIABEL ENCODER MOTOR ---
volatile long pulseCount = 0;
volatile int directionSign = 1;
volatile unsigned long lastPulseMicros = 0;
volatile unsigned long pulsePeriodMicros = 0;

// --- VARIABEL KONTROL PID ---
const float MIN_SETPOINT_RPM = -1000.0f;
const float MAX_SETPOINT_RPM = 1000.0f;

float setpointRPM = 0.0f;
float actualRPM   = 0.0f;
float rpmFiltered = 0.0f;
float voltage     = 0.0f;

// Parameter PID Awal (Lebih halus untuk mengurangi getaran; bisa diatur real-time)
float Kp = 0.35f;
float Ki = 0.40f;
float Kd = 0.00f;

float error = 0.0f;
float prevError = 0.0f;
float integral = 0.0f;
float derivative = 0.0f;
float pTerm = 0.0f, iTerm = 0.0f, dTerm = 0.0f;
int pwmOutput = 0;

// --- MODE TUNING TOMBOL LCD SHIELD & ENCODER ---
// 0 = SP (Setpoint), 1 = P (Kp), 2 = I (Ki), 3 = D (Kd), 4 = PID (Semua)
enum TuneMode { MODE_SP = 0, MODE_P = 1, MODE_I = 2, MODE_D = 3, MODE_PID = 4 };
TuneMode currentTuneMode = MODE_SP; // Default saat menyala langsung mengatur SP

// --- TIMING LOOP ---
unsigned long lastPidTime = 0;
const unsigned long PID_INTERVAL_MS = 50;  // 50 ms (20 Hz) untuk PID & Serial
unsigned long lastLcdTime = 0;
const unsigned long LCD_INTERVAL_MS = 250; // 250 ms agar LCD tidak flicker
unsigned long lastBtnTime = 0;

long lastEncModulePos = 0;
String lastEvent = "READY"; // Status aksi terakhir untuk ditampilkan di Dashboard

// --- TOMBOL LCD SHIELD ---
#define btnRIGHT  0
#define btnUP     1
#define btnDOWN   2
#define btnLEFT   3
#define btnSELECT 4
#define btnNONE   5

int lastStableBtn = btnNONE;

// --- FUNGSI BACA TOMBOL ANTI-BOUNCE (DOUBLE-SAMPLE) ---
int readLCDButtonsStable() {
  int adc1 = analogRead(PIN_LCD_BTN);
  delayMicroseconds(500); // Jeda singkat agar tegangan kapasitor jalur stabil
  int adc2 = analogRead(PIN_LCD_BTN);

  // Jika selisih kedua pembacaan > 25, berarti tegangan sedang transien (ditekan/dilepas) -> abaikan
  if (abs(adc1 - adc2) > 25) return btnNONE;

  int adc = (adc1 + adc2) / 2;
  if (adc > 995)  return btnNONE;
  if (adc < 50)   return btnRIGHT;
  if (adc < 300)  return btnUP;
  if (adc < 550)  return btnDOWN;
  if (adc < 800)  return btnLEFT;
  if (adc < 995)  return btnSELECT;
  return btnNONE;
}

String getTuneModeName() {
  switch (currentTuneMode) {
    case MODE_SP:  return "SP";
    case MODE_P:   return "P";
    case MODE_I:   return "I";
    case MODE_D:   return "D";
    case MODE_PID: return "PID";
    default:       return "SP";
  }
}

void adjustSelectedValue(int dir) {
  // dir = +1 untuk UP / putar kanan, -1 untuk DOWN / putar kiri
  const float stepSP = 50.0f;
  const float stepP  = 0.05f;
  const float stepI  = 0.05f;
  const float stepD  = 0.005f;

  if (currentTuneMode == MODE_SP) {
    setpointRPM = constrain(setpointRPM + (dir * stepSP), MIN_SETPOINT_RPM, MAX_SETPOINT_RPM);
    return;
  }

  if (currentTuneMode == MODE_P || currentTuneMode == MODE_PID) {
    Kp = max(0.0f, Kp + (dir * stepP));
  }
  if (currentTuneMode == MODE_I || currentTuneMode == MODE_PID) {
    Ki = max(0.0f, Ki + (dir * stepI));
    integral = 0.0f; // Hindari lonjakan integral saat Ki berubah
  }
  if (currentTuneMode == MODE_D || currentTuneMode == MODE_PID) {
    Kd = max(0.0f, Kd + (dir * stepD));
  }
}

// --- KONTROL DRIVER MOTOR RPWM & LPWM ---
void setMotorRPWM_LPWM(int speedSigned) {
  speedSigned = constrain(speedSigned, -255, 255);
  if (speedSigned > 0) {
    analogWrite(PIN_RPWM, speedSigned);
    analogWrite(PIN_LPWM, 0);
  } else if (speedSigned < 0) {
    analogWrite(PIN_RPWM, 0);
    analogWrite(PIN_LPWM, abs(speedSigned));
  } else {
    analogWrite(PIN_RPWM, 0);
    analogWrite(PIN_LPWM, 0);
  }
}

// --- ISR D FLIP-FLOP ENCODER MOTOR ---
void dFlipFlopISR() {
  unsigned long nowMicros = micros();
  pulsePeriodMicros = nowMicros - lastPulseMicros;
  lastPulseMicros = nowMicros;

  if (digitalRead(PIN_ENC_D) == HIGH) {
    directionSign = 1;
    pulseCount++;
  } else {
    directionSign = -1;
    pulseCount--;
  }
}

// --- RESET PID SAAT STOP ---
void stopAndResetPID(String reason) {
  setpointRPM = 0.0f;
  integral = 0.0f;
  prevError = 0.0f;
  pwmOutput = 0;
  setMotorRPWM_LPWM(0);
  lastEvent = reason;
}

// --- BACA PERINTAH DARI DASHBOARD PYTHON (SERIAL) ---
// Format perintah dari PC:
// SP:1000          -> Set Setpoint ke 1000 RPM (-1000 s/d 1000)
// PID:0.35,0.4,0.0 -> Ubah Kp, Ki, Kd
// STOP             -> Emergency Stop
void processSerialCommands() {
  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.startsWith("SP:")) {
      setpointRPM = constrain(cmd.substring(3).toFloat(), MIN_SETPOINT_RPM, MAX_SETPOINT_RPM);
      lastEvent = "PC_SET_SP";
    } else if (cmd.startsWith("PID:")) {
      String params = cmd.substring(4);
      int c1 = params.indexOf(',');
      int c2 = params.indexOf(',', c1 + 1);
      if (c1 > 0 && c2 > c1) {
        Kp = max(0.0f, params.substring(0, c1).toFloat());
        Ki = max(0.0f, params.substring(c1 + 1, c2).toFloat());
        Kd = max(0.0f, params.substring(c2 + 1).toFloat());
        integral = 0.0f; // Reset integral agar tidak loncat
        lastEvent = "PC_TUNE_PID";
      }
    } else if (cmd == "STOP") {
      stopAndResetPID("PC_STOP");
    }
  }
}

void setup() {
  analogReadResolution(10);
  Serial.begin(115200); // Baudrate tinggi agar grafik real-time mulus
  Serial.setTimeout(10);

  pinMode(PIN_BACKLIGHT, OUTPUT);
  analogWrite(PIN_BACKLIGHT, 80);
  pinMode(PIN_BTN_ENC, INPUT_PULLUP);

  lcd.begin(16, 2);
  lcd.print("PID Closed-Loop");
  lcd.setCursor(0, 1);
  lcd.print("Arduino Due Ready");
  delay(1000);
  lcd.clear();

  pinMode(PIN_RPWM, OUTPUT);
  pinMode(PIN_LPWM, OUTPUT);
  setMotorRPWM_LPWM(0);

  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_D, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_CLK), dFlipFlopISR, RISING);
}

void loop() {
  // 1. Cek perintah dari Dashboard Python
  processSerialCommands();

  // 2. Baca PB. Enc (Rotary Encoder mengikuti mode SELECT yang aktif)
  long currentEncPos = encModule.read() / 4;
  if (currentEncPos != lastEncModulePos) {
    long diff = currentEncPos - lastEncModulePos;
    adjustSelectedValue(diff);
    lastEncModulePos = currentEncPos;
    lastEvent = "ENC_" + getTuneModeName();
  }

  // 3. Baca Push Button Encoder & Tombol LCD Shield (Edge Detection + Debounce)
  unsigned long now = millis();
  int currentBtn = readLCDButtonsStable();

  // Reset kunci tombol hanya ketika tombol benar-benar sudah dilepas (btnNONE)
  if (currentBtn == btnNONE) {
    lastStableBtn = btnNONE;
  }

  if (now - lastBtnTime > 150) {
    if (digitalRead(PIN_BTN_ENC) == LOW) {
      stopAndResetPID("ENC_BTN_STOP");
      lastBtnTime = now;
    } 
    // Eksekusi HANYA jika tombol baru ditekan (transisi dari btnNONE ke tombol aktif)
    else if (currentBtn != btnNONE && lastStableBtn == btnNONE) {
      if (currentBtn == btnSELECT) {
        currentTuneMode = (TuneMode)((currentTuneMode + 1) % 5); // Siklus: SP -> P -> I -> D -> PID
        lastEvent = "MODE_" + getTuneModeName();
      } else if (currentBtn == btnUP) {
        adjustSelectedValue(+1);
        lastEvent = "UP_" + getTuneModeName();
      } else if (currentBtn == btnDOWN) {
        adjustSelectedValue(-1);
        lastEvent = "DOWN_" + getTuneModeName();
      }
      lastStableBtn = currentBtn; // Kunci agar tidak memicu tombol lain saat dilepas
      lastBtnTime = now;
    }
  }

  // 4. Loop Kontrol PID & Kirim Telemetri (Setiap 50 ms)
  if (now - lastPidTime >= PID_INTERVAL_MS) {
    float dt = (now - lastPidTime) / 1000.0f;
    lastPidTime = now;

    // Ambil data pulsa secara atomik
    noInterrupts();
    long pulses = pulseCount;
    pulseCount = 0;
    unsigned long timeSinceLast = micros() - lastPulseMicros;
    interrupts();

    // Hitung RPM Aktual (Metode Frekuensi)
    float pulseFreq = pulses / dt;
    actualRPM = (pulseFreq * 60.0f) / PPR;

    // Jika motor berhenti total > 150ms, paksa 0
    if (timeSinceLast > 150000 && pulses == 0) {
      actualRPM = 0.0f;
    }

    // Low-pass filter agar pembacaan RPM dan turunan (D) lebih halus
    rpmFiltered = (0.5f * actualRPM) + (0.5f * rpmFiltered);

    // Hitung PID
    if (abs(setpointRPM) < 1.0f) {
      // Jika target 0, rem motor dan nol-kan integral
      integral = 0.0f;
      prevError = 0.0f;
      error = 0.0f;
      pTerm = iTerm = dTerm = 0.0f;
      pwmOutput = 0;
    } else {
      error = setpointRPM - rpmFiltered;

      // Proportional
      pTerm = Kp * error;

      // Integral dengan Anti-Windup (mencegah integral menumpuk berlebihan)
      integral += error * dt;
      integral = constrain(integral, -255.0f / max(Ki, 0.001f), 255.0f / max(Ki, 0.001f));
      iTerm = Ki * integral;

      // Derivative
      derivative = (error - prevError) / dt;
      dTerm = Kd * derivative;
      prevError = error;

      pwmOutput = constrain((int)round(pTerm + iTerm + dTerm), -255, 255);
    }

    // Eksekusi ke Motor DC
    setMotorRPWM_LPWM(pwmOutput);

    // Baca Tegangan (Referensi 3.3V Arduino Due, sesuaikan pembagi tegangan modul)
    int adcVolt = analogRead(PIN_VOLT);
    voltage = (adcVolt * 3.3f / 1023.0f) * 5.0f;

    // Kirim Paket Data ke Dashboard Python (Format CSV rapi)
    // Urutan: TIME_MS,SP,RPM,ERR,PWM,P,I,D,KP,KI,KD,VOLT,EVENT
    Serial.print(now); Serial.print(",");
    Serial.print(setpointRPM, 1); Serial.print(",");
    Serial.print(rpmFiltered, 1); Serial.print(",");
    Serial.print(error, 1); Serial.print(",");
    Serial.print(pwmOutput); Serial.print(",");
    Serial.print(pTerm, 1); Serial.print(",");
    Serial.print(iTerm, 1); Serial.print(",");
    Serial.print(dTerm, 1); Serial.print(",");
    Serial.print(Kp, 3); Serial.print(",");
    Serial.print(Ki, 3); Serial.print(",");
    Serial.print(Kd, 3); Serial.print(",");
    Serial.print(voltage, 1); Serial.print(",");
    Serial.println(lastEvent);
  }

  // 5. Update LCD Shield (Setiap 250 ms)
// 5. Update LCD Shield (Setiap 250 ms)
  if (now - lastLcdTime >= LCD_INTERVAL_MS) {
    lastLcdTime = now;
    
    // Baris 1: Tandai "*S:" jika mode SP aktif, atau "S:" jika mode PID aktif
    lcd.setCursor(0, 0);
    lcd.print(currentTuneMode == MODE_SP ? "*S:" : "S:");
    lcd.print((int)setpointRPM);
    lcd.print(" A:");
    lcd.print((int)rpmFiltered);
    lcd.print("     ");

    // Baris 2: Mode Tuning + Nilai P, I, D dengan angka 0 utuh (16 karakter pas)
    // Format contoh: "*P  0.3 0.4 0.00" atau "ALL 0.4 0.4 0.01"
    lcd.setCursor(0, 1);
    if (currentTuneMode == MODE_SP)      lcd.print("SP  ");
    else if (currentTuneMode == MODE_P)  lcd.print("*P  ");
    else if (currentTuneMode == MODE_I)  lcd.print("*I  ");
    else if (currentTuneMode == MODE_D)  lcd.print("*D  ");
    else                                 lcd.print("ALL ");

    lcd.print(Kp, 1);
    lcd.print(" ");
    lcd.print(Ki, 1);
    lcd.print(" ");
    lcd.print(Kd, 2);
    lcd.print("  ");
  }}