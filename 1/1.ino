// ==================================================
// TUBES SKM
// DUAL DISCRETE PI CONTROL MOTOR DC
// Arduino Uno + TB6612FNG + 2 Rotary Encoder
// ==================================================

// MOTOR KIRI - CHANNEL A
const byte PWMA = 5;
const byte AIN1 = 7;
const byte AIN2 = 8;

// MOTOR KANAN - CHANNEL B
const byte PWMB = 6;
const byte BIN1 = 9;
const byte BIN2 = 10;

// STANDBY DRIVER
const byte STBY = 4;

// ==================================================
// KALIBRASI ENCODER
// ==================================================

const float PPR_LEFT = 25.30;
const float PPR_RIGHT = 26.20;

// ==================================================
// PARAMETER KONTROL PI
// ==================================================

const float SETPOINT = 55.0;

const float Kp = 1.0;
const float Ki = 0.2;
const float Kd = 0.0;

// Sampling time 1 detik
const unsigned long SAMPLE_TIME_MS = 1000;
const float SAMPLE_TIME = 1.0;

// PWM awal
const float BASE_PWM = 100.0;

// Batas PWM
const int PWM_MIN = 0;
const int PWM_MAX = 255;

// ==================================================
// VARIABEL ENCODER
// ==================================================

volatile unsigned long pulseLeft = 0;
volatile unsigned long pulseRight = 0;

volatile byte previousPortB;

// ==================================================
// VARIABEL PI MOTOR KIRI
// ==================================================

float errorLeft = 0;
float integralLeft = 0;
float pwmLeft = BASE_PWM;

// ==================================================
// VARIABEL PI MOTOR KANAN
// ==================================================

float errorRight = 0;
float integralRight = 0;
float pwmRight = BASE_PWM;

// ==================================================
// TIMER
// ==================================================

unsigned long previousTime = 0;

// ==================================================
// INTERRUPT ENCODER
// ==================================================

ISR(PCINT0_vect) {

  byte currentPortB = PINB;

  // Encoder kiri D11 / PB3
  if ((previousPortB & _BV(PB3)) &&
      !(currentPortB & _BV(PB3))) {

    pulseLeft++;
  }

  // Encoder kanan D12 / PB4
  if ((previousPortB & _BV(PB4)) &&
      !(currentPortB & _BV(PB4))) {

    pulseRight++;
  }

  previousPortB = currentPortB;
}

// ==================================================
// MOTOR CONTROL
// ==================================================

void startMotors() {

  digitalWrite(STBY, HIGH);

  // Arah motor kiri
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);

  // Arah motor kanan
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
}

void stopMotors() {

  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  digitalWrite(STBY, LOW);
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  Serial.begin(9600);

  // Konfigurasi pin motor
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  // Konfigurasi encoder
  pinMode(11, INPUT_PULLUP);
  pinMode(12, INPUT_PULLUP);

  stopMotors();

  // Inisialisasi kondisi encoder
  previousPortB = PINB;

  // Aktifkan Pin Change Interrupt
  cli();

  PCICR |= _BV(PCIE0);

  PCMSK0 |= _BV(PCINT3);
  PCMSK0 |= _BV(PCINT4);

  sei();

  // Informasi pengujian
  Serial.println("====================================");
  Serial.println("DUAL DISCRETE PI MOTOR DC");
  Serial.println("====================================");

  Serial.println("Setpoint : 55 RPM");
  Serial.println("Kp       : 1.0");
  Serial.println("Ki       : 0.2");
  Serial.println("Kd       : 0.0");
  Serial.println("Sampling : 1000 ms");

  Serial.println("------------------------------------");

  Serial.println(
    "Waktu,Setpoint,RPM_Kiri,PWM_Kiri,RPM_Kanan,PWM_Kanan"
  );

  delay(2000);

  // Reset penghitung pulsa
  noInterrupts();

  pulseLeft = 0;
  pulseRight = 0;

  previousPortB = PINB;

  interrupts();

  // Inisialisasi timer sebelum motor berjalan
  previousTime = millis();

  // Aktifkan motor
  startMotors();

  // Berikan PWM awal
  analogWrite(PWMA, BASE_PWM);
  analogWrite(PWMB, BASE_PWM);
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {

  unsigned long currentTime = millis();

  if (currentTime - previousTime >= SAMPLE_TIME_MS) {

    previousTime += SAMPLE_TIME_MS;

    float dt = SAMPLE_TIME;

    // ==============================================
    // BACA PULSA ENCODER
    // ==============================================

    unsigned long countLeft;
    unsigned long countRight;

    noInterrupts();

    countLeft = pulseLeft;
    countRight = pulseRight;

    pulseLeft = 0;
    pulseRight = 0;

    interrupts();

    // ==============================================
    // HITUNG RPM
    // ==============================================

    float rpmLeft =
      (countLeft * 60.0) / (PPR_LEFT * dt);

    float rpmRight =
      (countRight * 60.0) / (PPR_RIGHT * dt);

    // ==============================================
    // PI CONTROLLER MOTOR KIRI
    // ==============================================

    errorLeft = SETPOINT - rpmLeft;

    float newIntegralLeft =
      integralLeft + (errorLeft * dt);

    float rawLeft =
      BASE_PWM +
      (Kp * errorLeft) +
      (Ki * newIntegralLeft);

    // Anti-windup
    if ((rawLeft >= PWM_MIN && rawLeft <= PWM_MAX) ||
        (rawLeft > PWM_MAX && errorLeft < 0) ||
        (rawLeft < PWM_MIN && errorLeft > 0)) {

      integralLeft = newIntegralLeft;
    }

    float outputLeft =
      BASE_PWM +
      (Kp * errorLeft) +
      (Ki * integralLeft);

    pwmLeft = constrain(
      outputLeft,
      PWM_MIN,
      PWM_MAX
    );

    // ==============================================
    // PI CONTROLLER MOTOR KANAN
    // ==============================================

    errorRight = SETPOINT - rpmRight;

    float newIntegralRight =
      integralRight + (errorRight * dt);

    float rawRight =
      BASE_PWM +
      (Kp * errorRight) +
      (Ki * newIntegralRight);

    // Anti-windup
    if ((rawRight >= PWM_MIN && rawRight <= PWM_MAX) ||
        (rawRight > PWM_MAX && errorRight < 0) ||
        (rawRight < PWM_MIN && errorRight > 0)) {

      integralRight = newIntegralRight;
    }

    float outputRight =
      BASE_PWM +
      (Kp * errorRight) +
      (Ki * integralRight);

    pwmRight = constrain(
      outputRight,
      PWM_MIN,
      PWM_MAX
    );

    // ==============================================
    // OUTPUT PWM
    // ==============================================

    analogWrite(PWMA, (int)pwmLeft);
    analogWrite(PWMB, (int)pwmRight);

    // ==============================================
    // SERIAL MONITOR
    // ==============================================

    Serial.print(millis() / 1000.0, 1);
    Serial.print(",");

    Serial.print(SETPOINT);
    Serial.print(",");

    Serial.print(rpmLeft, 2);
    Serial.print(",");

    Serial.print(pwmLeft, 2);
    Serial.print(",");

    Serial.print(rpmRight, 2);
    Serial.print(",");

    Serial.println(pwmRight, 2);
  }
}