/*
 * motor_controller.ino
 *
 * Protocolo serial con la Raspberry Pi (57600 baud):
 *   RX: "m <izq> <der>\n"   velocidades PWM  -255..255
 *   TX: "e <izq> <der>\n"   ticks de encoder (acumulados, con signo)
 *
 * Pines (según esquemático):
 *   Motor izquierdo : ENA=8  IN1=9(PWM)  IN2=5(PWM)
 *   Motor derecho   : ENB=12 IN3=10(PWM) IN4=6(PWM)
 *   Encoder izq     : ENCA=D2 (INT0)  ENCB=D3 (INT1)
 *   Encoder der     : ENCA=A4 (PCINT) ENCB=A5 (PCINT)
 */

// ── Pines motor ──────────────────────────────────────────────
#define ENA  8
#define IN1  9
#define IN2  5
#define ENB  12
#define IN3  10
#define IN4  6

// ── Pines encoder ────────────────────────────────────────────
#define ENCA_L 2
#define ENCB_L 3
#define ENCA_R A4
#define ENCB_R A5

// ── Estado encoders (volátil: modificado en ISR) ─────────────
volatile long enc_left  = 0;
volatile long enc_right = 0;

// ── Timeout: si no llega comando en 500 ms, para motores ─────
unsigned long last_cmd_ms = 0;
const unsigned long CMD_TIMEOUT_MS = 5000;

// ── Enviar odometría cada 50 ms ──────────────────────────────
unsigned long last_odom_ms = 0;
const unsigned long ODOM_INTERVAL_MS = 50;

// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(57600);

  // Habilitar motores
  pinMode(ENA, OUTPUT); digitalWrite(ENA, HIGH);
  pinMode(ENB, OUTPUT); digitalWrite(ENB, HIGH);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  // Encoder izquierdo (interrupciones hardware INT0/INT1)
  pinMode(ENCA_L, INPUT_PULLUP);
  pinMode(ENCB_L, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA_L), isr_enc_left, CHANGE);

  // Encoder derecho (pin change interrupt PCINT1)
  pinMode(ENCA_R, INPUT_PULLUP);
  pinMode(ENCB_R, INPUT_PULLUP);
  PCICR  |= (1 << PCIE1);   // habilitar grupo PCINT[14:8]
  PCMSK1 |= (1 << PCINT12); // A4 = PCINT12
}

// ─────────────────────────────────────────────────────────────
void loop() {
  // Leer comando serial
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'm') {
      int l = Serial.parseInt();
      int r = Serial.parseInt();
      setMotor(l, r);
      last_cmd_ms = millis();
    } else if (cmd == 'r') {
      noInterrupts();
      enc_left  = 0;
      enc_right = 0;
      interrupts();
      Serial.println("e 0 0");
    }
  }

  // Timeout de seguridad
  if (millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    stopMotors();
  }

  // Enviar odometría periódicamente
  if (millis() - last_odom_ms >= ODOM_INTERVAL_MS) {
    last_odom_ms = millis();
    noInterrupts();
    long el = enc_left;
    long er = enc_right;
    interrupts();
    Serial.print("e ");
    Serial.print(el);
    Serial.print(" ");
    Serial.println(er);
  }
}

// ─────────────────────────────────────────────────────────────
void setMotor(int left_pwm, int right_pwm) {
  left_pwm  = constrain(left_pwm,  -255, 255);
  right_pwm = constrain(right_pwm, -255, 255);

  // Cableado físico invertido: IN1/IN2 controlan rueda derecha, IN3/IN4 izquierda
  // Motor derecho (IN1/IN2)
  if (right_pwm > 0) {
    analogWrite(IN1, right_pwm);
    analogWrite(IN2, 0);
  } else if (right_pwm < 0) {
    analogWrite(IN1, 0);
    analogWrite(IN2, -right_pwm);
  } else {
    analogWrite(IN1, 0);
    analogWrite(IN2, 0);
  }

  // Motor izquierdo (IN3/IN4)
  if (left_pwm > 0) {
    analogWrite(IN3, left_pwm);
    analogWrite(IN4, 0);
  } else if (left_pwm < 0) {
    analogWrite(IN3, 0);
    analogWrite(IN4, -left_pwm);
  } else {
    analogWrite(IN3, 0);
    analogWrite(IN4, 0);
  }
}

void stopMotors() {
  analogWrite(IN1, 0); analogWrite(IN2, 0);
  analogWrite(IN3, 0); analogWrite(IN4, 0);
}

// ── ISR encoder izquierdo (D2 = INT0) ────────────────────────
void isr_enc_left() {
  if (digitalRead(ENCB_L) == digitalRead(ENCA_L))
    enc_left++;
  else
    enc_left--;
}

// ── ISR encoder derecho (A4 = PCINT12) ───────────────────────
ISR(PCINT1_vect) {
  static uint8_t last_a = 0;
  uint8_t a = (PINC >> 4) & 1; // A4 = PC4
  uint8_t b = (PINC >> 5) & 1; // A5 = PC5
  if (a != last_a) {
    if (b != a) enc_right++;
    else        enc_right--;
  }
  last_a = a;
}
