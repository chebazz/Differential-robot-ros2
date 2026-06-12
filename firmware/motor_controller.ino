/*
 * motor_controller.ino  —  Feedforward + corrección PD
 *
 * Protocolo serial (57600 baud):
 *   RX: "m <tps_izq> <tps_der>\n"   ticks/s objetivo (con signo)
 *   RX: "o <pwm_izq> <pwm_der>\n"   PWM directo -255..255
 *   RX: "r\n"                        reset encoders
 *   RX: "p <Kp> <Kd> <Ko>\n"        ajustar ganancias en vivo
 *   TX: "e <ticks_izq> <ticks_der>\n" cada 50 ms
 *
 * Feedforward calibrado (sin carga):
 *   Izquierdo: 8000 ticks/s @ PWM 80  →  100 ticks/s por PWM
 *   Derecho  : 9278 ticks/s @ PWM 80  →  116 ticks/s por PWM
 *
 * Pines:
 *   Motor izquierdo : ENA=8  IN3=10(PWM)  IN4=6(PWM)
 *   Motor derecho   : ENB=12 IN1=9(PWM)   IN2=5(PWM)
 *   Encoder izq     : ENCA=D2 (INT0)  ENCB=D3
 *   Encoder der     : ENCA=A4 (PCINT) ENCB=A5
 */

// ── Pines ────────────────────────────────────────────────────
#define ENA  8
#define IN1  9
#define IN2  5
#define ENB  12
#define IN3  10
#define IN4  6

#define ENCA_L 2
#define ENCB_L 3
#define ENCA_R A4
#define ENCB_R A5

// ── Feedforward: ticks/s por unidad de PWM (calibrado) ───────
// Con carga (robot en el suelo) puede ser necesario ajustar
const float FF_LEFT  = 100.0;   // ticks/s por PWM
const float FF_RIGHT = 116.0;

// ── Ganancias PD (ajustables en vivo con 'p') ─────────────────
float Kp = 0.008;
float Kd = 0.003;
float Ko = 1.0;

// ── Encoders ─────────────────────────────────────────────────
volatile long enc_left  = 0;
volatile long enc_right = 0;

// ── Estado ───────────────────────────────────────────────────
float target_l = 0, target_r = 0;
float prev_err_l = 0, prev_err_r = 0;

unsigned long last_pid_ms = 0;
unsigned long last_cmd_ms = 0;
const unsigned long PID_INTERVAL_MS = 50;
const unsigned long CMD_TIMEOUT_MS  = 2000;

// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(57600);

  pinMode(ENA, OUTPUT); digitalWrite(ENA, HIGH);
  pinMode(ENB, OUTPUT); digitalWrite(ENB, HIGH);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  pinMode(ENCA_L, INPUT_PULLUP);
  pinMode(ENCB_L, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA_L), isr_enc_left, CHANGE);

  pinMode(ENCA_R, INPUT_PULLUP);
  pinMode(ENCB_R, INPUT_PULLUP);
  PCICR  |= (1 << PCIE1);
  PCMSK1 |= (1 << PCINT12);
}

// ─────────────────────────────────────────────────────────────
void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'm') {
      target_l    = Serial.parseFloat();
      target_r    = Serial.parseFloat();
      // Inicializar prev_err = target para evitar derivative kick en frame 1
      prev_err_l  = target_l;
      prev_err_r  = target_r;
      last_cmd_ms = millis();

    } else if (cmd == 'o') {
      target_l = 0; target_r = 0;
      int pl = Serial.parseInt();
      int pr = Serial.parseInt();
      applyMotorL(pl);
      applyMotorR(pr);
      last_cmd_ms = millis();

    } else if (cmd == 'r') {
      noInterrupts();
      enc_left = 0; enc_right = 0;
      interrupts();
      prev_err_l = 0; prev_err_r = 0;
      Serial.println("e 0 0");

    } else if (cmd == 'p') {
      Kp = Serial.parseFloat();
      Kd = Serial.parseFloat();
      Ko = Serial.parseFloat();
    }
  }

  // Timeout
  if (millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    target_l = 0; target_r = 0;
  }

  // Loop a 20 Hz
  unsigned long now = millis();
  if (now - last_pid_ms >= PID_INTERVAL_MS) {
    float dt = (now - last_pid_ms) / 1000.0;
    last_pid_ms = now;

    noInterrupts();
    long el = enc_left;
    long er = enc_right;
    interrupts();

    static long prev_el = 0, prev_er = 0;
    float vel_l = (el - prev_el) / dt;
    float vel_r = (er - prev_er) / dt;
    prev_el = el; prev_er = er;

    if (target_l == 0 && target_r == 0) {
      stopMotors();
      prev_err_l = 0; prev_err_r = 0;
    } else {
      int pwm_l = computePWM(target_l, vel_l, prev_err_l, dt, FF_LEFT);
      int pwm_r = computePWM(target_r, vel_r, prev_err_r, dt, FF_RIGHT);
      applyMotorL(pwm_l);
      applyMotorR(pwm_r);
    }

    Serial.print("e ");
    Serial.print(el);
    Serial.print(" ");
    Serial.println(er);
  }
}

// ── Feedforward + PD ─────────────────────────────────────────
int computePWM(float target, float vel, float &prev_err, float dt, float ff) {
  // Feedforward: PWM aproximado para la velocidad pedida
  float output = target / ff;

  // Corrección PD
  float err    = target - vel;
  float deriv  = (err - prev_err) / dt;
  output      += (Kp * err + Kd * deriv) / Ko;
  prev_err     = err;

  return (int)constrain(output, -255, 255);
}

// ── Aplicar PWM ───────────────────────────────────────────────
void applyMotorL(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { analogWrite(IN3, pwm);  analogWrite(IN4, 0); }
  else if (pwm < 0) { analogWrite(IN3, 0);    analogWrite(IN4, -pwm); }
  else              { analogWrite(IN3, 0);    analogWrite(IN4, 0); }
}

void applyMotorR(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { analogWrite(IN1, pwm);  analogWrite(IN2, 0); }
  else if (pwm < 0) { analogWrite(IN1, 0);    analogWrite(IN2, -pwm); }
  else              { analogWrite(IN1, 0);    analogWrite(IN2, 0); }
}

void stopMotors() {
  analogWrite(IN1, 0); analogWrite(IN2, 0);
  analogWrite(IN3, 0); analogWrite(IN4, 0);
}

// ── ISR encoder izquierdo (D2) ────────────────────────────────
void isr_enc_left() {
  if (digitalRead(ENCB_L) == digitalRead(ENCA_L)) enc_left--;
  else                                             enc_left++;
}

// ── ISR encoder derecho (A4 PCINT) ───────────────────────────
ISR(PCINT1_vect) {
  static uint8_t last_a = 0;
  uint8_t a = (PINC >> 4) & 1;
  uint8_t b = (PINC >> 5) & 1;
  if (a != last_a) {
    if (b != a) enc_right++;
    else        enc_right--;
  }
  last_a = a;
}
