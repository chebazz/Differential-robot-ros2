/*
 * motor_controller.ino  —  Control PID de velocidad por rueda
 *
 * Protocolo serial (57600 baud):
 *   RX: "m <vel_izq> <vel_der>\n"   velocidad objetivo en ticks/s (con signo)
 *   RX: "r\n"                        reset encoders a 0
 *   TX: "e <ticks_izq> <ticks_der>\n" cada 50 ms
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

// ── PID ──────────────────────────────────────────────────────
const float KP = 0.015;
const float KI = 0.008;
const float KD = 0.001;
const int   MIN_PWM = 50;   // PWM minimo para vencer friccion estatica

// ── Encoders (ISR) ───────────────────────────────────────────
volatile long enc_left  = 0;
volatile long enc_right = 0;

// ── Estado PID ───────────────────────────────────────────────
long  prev_enc_l = 0, prev_enc_r = 0;
float target_l   = 0, target_r   = 0;
float integral_l = 0, integral_r = 0;
float prev_err_l = 0, prev_err_r = 0;
int   pwm_l      = 0, pwm_r      = 0;

// ── Timers ───────────────────────────────────────────────────
unsigned long last_pid_ms  = 0;
unsigned long last_odom_ms = 0;
unsigned long last_cmd_ms  = 0;
const unsigned long PID_INTERVAL_MS  = 50;
const unsigned long CMD_TIMEOUT_MS   = 500;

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
  PCMSK1 |= (1 << PCINT12); // A4
}

// ─────────────────────────────────────────────────────────────
void loop() {
  // Leer comando
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'm') {
      target_l    = Serial.parseFloat();
      target_r    = Serial.parseFloat();
      last_cmd_ms = millis();
      // Reset integral si el signo cambia
      if ((target_l >= 0) != (integral_l >= 0)) integral_l = 0;
      if ((target_r >= 0) != (integral_r >= 0)) integral_r = 0;
    } else if (cmd == 'r') {
      noInterrupts();
      enc_left = 0; enc_right = 0;
      interrupts();
      prev_enc_l = 0; prev_enc_r = 0;
      integral_l = 0; integral_r = 0;
      Serial.println("e 0 0");
    }
  }

  // Timeout de seguridad
  if (millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    target_l = 0; target_r = 0;
  }

  // PID cada 50 ms
  unsigned long now = millis();
  if (now - last_pid_ms >= PID_INTERVAL_MS) {
    float dt = (now - last_pid_ms) / 1000.0;
    last_pid_ms = now;

    noInterrupts();
    long el = enc_left;
    long er = enc_right;
    interrupts();

    // Velocidad medida (ticks/s)
    float vel_l = (el - prev_enc_l) / dt;
    float vel_r = (er - prev_enc_r) / dt;
    prev_enc_l = el;
    prev_enc_r = er;

    // PID izquierdo
    pwm_l = pidStep(target_l, vel_l, integral_l, prev_err_l, dt);
    // PID derecho
    pwm_r = pidStep(target_r, vel_r, integral_r, prev_err_r, dt);

    applyMotorL(pwm_l);
    applyMotorR(pwm_r);

    // Enviar odometría
    Serial.print("e ");
    Serial.print(el);
    Serial.print(" ");
    Serial.println(er);
  }
}

// ── PID ──────────────────────────────────────────────────────
int pidStep(float target, float measured, float &integral, float &prev_err, float dt) {
  if (target == 0) {
    integral = 0; prev_err = 0;
    return 0;
  }
  float err   = target - measured;
  integral   += err * dt;
  integral    = constrain(integral, -150.0, 150.0);
  float deriv = (err - prev_err) / dt;
  prev_err    = err;
  float out   = KP * err + KI * integral + KD * deriv;
  int   pwm   = (int)constrain(out, -255, 255);
  // Zona muerta: si la salida es muy pequena no mueve el motor, solo zumba
  if (pwm > 0 && pwm < MIN_PWM)  pwm = MIN_PWM;
  if (pwm < 0 && pwm > -MIN_PWM) pwm = -MIN_PWM;
  return pwm;
}

// ── Aplicar PWM a motores ─────────────────────────────────────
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

// ── ISR encoder izquierdo ────────────────────────────────────
void isr_enc_left() {
  if (digitalRead(ENCB_L) == digitalRead(ENCA_L)) enc_left--;
  else                                             enc_left++;
}

// ── ISR encoder derecho (PCINT A4) ───────────────────────────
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
