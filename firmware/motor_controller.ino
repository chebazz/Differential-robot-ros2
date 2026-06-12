/*
 * motor_controller.ino  —  Feedforward + PI
 *
 * Protocolo serial (57600 baud):
 *   RX: "m <tps_izq> <tps_der>\n"   ticks/s objetivo (con signo)
 *   RX: "o <pwm_izq> <pwm_der>\n"   PWM directo -255..255 (sin control)
 *   RX: "r\n"                        reset encoders a 0
 *   RX: "p <Kp> <Ki>\n"             ajustar ganancias en vivo
 *   TX: "e <ticks_izq> <ticks_der>\n" cada 50 ms
 *
 * Logica de control por rueda:
 *   vel_medida  = (ticks_actuales - ticks_anteriores) / dt          [ticks/s]
 *   error       = vel_objetivo - vel_medida                         [ticks/s]
 *   integral   += error * dt                                        [ticks]
 *   correccion  = Kp * error + Ki * integral                       [PWM]
 *   pwm_salida  = feedforward + correccion
 *   feedforward = vel_objetivo / ticks_por_pwm                     [PWM]
 *
 * Feedforward calibrado (sin carga):
 *   Izquierdo: 8000 ticks/s @ PWM 80  →  FF_LEFT  = 100 ticks/s por PWM
 *   Derecho  : 9278 ticks/s @ PWM 80  →  FF_RIGHT = 116 ticks/s por PWM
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

// ── Feedforward (ticks/s por unidad de PWM) ──────────────────
const float FF_LEFT  = 7.5;
const float FF_RIGHT = 7.0;

// ── Ganancias PI (ajustables con comando 'p') ─────────────────
float Kp = 0.001;   // proporcional
float Ki = 0.0;     // integral (empieza en 0, activar tras probar P solo)

// ── Encoders ─────────────────────────────────────────────────
volatile long enc_left  = 0;
volatile long enc_right = 0;

// ── Estado control ───────────────────────────────────────────
float target_l   = 0, target_r   = 0;
float integral_l = 0, integral_r = 0;
long  prev_el    = 0, prev_er    = 0;

unsigned long last_pid_ms = 0;
unsigned long last_cmd_ms = 0;

const unsigned long LOOP_MS     = 50;    // 20 Hz
const unsigned long TIMEOUT_MS  = 2000;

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
  // ── Leer comandos ────────────────────────────────────────
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'm') {
      target_l    = Serial.parseFloat();
      target_r    = Serial.parseFloat();
      integral_l  = 0;   // resetear integral al cambiar objetivo
      integral_r  = 0;
      last_cmd_ms = millis();
    }
    else if (cmd == 'o') {
      target_l = 0; target_r = 0;
      int pl = Serial.parseInt();
      Serial.read();  // consumir espacio separador
      int pr = Serial.parseInt();
      applyMotorL(pl);
      applyMotorR(pr);
      last_cmd_ms = millis();
    }
    else if (cmd == 'r') {
      noInterrupts(); enc_left = 0; enc_right = 0; interrupts();
      prev_el = 0; prev_er = 0;
      integral_l = 0; integral_r = 0;
      Serial.println("e 0 0");
    }
    else if (cmd == 'p') {
      Kp = Serial.parseFloat();
      Ki = Serial.parseFloat();
    }
  }

  // ── Timeout de seguridad ─────────────────────────────────
  if (millis() - last_cmd_ms > TIMEOUT_MS) {
    target_l = 0; target_r = 0;
  }

  // ── Loop de control a 20 Hz ──────────────────────────────
  unsigned long now = millis();
  if (now - last_pid_ms < LOOP_MS) return;
  float dt = (now - last_pid_ms) / 1000.0;
  last_pid_ms = now;

  // Leer encoders
  noInterrupts();
  long el = enc_left;
  long er = enc_right;
  interrupts();

  // Velocidad medida [ticks/s]
  float vel_l = (el - prev_el) / dt;
  float vel_r = (er - prev_er) / dt;
  prev_el = el;
  prev_er = er;

  if (target_l == 0 && target_r == 0) {
    integral_l = 0; integral_r = 0;
    stopMotors();
  } else {
    // ── Control izquierdo ─────────────────────────────────
    float error_l   = target_l - vel_l;
    integral_l     += error_l * dt;
    integral_l      = constrain(integral_l, -5000, 5000);  // anti-windup
    float ff_l      = target_l / FF_LEFT;                  // feedforward
    float corr_l    = Kp * error_l + Ki * integral_l;      // PI
    int   pwm_l     = (int)constrain(ff_l + corr_l, -255, 255);
    applyMotorL(pwm_l);

    // ── Control derecho ───────────────────────────────────
    float error_r   = target_r - vel_r;
    integral_r     += error_r * dt;
    integral_r      = constrain(integral_r, -5000, 5000);
    float ff_r      = target_r / FF_RIGHT;
    float corr_r    = Kp * error_r + Ki * integral_r;
    int   pwm_r     = (int)constrain(ff_r + corr_r, -255, 255);
    applyMotorR(pwm_r);
  }

  // Enviar encoders
  Serial.print("e ");
  Serial.print(el);
  Serial.print(" ");
  Serial.println(er);
}

// ── Aplicar PWM motores ───────────────────────────────────────
void applyMotorL(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if      (pwm > 0) { analogWrite(IN3, pwm);  analogWrite(IN4, 0); }
  else if (pwm < 0) { analogWrite(IN3, 0);    analogWrite(IN4, -pwm); }
  else              { analogWrite(IN3, 0);    analogWrite(IN4, 0); }
}

void applyMotorR(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if      (pwm > 0) { analogWrite(IN1, pwm);  analogWrite(IN2, 0); }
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
