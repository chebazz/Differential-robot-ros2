/*
 * motor_controller.ino  —  Control PID de velocidad por rueda
 *
 * Basado en el enfoque de ros_arduino_bridge (joshnewans):
 *   - PID en ticks/frame (no ticks/segundo)
 *   - Ganancias: Kp=20 Kd=12 Ki=0 Ko=50  (Ko es divisor de salida)
 *   - Derivativo usa input previo (no error previo) -> sin derivative kick
 *   - Ki=0 por defecto: solo P+D, estable sin integral windup
 *   - Comando 'p' para ajustar ganancias en tiempo real
 *
 * Protocolo serial (57600 baud):
 *   RX: "m <tps_izq> <tps_der>\n"   ticks/s objetivo (enteros, con signo)
 *   RX: "o <pwm_izq> <pwm_der>\n"   PWM directo -255..255 (sin PID)
 *   RX: "r\n"                        reset encoders a 0
 *   RX: "p <Kp> <Kd> <Ki> <Ko>\n"   ajustar ganancias PID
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

// ── PID frame ────────────────────────────────────────────────
#define PID_INTERVAL_MS 50           // 20 Hz
#define PID_RATE        (1000 / PID_INTERVAL_MS)  // frames/s = 20

// Ganancias (ajustables via comando 'p')
int Kp = 20;
int Kd = 12;
int Ki = 0;
int Ko = 50;

// ── Encoders ─────────────────────────────────────────────────
volatile long enc_left  = 0;
volatile long enc_right = 0;

// ── Struct PID (igual que ros_arduino_bridge) ─────────────────
typedef struct {
  long TargetTicksPerFrame;
  long Encoder;
  long PrevEnc;
  int  PrevInput;
  int  ITerm;
  int  output;
} SetPointInfo;

SetPointInfo leftPID, rightPID;

// ── Estado ───────────────────────────────────────────────────
bool moving        = false;
bool pid_enabled   = true;
unsigned long last_pid_ms = 0;
unsigned long last_cmd_ms = 0;
const unsigned long CMD_TIMEOUT_MS = 2000;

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

  resetPID();
}

// ── Reset PID ─────────────────────────────────────────────────
void resetPID() {
  leftPID.TargetTicksPerFrame  = 0;
  rightPID.TargetTicksPerFrame = 0;

  noInterrupts();
  leftPID.Encoder  = enc_left;
  rightPID.Encoder = enc_right;
  interrupts();
  leftPID.PrevEnc  = leftPID.Encoder;
  rightPID.PrevEnc = rightPID.Encoder;

  leftPID.output   = 0; leftPID.PrevInput  = 0; leftPID.ITerm = 0;
  rightPID.output  = 0; rightPID.PrevInput = 0; rightPID.ITerm = 0;
}

// ─────────────────────────────────────────────────────────────
void loop() {
  // Leer comandos serial
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'm') {
      // Ticks/s → ticks/frame
      long tps_l = Serial.parseInt();
      long tps_r = Serial.parseInt();
      leftPID.TargetTicksPerFrame  = tps_l / PID_RATE;
      rightPID.TargetTicksPerFrame = tps_r / PID_RATE;
      pid_enabled = true;
      moving      = (tps_l != 0 || tps_r != 0);
      last_cmd_ms = millis();

    } else if (cmd == 'o') {
      // PWM directo (sin PID)
      int pl = Serial.parseInt();
      int pr = Serial.parseInt();
      pid_enabled = false;
      applyMotorL(pl);
      applyMotorR(pr);
      last_cmd_ms = millis();

    } else if (cmd == 'r') {
      noInterrupts();
      enc_left = 0; enc_right = 0;
      interrupts();
      resetPID();
      Serial.println("e 0 0");

    } else if (cmd == 'p') {
      Kp = Serial.parseInt();
      Kd = Serial.parseInt();
      Ki = Serial.parseInt();
      Ko = Serial.parseInt();
    }
  }

  // Timeout de seguridad
  if (moving && millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    leftPID.TargetTicksPerFrame  = 0;
    rightPID.TargetTicksPerFrame = 0;
    moving = false;
  }

  // PID a 20 Hz
  unsigned long now = millis();
  if (now - last_pid_ms >= PID_INTERVAL_MS) {
    last_pid_ms = now;

    noInterrupts();
    leftPID.Encoder  = enc_left;
    rightPID.Encoder = enc_right;
    interrupts();

    if (!moving) {
      // En reposo: resetear integrales para no acumular error
      resetPID();
      stopMotors();
    } else if (pid_enabled) {
      doPID(&leftPID);
      doPID(&rightPID);
      applyMotorL(leftPID.output);
      applyMotorR(rightPID.output);
    }

    Serial.print("e ");
    Serial.print(leftPID.Encoder);
    Serial.print(" ");
    Serial.println(rightPID.Encoder);
  }
}

// ── Calculo PID (igual que ros_arduino_bridge) ────────────────
void doPID(SetPointInfo* p) {
  long input   = p->Encoder - p->PrevEnc;  // ticks este frame
  long error   = p->TargetTicksPerFrame - input;

  long output  = (Kp * error - Kd * (input - p->PrevInput) + p->ITerm) / Ko;
  output      += p->output;                // salida incremental
  output       = constrain(output, -255, 255);

  // Anti-windup: solo acumular integral si no estamos saturados
  if (output < 255 && output > -255)
    p->ITerm += Ki * error;

  p->output    = (int)output;
  p->PrevEnc   = p->Encoder;
  p->PrevInput = input;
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
