#include <LiquidCrystal_I2C.h>
#include <Wire.h>

// ==============================
// Pin assignments (Arduino UNO)
// ==============================
const int MOTOR_L_PWM  = 11;
const int MOTORS_IN1  = 7;//10;
const int MOTORS_IN2  = 8;//9;

const int MOTOR_L_ENC_A = 2; // yellow (INT 0)
const int MOTOR_L_ENC_B = 4; // green

// const int MOTOR_L_IN2 = 8;
// const int MOTOR_L_IN1 = 7;
const int MOTOR_R_PWM = 6;

const int MOTOR_R_ENC_A = 3; // yellow (INT 1)
const int MOTOR_R_ENC_B = 5; // green

// ==============================
// Encoder + timing
// ==============================
// NOTE: Verify this value for YOUR encoder:
// - depends on x1/x2/x4 decoding
// - depends on whether it's motor-shaft or output-shaft pulses

const int NUM_PULSES_ROUND = 100; // number of pulses per round 
volatile long motorL_pulses = 0;  // ISR pulses
volatile long motorR_pulses = 0;  // ISR pulses

const unsigned long STOP_TIMEOUT_US = 200000; // 0.2 s

// ==============================
// PWM limits
// ==============================
const int PWM_MIN = 0;
const int PWM_MAX = 255;

// ==============================
// PID integration clamp
// ==============================
const float I_MIN =-100.0f;
const float I_MAX =-100.0f;

float  errorL_last = 0.0f;
float  errorR_last = 0.0f;

float  errorL_integral = 0.0f;
float  errorR_integral = 0.0f;

// ==============================
// Motor spin counts and timing 
// ==============================
volatile unsigned long motor_L_start_round;
volatile unsigned long motor_L_stop_round;

volatile unsigned long motor_R_start_round;
volatile unsigned long motor_R_stop_round;

volatile unsigned long motor_L_elapsed =0;
volatile unsigned long motor_R_elapsed =0;

// ==============================
// Runtime state
// ==============================
int motorsEnabled = false;
int speedL = 0;
int speedR = 0;
float target_rpm = 0; // target RPM over the path (instant)

// ==============================
// Wheel geometry + distance
// ==============================
static const float DISTANCE = 10.0f; // meters 
float const WHEEL_RADIUS_M = 0.0415f;// meters 
float const WHEEL_CIRC_M = 2.0f * PI * WHEEL_RADIUS_M; // meters

float averageRPM; // average RPM to compute the distance 

// ==============================
// Motion profile timing (ms)
// ==============================
unsigned long DURATION; //ms
unsigned long START_UP; //ms
unsigned long SLOW_DOWN; //ms

// ==============================
// LCD display
// ==============================

LiquidCrystal_I2C lcd(0x27,20,4);

void setup()
{
  //Serial first (so debugging works), comment for actual runs 
  Serial.begin(9600);
  delay(50);

  //Configure pins PWM
  pinMode(MOTOR_R_PWM, OUTPUT);
  pinMode(MOTOR_L_PWM, OUTPUT);

  //Configure pins direction 
  pinMode(MOTORS_IN1, OUTPUT);
  pinMode(MOTORS_IN2, OUTPUT);

  //Encoder pins (set both A and B even if only A is interrupt)
  pinMode(MOTOR_R_ENC_A, INPUT_PULLUP);
  pinMode(MOTOR_R_ENC_B, INPUT_PULLUP);
  pinMode(MOTOR_L_ENC_A, INPUT_PULLUP);
  pinMode(MOTOR_L_ENC_B, INPUT_PULLUP);

  //Hard stop motors (PWM=0)
  analogWrite(MOTOR_R_PWM, 0);
  analogWrite(MOTOR_L_PWM, 0);

  //Define forward direction (keep your original polarity)
  digitalWrite(MOTORS_IN1, LOW);
  digitalWrite(MOTORS_IN2, HIGH);

  delay(50); // let H-bridge settle
  motorsEnabled = true;

  //Attach interrupts last (after inputs configured) ----
  attachInterrupt(digitalPinToInterrupt(MOTOR_R_ENC_A), motorR_ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(MOTOR_L_ENC_A), motorL_ISR, RISING);

  // Motion profile timing
  // Weighted average RPM (same as you had, just clearer)
  averageRPM = (1.0f* 250.0f + 3.0f*500.0f + 1.0f*250.0f)/5.0f;

  float duration = (DISTANCE/WHEEL_CIRC_M)*60.0f/(float)averageRPM;

  DURATION  = (unsigned long) (duration*1000); //ms
  START_UP  = (unsigned long) (duration*1000.0f/5.0f); //ms
  SLOW_DOWN = (unsigned long) (DURATION-START_UP/2.0f); // slow down 

  //Debugging information 
  Serial.println("BOOT");
  Serial.println(DURATION);
  Serial.println(START_UP);
  Serial.println(SLOW_DOWN);

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0,0);
  lcd.print("Welcome");

  lcd.setCursor(1,1);
  lcd.print("Ben Drag Racer");

  delay(1000);

  lcd.clear();

  // Wire.begin();
  // Serial.println("Scanning...");
  // for (byte addr = 1; addr < 127; addr++) {
  //   Wire.beginTransmission(addr);
  //   if (Wire.endTransmission() == 0) {
  //     Serial.print("Found I2C device at 0x");
  //     Serial.println(addr, HEX);
  //   }
  // }
}

void motorL_ISR() 
{
  if (!motorsEnabled) 
    return;
  motorL_pulses++;
}

void motorR_ISR()
 {
  if (!motorsEnabled) 
    return;
  motorR_pulses++;
}

void stop()
 {
  // moving forward stop first 
  digitalWrite(MOTORS_IN2, LOW);
  digitalWrite(MOTORS_IN1, LOW);

  // just the safety 
  analogWrite(MOTOR_R_PWM, 0);
  analogWrite(MOTOR_L_PWM, 0);
 }

float computeRPM(unsigned long elapsedTimeRound_us)
{
  // RPM = 60,000,000 / microseconds_per_revolution
  if (elapsedTimeRound_us == 0) return 0.0f;
  return 60000000.0f / (float)elapsedTimeRound_us;
}

void loop_() 
{
  const unsigned long Ts_ms = 10;

  static unsigned long t_start = 0;
  static unsigned long t_lastControl = 0; // in "since start" milliseconds


  if (t_start == 0) 
  {
    speedL = 110;
    speedR = 100;
    analogWrite(MOTOR_L_PWM, speedL);
    analogWrite(MOTOR_R_PWM, speedR);
    digitalWrite(MOTORS_IN1, LOW);
    digitalWrite(MOTORS_IN2, HIGH);
    analogWrite(MOTOR_L_PWM, speedL);
    analogWrite(MOTOR_R_PWM, speedR);
    t_start = millis();
    t_lastControl = 0;          // first control at t=0
  }

  unsigned long t_now = millis() - t_start;

  if (t_now - t_lastControl < Ts_ms) 
    return;

  float dt = (t_now - t_lastControl) * 0.001f;

  // Snapshot pulse counts
  uint16_t pulsesL, pulsesR;
  noInterrupts();
  pulsesL = motorL_pulses;
  pulsesR = motorR_pulses;
  motorL_pulses = 0;
  motorR_pulses = 0;
  interrupts();

  // Convert pulses → RPM
  float Lrpm = (pulsesL > 0) ? (pulsesL * 60.0f) / (NUM_PULSES_ROUND * dt) : 0.0f;
  float Rrpm = (pulsesR > 0) ? (pulsesR * 60.0f) / (NUM_PULSES_ROUND * dt) : 0.0f;

  Serial.print(Lrpm); Serial.print(" "); Serial.println(Rrpm);
}
void loop() 
{
  const unsigned long Ts_ms = 10;

  static unsigned long t_start = 0;
  static unsigned long t_lastControl = 0; // in "since start" milliseconds

  static float dist_L =0;
  static float dist_R =0;
  static float dist_target = 0;

  if (t_start == 0) 
  {
    speedL = 55;
    speedR = 50;
    analogWrite(MOTOR_L_PWM, speedL);
    analogWrite(MOTOR_R_PWM, speedR);
    digitalWrite(MOTORS_IN2, HIGH);
    t_start = millis();
    t_lastControl = 0;          // first control at t=0
  }

  unsigned long t_now = millis() - t_start;

  if (t_now - t_lastControl < Ts_ms) 
    return;

  float dt = (t_now - t_lastControl) * 0.001f;
  
  t_lastControl = t_now;

  float dist = (dist_L + dist_R)/2.0f;

  if (dist  > DISTANCE) 
  {
    speedL = 0;
    speedR = 0;
    analogWrite(MOTOR_L_PWM, speedL);
    analogWrite(MOTOR_R_PWM, speedR);
    digitalWrite(MOTORS_IN2, LOW);
    lcd.setCursor(0,0);
    lcd.print("M L:");
    lcd.setCursor(4,0);
    char dist_L_str[10]; // Buffer to hold the string
    dtostrf(dist_L, 5, 2, dist_L_str);
    lcd.print(dist_L_str);

    lcd.setCursor(0,1);
    lcd.print("M R:");
    lcd.setCursor(4,1);
    char dist_R_str[10]; // Buffer to hold the string
    dtostrf(dist_R, 5, 2, dist_R_str);
    lcd.print(dist_R_str);
    while (1) {}
  }

  // Snapshot pulse counts
  uint16_t pulsesL, pulsesR;
  noInterrupts();
  pulsesL = motorL_pulses;
  pulsesR = motorR_pulses;
  motorL_pulses = 0;
  motorR_pulses = 0;
  interrupts();

  // Convert pulses → RPM
  float Lrpm = (pulsesL > 0) ? (pulsesL * 60.0f) / (NUM_PULSES_ROUND * dt) : 0.0f;
  float Rrpm = (pulsesR > 0) ? (pulsesR * 60.0f) / (NUM_PULSES_ROUND * dt) : 0.0f;


  dist_target += target_rpm* ((float) dt)/60.0f *WHEEL_CIRC_M;
  dist_L += Lrpm* ((float) dt)/60.0f *WHEEL_CIRC_M;
  dist_R += Rrpm* ((float) dt)/60.0f *WHEEL_CIRC_M;

  lcd.setCursor(0,0);
  lcd.print("M L:");
  lcd.setCursor(4,0);
  char dist_L_str[10]; // Buffer to hold the string
  dtostrf(dist_L, 5, 2, dist_L_str);
  lcd.print(dist_L_str);

  lcd.setCursor(0,1);
  lcd.print("M R:");
  lcd.setCursor(4,1);
  char dist_R_str[10]; // Buffer to hold the string
  dtostrf(dist_R, 5, 2, dist_R_str);
  lcd.print(dist_R_str);

  // setting the desired target rpm (speed), start_up, slow_down. 
  float dist_multi;

  if (t_now < START_UP) 
  {
    float a = (float)t_now / (float)START_UP;          // 0..1
    if (a > 1.0f) a = 1.0f;
    target_rpm = 50.0f + 450.0f * a;                   // 50..500
    dist_multi = 150;
  }
  else if (t_now < SLOW_DOWN) 
  {
    target_rpm = 500.0f;
    dist_multi = 150;
  }
  else if (t_now < DURATION) 
  {
    float denom = (float)(DURATION - SLOW_DOWN);
    float a = (float)(t_now - SLOW_DOWN) / denom;      // 0..1
    if (a > 1.0f) a = 1.0f;
    target_rpm = 500.0f * (1.0f - a);                  // 500..0
    dist_multi = 50;
  }
  else 
  {
    target_rpm = 0.0f;
    dist_multi = 50; 
  }

  float errorL = (target_rpm - Lrpm) ;//+ dist_multi*(dist_target - dist_L);
  float errorR = (target_rpm - Rrpm) ;//+ dist_multi*(dist_target - dist_R);

  // --- integral (error * time) ---
  //errorL_integral += errorL * dt;
  //errorR_integral += errorR * dt;

  //errorL_integral = constrain(errorL_integral, I_MIN, I_MAX);
  //errorR_integral = constrain(errorR_integral, I_MIN, I_MAX);

  // --- derivative (delta error / dt) ---
  //float derivativeL = (errorL - errorL_last) / dt;
  //float derivativeR = (errorR - errorR_last) / dt;

  float Kp_L = 0.2f;
  float Ki_L = 0.0015f;   // per second
  float Kd_L = 0.0f;

  float Kp_R = 0.2f;
  float Ki_R = 0.0005f;   // per second
  float Kd_R = 0.0f;

  float deltaL = Kp_L*errorL;

  if (deltaL > 1.0f) deltaL =  1.0f;
  if (deltaL < -3.0f) deltaL = -3.0f;

  float deltaR = Kp_R*errorR;

  if (deltaR > 1.0f) deltaR =  1.0f;
  if (deltaR < -3.0f) deltaR = -3.0f;

  // --- control output ---
  float uL = (float) speedL + deltaL;//+ (Ki_L * errorL_integral) + (Kd_L * derivativeL);
  float uR = (float) speedR + deltaR; //+ (Ki_R * errorR_integral) + (Kd_R * derivativeR);


  // clamp to PWM range
  speedL = (int)(constrain(uL, 0.0f, 255.0f) +0.5);
  speedR = (int)(constrain(uR, 0.0f, 255.0f) +0.5);

  analogWrite(MOTOR_L_PWM, speedL);
  analogWrite(MOTOR_R_PWM, speedR);


  //Serial Plotter (numbers only): target Lrpm Rrpm speedL speedR
 // Serial.print(t_now); Serial.print(" ");
  Serial.print(target_rpm); Serial.print(" ");
  Serial.print(Lrpm);      Serial.print(" ");
  Serial.print(Rrpm);      Serial.print(" ");
  Serial.print(dist_target); Serial.print(" ");
  Serial.print(dist_L);       Serial.print(" ");
  Serial.println(dist_R);     
}
