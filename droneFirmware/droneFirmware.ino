#include <Arduino.h>
#include <Adafruit_LSM6DSO32.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <SimpleKalmanFilter.h>
#include <Wire.h>

//---------------RTOS Freq (1 ms)------------------
#undef CONFIG_FREERTOS_HZ
#define CONFIG_FREERTOS_HZ 1000

//---------------Hardware Pins------------------
#define MOTOR_FL 12
#define MOTOR_FR 15
#define MOTOR_BL 13
#define MOTOR_BR 14

#define MOTOR_COUNT 4

#define LIGHT_FRONT 18
#define LIGHT_DOWN 19
#define POWER_BUTTON 4

//---------------PWM Config-------------------
#define PWM_FREQ 416
#define PWM_RES 10
#define PWM_ARM_US  1000   
#define PWM_RUN_US  1200
#define PWM_FULL_US 2000

//---------------Sensor Constants---------------
#define ACCEL_RANGE LSM6DSO32_ACCEL_RANGE_8_G
#define GYRO_RANGE LSM6DS_GYRO_RANGE_1000_DPS
#define ACCEL_DATA_RATE LSM6DS_RATE_208_HZ
#define GYRO_DATA_RATE LSM6DS_RATE_208_HZ

//---------------Kalman Filters------------------
SimpleKalmanFilter gyroXFilter(1, 1, 0.02);
SimpleKalmanFilter gyroYFilter(1, 1, 0.02);
SimpleKalmanFilter gyroZFilter(1, 0, 0.02);
SimpleKalmanFilter pitch_filter(0.1, 0.1, 0.01);
SimpleKalmanFilter roll_filter(0.1, 0.1, 0.01);
SimpleKalmanFilter yaw_filter(0.1, 0, 0.01);
SimpleKalmanFilter altFilter(1.5f, 1.0f, 0.008f);

//---------------PID Structure-------------------
typedef struct {
  float kp;
  float ki;
  float kd;

  float integral;
  float prev_measurment;

  float i_limit;
  float out_limit;

  float output;
} PID;

//-------------enum for LED Modes------------------------------
typedef enum {
  OFF = 0,
  BLINK,
  CONSTANT,
} LEDState;

//----------------enum for Flight Modes-------------------------
typedef enum {
  OFF = 0,
  MANUAL,
  CALIBERATING,
  STABLIZE,
  RTH,
} FlightMode;

//--------------State Structure (for Drone States)-------------
typedef struct{
  FlightMode mode;
  int throttle, yaw, roll, pitch;
  unsigned long lastPacket;
} State;

//--------------3D Vectors----------------
typedef struct {
  float x;   
  float y;  
  float z;
} Vector3f;

//--------------GPS Data Storage----------
typedef struct{
  Vector3f Velocity;
  Vector3f Position;
  float Yaw;
  bool valid;
} GPSState;

//----------------Position Targeting--------
typedef struct{
  Vector3f Velocity;
  Vector3f Position;
  float yaw;
  bool valid;
} GPSTarget;

//--------------Shared Structure (for controller commands)--------------
typedef struct{
  FlightMode mode;
  float targetThrottle;
  float targetYawAngle;
  float targetRollAngle;
  float targetPitchAngle;
  uint32_t timestamp;
} ControlValue;

volatile ControlValue wifiCmd;
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

//---------------Sensors and out_Events------------------
Adafruit_LSM6DSO32 lsm6ds;
Adafruit_BMP280 bmp;
sensor_event_t accel, gyro, temp;

State state;

//----------------Constants and Values initializing-----------------------
unsigned long baud = 115200L;
unsigned long dt = 0.005;

float accelBiasX = 0, accelBiasY = 0, accelBiasZ = 0;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

float pitchOffDeg = 0.0f, rollOffDeg = 0.0f;

//---------------PWM pulses to Duty Cycle-----------------
uint32_t pulseToDuty(uint32_t us) {
  uint32_t maxDuty = (1 << PWM_RES) - 1;
  uint32_t periodUs = 1000000 / PWM_FREQ;
  return (us * maxDuty) / periodUs;
}

//----------------Initialize Drone State--------------------
void initState(State *state){
  state->mode=OFF;
  state->pitch=0;
  state->roll=0;
  state->yaw=0;
  state->throttle=0;
}

//----------------Initialize ControlValue State----------------
void initCommandState(volatile ControlValue *wifiCmd){
  portENTER_CRITICAL(&cmdMux);

  wifiCmd->mode = OFF;

  wifiCmd->targetPitchAngle = 0.0f;
  wifiCmd->targetRollAngle = 0.0f;
  wifiCmd->targetYawAngle = 0.0f;
  wifiCmd->targetThrottle = 0.0f;

  wifiCmd->timestamp = millis();

  portEXIT_CRITICAL(&cmdMux);
}

//-----------------Angle PID Controller-----------------------
void AnglePIDUpdate(PID *pid, float targetAngle, float measuredAngle){
  float error = targetAngle - measuredAngle;

  if (pid->Ki>0.0f){
    pid->integral += error * dt;
    pid->integral = constrain(pid->integral, -pid->i_limit, pid->i_limit);
  }

  float output = pid->Kp*error + pid->Ki*pid->integral;
  pid->output = constrain(output, -pid->out_imit, pid->out_limit);
}

//-----------------Rate PID Controller-----------------------
void RatePIDUpdate(PID *pid, float targetRate, float measuredRate){
  float error = targetRate - measuredRate;

  float derivative = -(measuredRate - pid->prev_measurement)/dt;
  pid->prev_measurement = measuredRate;
  pid->integral += error * dt;
  pid->integral = constrain(pid->integral, -pid->i_limit, pid->i_limit);
  float output_unsat = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative;
  pid->output = constrain(output, -pid->out_imit, pid->out_limit); 
}

//-----------------Altitude PID Controller-----------------------
void AltPIDUpdate(PID *pid, float targetAlt, float measuredAlt){
  float error = targetAlt - measuredAlt;

  float derivative = -(measuredAlt - pid->prev_measurement)/dt;
  pid->prev_measurement = measuredAlt;
  pid->integral += error * dt;
  pid->integral = constrain(pid->integral, -pid->i_limit, pid->i_limit);
  float output_unsat = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative; 
  pid->output = constrain(output, -pid->out_imit, pid->out_limit);
}

//-----------------Position PID Controller-----------------------
void PosPIDUpdate(PID *pid, float targetPos, float measuredPos){
  float error = targetPos - measuredPos;

  float derivative = -(measuredPos - pid->prev_measurement)/dt;
  pid->prev_measurement = measuredPos;
  pid->integral += error * dt;
  pid->integral = constrain(pid->integral, -pid->i_limit, pid->i_limit);
  float output_unsat = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative; 
  pid->output = constrain(output, -pid->out_imit, pid->out_limit);
}

//-----------------Velocity PID Controller-----------------------
void VelPIDUpdate(PID *pid, float targetVel, float measuredVel){
  float error = targetVel - measuredVel;

  float derivative = -(measuredVel - pid->prev_measurement)/dt;
  pid->prev_measurement = measuredVel;
  pid->integral += error * dt;
  pid->integral = constrain(pid->integral, -pid->i_limit, pid->i_limit);
  float output_unsat = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative; 
  pid->output = constrain(output, -pid->out_imit, pid->out_limit);
}

TimerHandler_t ledTimer;
void frontLightBlink(TimerHandler_t xTimer){
  static bool ledState = true;
  digitalWrite(LIGHT_FRONT, ledState);
  ledState = !ledState;
}

void startBlink(void){
  xTimerStart(ledTimer, 0);
}

void stopBlink(void){
  xTimerStop(ledTimer, 0);
  digitalWrite(LIGHT_FRONT, LOW);
}

void downLightsControl(){
  digitalWrite(LIGHT_DOWN, HIGH);
  delay(500);
  digitalWrite(LIGHT_DOWN, LOW);
  delay(500);
}

void setIMU(){
  if(!lsm6ds.begin_I2C(0x6A)){
    Serial.println("lsm6ds032 senosr setup failed!");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
  }

  lsm6ds.setAccelRange(ACCEL_RANGE);
  lsm6ds.setGyroRange(GYRO_RANGE);
  lsm6ds.setAccelDataRate(ACCEL_DATA_RANGE);
  lsm6ds.setGyroDataRate(GYRO_DATA_RANGE);
}

void initMotors(){
  ledcAttach(MOTOR_FL, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_FR, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_BL, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_BR, PWM_FREQ, PWM_RES);
  ledcWrite(MOTOR_FL, pulseToDuty(PWM_ARM_US));
  ledcWrite(MOTOR_FR, pulseToDuty(PWM_ARM_US));
  ledcWrite(MOTOR_BL, pulseToDuty(PWM_ARM_US));
  ledcWrite(MOTOR_BR, pulseToDuty(PWM_ARM_US));
}

void stopAllMotors() {
  ledcWrite(MOTOR_FL, pulseToDuty(PWM_ARM_US));
  ledcWrite(MOTOR_FR, pulseToDuty(PWM_ARM_US));
  ledcWrite(MOTOR_BL, pulseToDuty(PWM_ARM_US));
  ledcWrite(MOTOR_BR, pulseToDuty(PWM_ARM_US));
}

void setMotor(int MOTOR, int motorValue){
  ledcWrite(MOTOR, pulseToDuty(motorValue));
}

float altZeroOffset = 0;

void core1_task(void *p) {
  TickType_t xLastTick = xTaskGetTickCount();
  initState(&state);
  setIMU();
  startBlink();
  static uint32_t last_us = micros();
  uint32_t now = micros();
  float dt = (now - last_us) * 1e-6f;
  last_us = now;
  vTaskDelay(pdMS_TO_TICKS(10000));
  
  //----------Caliberating------------
  stopBlink();
  state.cliberating = true;
  Serial.println("Gyroscope calibrating...");
  float accSumX = 0, accSumY = 0, accSumZ = 0;

  for(int i =0;i<500;i++){
    lsm6ds.getEvent(&accel, &gyro, &temp);

    gyroBiasX += gyro.gyro.x;
    gyroBiasY += gyro.gyro.y;
    gyroBiasZ += gyro.gyro.z;

    accSumX += accel.acceleration.x;
    accSumY += accel.acceleration.y;
    accSumZ += accel.acceleration.z;
  }

  gyroBiasX /= 500.0f;
  gyroBiasY /= 500.0f;
  gyroBiasZ /= 500.0f;

  accSumX /= 500.0f;
  accSumY /= 500.0f;
  accSumZ /= 500.0f;

  pitchOffdeg = atan2f(-accSumX, sqrt(accSumY*accSumY + accSumZ*accSumZ)) * 57.2958f; //1 rad = 57.2958 deg
  rollOffDeg = atanf(accSumY/accSumZ) * 57.2958f;
  // --- Ground reference ---
  altZeroOffset = bmp.readAltitude(1013.25);
  Serial.print("reference altitude (raw): ");
  Serial.println(altZeroOffset);

  // --- Prime Kalman ---
  for (int i = 0; i < 20; i++) {
    float raw = bmp.readAltitude(1013.25) - altZeroOffset;
    altFilter.updateEstimate(raw);
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  float raw = bmp.readAltitude(1013.25) - altZeroOffset;
  float kalmanAlt = altFilter.updateEstimate(raw);

  Serial.print("reference altitude (kalman): ");
  Serial.println(kalmanAlt);
  Serial.print("size left:");Serial.println(uxTaskGetStackHighWaterMark(NULL));

  xTaskDelayUntil(&xLastTick, pdMS_TO_TICKS(5));
}

void setup() {
  setCpuFrequencyMhz(240);
  Serial.begin(baud);
  Wire.begin(21,22);
  initMotors();
  delay(1000);

  if (!bmp.begin(0x76)) {
    Serial.println("BMP280 init failed!");
    while (1);
  }
  ledTimer = xTimerCreate("CalibTimer", pdMS_TO_TICKS(300), pdTRUE, NULL, frontLightBlink);
  xTaskCreatePinnedToCore(core1_task,"Core0",20000,NULL,5,NULL,1);
}

void loop() {}

