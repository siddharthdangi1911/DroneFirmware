#include <Arduino.h>
#include <Adafruit_LSM6DSO32.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <NMEAGPS.h>
#include <SimpleKalmanFilter.h>
#include <Wire.h>
#include <esp_now.h>
#include <WiFi.h>

#define WIFI_SSID "DRONE_CTRL"
#define WIFI_PASS "12345678"
#define UDP_PORT  14550

WiFiUDP udp;

void initWiFi()
{
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    udp.begin(UDP_PORT);
}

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

#define GPS_TX 25
#define GPS_RX 26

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
  float Kp;
  float Ki;
  float Kd;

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
  FLIGHT_OFF = 0,
  FLIGHT_MANUAL,
  FLIGHT_CALIBERATION,
  FLIGHT_STABLIZE,
  FLIGHT_RTH,
} FlightMode;

//--------------State Structure (for Drone States)-------------
typedef struct{
  FlightMode mode;
  int throttle, yaw, roll, pitch;
  unsigned long lastPacket;
  LEDState ledstate;
} State;

//--------------3D Vectors----------------
typedef struct {
  float x;   
  float y;  
  float z;
} Vector3f;

//--------------Sensors Data-----------------
typedef struct{
  float altitude;
  float climbRate;
} Altitude;

typedef struct{
  float Pitch, Roll, Yaw;
  float pitchRate, rollRate, yawRate;
} Attitude;

//--------------GPS Data Storage----------
typedef struct{
  Vector3f Velocity;
  Vector3f Position;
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
  LEDState ledstate;
  uint32_t timestamp;
} ControlValue;

typedef struct {
    float roll;
    float pitch;
    float yaw;
    float throttle;
} ControlTarget;

typedef struct __attribute__((packed)) {
    uint8_t mode;
    int16_t throttle;
    int16_t roll;
    int16_t pitch;
    int16_t yaw;
} ControlPacket;

static ControlTarget target;

volatile ControlValue wifiCmd;
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

//---------------Sensors and out_Events------------------
Adafruit_LSM6DSO32 lsm6ds;
Adafruit_BMP280 bmp;
HardwareSerial GPSSerial(2);

sensors_event_t accel, gyro, temp;

State state;

//----------------Constants and Values initializing-----------------------
unsigned long baud = 115200L;
unsigned long dt = 0.005;

PID angleRollPID, rateRollPID;
PID anglePitchPID, ratePitchPID;
PID rateYawPID;

PID velPID, altPID, posPID;

//---------------PWM pulses to Duty Cycle-----------------
uint32_t pulseToDuty(uint32_t pulseWidth) {
  return (pulseWidth * 1024) / 2404;
}

//----------------Initialize Drone State--------------------
void initState(State &state){
  state.mode=FLIGHT_OFF;
  state.pitch=0;
  state.roll=0;
  state.yaw=0;
  state.throttle=0;
}

//----------------Initialize PID Controller Values------------
void initPIDController(PID &pid, float kp, float ki, float kd, float i_limit, float out_limit){
  pid.Kp = kp;
  pid.Ki = ki;
  pid.Kd = kd;
  pid.integral = 0;
  pid.prev_measurment =0;
  pid.output = 0;
  pid.i_limit = i_limit;
  pid.out_limit = out_limit;
}

//----------------Initialize ControlValue State----------------
void initCommandState(volatile ControlValue &wifiCmd){
  portENTER_CRITICAL(&cmdMux);

  wifiCmd.mode = FLIGHT_OFF;

  wifiCmd.targetPitchAngle = 0.0f;
  wifiCmd.targetRollAngle = 0.0f;
  wifiCmd.targetYawAngle = 0.0f;
  wifiCmd.targetThrottle = 0.0f;
  wifiCmd.ledstate = OFF;

  wifiCmd.timestamp = millis();

  portEXIT_CRITICAL(&cmdMux);
}

//-----------------LED Management------------------------
volatile LEDState ledState = OFF;
TimerHandle_t ledTimer;
void frontLightBlink(TimerHandle_t xTimer){
  static bool led = true;
  digitalWrite(LIGHT_FRONT, led);
  led = !led;
}

void startBlink(void){
  xTimerStart(ledTimer, 0);
}

void stopBlink(void){
  xTimerStop(ledTimer, 0);
  digitalWrite(LIGHT_FRONT, LOW);
}

void LEDTask(void *p){
  LEDState last = OFF;

  for(;;){
    if(ledState != last){
      switch(ledState){
        case OFF:
          xTimerStop(ledTimer, 0);
          digitalWrite(LIGHT_FRONT, LOW);
          break;

        case CONSTANT:
          xTimerStop(ledTimer, 0);
          digitalWrite(LIGHT_FRONT, HIGH);
          break;

        case BLINK:
          startBlink();
          break;
      }

      last = ledState;
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void downLightsControl(){
  digitalWrite(LIGHT_DOWN, HIGH);
  delay(500);
  digitalWrite(LIGHT_DOWN, LOW);
  delay(500);
}


//-----------------Angle PID Controller-----------------------
void AnglePIDUpdate(PID &pid, float targetAngle, float measuredAngle){
  float error = targetAngle - measuredAngle;

  if (pid.Ki>0.0f){
    pid.integral += error * dt;
    pid.integral = constrain(pid.integral, -pid.i_limit, pid.i_limit);
  }

  float output = pid.Kp*error + pid.Ki*pid.integral;
  pid.output = constrain(output, -pid.out_limit, pid.out_limit);
}

//-----------------Rate PID Controller-----------------------
void RatePIDUpdate(PID &pid, float targetRate, float measuredRate){
  float error = targetRate - measuredRate;

  float derivative = -(measuredRate - pid.prev_measurment)/dt;
  pid.prev_measurment = measuredRate;
  pid.integral += error * dt;
  pid.integral = constrain(pid.integral, -pid.i_limit, pid.i_limit);
  float output = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative;
  pid.output = constrain(output, -pid.out_limit, pid.out_limit); 
}

//-----------------Altitude PID Controller-----------------------
void AltPIDUpdate(PID &pid, float targetAlt, float measuredAlt){
  float error = targetAlt - measuredAlt;

  float derivative = -(measuredAlt - pid.prev_measurment)/dt;
  pid.prev_measurment = measuredAlt;
  pid.integral += error * dt;
  pid.integral = constrain(pid.integral, -pid.i_limit, pid.i_limit);
  float output = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative; 
  pid.output = constrain(output, -pid.out_limit, pid.out_limit);
}

//-----------------Position PID Controller-----------------------
void PosPIDUpdate(PID &pid, float targetPos, float measuredPos){
  float error = targetPos - measuredPos;

  float derivative = -(measuredPos - pid.prev_measurment)/dt;
  pid.prev_measurment = measuredPos;
  pid.integral += error * dt;
  pid.integral = constrain(pid.integral, -pid.i_limit, pid.i_limit);
  float output = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative; 
  pid.output = constrain(output, -pid.out_limit, pid.out_limit);
}

//-----------------Velocity PID Controller-----------------------
void VelPIDUpdate(PID &pid, float targetVel, float measuredVel){
  float error = targetVel - measuredVel;

  float derivative = -(measuredVel - pid.prev_measurment)/dt;
  pid.prev_measurment = measuredVel;
  pid.integral += error * dt;
  pid.integral = constrain(pid.integral, -pid.i_limit, pid.i_limit);
  float output = pid.Kp*error + pid.Ki*pid.integral + pid.Kd * derivative; 
  pid.output = constrain(output, -pid.out_limit, pid.out_limit);
}

// float EMA(float current, float pre_input,float alpha){
//   return alpha * current + (1 - alpha) * prev_input;
// }

//-----------------Sensor Reading-------------------------
// #define EMA_ALPHA 0.3482f

#define IMU_HZ 1000.0f
#define DT (1.0f/IMU_HZ)
#define DT_BARO 0.02;
#define RAD2DEG 57.2985f
#define DEG2RAD 0.01745f

float accelBiasX = 0, accelBiasY = 0, accelBiasZ = 0;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

static float pitchOffDeg = 0.0f, rollOffDeg = 0.0f;

// static float imu_gyroRoll_prev = 0, imu_gyroPitch_prev = 0, imu_gyroYaw_prev = 0;
// static float imu_accelRoll_prev = 0, imu_accelPitch_prev = 0;

void initIMU(){
  if(!lsm6ds.begin_I2C(0x6A)){
    Serial.println("lsm6ds032 senosr setup failed!");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
  }

  lsm6ds.setAccelRange(ACCEL_RANGE);
  lsm6ds.setGyroRange(GYRO_RANGE);
  lsm6ds.setAccelDataRate(ACCEL_DATA_RATE);
  lsm6ds.setGyroDataRate(GYRO_DATA_RATE);

  float accSumX = 0, accSumY = 0, accSumZ = 0;

  for (int i = 0; i < 500; i++)
    {
        lsm6ds.getEvent(&accel, &gyro, &temp);
        gyroBiasX += gyro.gyro.x;
        gyroBiasY += gyro.gyro.y;
        gyroBiasZ += gyro.gyro.z;

        accSumX += accel.acceleration.x;
        accSumY += accel.acceleration.y;
        accSumZ += accel.acceleration.z;

        vTaskDelay(pdMS_TO_TICKS(5));
    }
    gyroBiasX /= 500.0f;
    gyroBiasY /= 500.0f;
    gyroBiasZ /= 500.0f;

    accSumX /= 500.0f;
    accSumY /= 500.0f;
    accSumZ /= 500.0f;

    pitchOffDeg = atan2f(-accSumX, sqrtf(accSumY*accSumY + accSumZ*accSumZ)) * 57.2958f;
    rollOffDeg  = atanf(accSumY / accSumZ) * 57.2958f;
}

float altZeroOff = 0.0f;

void initBaro(){
  if(!bmp.begin(0x77)){
    Serial.println("bmp280 sensor setup failed!");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
  }

  altZeroOff = bmp.readAltitude();
  for(int i=0;i<20;i++){
    float raw0 = bmp.readAltitude() - altZeroOff;
    altFilter.updateEstimate(raw0);
    vTaskDelay(pdMS_TO_TICKS(5));
  }

}

static Attitude attitude;
static Altitude altitude;
static GPSState gpsState;
static NMEAGPS gps;
static gps_fix fix;

TaskHandle_t imuTimer;
void IRAM_ATTR imuISR(){
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xTaskNotifyFromISR(imuTimer, 0, eNoAction, xHigherPriorityTaskWoken);
  if(xHigherPriorityTaskWoken) portYIELD_FROM_ISR;
}

void IMUTask(void *p){
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;

  while(1){
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    lsm6ds.getEvent(&accel, &gyro, &temp);

    float gX = (gyro.gyro.x - gyroBiasX);
    float gY = (gyro.gyro.y - gyroBiasY);
    float gZ = (gyro.gyro.z - gyroBiasZ);

    // float filtered_gX = EMA(gX, imu_gyroRoll_prev, EMA_ALPHA);
    // float filtered_gY = EMA(gY, imu_gyroPitch_prev, EMA_ALPHA);
    // float filtered_gZ = EMA(gZ, imu_gyroYaW_prev, EMA_ALPHA);

    // float kalman_gX = gyroXFilter.updateEstimate(filtered_gX);
    // float kalman_gY = gyroYFilter.updateEstimate(filtered_gY);
    // float kalman_gZ = gyroZFilter.updateEstimate(filtered_gZ);

    // attitude.rollRate = kalman_gX;
    // attitude.pitchRate = kalaman_gY;
    // attitude.yawRate = kalman_gZ;

    // imu_gyroRoll_prev = kalman_gX;
    // imu_gyroPitch_prev = kalman_gY;
    // imu_gyroYaw_prev = kalman_gZ;

    roll += gX * DT * RAD2DEG;
    pitch += gY * DT * RAD2DEG;
    yaw += gZ * DT * RAD2DEG;

    float aX = (accel.acceleration.x - accelBiasX);
    float aY = (accel.acceleration.y - accelBiasY);
    float aZ = (accel.acceleration.z - accelBiasZ);

    float accelPitch = atan2f(-aX, sqrt(aY*aY + aZ*aZ)) * RAD2DEG - pitchOffDeg;
    float accelRoll = atanf(aY/aZ) * RAD2DEG - rollOffDeg;

    // float filtered_aP = EMA(accelPitch, imu_accelPitch_prev, EMA_ALPHA);
    // float filtered_aR = EMA(accelRoll, imu_accelRoll_prev, EMA_ALPHA);

    // float kalman_aP = pitch_filter.updateEstimate(filtered_aP);
    // float kalman_aR = Roll_filter.updateEstimate(filtered_aR);

    // imu_accelPitch_prev = kalman_aP;
    // imu_accelRoll_prev = kalman_aR;

    // float gyroPitch = attitude.Pitch + kalman_gY * dt;
    // float gyroRoll = attitude.Roll + kalman_gX * dt;

    float alpha = 0.08f;

    roll += alpha * (accelRoll - roll);
    pitch += alpha * (accelPitch - pitch);

    attitude.Roll = roll;
    attitude.Pitch = pitch;
    attitude.Yaw = yaw;
  }
}

void BaroTask(void *arg) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));

    float rawAlt = bmp.readAltitude(1013.25f) - altZeroOff;
    float filtAlt = altFilter.updateEstimate(rawAlt);

    altitude.climbRate = (filtAlt - altitude.altitude) / DT_BARO;
    altitude.altitude = filtAlt;
  }
}

void GPSTask(void *arg) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(100));

    while(GPSSerial.available()){
      if(gps.decode(GPSSerial.read())){
        fix = gps.fix();

        if(fix.valid.location){
          gpsState.Position.x = fix.latitude();
          gpsState.Position.y = fix.longitude();
        }
        if(fix.valid.altitude){
          gpsState.Position.z = fix.altitude();
        }
        if(fix.valid.speed){
          float heading = fix.heading();
          float speed = fix.speed();

          gpsState.Velocity.x = speed * cosf(heading * DEG2RAD);
          gpsState.Velocity.y = speed * sinf(heading * DEG2RAD);
        }
      }
    }
  }
}

#define ALT_HOLD_THROTTLE     1120  
#define ALT_HOLD_DEADBAND    20   

static bool altHoldActive = false;
static float altHoldTarget = 0.0f;
static float altHoldBaseThrottle = 0.0f;

void AltitudeTask(void *arg)
{
  TickType_t lastWake = xTaskGetTickCount();

  while (1)
  {
    portENTER_CRITICAL(&cmdMux);

    if (wifiCmd.mode != FLIGHT_OFF)
    {
      if (!altHoldActive &&
        wifiCmd.targetThrottle < (ALT_HOLD_THROTTLE - ALT_HOLD_DEADBAND))
      {
        altHoldTarget = altitude.altitude;
        altHoldBaseThrottle = wifiCmd.targetThrottle;

        altPID.integral = 0;
        altPID.prev_measurment = altitude.altitude;
        altHoldActive = true;
      }

      if (altHoldActive &&
        wifiCmd.targetThrottle > (ALT_HOLD_THROTTLE + ALT_HOLD_DEADBAND))
      {
        altHoldActive = false;
        altPID.integral = 0;
        altPID.output = 0;
      }

      if (altHoldActive)
      {
        AltPIDUpdate(
            altPID,
            altHoldTarget,
            altitude.altitude
        );

        wifiCmd.targetThrottle = constrain(
            altHoldBaseThrottle + altPID.output,
            PWM_ARM_US,
            PWM_FULL_US
        );
      }
    }
    else
    {
      altHoldActive = false;
      altPID.integral = 0;
      altPID.output = 0;
    }

    portEXIT_CRITICAL(&cmdMux);
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(20));
  }
}


void CommTask(void *arg)
{
  ControlPacket pkt;

  for (;;)
  {
    int len = udp.parsePacket();
    if (len == sizeof(ControlPacket))
    {
      udp.read((uint8_t *)&pkt, sizeof(pkt));

      portENTER_CRITICAL(&cmdMux);

      wifiCmd.mode = (FlightMode)pkt.mode;
      wifiCmd.targetThrottle = pkt.throttle;
      wifiCmd.targetRollAngle  = pkt.roll  * 0.01f;
      wifiCmd.targetPitchAngle = pkt.pitch * 0.01f;
      wifiCmd.targetYawAngle   = pkt.yaw   * 0.01f;

      wifiCmd.timestamp = millis();

      portEXIT_CRITICAL(&cmdMux);
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

#define FAILSAFE_TIMEOUT_MS 500
#define ARM_THROTTLE_MAX    1050
#define MAX_ANGLE_DEG       25.0f
#define SAFE_HEIGHT 1; 

volatile bool systemArmed = false;

void StateTask(void *arg)
{
  TickType_t lastWake = xTaskGetTickCount();

  while (1)
  {
    portENTER_CRITICAL(&cmdMux);
    uint32_t now = millis();

    // -------- FAILSAFE --------
    if ((now - wifiCmd.timestamp) > FAILSAFE_TIMEOUT_MS)
    {
        wifiCmd.mode = FLIGHT_OFF;
        wifiCmd.targetThrottle = PWM_ARM_US;
        systemArmed = false;
        wifiCmd.ledstate = BLINK;
    }

    switch (wifiCmd.mode)
    {
      case FLIGHT_OFF:
          systemArmed = false;
          wifiCmd.targetThrottle = PWM_ARM_US;
          wifiCmd.ledstate = OFF;
          break;

      case FLIGHT_RTH:
          if (!systemArmed)
              systemArmed = true;
          wifiCmd.ledstate = BLINK;
          break;

      default:
          systemArmed = false;
          wifiCmd.mode = FLIGHT_OFF;
          break;
    }

    portEXIT_CRITICAL(&cmdMux);
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(20));
  }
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

void UpdateMotors(float throttle, float roll, float pitch, float yaw)
{
  int mFL = throttle + pitch + roll - yaw;
  int mFR = throttle + pitch - roll + yaw;
  int mBL = throttle - pitch + roll + yaw;
  int mBR = throttle - pitch - roll - yaw;

  mFL = constrain(mFL, PWM_ARM_US, PWM_FULL_US);
  mFR = constrain(mFR, PWM_ARM_US, PWM_FULL_US);
  mBL = constrain(mBL, PWM_ARM_US, PWM_FULL_US);
  mBR = constrain(mBR, PWM_ARM_US, PWM_FULL_US);

  ledcWrite(MOTOR_FL, pulseToDuty(mFL));
  ledcWrite(MOTOR_FR, pulseToDuty(mFR));
  ledcWrite(MOTOR_BL, pulseToDuty(mBL));
  ledcWrite(MOTOR_BR, pulseToDuty(mBR));
}

void ControlLoopTask(void *p){
  TickType_t lastWake = xTaskGetTickCount();

  while (1)
  {
    if (!systemArmed)
    {
      stopAllMotors();
      vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(2));
      continue;
    }

    portENTER_CRITICAL(&cmdMux);
    target.throttle = wifiCmd.targetThrottle;
    target.roll     = wifiCmd.targetRollAngle;
    target.pitch    = wifiCmd.targetPitchAngle;
    target.yaw      = wifiCmd.targetYawAngle;
    portEXIT_CRITICAL(&cmdMux);

    AnglePIDUpdate(angleRollPID, target.roll, attitude.Roll);
    RatePIDUpdate(rateRollPID, angleRollPID.output, attitude.rollRate);

    AnglePIDUpdate(anglePitchPID, target.pitch, attitude.Pitch);
    RatePIDUpdate(ratePitchPID, anglePitchPID.output, attitude.pitchRate);

    RatePIDUpdate(rateYawPID, target.yaw, attitude.yawRate);

    UpdateMotors(
      target.throttle,
      rateRollPID.output,
      ratePitchPID.output,
      rateYawPID.output
    );

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(2));
  }
}

void Core0BootTask(void *p)
{
  xTaskCreatePinnedToCore(StateTask, "STATE", 4096, NULL, 12, NULL, 0);
  xTaskCreatePinnedToCore(CommTask,  "COMM",  4096, NULL, 13, NULL, 0);
  xTaskCreatePinnedToCore(GPSTask,   "GPS",   4096, NULL, 10, NULL, 0);
  xTaskCreatePinnedToCore(LEDTask,   "LED",   2048, NULL,  5, NULL, 0);
  xTaskCreatePinnedToCore(core0_task, "core0_task",   4096, NULL,  4, NULL, 0);

  vTaskDelete(NULL);
}

void Core1BootTask(void *p)
{
  initState(state);
  initIMU();
  initBaro();
  initMotors();

  initPIDController(angleRollPID, 4.0f, 0.0f, 0.0f, 10, 200);
  initPIDController(rateRollPID,  0.15f, 0.002f, 0.003f, 50, 300);

  initPIDController(anglePitchPID, 4.0f, 0.0f, 0.0f, 10, 200);
  initPIDController(ratePitchPID,  0.15f, 0.002f, 0.003f, 50, 300);

  initPIDController(rateYawPID,    0.2f, 0.001f, 0.0f, 50, 300);

  xTaskCreatePinnedToCore(IMUTask, "IMU", 4096, NULL, 20, NULL, 1);
  xTaskCreatePinnedToCore(ControlLoopTask, "CTRL", 4096, NULL, 19, NULL, 1);

  vTaskDelete(NULL);
}

void core0_task(void *p){
  initCommandState(wifiCmd);
  while (1){
    vTaskDelay(pdMS_TO_TICKS(5));
    esp_now_register_recv_cb(onReceive);
  }
}

void onReceive(const esp_now_recv_info_t *info,
               const uint8_t *incomingData,
               int len) {

  if (len != sizeof(ControlValue)) {
    Serial.println("Invalid packet size");
    return;
  }

  memcpy((void*)&wifiCmd, incomingData, sizeof(ControlValue));
}

void setup() {
  setCpuFrequencyMhz(240);
  Serial.begin(baud);
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (1);
  }
  Wire.begin(21,22);
  initMotors();
  delay(1000);

  if (!bmp.begin(0x76)) {
    Serial.println("BMP280 init failed!");
    while (1);
  }
  ledTimer = xTimerCreate("CalibTimer", pdMS_TO_TICKS(300), pdTRUE, NULL, frontLightBlink);
  xTaskCreatePinnedToCore(Core1BootTask,"core1_boot",4096,NULL,21,NULL,1);
  xTaskCreatePinnedToCore(Core0BootTask,"core0_boot",4096,NULL,16,NULL,0);
}

void loop() {}