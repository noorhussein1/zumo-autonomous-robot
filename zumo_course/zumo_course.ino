#include <Wire.h>
#include <Zumo32U4.h>

/*
  Combined Zumo32U4 sketch: runs the full course automatically,
  WHILE simultaneously calculating and logging X, Y, Velocity, and Error!
*/

// -------------------- Zumo objects --------------------

Zumo32U4LineSensors lineSensors;
Zumo32U4ProximitySensors proxSensors; 
Zumo32U4Motors motors;
Zumo32U4ButtonC buttonC;
Zumo32U4OLED display;
Zumo32U4Buzzer buzzer;                 
Zumo32U4Encoders encoders;            // ADDED: Encoders for Odometry

// -------------------- Odometry & Logging Settings --------------------

#define SAMPLERATE 50                 // Log data every 50ms
unsigned long lastMillis = 0;
unsigned long lastMicros = 0;
float dt_time = SAMPLERATE / 1000.0;

#define GEAR_RATIO 51.45      
#define WHEELS_DISTANCE 98    
#define WHEEL_DIAMETER 37.5   
#define ENCODER_PPR 12        
float encoder2dist = WHEEL_DIAMETER * 3.14 / (ENCODER_PPR * GEAR_RATIO);  

float theta = 0; 
float posx = 0;
float posy = 0;
float absoluteVelocity = 0;   
int16_t pid_error = 0;                // Tracks line-following error for the graph

// -------------------- Line following shared settings --------------------

#define NUM_SENSORS 5
unsigned int lineSensorValues[NUM_SENSORS];

int16_t lastError = 0;

const int16_t NORMAL_DRIVE_SPEED = 260;
int16_t targetDriveSpeed = NORMAL_DRIVE_SPEED;
float currentDriveSpeed = NORMAL_DRIVE_SPEED;

const float DRIVE_SPEED_SMOOTHING = 0.08;

int16_t currentLeftMotorSpeed = 0;
int16_t currentRightMotorSpeed = 0;

const int16_t MOTOR_RAMP_STEP = 20;

// -------------------- Part 1 tuning --------------------
const unsigned long PART1_FOLLOW_TIME_MS = 2650;

// -------------------- Part 2 tuning --------------------
const int16_t TURN_SPEED = 180;
const unsigned long TURN_90_TIME_MS = 800;  

const int16_t P2_DRIVE_SPEED = 200;
const unsigned long P2_LEG1_MS = 1000;       
const unsigned long P2_LEG2_MS = 2000;       
const int16_t P2_LEG3_LEFT_SPEED = 140;
const int16_t P2_LEG3_RIGHT_SPEED = 250;

const unsigned long PAUSE_TIME_MS = 300;

// -------------------- Part 3 tuning --------------------
const uint16_t BLACK_THRESHOLD = 700;
const uint8_t STOP_BLACK_SENSOR_COUNT = 4;   
const uint8_t REQUIRED_STOP_COUNT = 3;       

const int16_t PART3_DRIVE_SPEED = 150;       
const int16_t PART3_MIN_WHEEL = 40;          
const int16_t PART3_MAX_WHEEL = 220;         

// -------------------- Part 4 tuning --------------------
const unsigned long TURN_10_TIME_MS = 250;
const unsigned long TURN_60_TIME_MS = 800;
const unsigned long TURN_50_TIME_MS = 770; 

const int16_t REPOS_FORWARD_SPEED = 150;
const unsigned long REPOS_FORWARD_TIME_MS = 3700;

// -------------------- Part 5 tuning --------------------
const int16_t SLOW_ADVANCE_SPEED = 120;        
const uint8_t CROSS_BLACK_SENSOR_COUNT = 3;    
const unsigned long LINE_STOP_PAUSE_MS = 200;  
const uint8_t NUM_COUNT_LINES = 5;

const unsigned int BUZZ_FREQ_HZ = 1000;
const unsigned int BUZZ_MS = 200;
const unsigned char BUZZ_VOLUME = 12; 

// -------------------- Part 6 tuning --------------------
const int16_t FINAL_ADVANCE_SPEED = 150;    
const int16_t SCAN_SPEED = 150;             
const uint16_t SCAN_TICKS = 150;            
const int16_t HOMING_TURN_SPEED = 120;      
const int16_t APPROACH_TARGET_SPEED = 150;  
const int16_t RAM_SPEED = 220;              
const unsigned long RAM_EXTRA_MS = 350;     
const uint8_t TARGET_DETECT_THRESHOLD = 2;  
const uint8_t TARGET_CONTACT_THRESHOLD = 5; 
const uint8_t HOMING_CENTER_TOLERANCE = 1;  

// ============================================================================
// ODOMETRY & MULTITASKING CORE
// ============================================================================

void resetOdometry() 
{
  posx = 0;
  posy = 0;
  theta = 0;
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  lastMillis = millis();
  lastMicros = micros();
}

// This runs the math and prints data, BUT ONLY if 50ms have passed.
void updateOdometryAndLog() 
{
  if (millis() - lastMillis >= SAMPLERATE) 
  {
    lastMillis = millis();
    unsigned long currentMicros = micros();
    unsigned long dtMicros = currentMicros - lastMicros;
    lastMicros = currentMicros;
    dt_time = float(dtMicros) / 1000000.0;

    int16_t countsLeft = encoders.getCountsAndResetLeft();
    int16_t countsRight = encoders.getCountsAndResetRight();
    
    float dx_1 = countsRight * encoder2dist;
    float dx_2 = countsLeft * encoder2dist;
    
    float center_dist = (dx_1 + dx_2) / 2.0;
    absoluteVelocity = center_dist / dt_time; 
    
    float d_theta = float(dx_1 - dx_2) / WHEELS_DISTANCE;
    
    posx += cos(theta + d_theta / 2.0) * center_dist;
    posy += sin(theta + d_theta / 2.0) * center_dist;
    theta += d_theta;

    // Output for Excel
    Serial.print(posx); Serial.print(",");
    Serial.print(posy); Serial.print(",");
    Serial.print(absoluteVelocity); Serial.print(",");
    Serial.print(pid_error); Serial.print(",");
    Serial.println(theta * 57.295);
  }
}

// THE MAGIC FUNCTION: Replaces delay() so the car can log data while waiting.
void odometryDelay(unsigned long waitTime) 
{
  unsigned long start = millis();
  while (millis() - start < waitTime) 
  {
    updateOdometryAndLog();
  }
}

// ============================================================================
// MOTOR HELPERS & DRIVING
// ============================================================================

int16_t rampToward(int16_t currentValue, int16_t targetValue, int16_t maxStep)
{
  if (currentValue < targetValue) {
    currentValue += maxStep;
    if (currentValue > targetValue) currentValue = targetValue;
  }
  else if (currentValue > targetValue) {
    currentValue -= maxStep;
    if (currentValue < targetValue) currentValue = targetValue;
  }
  return currentValue;
}

void setMotorsSmooth(int16_t targetLeftSpeed, int16_t targetRightSpeed)
{
  currentLeftMotorSpeed = rampToward(currentLeftMotorSpeed, targetLeftSpeed, MOTOR_RAMP_STEP);
  currentRightMotorSpeed = rampToward(currentRightMotorSpeed, targetRightSpeed, MOTOR_RAMP_STEP);
  motors.setSpeeds(currentLeftMotorSpeed, currentRightMotorSpeed);
}

void stopMotorsHard()
{
  motors.setSpeeds(0, 0);
  currentLeftMotorSpeed = 0;
  currentRightMotorSpeed = 0;
}

void resetLineFollower()
{
  lastError = 0;
  pid_error = 0;
  targetDriveSpeed = NORMAL_DRIVE_SPEED;
  currentDriveSpeed = NORMAL_DRIVE_SPEED;
  currentLeftMotorSpeed = 0;
  currentRightMotorSpeed = 0;
}

void turnCCWTimed(unsigned long ms)
{
  motors.setSpeeds(-TURN_SPEED, TURN_SPEED);
  odometryDelay(ms);                   // CHANGED TO CUSTOM DELAY
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);        // CHANGED TO CUSTOM DELAY
}

void turnCWTimed(unsigned long ms)
{
  motors.setSpeeds(TURN_SPEED, -TURN_SPEED);
  odometryDelay(ms);                   // CHANGED TO CUSTOM DELAY
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);        // CHANGED TO CUSTOM DELAY
}

void driveForwardTimed(int16_t speed, unsigned long ms)
{
  motors.setSpeeds(speed, speed);
  odometryDelay(ms);                   // CHANGED TO CUSTOM DELAY
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);        // CHANGED TO CUSTOM DELAY
}

void buzzOnce()
{
  buzzer.playFrequency(BUZZ_FREQ_HZ, BUZZ_MS, BUZZ_VOLUME);
}

// -------------------- Calibration --------------------

void calibrateSensors()
{
  display.clear();
  display.print(F("Calib"));
  delay(1000); // Standard delay is fine here, we aren't moving on the course yet

  for (uint16_t i = 0; i < 120; i++)
  {
    if (i > 30 && i <= 90) motors.setSpeeds(-200, 200);
    else motors.setSpeeds(200, -200);

    lineSensors.calibrate();
  }
  stopMotorsHard();
  display.clear();
  display.print(F("Done"));
  delay(500);
}

// -------------------- Shared smooth line follower --------------------

void followLineStep()
{
  int16_t position = lineSensors.readLine(lineSensorValues);
  int16_t error = position - 2000;
  
  pid_error = error; // CAPTURE THE ERROR FOR THE GRAPH!

  int16_t speedDifference = error / 4 + 2 * (error - lastError);
  lastError = error;

  currentDriveSpeed = currentDriveSpeed + DRIVE_SPEED_SMOOTHING * ((float)targetDriveSpeed - currentDriveSpeed);
  int16_t driveSpeedInt = (int16_t)currentDriveSpeed;

  int16_t targetLeftSpeed = driveSpeedInt + speedDifference;
  int16_t targetRightSpeed = driveSpeedInt - speedDifference;

  targetLeftSpeed = constrain(targetLeftSpeed, -400, 400);
  targetRightSpeed = constrain(targetRightSpeed, -400, 400);

  setMotorsSmooth(targetLeftSpeed, targetRightSpeed);
}

bool onBlackLine(uint8_t requiredBlack)
{
  lineSensors.readCalibrated(lineSensorValues);
  uint8_t blackCount = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
  {
    if (lineSensorValues[i] >= BLACK_THRESHOLD) blackCount++;
  }
  return blackCount >= requiredBlack;
}

void advanceUntilOnLine(int16_t speed)
{
  motors.setSpeeds(speed, speed);
  while (!onBlackLine(CROSS_BLACK_SENSOR_COUNT))
  {
    odometryDelay(5); // CHANGED TO CUSTOM DELAY
  }
  stopMotorsHard();
}

void advanceUntilOffLine(int16_t speed)
{
  motors.setSpeeds(speed, speed);
  while (onBlackLine(CROSS_BLACK_SENSOR_COUNT))
  {
    odometryDelay(5); // CHANGED TO CUSTOM DELAY
  }
  stopMotorsHard();
}

// -------------------- Part 1 --------------------
void runPart1LineFollower()
{
  display.clear();
  display.print(F("Part 1"));
  display.gotoXY(0, 1);
  display.print(F("Drive"));

  resetLineFollower();
  unsigned long startTime = millis();

  while (millis() - startTime < PART1_FOLLOW_TIME_MS)
  {
    followLineStep();
    odometryDelay(10); // CHANGED TO CUSTOM DELAY
  }
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);
}

// -------------------- Part 2 --------------------
void runPart2AroundObstacle()
{
  display.clear();
  display.print(F("Part 2"));
  odometryDelay(500);

  turnCCWTimed(TURN_90_TIME_MS);                 
  driveForwardTimed(P2_DRIVE_SPEED, P2_LEG1_MS); 
  turnCWTimed(TURN_90_TIME_MS);                  
  driveForwardTimed(P2_DRIVE_SPEED, P2_LEG2_MS); 
  turnCWTimed(TURN_90_TIME_MS);                  

  motors.setSpeeds(P2_LEG3_LEFT_SPEED, P2_LEG3_RIGHT_SPEED);
  while (!onBlackLine(1)) 
  {
    odometryDelay(5);
  }
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);
}

// -------------------- Part 3 --------------------
bool stopLineDetected()
{
  uint8_t blackCount = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
  {
    if (lineSensorValues[i] >= BLACK_THRESHOLD) blackCount++;
  }
  return blackCount >= STOP_BLACK_SENSOR_COUNT;
}

void runPart3DriveToWideBlackLine()
{
  display.clear();
  display.print(F("Part 3"));
  display.gotoXY(0, 1);
  display.print(F("To line"));

  int16_t position = lineSensors.readLine(lineSensorValues);
  lastError = position - 2000;
  uint8_t stopCount = 0;

  while (true)
  {
    position = lineSensors.readLine(lineSensorValues);
    int16_t error = position - 2000;
    pid_error = error; // LOG ERROR

    int16_t speedDifference = error / 8 + (error - lastError) / 2;
    lastError = error;

    int16_t left  = PART3_DRIVE_SPEED + speedDifference;
    int16_t right = PART3_DRIVE_SPEED - speedDifference;

    left  = constrain(left,  PART3_MIN_WHEEL, PART3_MAX_WHEEL);
    right = constrain(right, PART3_MIN_WHEEL, PART3_MAX_WHEEL);
    motors.setSpeeds(left, right);

    if (stopLineDetected()) stopCount++;
    else stopCount = 0;

    if (stopCount >= REQUIRED_STOP_COUNT) break;

    odometryDelay(10);
  }
  stopMotorsHard();
  display.clear();
  display.print(F("Black ln"));
  odometryDelay(400);
}

// -------------------- Part 4 --------------------
void runPart4Reposition()
{
  display.clear();
  display.print(F("Part 4"));
  display.gotoXY(0, 1);
  display.print(F("Reposn"));
  odometryDelay(400);

  turnCCWTimed(TURN_10_TIME_MS);                               
  driveForwardTimed(REPOS_FORWARD_SPEED, REPOS_FORWARD_TIME_MS - 400); 
  turnCCWTimed(TURN_60_TIME_MS);                               
  turnCWTimed(TURN_10_TIME_MS); 
}

// -------------------- Part 5 --------------------
void runPart5FiveLineStops()
{
  display.clear();
  display.print(F("Part 5"));
  odometryDelay(400);

  advanceUntilOffLine(SLOW_ADVANCE_SPEED);

  for (uint8_t n = 1; n <= NUM_COUNT_LINES; n++)
  {
    advanceUntilOnLine(SLOW_ADVANCE_SPEED);
    display.clear();
    display.print(F("Line "));
    display.print(n);

    buzzOnce();
    odometryDelay(LINE_STOP_PAUSE_MS);

    advanceUntilOffLine(SLOW_ADVANCE_SPEED);
  }
}

// -------------------- Part 6 --------------------
void scanAndRamTarget()
{
  display.clear();
  display.print(F("Scanning"));

  for (uint16_t i = 0; i < SCAN_TICKS; i++)
  {
    if (i < SCAN_TICKS / 4) motors.setSpeeds(SCAN_SPEED, -SCAN_SPEED);   
    else if (i < (3 * SCAN_TICKS) / 4) motors.setSpeeds(-SCAN_SPEED, SCAN_SPEED);   
    else motors.setSpeeds(SCAN_SPEED, -SCAN_SPEED);   

    proxSensors.read(); 
    odometryDelay(10);
  }
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);

  display.clear();
  display.print(F("Target"));

  while (true)
  {
    proxSensors.read();
    uint8_t l = proxSensors.countsFrontWithLeftLeds();
    uint8_t r = proxSensors.countsFrontWithRightLeds();
    uint8_t strongest = max(l, r);

    if (strongest >= TARGET_CONTACT_THRESHOLD)
    {
      motors.setSpeeds(RAM_SPEED, RAM_SPEED);
      odometryDelay(RAM_EXTRA_MS);
      stopMotorsHard();
      break;
    }
    else if (strongest < TARGET_DETECT_THRESHOLD) motors.setSpeeds(-HOMING_TURN_SPEED, HOMING_TURN_SPEED);
    else if (l > r + HOMING_CENTER_TOLERANCE) motors.setSpeeds(-HOMING_TURN_SPEED, HOMING_TURN_SPEED);
    else if (r > l + HOMING_CENTER_TOLERANCE) motors.setSpeeds(HOMING_TURN_SPEED, -HOMING_TURN_SPEED);
    else motors.setSpeeds(APPROACH_TARGET_SPEED, APPROACH_TARGET_SPEED);

    odometryDelay(20);
  }

  display.clear();
  display.print(F("Hit!"));
  odometryDelay(500);
}

void runPart6FinalLineScanRam()
{
  display.clear();
  display.print(F("Part 6"));
  display.gotoXY(0, 1);
  display.print(F("Final"));
  odometryDelay(400);

  advanceUntilOffLine(FINAL_ADVANCE_SPEED); 
  advanceUntilOnLine(FINAL_ADVANCE_SPEED);  
  stopMotorsHard();
  odometryDelay(PAUSE_TIME_MS);

  scanAndRamTarget();
}

// -------------------- Full sequence --------------------

void runAllParts()
{
  display.clear();
  display.print(F("Start all"));
  delay(500); // Standard delay is fine here before we start tracking

  // We are about to start! Reset Odometry and Print the Excel Header Row
  resetOdometry();
  Serial.println("X,Y,Velocity,Error,Theta");

  runPart1LineFollower();
  runPart2AroundObstacle();
  runPart3DriveToWideBlackLine();
  runPart4Reposition();
  runPart5FiveLineStops();
  runPart6FinalLineScanRam();

  stopMotorsHard();

  display.clear();
  display.print(F("All done"));
  display.gotoXY(0, 1);
  display.print(F("Press C"));
}

// -------------------- Setup / loop --------------------

void setup()
{
  Serial.begin(9600);

  lineSensors.initFiveSensors();
  proxSensors.initFrontSensor(); 

  display.clear();
  display.print(F("Press C"));
  display.gotoXY(0, 1);
  display.print(F("to calib"));

  buttonC.waitForButton();
  calibrateSensors();

  display.clear();
  display.print(F("Press C"));
  display.gotoXY(0, 1);
  display.print(F("to start"));
}

void loop()
{
  buttonC.waitForButton();
  runAllParts();
}