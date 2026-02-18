/*
 * ESP32 Test Fixture Controller
 * Dual-Core Architecture:
 * - Core 0: Stepper motor control (time-critical)
 * - Core 1: Load cell reading, serial communication, servo control
 * 
 * Modes:
 * - SETUP: Configure parameters and test sequence via serial
 * - ADJUSTMENTS: Fine-tune positions and calibrate sensors
 * - LIVE_TEST: Execute test cycles with logging
 */

#include <Arduino.h>
#include <AccelStepper.h>
#include <HX711.h>
#include <ESP32Servo.h>
#include <EEPROM.h>

// ============================================================================
// CONFIGURATION CONSTANTS
// ============================================================================

#define EEPROM_SIZE 512
#define MAX_TEST_STEPS 50
#define MAX_SERVOS 4
#define SERIAL_BAUD 115200

// ============================================================================
// PIN DEFINITIONS (Modify these for your hardware)
// ============================================================================

// Stepper Motor Pins
#define STEP_PIN 14
#define DIR_PIN 13
#define ENABLE_PIN 12

// Load Cell Pins (HX711)
#define LOADCELL_DOUT_PIN 32
#define LOADCELL_SCK_PIN 33

// ============================================================================
// ENUMS AND STRUCTURES
// ============================================================================

enum OperationMode {
  MODE_SETUP,
  MODE_ADJUSTMENTS,
  MODE_LIVE_TEST
};

enum TestState {
  TEST_IDLE,
  TEST_RUNNING,
  TEST_PAUSED,
  TEST_COMPLETE
};

enum StepType {
  STEP_MOVE,
  STEP_WAIT,
  STEP_READ_LOADCELL,
  STEP_SERVO
};

struct ServoConfig {
  int pin;
  bool enabled;
  Servo servo;
};

struct LoadCellConfig {
  float calibrationFactor;
  float offset;
  float upperLimit;
  float lowerLimit;
  bool limitsEnabled;
  int numReadings;  // Number of readings to average
};

struct StepperConfig {
  long stepsPerRevolution;
  float maxSpeed;
  float acceleration;
  bool invertDirection;
};

struct TestStep {
  StepType type;
  long targetPosition;      // For STEP_MOVE
  float speed;              // For STEP_MOVE
  float acceleration;       // For STEP_MOVE
  int waitTime;             // For STEP_WAIT (milliseconds)
  int servoIndex;           // For STEP_SERVO
  int servoAngle;           // For STEP_SERVO
  int numLoadCellReadings;  // For STEP_READ_LOADCELL
  bool checkLimits;         // For STEP_READ_LOADCELL
};

// ============================================================================
// GLOBAL OBJECTS
// ============================================================================

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
HX711 loadCell;
ServoConfig servos[MAX_SERVOS];

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

// Mode and State
OperationMode currentMode = MODE_SETUP;
TestState testState = TEST_IDLE;

// Configuration
StepperConfig stepperConfig = {400, 200.0, 500.0, false};
LoadCellConfig loadCellConfig = {1.0, 0.0, 1000.0, -1000.0, false, 10};

// Test Sequence
TestStep testSequence[MAX_TEST_STEPS];
int numTestSteps = 0;
int currentStepIndex = 0;
int currentCycle = 0;
int targetCycles = 0;
unsigned long stepStartTime = 0;

// Adjustment Mode
long adjustmentPositions[10];  // Store up to 10 adjustment positions
int numAdjustmentPositions = 0;
int currentAdjustmentIndex = 0;

// Core 1 (Load Cell) Variables
float lastLoadCellReading = 0.0;
bool loadCellReadingInProgress = false;
bool loadCellLimitExceeded = false;

// Synchronization
SemaphoreHandle_t xMutex;
volatile bool stepperMoveComplete = false;

// Serial Command Buffer
String serialBuffer = "";

// ============================================================================
// CORE 0 TASK - STEPPER MOTOR CONTROL
// ============================================================================

void stepperTask(void *parameter) {
  // Enable stepper
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);  // Enable stepper (active low)
  
  for(;;) {
    // Run stepper motor - this needs to be called frequently
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      stepper.run();
      
      // Check if movement is complete
      if (stepper.distanceToGo() == 0 && !stepperMoveComplete) {
        stepperMoveComplete = true;
      }
      
      xSemaphoreGive(xMutex);
    }
    
    // Small delay to prevent watchdog issues
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// ============================================================================
// LOAD CELL FUNCTIONS
// ============================================================================

float readLoadCell() {
  if (!loadCell.is_ready()) {
    return lastLoadCellReading;
  }
  
  float sum = 0;
  int validReadings = 0;
  
  for (int i = 0; i < loadCellConfig.numReadings; i++) {
    if (loadCell.wait_ready_timeout(100)) {
      long reading = loadCell.read();
      float value = (reading - loadCellConfig.offset) / loadCellConfig.calibrationFactor;
      sum += value;
      validReadings++;
    }
  }
  
  if (validReadings > 0) {
    lastLoadCellReading = sum / validReadings;
  }
  
  return lastLoadCellReading;
}

bool checkLoadCellLimits(float reading) {
  if (!loadCellConfig.limitsEnabled) {
    return true;
  }
  
  if (reading > loadCellConfig.upperLimit || reading < loadCellConfig.lowerLimit) {
    return false;
  }
  
  return true;
}

void calibrateLoadCell() {
  Serial.println("Load Cell Calibration");
  Serial.println("Remove all weight and press Enter...");
  
  while (!Serial.available()) {
    delay(10);
  }
  while (Serial.available()) Serial.read();
  
  Serial.println("Reading zero offset...");
  delay(1000);
  
  long zeroSum = 0;
  for (int i = 0; i < 10; i++) {
    if (loadCell.wait_ready_timeout(1000)) {
      zeroSum += loadCell.read();
    }
    delay(100);
  }
  loadCellConfig.offset = zeroSum / 10.0;
  
  Serial.print("Zero offset set to: ");
  Serial.println(loadCellConfig.offset);
  Serial.println("Place known weight and enter weight in grams:");
  
  while (!Serial.available()) {
    delay(10);
  }
  float knownWeight = Serial.parseFloat();
  while (Serial.available()) Serial.read();
  
  Serial.println("Reading calibration weight...");
  delay(1000);
  
  long calSum = 0;
  for (int i = 0; i < 10; i++) {
    if (loadCell.wait_ready_timeout(1000)) {
      calSum += loadCell.read();
    }
    delay(100);
  }
  float calReading = calSum / 10.0;
  
  loadCellConfig.calibrationFactor = (calReading - loadCellConfig.offset) / knownWeight;
  
  Serial.print("Calibration factor set to: ");
  Serial.println(loadCellConfig.calibrationFactor);
  Serial.println("Calibration complete!");
  
  saveConfigToEEPROM();
}

// ============================================================================
// SERVO FUNCTIONS
// ============================================================================

void initServo(int index, int pin) {
  if (index >= 0 && index < MAX_SERVOS) {
    servos[index].pin = pin;
    servos[index].servo.attach(pin);
    servos[index].enabled = true;
    Serial.print("Servo ");
    Serial.print(index);
    Serial.print(" initialized on pin ");
    Serial.println(pin);
  }
}

void setServoPosition(int index, int angle) {
  if (index >= 0 && index < MAX_SERVOS && servos[index].enabled) {
    servos[index].servo.write(angle);
    Serial.print("Servo ");
    Serial.print(index);
    Serial.print(" set to ");
    Serial.print(angle);
    Serial.println(" degrees");
  }
}

// ============================================================================
// TEST SEQUENCE FUNCTIONS
// ============================================================================

void addMoveStep(long position, float speed, float accel) {
  if (numTestSteps < MAX_TEST_STEPS) {
    testSequence[numTestSteps].type = STEP_MOVE;
    testSequence[numTestSteps].targetPosition = position;
    testSequence[numTestSteps].speed = speed;
    testSequence[numTestSteps].acceleration = accel;
    numTestSteps++;
    Serial.print("Added MOVE step to position ");
    Serial.println(position);
  } else {
    Serial.println("ERROR: Maximum test steps reached!");
  }
}

void addWaitStep(int milliseconds) {
  if (numTestSteps < MAX_TEST_STEPS) {
    testSequence[numTestSteps].type = STEP_WAIT;
    testSequence[numTestSteps].waitTime = milliseconds;
    numTestSteps++;
    Serial.print("Added WAIT step for ");
    Serial.print(milliseconds);
    Serial.println(" ms");
  }
}

void addLoadCellStep(int numReadings, bool checkLimits) {
  if (numTestSteps < MAX_TEST_STEPS) {
    testSequence[numTestSteps].type = STEP_READ_LOADCELL;
    testSequence[numTestSteps].numLoadCellReadings = numReadings;
    testSequence[numTestSteps].checkLimits = checkLimits;
    numTestSteps++;
    Serial.print("Added LOADCELL step with ");
    Serial.print(numReadings);
    Serial.println(" readings");
  }
}

void addServoStep(int servoIndex, int angle) {
  if (numTestSteps < MAX_TEST_STEPS) {
    testSequence[numTestSteps].type = STEP_SERVO;
    testSequence[numTestSteps].servoIndex = servoIndex;
    testSequence[numTestSteps].servoAngle = angle;
    numTestSteps++;
    Serial.print("Added SERVO step - Servo ");
    Serial.print(servoIndex);
    Serial.print(" to ");
    Serial.print(angle);
    Serial.println(" degrees");
  }
}

void clearTestSequence() {
  numTestSteps = 0;
  currentStepIndex = 0;
  Serial.println("Test sequence cleared");
}

void printTestSequence() {
  Serial.println("\n=== Current Test Sequence ===");
  for (int i = 0; i < numTestSteps; i++) {
    Serial.print("Step ");
    Serial.print(i);
    Serial.print(": ");
    
    switch(testSequence[i].type) {
      case STEP_MOVE:
        Serial.print("MOVE to ");
        Serial.print(testSequence[i].targetPosition);
        Serial.print(" @ speed ");
        Serial.print(testSequence[i].speed);
        Serial.print(", accel ");
        Serial.println(testSequence[i].acceleration);
        break;
      case STEP_WAIT:
        Serial.print("WAIT ");
        Serial.print(testSequence[i].waitTime);
        Serial.println(" ms");
        break;
      case STEP_READ_LOADCELL:
        Serial.print("READ LOADCELL (");
        Serial.print(testSequence[i].numLoadCellReadings);
        Serial.print(" readings, limits ");
        Serial.print(testSequence[i].checkLimits ? "ON" : "OFF");
        Serial.println(")");
        break;
      case STEP_SERVO:
        Serial.print("SERVO ");
        Serial.print(testSequence[i].servoIndex);
        Serial.print(" to ");
        Serial.print(testSequence[i].servoAngle);
        Serial.println(" degrees");
        break;
    }
  }
  Serial.println("=============================\n");
}

// ============================================================================
// TEST EXECUTION
// ============================================================================

void executeTestStep() {
  if (currentStepIndex >= numTestSteps) {
    // Cycle complete
    currentCycle++;
    Serial.print("Cycle ");
    Serial.print(currentCycle);
    Serial.println(" complete");
    
    if (currentCycle >= targetCycles) {
      testState = TEST_COMPLETE;
      Serial.println("All cycles complete! Test paused for inspection.");
      return;
    }
    
    currentStepIndex = 0;  // Start next cycle
  }
  
  TestStep &step = testSequence[currentStepIndex];
  
  switch(step.type) {
    case STEP_MOVE:
      if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
        stepper.setMaxSpeed(step.speed);
        stepper.setAcceleration(step.acceleration);
        stepper.moveTo(step.targetPosition);
        stepperMoveComplete = false;
        xSemaphoreGive(xMutex);
      }
      Serial.print("Moving to position ");
      Serial.println(step.targetPosition);
      stepStartTime = millis();
      break;
      
    case STEP_WAIT:
      Serial.print("Waiting ");
      Serial.print(step.waitTime);
      Serial.println(" ms");
      stepStartTime = millis();
      break;
      
    case STEP_READ_LOADCELL: {
      Serial.print("Reading load cell... ");
      float reading = readLoadCell();
      Serial.print(reading);
      Serial.println(" g");
      
      if (step.checkLimits && !checkLoadCellLimits(reading)) {
        Serial.println("WARNING: Load cell limit exceeded! Pausing test.");
        testState = TEST_PAUSED;
        loadCellLimitExceeded = true;
        return;
      }
      currentStepIndex++;
      return;  // Move to next step immediately
    }
      
    case STEP_SERVO:
      setServoPosition(step.servoIndex, step.servoAngle);
      currentStepIndex++;
      return;  // Move to next step immediately
  }
}

void updateTestExecution() {
  if (testState != TEST_RUNNING) {
    return;
  }
  
  if (currentStepIndex >= numTestSteps) {
    executeTestStep();  // This will handle cycle completion
    return;
  }
  
  TestStep &step = testSequence[currentStepIndex];
  
  switch(step.type) {
    case STEP_MOVE:
      if (stepperMoveComplete) {
        currentStepIndex++;
        if (currentStepIndex < numTestSteps) {
          executeTestStep();
        }
      }
      break;
      
    case STEP_WAIT:
      if (millis() - stepStartTime >= step.waitTime) {
        currentStepIndex++;
        if (currentStepIndex < numTestSteps) {
          executeTestStep();
        }
      }
      break;
  }
}

void startTest(int cycles) {
  if (numTestSteps == 0) {
    Serial.println("ERROR: No test sequence defined!");
    return;
  }
  
  targetCycles = cycles;
  
  if (testState == TEST_PAUSED) {
    // Resume from current position
    Serial.println("Resuming test...");
  } else {
    // Start fresh
    currentCycle = 0;
    currentStepIndex = 0;
    Serial.print("Starting test for ");
    Serial.print(cycles);
    Serial.println(" cycles");
  }
  
  testState = TEST_RUNNING;
  loadCellLimitExceeded = false;
  executeTestStep();
}

void pauseTest() {
  testState = TEST_PAUSED;
  Serial.println("Test paused");
}

void stopTest() {
  testState = TEST_IDLE;
  currentStepIndex = 0;
  currentCycle = 0;
  Serial.println("Test stopped");
}

// ============================================================================
// EEPROM FUNCTIONS
// ============================================================================

void saveConfigToEEPROM() {
  int addr = 0;
  
  EEPROM.put(addr, stepperConfig);
  addr += sizeof(stepperConfig);
  
  EEPROM.put(addr, loadCellConfig);
  addr += sizeof(loadCellConfig);
  
  EEPROM.put(addr, numAdjustmentPositions);
  addr += sizeof(numAdjustmentPositions);
  
  for (int i = 0; i < numAdjustmentPositions; i++) {
    EEPROM.put(addr, adjustmentPositions[i]);
    addr += sizeof(long);
  }
  
  EEPROM.commit();
  Serial.println("Configuration saved to EEPROM");
}

void loadConfigFromEEPROM() {
  int addr = 0;
  
  EEPROM.get(addr, stepperConfig);
  addr += sizeof(stepperConfig);
  
  EEPROM.get(addr, loadCellConfig);
  addr += sizeof(loadCellConfig);
  
  EEPROM.get(addr, numAdjustmentPositions);
  addr += sizeof(numAdjustmentPositions);
  
  if (numAdjustmentPositions > 10) numAdjustmentPositions = 0;
  
  for (int i = 0; i < numAdjustmentPositions; i++) {
    EEPROM.get(addr, adjustmentPositions[i]);
    addr += sizeof(long);
  }
  
  Serial.println("Configuration loaded from EEPROM");
}

// ============================================================================
// COMMAND PARSING
// ============================================================================

void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  
  if (cmd.length() == 0) return;
  
  // Mode switching commands
  if (cmd == "MODE SETUP") {
    currentMode = MODE_SETUP;
    Serial.println("Switched to SETUP mode");
    return;
  } else if (cmd == "MODE ADJ" || cmd == "MODE ADJUSTMENTS") {
    currentMode = MODE_ADJUSTMENTS;
    Serial.println("Switched to ADJUSTMENTS mode");
    return;
  } else if (cmd == "MODE TEST" || cmd == "MODE LIVE") {
    currentMode = MODE_LIVE_TEST;
    Serial.println("Switched to LIVE TEST mode");
    return;
  }
  
  // Process based on current mode
  switch(currentMode) {
    case MODE_SETUP:
      processSetupCommand(cmd);
      break;
    case MODE_ADJUSTMENTS:
      processAdjustmentCommand(cmd);
      break;
    case MODE_LIVE_TEST:
      processLiveTestCommand(cmd);
      break;
  }
}

void processSetupCommand(String cmd) {
  // G-code style commands for test sequence
  if (cmd.startsWith("G0") || cmd.startsWith("G1")) {
    // Move command: G0 X1000 F500 A250
    // X = position, F = speed, A = acceleration
    long pos = 0;
    float speed = stepperConfig.maxSpeed;
    float accel = stepperConfig.acceleration;
    
    int xIdx = cmd.indexOf('X');
    int fIdx = cmd.indexOf('F');
    int aIdx = cmd.indexOf('A');
    
    if (xIdx != -1) {
      pos = cmd.substring(xIdx + 1).toInt();
    }
    if (fIdx != -1) {
      speed = cmd.substring(fIdx + 1).toFloat();
    }
    if (aIdx != -1) {
      accel = cmd.substring(aIdx + 1).toFloat();
    }
    
    addMoveStep(pos, speed, accel);
    
  } else if (cmd.startsWith("G4")) {
    // Wait command: G4 P1000 (wait 1000ms)
    int pIdx = cmd.indexOf('P');
    if (pIdx != -1) {
      int waitTime = cmd.substring(pIdx + 1).toInt();
      addWaitStep(waitTime);
    }
    
  } else if (cmd.startsWith("M100")) {
    // Load cell read: M100 R10 L1
    // R = number of readings, L = check limits (1=yes, 0=no)
    int numReadings = 10;
    bool checkLimits = false;
    
    int rIdx = cmd.indexOf('R');
    int lIdx = cmd.indexOf('L');
    
    if (rIdx != -1) {
      numReadings = cmd.substring(rIdx + 1).toInt();
    }
    if (lIdx != -1) {
      checkLimits = cmd.substring(lIdx + 1).toInt() == 1;
    }
    
    addLoadCellStep(numReadings, checkLimits);
    
  } else if (cmd.startsWith("M280")) {
    // Servo command: M280 S0 P90
    // S = servo index, P = position (angle)
    int servoIdx = 0;
    int angle = 90;
    
    int sIdx = cmd.indexOf('S');
    int pIdx = cmd.indexOf('P');
    
    if (sIdx != -1) {
      servoIdx = cmd.substring(sIdx + 1).toInt();
    }
    if (pIdx != -1) {
      angle = cmd.substring(pIdx + 1).toInt();
    }
    
    addServoStep(servoIdx, angle);
    
  } else if (cmd == "CLEAR") {
    clearTestSequence();
    
  } else if (cmd == "LIST" || cmd == "SHOW") {
    printTestSequence();
    
  } else if (cmd == "SAVE") {
    saveConfigToEEPROM();
    
  } else if (cmd == "LOAD") {
    loadConfigFromEEPROM();
    
  } else if (cmd.startsWith("SERVO INIT")) {
    // SERVO INIT S0 PIN14
    int sIdx = cmd.indexOf('S');
    int pinIdx = cmd.indexOf("PIN");
    
    if (sIdx != -1 && pinIdx != -1) {
      int servoIndex = cmd.substring(sIdx + 1, pinIdx).toInt();
      int pin = cmd.substring(pinIdx + 3).toInt();
      initServo(servoIndex, pin);
    }
    
  } else if (cmd.startsWith("STEPPER")) {
    // STEPPER STEPS200 SPEED1000 ACCEL500
    if (cmd.indexOf("STEPS") != -1) {
      int val = cmd.substring(cmd.indexOf("STEPS") + 5).toInt();
      stepperConfig.stepsPerRevolution = val;
      Serial.print("Steps per revolution set to ");
      Serial.println(val);
    }
    if (cmd.indexOf("SPEED") != -1) {
      int idx = cmd.indexOf("SPEED") + 5;
      float val = cmd.substring(idx).toFloat();
      stepperConfig.maxSpeed = val;
      Serial.print("Max speed set to ");
      Serial.println(val);
    }
    if (cmd.indexOf("ACCEL") != -1) {
      int idx = cmd.indexOf("ACCEL") + 5;
      float val = cmd.substring(idx).toFloat();
      stepperConfig.acceleration = val;
      Serial.print("Acceleration set to ");
      Serial.println(val);
    }
    
  } else if (cmd.startsWith("LOADCELL")) {
    // LOADCELL UPPER1000 LOWER-100 ENABLE
    if (cmd.indexOf("UPPER") != -1) {
      int idx = cmd.indexOf("UPPER") + 5;
      loadCellConfig.upperLimit = cmd.substring(idx).toFloat();
      Serial.print("Upper limit set to ");
      Serial.println(loadCellConfig.upperLimit);
    }
    if (cmd.indexOf("LOWER") != -1) {
      int idx = cmd.indexOf("LOWER") + 5;
      loadCellConfig.lowerLimit = cmd.substring(idx).toFloat();
      Serial.print("Lower limit set to ");
      Serial.println(loadCellConfig.lowerLimit);
    }
    if (cmd.indexOf("ENABLE") != -1) {
      loadCellConfig.limitsEnabled = true;
      Serial.println("Load cell limits enabled");
    }
    if (cmd.indexOf("DISABLE") != -1) {
      loadCellConfig.limitsEnabled = false;
      Serial.println("Load cell limits disabled");
    }
    
  } else if (cmd == "HELP") {
    printSetupHelp();
    
  } else {
    Serial.println("Unknown command. Type HELP for command list.");
  }
}

void processAdjustmentCommand(String cmd) {
  if (cmd == "UP") {
    // Move up by small increment
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      long currentPos = stepper.currentPosition();
      stepper.moveTo(currentPos + 10);
      xSemaphoreGive(xMutex);
    }
    Serial.println("Moving up");
    
  } else if (cmd == "DOWN") {
    // Move down by small increment
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      long currentPos = stepper.currentPosition();
      stepper.moveTo(currentPos - 10);
      xSemaphoreGive(xMutex);
    }
    Serial.println("Moving down");
    
  } else if (cmd == "BIGUP") {
    // Move up by larger increment
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      long currentPos = stepper.currentPosition();
      stepper.moveTo(currentPos + 100);
      xSemaphoreGive(xMutex);
    }
    Serial.println("Moving up (large)");
    
  } else if (cmd == "BIGDOWN") {
    // Move down by larger increment
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      long currentPos = stepper.currentPosition();
      stepper.moveTo(currentPos - 100);
      xSemaphoreGive(xMutex);
    }
    Serial.println("Moving down (large)");
    
  } else if (cmd.startsWith("SET") || cmd.startsWith("SAVE POS")) {
    // Save current position
    long currentPos;
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      currentPos = stepper.currentPosition();
      xSemaphoreGive(xMutex);
    }
    
    int posIndex = currentAdjustmentIndex;
    
    // Check if command specifies index: SET0, SET1, etc.
    if (cmd.length() > 3 && isDigit(cmd.charAt(3))) {
      posIndex = cmd.substring(3).toInt();
    }
    
    if (posIndex >= 0 && posIndex < 10) {
      adjustmentPositions[posIndex] = currentPos;
      if (posIndex >= numAdjustmentPositions) {
        numAdjustmentPositions = posIndex + 1;
      }
      Serial.print("Position ");
      Serial.print(posIndex);
      Serial.print(" set to ");
      Serial.println(currentPos);
      currentAdjustmentIndex = (posIndex + 1) % numAdjustmentPositions;
    }
    
  } else if (cmd.startsWith("GOTO")) {
    // Go to saved position: GOTO0, GOTO1, etc.
    if (cmd.length() > 4 && isDigit(cmd.charAt(4))) {
      int posIndex = cmd.substring(4).toInt();
      if (posIndex >= 0 && posIndex < numAdjustmentPositions) {
        if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
          stepper.moveTo(adjustmentPositions[posIndex]);
          xSemaphoreGive(xMutex);
        }
        Serial.print("Moving to position ");
        Serial.print(posIndex);
        Serial.print(": ");
        Serial.println(adjustmentPositions[posIndex]);
      }
    }
    
  } else if (cmd == "LIST POS" || cmd == "SHOW POS") {
    Serial.println("\n=== Saved Positions ===");
    for (int i = 0; i < numAdjustmentPositions; i++) {
      Serial.print("Position ");
      Serial.print(i);
      Serial.print(": ");
      Serial.println(adjustmentPositions[i]);
    }
    Serial.println("=====================\n");
    
  } else if (cmd == "CAL LOADCELL" || cmd == "CALIBRATE") {
    calibrateLoadCell();
    
  } else if (cmd == "READ LOADCELL" || cmd == "READ") {
    float reading = readLoadCell();
    Serial.print("Load Cell: ");
    Serial.print(reading);
    Serial.println(" g");
    
  } else if (cmd == "SAVE") {
    saveConfigToEEPROM();
    
  } else if (cmd == "HELP") {
    printAdjustmentHelp();
    
  } else {
    Serial.println("Unknown command. Type HELP for command list.");
  }
}

void processLiveTestCommand(String cmd) {
  if (cmd.startsWith("START")) {
    // START or START 100 (for 100 cycles)
    int cycles = 1;
    if (cmd.length() > 6) {
      cycles = cmd.substring(6).toInt();
    }
    if (testState == TEST_COMPLETE) {
      // Add more cycles
      targetCycles += cycles;
      Serial.print("Adding ");
      Serial.print(cycles);
      Serial.println(" more cycles");
      testState = TEST_RUNNING;
      executeTestStep();
    } else {
      startTest(cycles);
    }
    
  } else if (cmd == "PAUSE") {
    pauseTest();
    
  } else if (cmd == "RESUME") {
    if (testState == TEST_PAUSED || testState == TEST_COMPLETE) {
      testState = TEST_RUNNING;
      Serial.println("Resuming test...");
      executeTestStep();
    }
    
  } else if (cmd == "STOP") {
    stopTest();
    
  } else if (cmd == "STATUS") {
    Serial.print("State: ");
    switch(testState) {
      case TEST_IDLE: Serial.println("IDLE"); break;
      case TEST_RUNNING: Serial.println("RUNNING"); break;
      case TEST_PAUSED: Serial.println("PAUSED"); break;
      case TEST_COMPLETE: Serial.println("COMPLETE"); break;
    }
    Serial.print("Cycle: ");
    Serial.print(currentCycle);
    Serial.print(" / ");
    Serial.println(targetCycles);
    Serial.print("Step: ");
    Serial.print(currentStepIndex);
    Serial.print(" / ");
    Serial.println(numTestSteps);
    
    long currentPos;
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
      currentPos = stepper.currentPosition();
      xSemaphoreGive(xMutex);
    }
    Serial.print("Current Position: ");
    Serial.println(currentPos);
    
  } else if (cmd == "HELP") {
    printLiveTestHelp();
    
  } else {
    Serial.println("Unknown command. Type HELP for command list.");
  }
}

// ============================================================================
// HELP FUNCTIONS
// ============================================================================

void printSetupHelp() {
  Serial.println("\n=== SETUP MODE COMMANDS ===");
  Serial.println("Test Sequence:");
  Serial.println("  G0 X<pos> F<speed> A<accel> - Add move step");
  Serial.println("  G4 P<ms>                    - Add wait step");
  Serial.println("  M100 R<num> L<0/1>          - Add load cell reading");
  Serial.println("  M280 S<servo> P<angle>      - Add servo move");
  Serial.println("  CLEAR                       - Clear test sequence");
  Serial.println("  LIST/SHOW                   - Show test sequence");
  Serial.println("\nConfiguration:");
  Serial.println("  STEPPER STEPS<n> SPEED<n> ACCEL<n>");
  Serial.println("  LOADCELL UPPER<n> LOWER<n> ENABLE/DISABLE");
  Serial.println("  SERVO INIT S<index> PIN<pin>");
  Serial.println("  SAVE/LOAD                   - Save/load config");
  Serial.println("\nMode: MODE ADJ, MODE TEST");
  Serial.println("==========================\n");
}

void printAdjustmentHelp() {
  Serial.println("\n=== ADJUSTMENTS MODE COMMANDS ===");
  Serial.println("Movement:");
  Serial.println("  UP/DOWN       - Small increment");
  Serial.println("  BIGUP/BIGDOWN - Large increment");
  Serial.println("  GOTO<n>       - Go to position n");
  Serial.println("\nPositions:");
  Serial.println("  SET/SET<n>    - Save current position");
  Serial.println("  LIST POS      - Show saved positions");
  Serial.println("\nLoad Cell:");
  Serial.println("  CAL LOADCELL  - Calibrate load cell");
  Serial.println("  READ          - Read load cell");
  Serial.println("\nOther:");
  Serial.println("  SAVE          - Save to EEPROM");
  Serial.println("\nMode: MODE SETUP, MODE TEST");
  Serial.println("================================\n");
}

void printLiveTestHelp() {
  Serial.println("\n=== LIVE TEST MODE COMMANDS ===");
  Serial.println("  START <n>  - Start test (n cycles)");
  Serial.println("  PAUSE      - Pause test");
  Serial.println("  RESUME     - Resume test");
  Serial.println("  STOP       - Stop test");
  Serial.println("  STATUS     - Show test status");
  Serial.println("\nMode: MODE SETUP, MODE ADJ");
  Serial.println("==============================\n");
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  
  Serial.println("\n\n=================================");
  Serial.println("ESP32 Test Fixture Controller");
  Serial.println("=================================\n");
  
  // Initialize EEPROM
  EEPROM.begin(EEPROM_SIZE);
  
  // Create mutex for stepper access
  xMutex = xSemaphoreCreateMutex();
  
  // Initialize stepper
  stepper.setMinPulseWidth(5);   // try 5 us; if still bad try 10
  stepper.setMaxSpeed(stepperConfig.maxSpeed);
  stepper.setAcceleration(stepperConfig.acceleration);
  stepper.setCurrentPosition(0);
  
  // Initialize load cell
  loadCell.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  loadCell.set_scale();
  loadCell.tare();
  
  // Initialize servos as disabled
  for (int i = 0; i < MAX_SERVOS; i++) {
    servos[i].enabled = false;
  }
  
  // Start stepper task on Core 0
  xTaskCreatePinnedToCore(
    stepperTask,      // Task function
    "StepperTask",    // Task name
    10000,            // Stack size
    NULL,             // Parameters
    1,                // Priority
    NULL,             // Task handle
    0                 // Core 0
  );
  
  Serial.println("System initialized!");
  Serial.println("Type HELP for command list\n");
  Serial.println("Current mode: SETUP");
}

// ============================================================================
// MAIN LOOP (Core 1)
// ============================================================================

void loop() {
  // Handle serial input
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() > 0) {
        processCommand(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += c;
    }
  }
  
  // Update test execution if in live test mode
  if (currentMode == MODE_LIVE_TEST) {
    updateTestExecution();
  }
  
  // Small delay
  delay(10);
}
