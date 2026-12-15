#include <Arduino.h>
#include <math.h>

const float R = 35.0;
const float r = 20.0;
const float h = 26.5;
const float Ln = sqrt((R - r) * (R - r) + h * h);

const int joystickX = A6;
const int joystickY = A7;
const int joystickButton = 2;
const int centerValue = 512;
const int maxValue = 1023;
const int DEAD_ZONE = 100;
const int SAMPLES = 10;
const int SAMPLE_DELAY = 1;

unsigned long lastJoystickUpdate = 0;
const unsigned long JOYSTICK_UPDATE_INTERVAL = 50; 

struct Cylinder {
  int potPin;    
  int relayA;    
  int relayB;    
  float targetPos; 
  float initialPos;  
  int analogMin;   
  int analogMax;
  unsigned long lastAnalogRead;
  int analogReadCount;         
  long analogSum;              
};

Cylinder cylinders[3] = {
  {A0, 6, 4, 0.00, 0.00, 0, 0, 0, 0, 0},
  {A1, 8, 3, 0.00, 0.00, 0, 0, 0, 0, 0},
  {A2, 7, 5, 0.00, 0.00, 0, 0, 0, 0, 0}
};

// System parameters
bool systemEnabled = false;
bool isCalibrating = false;
const float TOLERANCE = 1.00;   // sai so cho phep cua xi lanh (mm)
unsigned long calibrationStartTime;
bool phase1Complete = false;
bool phase2Complete = false;

// Angle limits (do)
// Voi R=35, r=20, h=26.5 (cm) va hanh trinh xi lanh 100 mm, muc tieu xi lanh
// chi nam trong 0..100 mm khi |goc| <= ~11 do. Gioi han 10 do giu muc tieu
// trong khoang 13..94 mm. Gioi han cu 60 do cho muc tieu toi ~300 mm.
const float YAW_LIMIT = 10.0;
const float PITCH_LIMIT = 10.0;

// Button debounce variables
bool lastButtonState = HIGH;
bool stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;

// New function for filtered analog reading
int readAnalogFiltered(int pin) {
    long sum = 0;
    for(int i = 0; i < SAMPLES; i++) {
        sum += analogRead(pin);
        delay(SAMPLE_DELAY);
    }
    return sum / SAMPLES;
}

// New function for applying dead zone
int applyDeadZone(int value, int center, int threshold) {
    if(abs(value - center) < threshold) {
        return center;
    }
    return value;
}

// Quy doi gia tri analog cua bien tro sang hanh trinh xi lanh (0..100 mm)
float mapAnalogToLength(int analogValue, int analogMin, int analogMax) {
  analogValue = constrain(analogValue, analogMin, analogMax);
  return (float)(analogValue - analogMin) * 100.0 / (float)(analogMax - analogMin);
}
void calculateRotationMatrix(float alpha, float beta, float T[3][3]) {
    T[0][0] = cos(beta);
    T[0][1] = sin(alpha) * sin(beta);
    T[0][2] = cos(alpha) * sin(beta);
    T[1][0] = 0;
    T[1][1] = cos(alpha);
    T[1][2] = -sin(alpha);
    T[2][0] = -sin(beta);
    T[2][1] = sin(alpha) * cos(beta);
    T[2][2] = cos(alpha) * cos(beta);
}

float calculateCylinderLength(int i, float alpha, float beta) {
    float Pb[3][3] = {
        {0, 1.7320508f * R / 2, -1.7320508f * R / 2},
        {R, -R / 2, -R / 2},
        {0, 0, 0}
    };
    float Pt[3][3] = {
        {0, 1.7320508f * r / 2, -1.7320508f * r / 2},
        {r, -r / 2, -r / 2},
        {0, 0, 0}
    };

    float T[3][3];
    calculateRotationMatrix(alpha, beta, T);

    float Bt[3];
    for (int j = 0; j < 3; j++) {
        Bt[j] = T[j][0] * Pt[0][i] + T[j][1] * Pt[1][i] + T[j][2] * Pt[2][i];
    }

    float Po[3] = {0, 0, h};
    float deltaX = (Bt[0] + Po[0]) - Pb[0][i];
    float deltaY = (Bt[1] + Po[1]) - Pb[1][i];
    float deltaZ = (Bt[2] + Po[2]) - Pb[2][i];

    float L = sqrt(deltaX * deltaX + deltaY * deltaY + deltaZ * deltaZ);

    // (L - Ln) tinh bang cm -> nhan 10 de doi ra mm; +50 de lay giua hanh
    // trinh (xi lanh 100 mm) lam vi tri 0 do. Ket qua duoc kep trong 0..100 mm.
    float target = round((L - Ln) * 10.0 + 50.0);
    return constrain(target, 0.0, 100.0);
}


void calculateAllCylinders(float alpha, float beta, Cylinder cylinders[], int numCylinders) {
  for (int i = 0; i < numCylinders; i++) {
    cylinders[i].targetPos = calculateCylinderLength(i, alpha, beta);
  }
}
void resetCalibrationData() {
  phase1Complete = false;
  phase2Complete = false;
  for (int i = 0; i < 3; i++) {
    cylinders[i].analogMin = 0;
    cylinders[i].analogMax = 0;
    cylinders[i].analogSum = 0;
    cylinders[i].analogReadCount = 0;
    cylinders[i].lastAnalogRead = 0;
  }
}

// Nut nhan joystick (INPUT_PULLUP: nhan = LOW). Chong rung, bat dau hieu chuan
// khi phat hien canh xuong (HIGH -> LOW) da on dinh.
void handleButton() {
  bool reading = digitalRead(joystickButton);

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }
  lastButtonState = reading;

  if ((millis() - lastDebounceTime) > debounceDelay && reading != stableButtonState) {
    stableButtonState = reading;

    if (stableButtonState == LOW && !isCalibrating && !systemEnabled) {
      Serial.println("Starting calibration...");
      resetCalibrationData();
      isCalibrating = true;
      calibrationStartTime = millis();
    }
  }
}
void calibrateCylinders() {
  unsigned long elapsedTime = millis() - calibrationStartTime;
  
  static unsigned long lastProgressPrint = 0;
  if (millis() - lastProgressPrint >= 1000) {
    Serial.print("Calibration Progress: ");
    Serial.print(elapsedTime);
    Serial.println("ms");
    lastProgressPrint = millis();
  }

  if (!phase1Complete) {
    // Phase 1: Extend cylinders to read MAX value
    bool allCylindersComplete = true;
    
    for (int i = 0; i < 3; i++) {
      digitalWrite(cylinders[i].relayA, LOW);
      digitalWrite(cylinders[i].relayB, HIGH);
      
      // Start reading after 3.5s
      if (elapsedTime >= 3500) {
        if (millis() - cylinders[i].lastAnalogRead >= 20) {
          cylinders[i].analogSum += analogRead(cylinders[i].potPin);
          cylinders[i].analogReadCount++;
          cylinders[i].lastAnalogRead = millis();
          
          // After 10 readings, calculate average for analogMax
          if (cylinders[i].analogReadCount >= 10) {
            cylinders[i].analogMax = cylinders[i].analogSum / cylinders[i].analogReadCount;
            Serial.print("Cylinder ");
            Serial.print(i);
            Serial.print(" Max: ");
            Serial.println(cylinders[i].analogMax);
          } else {
            allCylindersComplete = false;
          }
        }
      } else {
        allCylindersComplete = false;
      }

      // Chua du 10 mau thi chua xong, ke ca khi chua toi luot doc
      if (cylinders[i].analogReadCount < 10) {
        allCylindersComplete = false;
      }
    }

    if (allCylindersComplete) {
      phase1Complete = true;
      Serial.println("Phase 1 done. Phase 2: Retracting cylinders");
      // Reset counters for phase 2
      for (int i = 0; i < 3; i++) {
        cylinders[i].analogSum = 0;
        cylinders[i].analogReadCount = 0;
      }
    }
    return;
  }

  if (!phase2Complete) {
    // Phase 2: Retract cylinders to read MIN value
    bool allCylindersComplete = true;
    
    for (int i = 0; i < 3; i++) {
      digitalWrite(cylinders[i].relayA, HIGH);
      digitalWrite(cylinders[i].relayB, LOW);
      
      // Start reading after 1.5s in phase 2
      if (elapsedTime >= (4000 + 1500)) {
        if (millis() - cylinders[i].lastAnalogRead >= 20) {
          cylinders[i].analogSum += analogRead(cylinders[i].potPin);
          cylinders[i].analogReadCount++;
          cylinders[i].lastAnalogRead = millis();
          
          // After 10 readings, calculate average for analogMin
          if (cylinders[i].analogReadCount >= 10) {
            cylinders[i].analogMin = cylinders[i].analogSum / cylinders[i].analogReadCount;
            Serial.print("Cylinder ");
            Serial.print(i);
            Serial.print(" Min: ");
            Serial.println(cylinders[i].analogMin);
          } else {
            allCylindersComplete = false;
          }
        }
      } else {
        allCylindersComplete = false;
      }

      if (cylinders[i].analogReadCount < 10) {
        allCylindersComplete = false;
      }
    }

    if (allCylindersComplete) {
      phase2Complete = true;
    }
    return;
  }

  // Phase 3: Complete calibration only when both phases are done
  bool validCalibration = true;
  for (int i = 0; i < 3; i++) {
    if (cylinders[i].analogMin == 0 || cylinders[i].analogMax == 0 || 
        cylinders[i].analogMin >= cylinders[i].analogMax) {
      validCalibration = false;
      Serial.print("Invalid calibration for cylinder ");
      Serial.println(i);
    }
  }
    
  if (validCalibration) {
    Serial.println("Calibration complete!");
    for (int i = 0; i < 3; i++) {
      digitalWrite(cylinders[i].relayA, HIGH);
      digitalWrite(cylinders[i].relayB, HIGH);
        
      float currentPos = mapAnalogToLength(
        analogRead(cylinders[i].potPin),
        cylinders[i].analogMin,
        cylinders[i].analogMax
      );
      cylinders[i].initialPos = currentPos;
      cylinders[i].targetPos = currentPos;
        
      Serial.print("Cylinder ");
      Serial.print(i);
      Serial.print(" calibrated - Min: ");
      Serial.print(cylinders[i].analogMin);
      Serial.print(", Max: ");
      Serial.print(cylinders[i].analogMax);
      Serial.print(", Initial Position: ");
      Serial.println(cylinders[i].initialPos);
    }
    isCalibrating = false;
    systemEnabled = true;
  } else {
    // Reset calibration if invalid
    Serial.println("Calibration failed! Resetting...");
    for (int i = 0; i < 3; i++) {
      digitalWrite(cylinders[i].relayA, HIGH);
      digitalWrite(cylinders[i].relayB, HIGH);
    }
    isCalibrating = false;
    systemEnabled = false;
    resetCalibrationData();   // xoa so lieu hieu chuan loi
  }

  // Reset phase flags for next calibration (giu lai analogMin/analogMax)
  phase1Complete = false;
  phase2Complete = false;
}

void controlCylinders(Cylinder cylinders[], int numCylinders) {
  for (int i = 0; i < numCylinders; i++) {
    int currentAnalog = analogRead(cylinders[i].potPin);
    float currentLength = mapAnalogToLength(currentAnalog, cylinders[i].analogMin,
                                            cylinders[i].analogMax);

    if (currentLength < cylinders[i].targetPos - TOLERANCE) {
      digitalWrite(cylinders[i].relayA, LOW);
      digitalWrite(cylinders[i].relayB, HIGH);
    }
    else if (currentLength > cylinders[i].targetPos + TOLERANCE) {
      digitalWrite(cylinders[i].relayA, HIGH);
      digitalWrite(cylinders[i].relayB, LOW);
    } 
    else {
      digitalWrite(cylinders[i].relayA, HIGH);
      digitalWrite(cylinders[i].relayB, HIGH);
    }
  }
}

void handleJoystickControl() {
    // Check if it's time to update
    if (millis() - lastJoystickUpdate < JOYSTICK_UPDATE_INTERVAL) {
        return;
    }
    lastJoystickUpdate = millis();
    
    // Read and filter joystick values
    int xValue = readAnalogFiltered(joystickX);
    int yValue = readAnalogFiltered(joystickY);
    
    // Apply dead zone
    xValue = applyDeadZone(xValue, centerValue, DEAD_ZONE);
    yValue = applyDeadZone(yValue, centerValue, DEAD_ZONE);
    
    // Calculate normalized values
    float xNormalized = ((float)(xValue - centerValue) / (maxValue - centerValue));
    float yNormalized = ((float)(yValue - centerValue) / (maxValue - centerValue));
    
    // Calculate and constrain angles
    float yaw = constrain(xNormalized * YAW_LIMIT, -YAW_LIMIT, YAW_LIMIT);
    float pitch = constrain(yNormalized * PITCH_LIMIT, -PITCH_LIMIT, PITCH_LIMIT);
    
    // Debug output
    static unsigned long lastDebugPrint = 0;
    if (millis() - lastDebugPrint >= 500) {  // Print debug every 500ms
        Serial.print("Joystick - Raw X: ");
        Serial.print(xValue);
        Serial.print(", Raw Y: ");
        Serial.print(yValue);
        Serial.print(" | Filtered - Yaw: ");
        Serial.print(yaw);
        Serial.print(", Pitch: ");
        Serial.println(pitch);
        lastDebugPrint = millis();
    }
    
    calculateAllCylinders(radians(pitch), radians(yaw), cylinders, 3);
    controlCylinders(cylinders, 3);
}

void setup() {
  Serial.begin(9600);
  
  // Joystick setup
  pinMode(joystickX, INPUT);
  pinMode(joystickY, INPUT);
  pinMode(joystickButton, INPUT_PULLUP);
  
  for (int i = 0; i < 3; i++) {
    pinMode(cylinders[i].relayA, OUTPUT);
    pinMode(cylinders[i].relayB, OUTPUT);
    digitalWrite(cylinders[i].relayA, HIGH);
    digitalWrite(cylinders[i].relayB, HIGH);
  }
  
  Serial.println("=== System Started ===");
  Serial.println("Waiting for button press to start calibration...");
}

void loop() {

  handleButton();
  
  static unsigned long lastDebugPrint = 0;
  if (millis() - lastDebugPrint >= 1000) {
    Serial.print("System State - Calibrating: ");
    Serial.print(isCalibrating);
    Serial.print(", Enabled: ");
    Serial.println(systemEnabled);
    lastDebugPrint = millis();
  }

  if (isCalibrating) {
    calibrateCylinders();
  } 
  else if (systemEnabled) {
    handleJoystickControl();
  }
  
  delay(50);
}