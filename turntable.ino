#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TimerOne.h>

// OLED
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// PINS
#define ENCODER_CLK  2
#define ENCODER_DT   3
#define ENCODER_SW   4
#define POWER_BTN    7
#define MODE_BTN     8
#define STEP_PIN     9   
#define DIR_PIN      10
#define TCRT_PIN     A0

// MOTOR AND CALIBRATION SETTINGS
const float GEAR_RATIO    = 3.0;
const int   STEPS_PER_REV = 3200; // DM542: 1/16 microstep

long rpmToPeriod(float rpm) {
  if (rpm < 0.5) return 0;
  
  // RPM_CORRECTION has been completely removed. Pure physical steps are calculated.
  float stepsPerSec = rpm * GEAR_RATIO * (float)STEPS_PER_REV / 60.0;
  float periodUs    = 500000.0 / stepsPerSec;
  
  // Round to the nearest microsecond (maximum rounding error ±0.5 µs)
  return (long)(periodUs + 0.5); 
}

// STATE MACHINE
enum SysState {
  SYS_OFF,
  SYS_CALIB,      // calibration rotations
  SYS_CALIB_DONE, // calibration complete screen
  SYS_RPM_SELECT, // RPM selection screen, motor stopped
  SYS_ACCEL,      // accelerating to target
  SYS_RUNNING,    // running at target speed
  SYS_DECEL       // decelerating
};

enum DispMode { DISP_RPM, DISP_TCRT };

SysState sysState = SYS_OFF;
DispMode dispMode = DISP_RPM;

// MOTOR
volatile bool stepState  = false;
float currentRPM  = 0.0;
float targetRPM   = 33.0;
int   setRPM      = 33;

const float RAMP_STEP_RPM = 0.2; // RPM change each ramp
const int   RAMP_MS       = 20;  // Time between ramps
unsigned long lastRampMs  = 0;

// High-speed direct port manipulation for D9 (PB1)
void stepISR() {
  stepState = !stepState;
  if (stepState) PORTB |= (1 << PB1);   // D9 HIGH
  else           PORTB &= ~(1 << PB1);  // D9 LOW
}

void motorStart() {
  stepState = false;
  PORTB &= ~(1 << PB1); 
  Timer1.initialize(rpmToPeriod(0.5));
  Timer1.attachInterrupt(stepISR); 
}

void motorSetRPM(float rpm) {
  if (rpm < 0.5) {
    Timer1.stop();
    currentRPM = 0;
    return;
  }
  Timer1.setPeriod(rpmToPeriod(rpm)); 
  currentRPM = rpm;
}

void motorStop() {
  Timer1.stop();
  Timer1.detachInterrupt();
  PORTB &= ~(1 << PB1); 
  currentRPM = 0;
}

// CALIBRATION
int           tcrtMin        = 1023;
int           tcrtMax        = 0;
int           tcrtThresh     = 512;
unsigned long calibStartMs  = 0;
const unsigned long CAL_DURATION = 18000; 
unsigned long calibDoneMs   = 0;

// TCRT SENSOR AND TRANSITION MEMORY
int           tcrtRaw              = 0;
unsigned long lastTcrtMs           = 0;
bool          tcrtAboveThresh      = false;
bool          tcrtCrossed          = false;
unsigned long crossedMs            = 0;
unsigned long bandDetectedMs       = 0;
const unsigned long BAND_HOLD_MS   = 400; // Duration to hold the band indicator on screen (ms)
bool          bandCurrentlyVisible = false;

unsigned long tcrtLastRpmUs        = 0;   // Precise timestamp for previous rotation (microseconds)
float          measuredRPM          = 0.0; // Actual instant RPM calculated by TCRT sensor

// ENCODER
int           encLastClk   = HIGH;
unsigned long encBtnLastMs = 0;

// BUTTONS
unsigned long pwrBtnMs = 0;
unsigned long modBtnMs = 0;

// DISPLAY
unsigned long lastDispMs  = 0;
bool          dispUpdate  = true;

void setup() {
  Serial.begin(115200);

  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT,  INPUT_PULLUP);
  pinMode(ENCODER_SW,  INPUT_PULLUP);
  pinMode(POWER_BTN,   INPUT_PULLUP);
  pinMode(MODE_BTN,    INPUT_PULLUP);
  pinMode(STEP_PIN,    OUTPUT);
  pinMode(DIR_PIN,     OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN,  HIGH);

  Timer1.initialize(100);
  Timer1.stop();

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  encLastClk = digitalRead(ENCODER_CLK);
  drawOff();
}

void loop() {
  readPower();
  if (sysState == SYS_OFF) return;

  readTCRT();

  switch (sysState) {
    case SYS_CALIB:
      doCalib();
      break;

    case SYS_CALIB_DONE:
      if (millis() - calibDoneMs >= 2000) {
        motorStop();
        sysState   = SYS_RPM_SELECT;
        dispUpdate = true;
      }
      break;

    case SYS_RPM_SELECT:
      readEnc();
      readEncBtn();
      readMod();
      break;

    case SYS_ACCEL:
    case SYS_RUNNING:
    case SYS_DECEL:
      readEncBtn();
      readMod();
      break;
  }
  
  doRamp();

  // Dynamic interval allocation
  unsigned long dispInterval;
  if (dispMode == DISP_TCRT) {
    dispInterval = 100;
  } else {
    dispInterval = (sysState == SYS_RUNNING) ? 800 : 200;
  }

  if (millis() - lastDispMs >= dispInterval || dispUpdate) {
    lastDispMs = millis();
    dispUpdate = false;
    drawMain();
  }
}

// POWER BUTTON
void readPower() {
  if (digitalRead(POWER_BTN) != LOW) return;
  if (millis() - pwrBtnMs < 500)     return;
  pwrBtnMs = millis();

  if (sysState == SYS_OFF) {
    // Reset
    tcrtMin        = 1023;
    tcrtMax        = 0;
    tcrtLastRpmUs = 0;   
    measuredRPM   = 0.0; 
    calibStartMs  = millis(); 
    sysState      = SYS_CALIB;
    dispUpdate    = true;
    
    motorStart();
    motorSetRPM(10.0); 
  } else {
    motorStop();
    sysState   = SYS_OFF;
    dispMode   = DISP_RPM;
    dispUpdate = true;
    drawOff();
  }
}

// CALIBRATION LOOP
void doCalib() {
  if (tcrtRaw < tcrtMin) tcrtMin = tcrtRaw;
  if (tcrtRaw > tcrtMax) tcrtMax = tcrtRaw;

  if (millis() - calibStartMs >= CAL_DURATION) {
    if (tcrtMax - tcrtMin >= 50) {
      tcrtThresh = (tcrtMin + tcrtMax) / 2;
    } else {
      tcrtThresh = 512; 
      Serial.println(F("Warning: low contrast, threshold=512"));
    }
    
    Serial.print(F("Min:")); Serial.print(tcrtMin);
    Serial.print(F(" Max:")); Serial.print(tcrtMax);
    Serial.print(F(" Threshold:")); Serial.println(tcrtThresh);

    calibDoneMs  = millis();
    sysState     = SYS_CALIB_DONE;
    dispUpdate   = true;
  }
}

// TCRT READING - EDGE AND RPM DETECTOR
void readTCRT() {
  if (millis() - lastTcrtMs < 1) return;
  lastTcrtMs = millis();
  tcrtRaw    = analogRead(TCRT_PIN);

  bool above = (tcrtRaw > tcrtThresh);
  if (above != tcrtAboveThresh) {  // Edge transition detected
    tcrtCrossed = true;
    crossedMs   = millis();
    
    // Falling edge: Band detected (analog value drops below threshold) = one full revolution completed
    if (tcrtAboveThresh && !above) {
      unsigned long now = micros();
      if (tcrtLastRpmUs > 0) {
        unsigned long interval = now - tcrtLastRpmUs;

        // Filter: Valid interval is between 0.5 s and 10 s (6–120 RPM)
        if (interval > 500000UL && interval < 10000000UL) {
          measuredRPM = 60000000.0f / (float)interval;
          dispUpdate  = true; // Update the display immediately when a new measurement is available!
        }
      }
      tcrtLastRpmUs        = now;
      bandDetectedMs       = millis();
      bandCurrentlyVisible = true;
    }
  }
  tcrtAboveThresh = above;

  // Check whether the visibility/hold period has expired
  if (bandCurrentlyVisible && (millis() - bandDetectedMs >= BAND_HOLD_MS)) {
    bandCurrentlyVisible = false;
    dispUpdate           = true; 
  }
}

// ENCODER
void readEnc() {
  int clk = digitalRead(ENCODER_CLK);
  if (clk != encLastClk && clk == LOW) {
    if (digitalRead(ENCODER_DT) != clk) setRPM++;
    else                                 setRPM--;
    setRPM     = constrain(setRPM, 1, 100);
    dispUpdate = true;
  }
  encLastClk = clk;
}

void readEncBtn() {
  if (digitalRead(ENCODER_SW) != LOW) return;
  if (millis() - encBtnLastMs < 300)  return;
  encBtnLastMs = millis();

  if (sysState == SYS_RPM_SELECT) {
    targetRPM     = (float)setRPM;
    currentRPM    = 0.5; 
    tcrtLastRpmUs = 0;   // motor restart
    measuredRPM   = 0.0;
    motorStart();            
    motorSetRPM(currentRPM); 
    sysState   = SYS_ACCEL;
    dispUpdate = true;
  } else if (sysState == SYS_RUNNING || sysState == SYS_ACCEL) {
    sysState   = SYS_DECEL;
    dispUpdate = true;
  }
}

// MODE BUTTON
void readMod() {
  if (digitalRead(MODE_BTN) != LOW) return;
  if (millis() - modBtnMs < 300)    return;
  modBtnMs   = millis();
  dispMode   = (dispMode == DISP_RPM) ? DISP_TCRT : DISP_RPM;
  dispUpdate = true;
}

// RAMP
void doRamp() {
  if (sysState != SYS_ACCEL && sysState != SYS_DECEL) return;
  if (millis() - lastRampMs < (unsigned long)RAMP_MS) return;
  lastRampMs = millis();

  if (sysState == SYS_ACCEL) {
    currentRPM += RAMP_STEP_RPM;
    if (currentRPM >= targetRPM) {
      currentRPM = targetRPM;
      sysState   = SYS_RUNNING;
      dispUpdate = true;
    }
    motorSetRPM(currentRPM);

  } else if (sysState == SYS_DECEL) {
    currentRPM -= RAMP_STEP_RPM;
    if (currentRPM <= 0.5) {
      motorStop();
      currentRPM  = 0;
      measuredRPM = 0.0; // Clear the measured RPM when the motor stops
      sysState    = SYS_RPM_SELECT;
      dispUpdate  = true;
    } else {
      motorSetRPM(currentRPM);
    }
  }
}

// DISPLAY SCREENS
void drawOff() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(18, 14);
  display.print(F("System Off"));
  display.setCursor(6, 30);
  display.print(F("To start:"));
  display.setCursor(10, 44);
  display.print(F("Press POWER button"));
  display.display();
}

void drawMain() {
  display.clearDisplay();

  // --- SYS_CALIB
  if (sysState == SYS_CALIB) {
    display.fillRect(0, 0, 128, 13, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(26, 3);
    display.print(F("CALIBRATION"));

    display.setTextColor(SSD1306_WHITE);
    display.setCursor(4, 18);
    display.print(F("Disk rotating..."));

    unsigned long elapsed   = millis() - calibStartMs;
    unsigned long remaining = (CAL_DURATION - min(elapsed, CAL_DURATION)) / 1000;
    int rotation = (int)(elapsed / 6000) + 1;

    display.setCursor(4, 32);
    display.print(F("Turn ~"));
    display.print(constrain(rotation, 1, 3));
    display.print(F("/3   "));
    display.print(remaining);
    display.print(F("s"));

    int bar = constrain(map(elapsed, 0, CAL_DURATION, 0, 116), 0, 116);
    display.drawRect(4, 48, 120, 10, SSD1306_WHITE);
    display.fillRect(6, 50, bar, 6, SSD1306_WHITE);
    display.display();
    return;
  }

  // --- SYS_CALIB_DONE
  if (sysState == SYS_CALIB_DONE) {
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(10, 10);
    display.print(F("Calibration Complete!"));
    display.setCursor(4, 28);
    display.print(F("Threshold: "));
    display.print(tcrtThresh);
    display.setCursor(4, 44);
    display.print(F("Switching to RPM"));
    display.setCursor(4, 56);
    display.print(F("selection..."));
    display.display();
    return;
  }

  // --- MODE 1: RPM Choose / Start
  if (dispMode == DISP_RPM) {
    display.fillRect(0, 0, 128, 13, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    if (sysState == SYS_RPM_SELECT) {
      display.setCursor(34, 3);
      display.print(F("RPM SELECT"));
    } else if (sysState == SYS_ACCEL) {
      display.setCursor(16, 3);
      display.print(F("ACCELERATING..."));
    } else if (sysState == SYS_RUNNING) {
      display.setCursor(43, 3);
      display.print(F("RUNNING"));
    } else if (sysState == SYS_DECEL) {
      display.setCursor(19, 3);
      display.print(F("DECELERATING..."));
    }

    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(3);
    int x = (setRPM < 10) ? 52 : (setRPM < 100) ? 34 : 16;
    display.setCursor(x, 18);
    display.print(setRPM);

    display.setTextSize(1);
    display.setCursor(0, 46);
    display.print(F("Target: "));
    display.print(setRPM);
    display.print(F("  Current: "));
    display.print((int)currentRPM);

    display.setCursor(0, 56);
    if (sysState == SYS_RPM_SELECT) {
      display.print(F("Turn=Set Press=Start"));
    } else {
      display.print(F("Press=Stop <MOD>=TCRT"));
    }

  // --- MODE 2: TCRT SENSOR Screen
  } else {
    display.fillRect(0, 0, 128, 13, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(28, 3);
    display.print(F("TCRT SENSOR"));

    display.setTextColor(SSD1306_WHITE);

    display.setTextSize(2);
    display.setCursor(4, 16);
    display.print(F("RPM:"));
    display.setCursor(60, 16);
    if (measuredRPM < 0.5f) {
      display.print(F("---"));
    } else {
      display.print(measuredRPM, 1);
    }

    display.setTextSize(1);
    display.setCursor(4, 36);
    display.print(F("Raw:"));
    display.print(tcrtRaw);
    display.print(F("  Th:"));
    display.print(tcrtThresh);

    display.setCursor(96, 36);
    if (bandCurrentlyVisible) {
      display.fillRect(92, 34, 32, 11, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.print(F("BAND"));
      display.setTextColor(SSD1306_WHITE);
    } else {
      display.print(F("AWAY"));
    }

    int barW    = map(tcrtRaw,    0, 1023, 0, 120);
    int threshX = map(tcrtThresh, 0, 1023, 4, 124); 

    display.drawRect(4, 52, 120, 7, SSD1306_WHITE);
    display.fillRect(4, 52, barW, 7, SSD1306_WHITE);

    display.drawLine(threshX, 50, threshX, 60, SSD1306_WHITE);
  }

  display.display();
}