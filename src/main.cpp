#include <SensorArray.h>
#include <Motor.h>
#include <LHR.h>
#include <LHRM.h>
#include <DFS.h>
#include <GEM_u8g2.h>
#include <Adafruit_GFX.h>
#include <Frames.h>
#include <Config.h>

/*
==============================================================================================
||                                     OLED Config                                          ||
==============================================================================================
*/

// Full buffer mode
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

/*------------------------------------------------------------------------------------------*/

/*
==============================================================================================
||                                     Button Config                                        ||
==============================================================================================
*/

#define btnUP 36
#define btnDOWN 35
#define btnOK 39
#define btnCANCEL 34

/*------------------------------------------------------------------------------------------*/

// Hardware definitions
const uint8_t MUX_PINS[] = {32, 33, 17, 23};
const uint8_t SENSOR_ANALOG_PIN = 4;
const uint8_t STDBY_PIN = 27;

SensorArray lineSensor(11);
Motor motorL(0, 8, 5000, 1);
Motor motorR(1, 8, 5000, 0.95);

/*
==============================================================================================
||                               Different Speed Profiles                                   ||
==============================================================================================
*/

// Initialization without designated initializers
Config defaultConfig = {
    60,   // kp
    450,  // kd
    0,    // ki
    80,  // baseSpeed
    125,  // maxSpeed
    40, // turnSpeed
    10 // overshoot delay
};

Config slowConfig = {
    60,   // kp
    450,  // kd
    0,    // ki
    80,  // baseSpeed
    125,  // maxSpeed
    40, // turnSpeed
    10 // overshoot delay
};

Config mediumConfig = {
    60,   // kp
    450,  // kd
    0,    // ki
    140,  // baseSpeed
    180,  // maxSpeed
    50, // turnSpeed
    15 // overshoot delay
};

Config fastConfig = {
    60,   // kp
    450,  // kd
    0,    // ki
    170,  // baseSpeed
    210,  // maxSpeed
    100, // turnSpeed
    10 // overshoot delay
};
/*------------------------------------------------------------------------------------------*/

LHR lfrLHR(lineSensor, motorL, motorR, defaultConfig); // Initialized the bot with slow config
LHRM lfrLHRM(lineSensor, motorL, motorR, defaultConfig);
DFS lfrDFS(lineSensor, motorL, motorR, defaultConfig);

/*
==============================================================================================
||                                Function Declaration                                      ||
==============================================================================================
*/

void setup();
void loop();
void setupMenu();

// Line Follower menu button
void lfrLHRActn();
void lfrLHREnter();
void lfrLHRLoop();
void lfrLHRExit();

void lfrLHRMActn();
void lfrLHRMEnter();
void lfrLHRMLoop();
void lfrLHRMExit();

void lfrDFSActn();
void lfrDFSEnter();
void lfrDFSLoop();
void lfrDFSExit();

// Sensro Calibration menu button
void calibrateSensorActn();
void calibrateSensorLoop();
void calibrateSensorEnter();
void calibrateSensorExit();

void speedProfile_callback();

void checkSensorBinactn();
void checkSensorBinLoop();
void checkSensorBinEnter();
void checkSensorBinExit();

/*------------------------------------------------------------------------------------------*/

/*
==============================================================================================
||                                   GEM Object Creation                                    ||
==============================================================================================
*/

// PID configuration
// GEMSpinnerBoundariesInt kpBoundaries = { .step = 1, .min = 10, .max = 500 };
// GEMSpinner kpSpinner(kpBoundaries);
// GEMItem kpItem("Kp  :", lfrLHR.config.kp, kpSpinner);

// GEMSpinnerBoundariesInt kdBoundaries = { .step = 1, .min = 450, .max = 1800 };
// GEMSpinner kdSpinner(kdBoundaries);
// GEMItem kdItem("Kd  :", lfrLHR.config.kd, kdSpinner);

// GEMSpinnerBoundariesInt kiBoundaries = { .step = 1, .min = 0, .max = 20 };
// GEMSpinner kiSpinner(kiBoundaries);
// GEMItem kiItem("Ki  :", lfrLHR.config.ki, kiSpinner);

// Button creation
GEMItem lfrLHRbtn("LHR Algo", lfrLHRActn);
GEMItem lfrLHRMbtn("LHRM Algo", lfrLHRMActn);
GEMItem lfrDFSbtn("DFS Algo", lfrDFSActn);
GEMItem sensorCalibrationbtn("Calibrate Sensor", calibrateSensorActn);
GEMItem checkSensorBinbtn("Check Sensro BIN", checkSensorBinactn);

// Page creation
GEMPage menuPageMain("Turbo 3.1"); // Main page
// GEMPage pidAdjustPage("Adjust PID"); // PID config page
// GEMItem pidPageItem("Adjust PID", pidAdjustPage); // link page with the item

int speedProfileLink = 1;
SelectOptionInt speedProfileArray[] = {{"Slow", 1}, {"Medium", 2}, {"Fast", 3}};
GEMSelect speedProfileSelect(sizeof(speedProfileArray)/sizeof(SelectOptionInt), speedProfileArray, GEM_LOOP);
GEMItem speedProfileItem("Speed: ", speedProfileLink, speedProfileSelect, speedProfile_callback);

GEMPage diagnosisPage("Diagnosis"); // Diagnosis page that contains sensor and motor check
GEMItem diagnosisItem("Diagnosis", diagnosisPage); // link diagnosis item to diagnosis page

// Created menu object
GEM_u8g2 menu(u8g2);

/*------------------------------------------------------------------------------------------*/

void setup() {
    Serial.begin(115200);
    delay(100);  // Wait for serial monitor

    // Initialize sensor array
    lineSensor.begin(MUX_PINS[0], MUX_PINS[1], MUX_PINS[2], MUX_PINS[3], SENSOR_ANALOG_PIN);

    // Initialize motor driver
    pinMode(STDBY_PIN, OUTPUT);
    digitalWrite(STDBY_PIN, HIGH);
    motorL.begin(13, 14, 25);  // AIN1, AIN2, PWM pin
    motorR.begin(19, 16, 18);  // BIN1, BIN2, PWM pin

    // Button pin config
    pinMode(btnUP, INPUT);
    pinMode(btnDOWN, INPUT);
    pinMode(btnOK, INPUT);
    pinMode(btnCANCEL, INPUT);

    // Menu Initialization
    u8g2.begin(btnOK, U8X8_PIN_NONE, U8X8_PIN_NONE, btnUP, btnDOWN, btnCANCEL);
    menu.hideVersion(true);
    menu.init();
    setupMenu();
    menu.drawMenu();

    Serial.println("System's Ready!");
}

/*------------------------------------------------------------------------------------------*/

void loop() {
    // If menu is ready to accept button press...
    if (menu.readyForKey()) {
        menu.registerKeyPress(u8g2.getMenuEvent());
    }
}

/*------------------------------------------------------------------------------------------*/

/*
==============================================================================================
||                                       Menu Setup                                         ||
==============================================================================================
*/

void setupMenu(){
    // menuPageMain.addMenuItem(pidPageItem);
    menuPageMain.addMenuItem(speedProfileItem);
    menuPageMain.addMenuItem(sensorCalibrationbtn);
    menuPageMain.addMenuItem(lfrLHRbtn);
    menuPageMain.addMenuItem(lfrLHRMbtn);
    menuPageMain.addMenuItem(lfrDFSbtn);
    menuPageMain.addMenuItem(diagnosisItem);

    diagnosisPage.addMenuItem(checkSensorBinbtn);
    diagnosisPage.setParentMenuPage(menuPageMain);

    // pidAdjustPage.addMenuItem(kpItem);
    // pidAdjustPage.addMenuItem(kdItem);
    // pidAdjustPage.addMenuItem(kiItem);
    // pidAdjustPage.setParentMenuPage(menuPageMain);
    menu.setMenuPageCurrent(menuPageMain);
}

/*
==============================================================================================
||                                    LHR Button                                            ||
==============================================================================================
*/

void lfrLHRActn(){
    // Declaration of context functions
    menu.context.loop = lfrLHRLoop;
    menu.context.enter = lfrLHREnter; // Optional
    menu.context.exit = lfrLHRExit; // Optional

    // Call of context functions
    menu.context.enter();
    menu.context.allowExit = false; // manual exit
}

void lfrLHREnter(){
    u8g2.clearDisplay();
    u8g2.clearBuffer();     // Clear the display buffer
    // u8g2.setFont(u8g2_font_micro_mr);
    // u8g2.drawStr(0, 24, "FAST FOLLOWING...");
    u8g2.drawXBMP(0, 0, CAR_LOGO_WIDTH, CAR_LOGO_HEIGHT, formulaOne);
    u8g2.sendBuffer();      // Update the display
    delay(800);
    lfrLHR.reset();
}

void lfrLHRLoop() {
    // Run line following logic
    lfrLHR.execute();
    
    // Check for menu interaction
    byte key = u8g2.getMenuEvent();
    if (key == GEM_KEY_CANCEL || lfrLHR.exitFlag) {
        menu.context.exit();
    }
}

void lfrLHRExit(){
    motorL.run(0);
    motorR.run(0);
    delay(50); // for stable stopping
    menu.reInit();
    menu.drawMenu();
    menu.clearContext();
    Serial.println("Exiting from following line");
}


/*
==============================================================================================
||                                      LHRM Button                                         ||
==============================================================================================
*/

void lfrLHRMActn(){
    // Declaration of context functions
    menu.context.loop = lfrLHRMLoop;
    menu.context.enter = lfrLHRMEnter; // Optional
    menu.context.exit = lfrLHRMExit; // Optional

    // Call of context functions
    menu.context.enter();
    menu.context.allowExit = false; // manual exit
}

void lfrLHRMEnter(){
    u8g2.clearDisplay();
    u8g2.clearBuffer();     // Clear the display buffer
    // u8g2.setFont(u8g2_font_micro_mr);
    // u8g2.drawStr(0, 24, "FAST FOLLOWING...");
    u8g2.drawXBMP(0, 0, CAR_LOGO_WIDTH, CAR_LOGO_HEIGHT, formulaOne);
    u8g2.sendBuffer();      // Update the display
    delay(800);
    lfrLHRM.reset();
}

void lfrLHRMLoop() {
    // Run line following logic
    lfrLHRM.execute();
    
    // Check for menu interaction
    byte key = u8g2.getMenuEvent();
    if (key == GEM_KEY_CANCEL || lfrLHRM.exitFlag) {
        menu.context.exit();
    }
}

void lfrLHRMExit(){
    motorL.run(0);
    motorR.run(0);
    delay(50); // for stable stopping
    menu.reInit();
    menu.drawMenu();
    menu.clearContext();
    Serial.println("Exiting from following line");
}

/*
==============================================================================================
||                                    DFS Button                                            ||
==============================================================================================
*/

void lfrDFSActn(){
    // Declaration of context functions
    menu.context.loop = lfrDFSLoop;
    menu.context.enter = lfrDFSEnter; // Optional
    menu.context.exit = lfrDFSExit; // Optional

    // Call of context functions
    menu.context.enter();
    menu.context.allowExit = false; // manual exit
}

void lfrDFSEnter(){
    u8g2.clearDisplay();
    u8g2.clearBuffer();     // Clear the display buffer
    // u8g2.setFont(u8g2_font_micro_mr);
    // u8g2.drawStr(0, 24, "FAST FOLLOWING...");
    u8g2.drawXBMP(0, 0, CAR_LOGO_WIDTH, CAR_LOGO_HEIGHT, formulaOne);
    u8g2.sendBuffer();      // Update the display
    delay(800);
    lfrDFS.reset();
}

void lfrDFSLoop() {
    // Run line following logic
    lfrDFS.execute();
    
    // Check for menu interaction
    byte key = u8g2.getMenuEvent();
    if (key == GEM_KEY_CANCEL || lfrDFS.exitFlag) {
        menu.context.exit();
    }
}

void lfrDFSExit(){
    motorL.run(0);
    motorR.run(0);
    delay(50); // for stable stopping
    menu.reInit();
    menu.drawMenu();
    menu.clearContext();
    Serial.println("Exiting from following line");
}

/*
==============================================================================================
||                               Sensor Calibration Button                                  ||
==============================================================================================
*/

void calibrateSensorActn(){
    // Declaration of context functions
    menu.context.loop = calibrateSensorLoop;
    menu.context.enter = calibrateSensorEnter; // Optional
    menu.context.exit = calibrateSensorExit; // Optional

    // Call of context functions
    menu.context.enter();
    menu.context.allowExit = false; // manual exit
}

void calibrateSensorEnter(){
    u8g2.clearDisplay();
    u8g2.clearBuffer();     // Clear the display buffer
    // u8g2.setFont(u8g2_font_micro_mr);
    u8g2.drawStr(0, 24, "Calibrating Sensor");
    u8g2.sendBuffer();      // Update the display
    delay(500);
}

void calibrateSensorLoop() {
    Serial.println("Calibrating sensors...");
    lineSensor.calibrate(2000);  // 2-second calibration
    Serial.println("Calibration complete!\n");
    menu.context.exit();
}

void calibrateSensorExit(){
    menu.reInit();
    menu.drawMenu();
    menu.clearContext();
    Serial.println("Exiting from Sensor Calibration");
}


/*
==============================================================================================
||                                 Speed Profile Callback                                   ||
==============================================================================================
*/

void speedProfile_callback(){
    switch(speedProfileLink){
        case 1:
            Serial.println("Slow is selected");
            defaultConfig.kp = slowConfig.kp;
            defaultConfig.kd = slowConfig.kd;
            defaultConfig.ki = slowConfig.ki;
            defaultConfig.baseSpeed = slowConfig.baseSpeed;
            defaultConfig.maxSpeed = slowConfig.maxSpeed;
            defaultConfig.turnSpeed = slowConfig.turnSpeed;
            defaultConfig.overshootDelay = slowConfig.overshootDelay;
            break;

        case 2:
            Serial.println("Medium is selected");
            defaultConfig.kp = mediumConfig.kp;
            defaultConfig.kd = mediumConfig.kd;
            defaultConfig.ki = mediumConfig.ki;
            defaultConfig.baseSpeed = mediumConfig.baseSpeed;
            defaultConfig.maxSpeed = mediumConfig.maxSpeed;
            defaultConfig.turnSpeed = mediumConfig.turnSpeed;
            defaultConfig.overshootDelay = mediumConfig.overshootDelay;
            break;
        
        case 3:
            Serial.println("Fast is selected");
            defaultConfig.kp = fastConfig.kp;
            defaultConfig.kd = fastConfig.kd;
            defaultConfig.ki = fastConfig.ki;
            defaultConfig.baseSpeed = fastConfig.baseSpeed;
            defaultConfig.maxSpeed = fastConfig.maxSpeed;
            defaultConfig.turnSpeed = fastConfig.turnSpeed;
            defaultConfig.overshootDelay = fastConfig.overshootDelay;
            break;
    }
}

void checkSensorBinactn(){
    // Declaration of context functions
    menu.context.loop = checkSensorBinLoop;
    menu.context.enter = checkSensorBinEnter; // Optional
    menu.context.exit = checkSensorBinExit; // Optional

    // Call of context functions
    menu.context.enter();
    menu.context.allowExit = false; // manual exit
}

void checkSensorBinEnter(){
    u8g2.clearDisplay();
    u8g2.clearBuffer();     // Clear the display buffer
    // u8g2.setFont(u8g2_font_micro_mr);
    delay(200);
}

void checkSensorBinLoop() {
    static unsigned long lastUpdateTime = 0;
    const unsigned long updateInterval = 100; // Update every 10 ms

    // Only update if enough time has passed
    if (millis() - lastUpdateTime >= updateInterval) {
        lastUpdateTime = millis(); // Update timestamp

        lineSensor.read();
        u8g2.clearBuffer();

        // Format binary values into a string
        char buffer[16];
        snprintf(buffer, sizeof(buffer), "%d%d%d%d%d%d%d%d%d%d%d",
                 lineSensor.binaryValue[0], lineSensor.binaryValue[1], lineSensor.binaryValue[2],
                 lineSensor.binaryValue[3], lineSensor.binaryValue[4], lineSensor.binaryValue[5],
                 lineSensor.binaryValue[6], lineSensor.binaryValue[7], lineSensor.binaryValue[8],
                 lineSensor.binaryValue[9], lineSensor.binaryValue[10]);

        u8g2.drawStr(23, 26, buffer);
        u8g2.sendBuffer();
    }

    if (u8g2.getMenuEvent() == GEM_KEY_CANCEL) {
        menu.context.exit();
    }
}

void checkSensorBinExit(){
    menu.reInit();
    menu.drawMenu();
    menu.clearContext();
    Serial.println("Exiting Check Sensor Binary");
}