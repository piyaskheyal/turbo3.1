#include <SensorArray.h>
#include <Motor.h>
#include <FollowLineFast.h>
#include <GEM_u8g2.h>
#include <Adafruit_GFX.h>
#include <Frames.h>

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
Motor motorL(0, 8, 5000);
Motor motorR(1, 8, 5000);

// Initialization without designated initializers
FollowLineFast::Config config = {
    60,   // kp
    450,  // kd
    0,    // ki
    100,  // baseSpeed
    150,  // maxSpeed
    6.0,  // refPosition
    0.6  // positionTolerance
};

FollowLineFast lineFollower(lineSensor, motorL, motorR, config);

/*
==============================================================================================
||                                Function Declaration                                      ||
==============================================================================================
*/

void setup();
void loop();
void setupMenu();

// Line Follower menu button
void followLineActn();
void followLineEnter();
void followLineLoop();
void followLineExit();

// Sensro Calibration menu button
void calibrateSensorActn();
void calibrateSensorLoop();
void calibrateSensorEnter();
void calibrateSensorExit();

/*------------------------------------------------------------------------------------------*/

/*
==============================================================================================
||                                   GEM Object Creation                                    ||
==============================================================================================
*/

// PID configuration
GEMSpinnerBoundariesInt kpBoundaries = { .step = 1, .min = 10, .max = 500 };
GEMSpinner kpSpinner(kpBoundaries);
GEMItem kpItem("Kp  :", lineFollower.config.kp, kpSpinner);

GEMSpinnerBoundariesInt kdBoundaries = { .step = 1, .min = 450, .max = 1800 };
GEMSpinner kdSpinner(kdBoundaries);
GEMItem kdItem("Kd  :", lineFollower.config.kd, kdSpinner);

GEMSpinnerBoundariesInt kiBoundaries = { .step = 1, .min = 0, .max = 20 };
GEMSpinner kiSpinner(kiBoundaries);
GEMItem kiItem("Ki  :", lineFollower.config.ki, kiSpinner);

// Button creation
GEMItem followLinebtn("Follow Line", followLineActn);
GEMItem sensorCalibrationbtn("Calibrate Sensor", calibrateSensorActn);

// Page creation
GEMPage menuPageMain("Turbo 3.1"); // Main page
GEMPage pidAdjustPage("Adjust PID"); // PID config page
GEMItem pidPageItem("Adjust PID", pidAdjustPage); // link page with the item

// Created menu object
GEM_u8g2 menu(u8g2);

/*------------------------------------------------------------------------------------------*/

void setup() {
    Serial.begin(115200);
    delay(1000);  // Wait for serial monitor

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

    Serial.println("System Ready!");
}

/*------------------------------------------------------------------------------------------*/

void loop() {

    // If menu is ready to accept button press...
    if (menu.readyForKey()) {
        byte key = u8g2.getMenuEvent();
        menu.registerKeyPress(key);
    }
}

/*------------------------------------------------------------------------------------------*/

/*
==============================================================================================
||                                       Menu Setup                                         ||
==============================================================================================
*/

void setupMenu(){
    menuPageMain.addMenuItem(pidPageItem);
    menuPageMain.addMenuItem(sensorCalibrationbtn);
    menuPageMain.addMenuItem(followLinebtn);

    pidAdjustPage.addMenuItem(kpItem);
    pidAdjustPage.addMenuItem(kdItem);
    pidAdjustPage.addMenuItem(kiItem);
    pidAdjustPage.setParentMenuPage(menuPageMain);
    menu.setMenuPageCurrent(menuPageMain);
}

/*
==============================================================================================
||                                  Follow Line Button                                      ||
==============================================================================================
*/

void followLineActn(){
    // Declaration of context functions
    menu.context.loop = followLineLoop;
    menu.context.enter = followLineEnter; // Optional
    menu.context.exit = followLineExit; // Optional

    // Call of context functions
    menu.context.enter();
    menu.context.allowExit = false; // manual exit
}

void followLineEnter(){
    u8g2.clearDisplay();
    u8g2.clearBuffer();     // Clear the display buffer
    // u8g2.setFont(u8g2_font_micro_mr);
    // u8g2.drawStr(0, 24, "FAST FOLLOWING...");
    u8g2.drawXBMP(0, 0, CAR_LOGO_WIDTH, CAR_LOGO_HEIGHT, formulaOne);
    u8g2.sendBuffer();      // Update the display
    delay(800);
    lineFollower.reset();
}

void followLineLoop() {
    // Run line following logic
    lineFollower.execute();
    
    // Check for menu interaction
    byte key = u8g2.getMenuEvent();
    if (key == GEM_KEY_CANCEL || lineFollower.exitFlag) {
        menu.context.exit();
    }
}

void followLineExit(){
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