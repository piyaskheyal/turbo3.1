#pragma once

#include <SensorArray.h>
#include <Motor.h>
#include <Config.h>

class LHR {
    public:    
        LHR(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config &config);
        char getLastTurn() const;
        void execute();
        void reset();

        bool exitFlag = false;
    
    private:
        enum State {
            FOLLOWING,
            TURNING,
            SEARCHING_LINE,
            SEARCHING_LEFT_LINE,
            CENTERING,
            STOPPED
        };

        float refPosition = 6;
        float positionTolerance = 0.5f;
    
        bool leftCleared = false;
        bool overshootDone = false;
        uint32_t overshootStartTime = 0;
        uint32_t turnStartTime = 0;

        bool lineLossDetected = false;
        uint32_t lineLossTime = 0;
        bool overshootAfterLossDone = false;

        // ── NEW variables for dotted line / dead end handling ────────────────
        bool wasGoingStraight = false;
        float straightThreshold = 1.2f;           // if |lastError| < this → considered straight
        float probeSpeedFactor = 0.75f;           // 75–80% speed during probe
        //

        // NEW - for distinguishing straight centered loss vs turn-related loss
        bool wasCenteredBeforeLoss = false;
        float centeredLossThreshold = 1.3f;     // tune: smaller = stricter "centered"

        uint32_t allBlackStartTime = 0;
        bool allBlackDetected = false;
        int stopDuration = 60;

        void followLinePID();
        void takeTurn(char direction);
        bool isApproximatelyEqual(float a, float b) const;
    
        void handleFollowing();
        void handleTurning();
        void handleSearchingLine();
        void handleSearchingLeftLine();
        void handleCentering();
    
        SensorArray& sensor;
        Motor& leftMotor;
        Motor& rightMotor;
        const Config& config;
        
        State currentState = FOLLOWING;
        uint32_t stateStartTime = 0;
        float error = 0;
        float lastError = 0;
        float PID = 0;
        char currentTurn = 's';

        // Variables of centering operation
        float centeringTolerance = 0.6;
        uint16_t centeringMaxSpeed = 50;
        uint16_t centeringMinSpeed = 20;
        int centeringKP = 30;
        int centeringKD = 150;
        int centeringKI = 0;
        bool centeredPauseStarted = false;
        unsigned long centeredPauseStartTime = 0;
        const unsigned long centeredPauseDuration = 100; // 300ms delay before FOLLOWING
        float slowDownFactor = 0.5;

        static constexpr float pidSmoothingFactor = 0.2f;
    };
    