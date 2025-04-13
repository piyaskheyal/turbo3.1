#pragma once

#include <SensorArray.h>
#include <Motor.h>

class FollowLineFast {
    public:
        struct Config {
            int kp;
            int kd;
            int ki;
            int baseSpeed;
            int maxSpeed;
            float refPosition;
            float positionTolerance = 0.5f;

            // Constructor
        Config(int kp, int kd, int ki, int baseSpeed, int maxSpeed, float refPosition, float positionTolerance)
        : kp(kp), kd(kd), ki(ki), baseSpeed(baseSpeed), maxSpeed(maxSpeed), refPosition(refPosition), positionTolerance(positionTolerance) {}
        };
    
        Config config;
    
        FollowLineFast(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config);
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
    
        bool leftCleared = false;
        bool overshootDone = false;
        uint32_t overshootStartTime = 0;
        uint32_t turnStartTime = 0;

        int overshootDelay = 15;

        bool lineLossDetected = false;
        uint32_t lineLossTime = 0;
        bool overshootAfterLossDone = false;

        uint32_t allBlackStartTime = 0;
        bool allBlackDetected = false;
        int stopDuration = 60;

        void followLinePID();
        void takeTurn(char direction);
        void updateTurnSpeed();
        bool isApproximatelyEqual(float a, float b) const;
        void nonBlockingDelay(uint32_t delayTime);
    
        void handleFollowing();
        void handleTurning();
        void handleSearchingLine();
        void handleSearchingLeftLine();
        void handleCentering();
    
        SensorArray& sensor;
        Motor& leftMotor;
        Motor& rightMotor;
        
        State currentState = FOLLOWING;
        uint32_t stateStartTime = 0;
        float error = 0;
        float lastError = 0;
        float PID = 0;
        char currentTurn = 's';
        uint8_t turnSpeed = 100;
        int turnAttempts = 0;

        // Variables of centering operation
        float centeringTolerance = 0.6;
        uint16_t centeringMaxSpeed = 120;
        uint16_t centeringMinSpeed = 60;
        int centeringKP = 45;
        int centeringKD = 400;
        int centeringKI = 0;
        bool centeredPauseStarted = false;
        unsigned long centeredPauseStartTime = 0;
        const unsigned long centeredPauseDuration = 100; // 300ms delay before FOLLOWING

    
        static constexpr int maxTurnAttempts = 3;
        static constexpr float pidSmoothingFactor = 0.2f;
        static constexpr float turnBias = 0.7f;
        static constexpr uint8_t initialTurnSpeed = 125;
        static constexpr uint8_t minTurnSpeed = 75;
        static constexpr uint8_t speedStep = 15;
    };
    