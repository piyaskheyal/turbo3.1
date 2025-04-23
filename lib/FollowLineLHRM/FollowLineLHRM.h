#pragma once

#include <SensorArray.h>
#include <Motor.h>

class FollowLineLHRM {
    public:
        struct Config {
            int kp;
            int kd;
            int ki;
            int baseSpeed;
            int maxSpeed;
            uint8_t turnSpeed;
            int overshootDelay;
            // Constructor
        Config(int kp, int kd, int ki, int baseSpeed, int maxSpeed, uint8_t turnSpeed, int overshootDelay)
        : kp(kp), kd(kd), ki(ki), baseSpeed(baseSpeed), maxSpeed(maxSpeed), turnSpeed(turnSpeed), overshootDelay(overshootDelay) {}
        };
    
        Config config;
    
        FollowLineLHRM(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config);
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
            DETECTING_INTERSECTION,
            STOPPED
        };
        
        bool sidesCleared = false;
        bool intersectionConfirmed = false;
        unsigned long intersectionCheckStartTime = 0;

        float refPosition = 6;
        float positionTolerance = 0.5f;
    
        bool leftCleared = false;
        bool overshootDone = false;
        uint32_t overshootStartTime = 0;
        uint32_t turnStartTime = 0;

        bool lineLossDetected = false;
        uint32_t lineLossTime = 0;
        bool overshootAfterLossDone = false;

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
        void handleDetectingIntersection();
    
        SensorArray& sensor;
        Motor& leftMotor;
        Motor& rightMotor;
        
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
    