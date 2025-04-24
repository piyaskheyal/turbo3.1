#pragma once

#include <SensorArray.h>
#include <Motor.h>
#include <Config.h>
#include <stack>
#include <vector>

class DFS {
public:
    DFS(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config);
    void execute();
    void reset();
    bool isDone() const;
    bool exitFlag = false;

private:
    enum State {
        FOLLOWING,
        AT_NODE,
        TURNING,
        SEARCHING_LINE,
        CENTERING,
        STOPPED
    };

    enum Direction {
        LEFT,
        STRAIGHT,
        RIGHT,
        BACK
    };

    struct Node {
        std::vector<Direction> unexplored;
        Direction arrivedFrom;
        bool visited = false;
    };

    // Core logic
    void followLine();
    void handleNode();
    void takeTurn(Direction dir);
    void centerAtNode();
    void backtrack();
    bool detectNode() const;
    Direction chooseNextDirection();

    // Helpers
    void updatePID();
    void setState(State newState);
    bool timedOut(uint32_t timeout) const;
    void stopMotors();

    // Hardware
    SensorArray& sensor;
    Motor& leftMotor;
    Motor& rightMotor;
    const Config& config;

    // State
    State currentState = FOLLOWING;
    uint32_t stateStartTime = 0;
    Direction currentDirection = STRAIGHT;
    std::stack<Node> pathStack;

    // Navigation
    static constexpr uint32_t TURN_TIME = 600;    // ms for 90° turn
    static constexpr uint32_t CENTER_TIME = 1000; // ms for centering
    static constexpr uint32_t SEARCH_TIMEOUT = 2000;
    static constexpr float NODE_THRESHOLD = 0.7f; // % sensors to detect node

    // PID Control
    float error = 0;
    float lastError = 0;
    float integral = 0;
    float derivative = 0;
    float output = 0;
    float refPosition = 6;
    float positionTolerance = 0.5f;
};