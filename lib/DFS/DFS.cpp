#include "DFS.h"
#include <Arduino.h>

DFS::DFS(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config)
    : sensor(sensor), leftMotor(leftMotor), rightMotor(rightMotor), config(config) {}

void DFS::execute() {
    switch(currentState) {
        case FOLLOWING:
            followLine();
            if(detectNode()) setState(AT_NODE);
            break;
            
        case AT_NODE:
            handleNode();
            break;
            
        case TURNING:
            if(timedOut(TURN_TIME)) {
                stopMotors();
                setState(SEARCHING_LINE);
            }
            break;
            
        case SEARCHING_LINE:
            if (sensor.sensorSum > 0) {
                setState(CENTERING);
            } else if (timedOut(SEARCH_TIMEOUT)) {
                backtrack();
            } else {
                // Slowly rotate in place
                leftMotor.run(config.turnSpeed);
                rightMotor.run(-config.turnSpeed);
            }
            break;        
            
        case CENTERING:
            centerAtNode();
            break;
            
        case STOPPED:
            stopMotors();
            break;
    }
}

void DFS::followLine() {
    sensor.read();
    updatePID();
    
    int leftSpeed = config.baseSpeed - output;
    int rightSpeed = config.baseSpeed + output;
    
    leftMotor.run(constrain(leftSpeed, -config.maxSpeed, config.maxSpeed));
    rightMotor.run(constrain(rightSpeed, -config.maxSpeed, config.maxSpeed));
}

void DFS::handleNode() {
    stopMotors();
    
    // Record current node
    Node currentNode;
    currentNode.arrivedFrom = currentDirection;
    
    // Detect available paths
    if(sensor.binaryValue[0] || sensor.binaryValue[1]) currentNode.unexplored.push_back(LEFT);
    if(sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6]) currentNode.unexplored.push_back(STRAIGHT);
    if(sensor.binaryValue[9] || sensor.binaryValue[10]) currentNode.unexplored.push_back(RIGHT);
    
    pathStack.push(currentNode);
    
    // Choose next direction
    Direction nextDir = chooseNextDirection();
    currentDirection = nextDir;
    
    takeTurn(nextDir);
    setState(TURNING);
}

DFS::Direction DFS::chooseNextDirection() {
    Node& currentNode = pathStack.top();
    
    // Prefer unvisited paths
    for(auto& dir : currentNode.unexplored) {
        if(dir != currentNode.arrivedFrom) return dir;
    }
    
    // If all explored, backtrack
    return BACK;
}

void DFS::takeTurn(Direction dir) {
    switch(dir) {
        case LEFT:
            leftMotor.run(-config.turnSpeed);
            rightMotor.run(config.turnSpeed);
            break;
            
        case RIGHT:
            leftMotor.run(config.turnSpeed);
            rightMotor.run(-config.turnSpeed);
            break;
            
        case BACK:
            leftMotor.run(config.turnSpeed);
            rightMotor.run(-config.turnSpeed);
            break;
            
        case STRAIGHT:
        default:
            // No turn needed
            break;
    }
}

void DFS::centerAtNode() {
    sensor.read();
    float position = sensor.avg;
    
    if(abs(position - refPosition) < positionTolerance || timedOut(CENTER_TIME)) {
        setState(FOLLOWING);
        return;
    }
    
    // Simple centering logic
    if(position > refPosition) {
        leftMotor.run(config.turnSpeed/2);
        rightMotor.run(-config.turnSpeed/2);
    } else {
        leftMotor.run(-config.turnSpeed/2);
        rightMotor.run(config.turnSpeed/2);
    }
}

void DFS::backtrack() {
    if(pathStack.empty()) {
        setState(STOPPED);
        return;
    }
    
    pathStack.pop();
    takeTurn(BACK);
    setState(TURNING);
}

bool DFS::detectNode() const {
    // At least 3 sensors active on each side
    uint8_t leftCount = sensor.binaryValue[0] + sensor.binaryValue[1];
    uint8_t rightCount = sensor.binaryValue[9] + sensor.binaryValue[10];
    uint8_t centerCount = sensor.binaryValue[4] + sensor.binaryValue[5] + sensor.binaryValue[6];
    
    return (leftCount >= 1 && rightCount >= 1 && centerCount >= 1);
}

void DFS::updatePID() {
    sensor.get_position();
    error = refPosition - sensor.avg;
    derivative = error - lastError;
    integral += error;
    
    output = (config.kp * error) + (config.ki * integral) + (config.kd * derivative);
    lastError = error;
}

void DFS::setState(State newState) {
    currentState = newState;
    stateStartTime = millis();
}

bool DFS::timedOut(uint32_t timeout) const {
    return (millis() - stateStartTime) > timeout;
}

void DFS::stopMotors() {
    leftMotor.run(0);
    rightMotor.run(0);
}

void DFS::reset() {
    setState(FOLLOWING);
    pathStack = std::stack<Node>();
    currentDirection = STRAIGHT;
    error = 0;
    lastError = 0;
    integral = 0;
}

bool DFS::isDone() const {
    return currentState == STOPPED;
}