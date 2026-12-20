#pragma once
class Robot {
public:
    static Robot *getInstance() { return nullptr; }
    void reset_position_from_current_actuator_position() {}
};
