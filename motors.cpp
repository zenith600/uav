#include "motors.h"

void Motors::begin() {
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    _fl.setPeriodHertz(50);
    _fr.setPeriodHertz(50);
    _br.setPeriodHertz(50);
    _bl.setPeriodHertz(50);

    _fl.attach(PIN_MOTOR_FL, MOTOR_MIN_US, MOTOR_MAX_US);
    _fr.attach(PIN_MOTOR_FR, MOTOR_MIN_US, MOTOR_MAX_US);
    _br.attach(PIN_MOTOR_BR, MOTOR_MIN_US, MOTOR_MAX_US);
    _bl.attach(PIN_MOTOR_BL, MOTOR_MIN_US, MOTOR_MAX_US);

    writeAll(MOTOR_MIN_US);
}

void Motors::arm() {
    writeAll(MOTOR_IDLE_US);
}

void Motors::disarm() {
    writeAll(MOTOR_MIN_US);
}

void Motors::write(int fl, int fr, int br, int bl) {
    _fl.writeMicroseconds(constrain(fl, MOTOR_MIN_US, MOTOR_MAX_US));
    _fr.writeMicroseconds(constrain(fr, MOTOR_MIN_US, MOTOR_MAX_US));
    _br.writeMicroseconds(constrain(br, MOTOR_MIN_US, MOTOR_MAX_US));
    _bl.writeMicroseconds(constrain(bl, MOTOR_MIN_US, MOTOR_MAX_US));
}

void Motors::writeAll(int us) {
    int v = constrain(us, MOTOR_MIN_US, MOTOR_MAX_US);
    _fl.writeMicroseconds(v);
    _fr.writeMicroseconds(v);
    _br.writeMicroseconds(v);
    _bl.writeMicroseconds(v);
}
