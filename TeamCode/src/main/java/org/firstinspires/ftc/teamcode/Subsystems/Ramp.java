package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Ramp {
    private Servo rampLeft;
    private Servo rampRight;
    double rampUpPos = 0.10;
    double rampDownPos = 0.28;
    public double testPos = 0;

    public Ramp(HardwareMap hwMap) {
        rampLeft = hwMap.get(Servo.class, "leftRamp");
        rampLeft.setDirection(Servo.Direction.FORWARD);
        rampRight = hwMap.get(Servo.class, "rightRamp");
        rampRight.setDirection(Servo.Direction.FORWARD);
    }

    public Ramp(HardwareMap hwMap, boolean isRamen) {
        rampRight = hwMap.get(Servo.class, "rightRamp");
        rampRight.setDirection(Servo.Direction.FORWARD);
        rampLeft = hwMap.get(Servo.class, "leftRamp");
        rampLeft.setDirection(Servo.Direction.REVERSE);

        if (isRamen) {
            rampUpPos = 0.04;
            rampDownPos = 0.265;
        } else {
            rampUpPos = 0.04;
            rampDownPos = 0.265;
        }
    }
    public void setRampPosUp() {
        rampRight.setPosition(rampUpPos);
        rampLeft.setPosition(rampUpPos);
    }
    public void setRampPosDown() {
        rampRight.setPosition(rampDownPos);
        rampLeft.setPosition(rampDownPos);
    }

    public void setRampZero() {
        rampRight.setPosition(0);
        rampLeft.setPosition(0);
    }

    public void upPos() {
        testPos += 0.02;
        rampRight.setPosition(testPos);
        rampLeft.setPosition(testPos);
    }
    public void downPos() {
        testPos -= 0.02;
        rampRight.setPosition(testPos);
        rampLeft.setPosition(testPos);

    }
    public double getRampPos() {
        return rampLeft.getPosition();
    }
}