package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.util.InterpLUT;

public class Hood {
    private Servo hood;
    double pollenPos = 0;
    public double nectarPos = 0;
    double downPos = 0;
    InterpLUT hoodMap = new InterpLUT();


    public Hood(HardwareMap hwMap) {
        hood = hwMap.get(Servo.class, "hood");
        hood.setDirection(Servo.Direction.FORWARD);
    }

    public Hood(HardwareMap hwMap, boolean isRamen) {

        hood = hwMap.get(Servo.class, "hood");
        if (isRamen) {
            hood.setDirection(Servo.Direction.FORWARD);
            downPos = 0.22;
            pollenPos = downPos + 0.48;
            nectarPos = downPos + 0.08;
        } else {
            hood.setDirection(Servo.Direction.FORWARD);
            downPos = 0.30;
            pollenPos = downPos + 0.48;
            nectarPos = downPos + 0.16;
        }
        hoodMap.add(0.6, downPos);
        hoodMap.add(1.0, downPos);
        hoodMap.add(1.4, downPos);
    }
    public void nectarPos() {
        hood.setPosition(nectarPos);
    }
    public void pollenPos() {
        hood.setPosition(pollenPos);
    }

    public void setZero() {
        hood.setPosition(0);
    }
    public void setOne() {
        hood.setPosition(1);
    }
    double testPos = 0.5;
    public void testPosUp() {
        testPos += 0.01;
        hood.setPosition(testPos);
    }
    public void testPosDown() {
        testPos -= 0.01;
        hood.setPosition(testPos);
    }

    public void shotmapHood(double dist) {
        hood.setPosition(hoodMap.get(dist));
    }
    public double getHoodPos() {
        return hood.getPosition();
    }
}