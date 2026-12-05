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

            hoodMap.add(0.2, 0);
            hoodMap.add(0.5, 0.14);
            hoodMap.add(0.9, 0.12);
            hoodMap.add(1.3, 0.12);
        } else {
            hood.setDirection(Servo.Direction.FORWARD);
            downPos = 0.32;
            pollenPos = downPos + 0.48;
            nectarPos = downPos + 0.16;

            hoodMap.add(0.2, 0.1);
            hoodMap.add(0.5, 0.14);
            hoodMap.add(0.9, 0.16);
            hoodMap.add(1.3, 0.12);
        }
        hoodMap.createLUT();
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
        hood.setPosition(downPos + hoodMap.get(dist));
    }
    public double getHoodPos() {
        return hood.getPosition();
    }
}