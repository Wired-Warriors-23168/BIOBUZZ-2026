package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.utils.BijectiveMap;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

public class Shooter {

    private DcMotorEx flywheel;
    double nectarSpeed = 0;
    double pollenSpeed = 0;
    double idleSpeed = 0;
    double flowerSpeed = 0;

    InterpLUT speedMap = new InterpLUT();

    public Shooter(HardwareMap hwMap, boolean isRamen) {

        flywheel = hwMap.get(DcMotorEx.class, "flywheel");

        if (isRamen) {
            flywheel.setDirection(DcMotorEx.Direction.REVERSE);
            nectarSpeed = 1260;
            pollenSpeed = 1060;
            flowerSpeed = 880;

            speedMap.add(0.2, 1000);
            speedMap.add(0.5, 1000);
            speedMap.add(0.9, 1020);
            speedMap.add(1.3, 1060);
        } else {
            flywheel.setDirection(DcMotorEx.Direction.REVERSE);
            nectarSpeed = 1400;
            pollenSpeed = 1120;
            flowerSpeed = 880;

            speedMap.add(0.2, 1000);
            speedMap.add(0.5, 1000);
            speedMap.add(0.9, 1040);
            speedMap.add(1.3, 1140);
        }
        speedMap.createLUT();

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setVelocityPIDFCoefficients(100, 0, 0, 17.8);
    }

       public Shooter(HardwareMap hwMap) {
           flywheel = hwMap.get(DcMotorEx.class, "flywheel");
            flywheel.setDirection(DcMotorEx.Direction.REVERSE);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setVelocityPIDFCoefficients(100, 0, 0, 17.8);
        }

    public void shootNectar() {
        flywheel.setVelocity(nectarSpeed);
    }
    public void shootPollen() {
        flywheel.setVelocity(pollenSpeed);
    }
    public void flowerShoot() { flywheel.setVelocity(flowerSpeed);}
    public void shoot() {
        flywheel.setVelocity(nectarSpeed);
    }
    public void idle() {
        flywheel.setVelocity(idleSpeed);
    }
    public void off() {
        flywheel.setPower(0);
    }


    public void shotmapSpeed(double dist) {
        flywheel.setVelocity(speedMap.get(dist));
    }
    public double getFlywheelSpeed() {return flywheel.getVelocity();}
    public double getFlywheelData() {return  flywheel.getCurrentPosition();}
    public void updateFlywheelSpeedUp() {
        nectarSpeed += 5;
        flywheel.setVelocity(nectarSpeed);
    }
    public void updateFlywheelSpeedDown() {
        nectarSpeed -= 5;
        flywheel.setVelocity(nectarSpeed);
    }
    public void update() {}
    public void flywheelon() {
        flywheel.setVelocity(idleSpeed);
    }
    public void flywheeloff() {
        flywheel.setPower(0);
    }
    public void bigFlywheel() {
        flywheel.setVelocity(nectarSpeed);
    }
}