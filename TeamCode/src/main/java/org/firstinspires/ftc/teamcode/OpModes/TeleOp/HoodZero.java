package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Hood;

@TeleOp(name="Hood Zero", group="Linear OpMode")
public class HoodZero extends LinearOpMode {

    boolean isRamen = false;
    @Override
    public void runOpMode() {

        Hood hood = new Hood(hardwareMap, isRamen);

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.y) {
                hood.setOne();
            }
            if (gamepad1.a) {
                hood.setZero();
            }
            if (gamepad1.dpadUpWasPressed()) {
                hood.testPosUp();
            }
            if (gamepad1.dpadDownWasPressed()) {
                hood.testPosDown();
            }

            telemetry.addData("hood Pos", hood.getHoodPos());
            telemetry.update();
        }
    }
}