package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.SlewRateLimiter;

import org.firstinspires.ftc.teamcode.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Ramp;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerMechanism;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name="FinalTeleOp", group="Linear OpMode")
public class FinalTeleOp extends LinearOpMode {

    boolean isRamen = false;
    SlewRateLimiter turnLimiter = new SlewRateLimiter(100.0);
    SlewRateLimiter xLimiter = new SlewRateLimiter(100.0);
    SlewRateLimiter yLimiter = new SlewRateLimiter(100.0);


    @Override
    public void runOpMode() {

        Feeder feeder = new Feeder(hardwareMap, isRamen);
        Intake intake = new Intake(hardwareMap, isRamen);
        Shooter flywheel = new Shooter(hardwareMap, isRamen);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, isRamen);
        Hood hood = new Hood(hardwareMap, isRamen);
        Ramp ramp = new Ramp(hardwareMap, isRamen);
        Vision vision = new Vision(hardwareMap);
        FlowerMechanism flower = new FlowerMechanism(hardwareMap, isRamen);

        Follower follower = new Follower(
                new OTOSLocalizer(hardwareMap, Constants.localizerConfig),
                new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(Constants.foresightConfig)
        );
        waitForStart();

        ramp.setRampPosUp();

        boolean pedrodrive = false;
        while (opModeIsActive()) {
            vision.update();
            telemetry.addData("tx", vision.getTx());
            telemetry.addData("yaw", drive.getYaw());
            telemetry.addData("pipeline", vision.limelight.getStatus().getPipelineIndex());
            telemetry.addData("distance limelight", vision.getDistanceMeters());

            double lefty = yLimiter.calculate(gamepad1.left_stick_y);
            double leftx = xLimiter.calculate(gamepad1.left_stick_x);
            double rightx = turnLimiter.calculate(gamepad1.right_stick_x);

//            DrivePowers powers = ManualDrive.fieldCentric(
//                lefty,
//                leftx,
//                rightx,
//                follower.pose().heading()
//            );

//            if (pedrodrive) {
//                follower.manual(powers);
//                follower.update();
//            } else {
                drive.updateDrive(
                        (lefty > 0) ? -lefty * lefty : lefty * lefty,
                        (leftx > 0) ? leftx * leftx : -leftx * leftx,
                        (rightx > 0) ? rightx * rightx : -rightx * rightx
                );
//            }
//
//            if (gamepad1.startWasPressed()) {
//                pedrodrive = !pedrodrive;
//                powers = ManualDrive.fieldCentric(0, 0, 0, follower.pose().heading());
//                follower.manual(powers);
//                follower.update();
//
//            }

            if (gamepad1.y) {
                ramp.setRampPosUp();
            }
            if (gamepad1.a) {
                ramp.setRampPosDown();
            }
            if (gamepad1.b) {
                ramp.setRampZero();
            }

            telemetry.addData("test ramp pos", ramp.testPos);
            if (gamepad2.dpad_down) {
                flower.setFlowerPosUp();
            }
            if (gamepad2.dpad_up) {
                flower.setFlowerPosDown();
            }
            if (gamepad1.xWasPressed()) {
                drive.resetYaw();
            }
            if (gamepad1.leftBumperWasPressed()) {
                vision.aimClose();
                vision.update();
            }
            if (gamepad1.left_bumper) {
                drive.autoAim(vision.getTx());
            }
            if (gamepad1.rightBumperWasPressed()) {
                vision.aimFar();
                vision.update();
            }
            if (gamepad1.right_bumper) {
                drive.autoAim(vision.getTx());
            }
            if (gamepad2.left_trigger>0.1) {
                feeder.on();
                intake.on();
                feeder.reverse();
            }
            if (gamepad2.left_trigger<0.1) {
                feeder.feederOff();
                intake.off();
                feeder.gateoff();
            }
            if (gamepad2.right_trigger>0.1) {
                feeder.gateon();
                feeder.on();
            }
            if (gamepad2.right_trigger<0.1) {
                feeder.gateoff();
                feeder.feederOff();
            }
            if (gamepad2.left_bumper) {
                intake.reverseintake();
            }
            if (gamepad2.y) {
                flywheel.shootPollen();
                hood.pollenPos();
            }
            if (gamepad2.x) {
                flywheel.shootNectar();
                hood.nectarPos();
            }


            if (gamepad1.dpadUpWasPressed()) {
                ramp.upPos();
            }
            if (gamepad1.dpadDownWasPressed()) {
                ramp.downPos();
            }

            telemetry.addData("flywheel speed", flywheel.getFlywheelSpeed());
            telemetry.addData("hoodpos", "%.2f", hood.getHoodPos());
            telemetry.addData("target hood", "%.2f", hood.nectarPos);

            telemetry.addData("feeder speed", feeder.getFeederSpeed());
            telemetry.update();
        }
    }
}
