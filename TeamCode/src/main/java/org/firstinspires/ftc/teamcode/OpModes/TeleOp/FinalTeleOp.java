package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.SlewRateLimiter;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Ramp;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerMechanism;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.Subsystems.LEDs;

@TeleOp(name = "FinalTeleOp", group = "Linear OpMode")
public class FinalTeleOp extends LinearOpMode {

    private final boolean isRamen = true;
    private static final boolean isBlue = true;


    // Pedro field coordinates are in inches; heading is in degrees.
    private static final double START_X_IN = 70.75;
    private static final double START_Y_IN = 141.5 - 9.0;
    private static final double START_HEADING_DEG = 270;

    // Always aim toward the center of the field when using pose.
    // Same location for both alliances; vision still corrects to the POI.
    private static final double FIELD_CENTER_X_IN = 70.75;
    private static final double FIELD_CENTER_Y_IN = 70.75;

    // Choose RED or BLUE before starting the match.

    private final SlewRateLimiter turnLimiter = new SlewRateLimiter(100.0);
    private final SlewRateLimiter xLimiter = new SlewRateLimiter(100.0);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(100.0);

    @Override
    public void runOpMode() {
        Feeder feeder = new Feeder(hardwareMap, isRamen);
        Intake intake = new Intake(hardwareMap, isRamen);
        Shooter flywheel = new Shooter(hardwareMap, isRamen);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, isRamen);
        Hood hood = new Hood(hardwareMap, isRamen);
        Ramp ramp = new Ramp(hardwareMap, isRamen);
        Vision vision = new Vision(hardwareMap);
        LEDs leds = new LEDs(hardwareMap, vision);
        vision.selectAlliance(isBlue);
        FlowerMechanism flower = new FlowerMechanism(hardwareMap, isRamen);

        // Only use Pedro's OTOS localizer for pose. Do not call follower.update()
        // on a separate Mecanum follower while FieldCentricDrive controls motors.
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(new Pose(START_X_IN, START_Y_IN,
                Math.toRadians(START_HEADING_DEG)));

        boolean wasAiming = false;
        telemetry.addData("Pose aim point (in)", "(70.75, 70.75)");
        telemetry.addLine("Hold gamepad1 LB or RB for the same auto aim target");
        telemetry.update();
        waitForStart();

        ramp.setRampPosUp();

        boolean isFlowerUp = false;
        try {
            while (opModeIsActive()) {

                // Maintain a fast yaw history for delayed vision measurements.
                drive.sampleYaw();
                localizer.update();

                vision.update();
                leds.update();

                double groundDistance = vision.getDistanceMeters();
                boolean validDistance = vision.hasTarget() && Double.isFinite(groundDistance);
                double distance = validDistance ? groundDistance : 1.0;
                flywheel.shotmapSpeed(distance);

                if (isFlowerUp) {
                    hood.pollenPos();
                } else {
                    hood.shotmapHood(distance);
                }
                // Both bumpers now aim at exactly the same POI.
                // Always have exactly ONE command path writing wheel velocities.
                boolean aiming = gamepad1.left_bumper;
                if (aiming && !wasAiming) drive.resetAutoAim();
                if (aiming) {
                    // Use OTOS pose until a valid AprilTag is acquired.
                    // Vision then refines the target heading.
                    drive.autoAim(vision, localizer.pose(),
                            FIELD_CENTER_X_IN, FIELD_CENTER_Y_IN);
                } else {
                    if (wasAiming) drive.resetAutoAim();

                    double leftY = yLimiter.calculate(gamepad1.left_stick_y);
                    double leftX = xLimiter.calculate(gamepad1.left_stick_x);
                    double rightX = turnLimiter.calculate(gamepad1.right_stick_x);
                    double forward = leftY > 0 ? -leftY * leftY : leftY * leftY;
                    double right = leftX > 0 ? leftX * leftX : -leftX * leftX;
                    double rotate = rightX > 0 ? rightX * rightX : -rightX * rightX;
                    if (gamepad1.right_bumper) {
                        drive.driveFieldCentric(forward / 2.0, right / 2.0, rotate / 4.0);
                    } else {
                        drive.driveFieldCentric(forward, right, rotate);
                    }

                }
                wasAiming = aiming;

                if (gamepad1.backWasPressed()) {
                    drive.resetYaw();
                }

                if (gamepad1.y) ramp.setRampPosUp();
                if (gamepad1.a) ramp.setRampPosDown();
                if (gamepad1.bWasPressed()) {
                    ramp.setRampZero();
                }
                if (gamepad1.bWasReleased()){
                    ramp.setRampPosUp();
                }


                if (gamepad2.dpad_down) {
                    flower.setFlowerPosUp();
                    isFlowerUp = false;
                }
                if (gamepad2.dpad_up) {
                    flower.setFlowerPosDown();
                    isFlowerUp = true;
                }

                if (gamepad2.left_trigger > 0.1) {
                    feeder.on();
                    intake.on();
                    feeder.reverse();
                }
                if (gamepad2.left_trigger < 0.1) {
                    feeder.feederOff();
                    intake.off();
                    feeder.gateoff();
                }
                if (gamepad2.right_trigger > 0.1) {
                    feeder.gateon();
                    feeder.on();
                }
                if (gamepad2.right_trigger < 0.1) {
                    feeder.gateoff();
                    feeder.feederOff();
                }
                if (gamepad2.left_bumper) intake.reverseintake();
                if (gamepad2.y) {
                    flywheel.shootPollen();
                    hood.pollenPos();
                }
                if (gamepad2.x) {
                    flywheel.shootNectar();
                    hood.nectarPos();
                }
                if (gamepad1.dpadUpWasPressed())
                    flywheel.updateFlywheelSpeedUp();
                if (gamepad1.dpadDownWasPressed())
                    flywheel.updateFlywheelSpeedDown();


                telemetry.addData("Aim source", drive.getAimSource());
                telemetry.addData("Aim error deg", "%.2f", drive.getAimErrorDegrees());
                telemetry.addData("Target yaw deg", "%.2f", drive.getTargetYawDegrees());
                telemetry.addData("IMU yaw deg", "%.2f", drive.getYaw());
                telemetry.addData("Vision tx deg", "%.2f", vision.getTx());
                telemetry.addData("Valid tag", vision.hasTarget());
                telemetry.addData("Frame age ms", "%.1f", vision.getFrameAgeMs());
                telemetry.addData("Pipeline slot", vision.getResultPipelineSlot());
                telemetry.addData("Hive distance m", "%.2f", vision.getDistanceMeters());
                telemetry.addData("OTOS X", "%.1f", localizer.pose().x());
                telemetry.addData("OTOS Y", "%.1f", localizer.pose().y());
                telemetry.addData("OTOS heading", "%.1f",
                        Math.toDegrees(localizer.pose().heading()));
                telemetry.addData("Test ramp pos", ramp.testPos);
                telemetry.addData("Flywheel speed", flywheel.getFlywheelSpeed());
                telemetry.addData("Hood pos", "%.2f", hood.getHoodPos());
                telemetry.addData("Target hood", "%.2f", hood.nectarPos);
                telemetry.addData("Feeder speed", feeder.getFeederSpeed());
                telemetry.addData("Aim Aligned", leds.isAligned());
                telemetry.addData("Aim Error", vision.getTx());
                telemetry.addData("Target Detected", vision.hasTarget());
                telemetry.update();
            }
        } finally {
            drive.driveRobotCentric(0, 0, 0);
            vision.limelight.stop();
        }
    }
}
