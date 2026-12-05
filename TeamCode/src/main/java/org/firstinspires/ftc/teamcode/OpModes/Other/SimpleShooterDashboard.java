package org.firstinspires.ftc.teamcode.OpModes.Other;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.LEDs;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;

@TeleOp(name = "Simple Shooter Dashboard", group = "Testing")
public class SimpleShooterDashboard extends LinearOpMode {

    // Match these to the names in the FTC Robot Configuration.
    private static final String FLYWHEEL_NAME = "flywheel";
    private static final String HOOD_NAME = "hood";

    // FTC Dashboard live settings. Velocity is in encoder ticks per second.
    private volatile double flywheelTPS = 0.0;
    private volatile double hoodPosition = 0.5;
    private  volatile double hoodDownPos = 0.32;

    private boolean isRamen = false;
    private volatile boolean blueAlliance = false;

    @Override
    public void runOpMode() {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        Servo hood = hardwareMap.get(Servo.class, HOOD_NAME);
        Vision vision = new Vision(hardwareMap);
        FtcDashboard dashboard = FtcDashboard.getInstance();

        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, isRamen);
        Feeder feeder = new Feeder(hardwareMap, isRamen);
        Intake intake = new Intake(hardwareMap, isRamen);
        LEDs leds = new LEDs(hardwareMap, vision);


        flywheel.setPower(0);
        flywheel.setDirection(DcMotorEx.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setVelocityPIDFCoefficients(100, 0, 0, 17.8);
        hoodPosition = hood.getPosition();  // Don't jump to a preset on initialization.

        // Direct registration, instead of @Config, so values update live.
        dashboard.addConfigVariable("SIMPLE_SHOOTER", "FlywheelTPS", new ValueProvider<Double>() {
            @Override public Double get() { return flywheelTPS; }
            @Override public void set(Double value) {
                if (value != null && Double.isFinite(value)) {
                    flywheelTPS = Math.max(0.0, value);
                }
            }
        });

        dashboard.addConfigVariable("SIMPLE_SHOOTER", "HoodPosition", new ValueProvider<Double>() {
            @Override public Double get() { return hoodPosition; }
            @Override public void set(Double value) {
                if (value != null && Double.isFinite(value)) {
                    hoodPosition = Math.max(0.0, Math.min(1.0, value));
                }
            }
        });

        dashboard.addConfigVariable("SIMPLE_SHOOTER", "BlueAlliance", new ValueProvider<Boolean>() {
            @Override public Boolean get() { return blueAlliance; }
            @Override public void set(Boolean value) {
                if (value != null) blueAlliance = value;
            }
        });

        vision.selectAlliance(blueAlliance);
        boolean lastBlueAlliance = blueAlliance;

        telemetry.addLine("Shooter starts stopped. Tune in Dashboard > SIMPLE_SHOOTER.");
        telemetry.update();

        try {
            waitForStart();
            while (opModeIsActive()) {

                double leftY = gamepad1.left_stick_y;
                double leftX = gamepad1.left_stick_x;
                double rightX = gamepad1.right_stick_x;
                double forward = leftY > 0 ? -leftY * leftY : leftY * leftY;
                double right = leftX > 0 ? leftX * leftX : -leftX * leftX;
                double rotate = rightX > 0 ? rightX * rightX : -rightX * rightX;
                drive.driveRobotCentric(forward, right, rotate);


                if (gamepad1.left_trigger > 0.1) {
                    feeder.on();
                    intake.on();
                    feeder.reverse();
                }
                if (gamepad1.left_trigger < 0.1) {
                    feeder.feederOff();
                    intake.off();
                    feeder.gateoff();
                }
                if (gamepad1.right_trigger > 0.1) {
                    feeder.gateon();
                    feeder.on();
                }
                if (gamepad1.right_trigger < 0.1) {
                    feeder.gateoff();
                    feeder.feederOff();
                }

                if (blueAlliance != lastBlueAlliance) {
                    vision.selectAlliance(blueAlliance);
                    lastBlueAlliance = blueAlliance;
                }
                vision.update();
                leds.update();

                double targetTPS = flywheelTPS;
                double targetHood = hoodDownPos + hoodPosition;
                flywheel.setVelocity(targetTPS);
                hood.setPosition(targetHood);

                double groundDistance = vision.getDistanceMeters();
                boolean validDistance = vision.hasTarget() && Double.isFinite(groundDistance);

                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Flywheel Target TPS", targetTPS);
                packet.put("Flywheel Actual TPS", flywheel.getVelocity());
                packet.put("Hood Position", targetHood);
                packet.put("Hive Ground Distance (m)", validDistance ? groundDistance : "NO VALID TAG");
                packet.put("Tag ID", vision.getDetectedTagId());
                packet.put("Cell Base", vision.getSelectedClusterBase());
                packet.put("Distance Method", vision.getDistanceMethod());
                packet.put("Alliance", blueAlliance ? "BLUE" : "RED");
                dashboard.sendTelemetryPacket(packet);

                telemetry.addData("Hive distance (m)", validDistance ? groundDistance : "NO VALID TAG");
                telemetry.addData("Flywheel target / actual TPS", "%.0f / %.0f",
                        targetTPS, flywheel.getVelocity());
                telemetry.addData("Hood position", "%.3f", targetHood);
                telemetry.addData("Tag ID", vision.getDetectedTagId());
                telemetry.update();

                sleep(20);
            }
        } finally {
            flywheel.setPower(0);
            vision.limelight.stop();
        }
    }
}
