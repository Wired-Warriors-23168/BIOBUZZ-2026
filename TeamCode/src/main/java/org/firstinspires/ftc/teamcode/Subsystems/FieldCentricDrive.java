package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Manual field-centric mecanum and hybrid pose/Limelight aiming. */
public class FieldCentricDrive {

    private final DcMotorEx frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive;
    private final IMU imu;

    // Same units as the old controller: output motor command per degree of error.
    public double kP = 0.025;
    public double kD = 0.00; // motor command per degree/second of yaw rate
    public double maxAimPower = 0.75;
    public double aimToleranceDegrees = 1.0;
    public double maxWheelSpeed = 1600;

    // How long to keep the last vision heading after losing the camera target.
    private static final long VISION_HOLD_NS = 300_000_000L;
    private static final double MAX_FRAME_AGE_MS = 350.0;

    // Local monotonic timestamps; do not compare directly with LL camera timestamps.
    private static final int HISTORY_LENGTH = 100;
    private final long[] yawTimes = new long[HISTORY_LENGTH];
    private final double[] yawAngles = new double[HISTORY_LENGTH];
    private int historySize = 0;
    private int historyNext = 0;

    private double targetYawRadians = Double.NaN;
    private double previousFrameTimestamp = Double.NaN;
    private long lastVisionNs = Long.MIN_VALUE;
    private boolean hasVisionLock = false;
    private String aimSource = "INACTIVE";
    private double aimErrorDegrees = 0;

    private double previousYawRadians = Double.NaN;
    private long previousYawNanos = 0;
    private double angularRateDegreesPerSecond = 0;

    private double frontLeftSpeed, frontRightSpeed, backLeftSpeed, backRightSpeed;

    public FieldCentricDrive(HardwareMap hwMap, boolean isRamen) {
        frontLeftDrive = hwMap.get(DcMotorEx.class, "front_left_drive");
        backLeftDrive = hwMap.get(DcMotorEx.class, "back_left_drive");
        frontRightDrive = hwMap.get(DcMotorEx.class, "front_right_drive");
        backRightDrive = hwMap.get(DcMotorEx.class, "back_right_drive");

        for (DcMotorEx motor : new DcMotorEx[]{
                frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Both branches of your original constructor used these same directions.
        frontLeftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightDrive.setDirection(DcMotorSimple.Direction.REVERSE);

        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        imu.initialize(new IMU.Parameters(orientation));
    }

    public FieldCentricDrive(HardwareMap hwMap) {
        this(hwMap, true);
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static double clamp(double value, double lower, double upper) {
        return Math.max(lower, Math.min(upper, value));
    }

    public double getYawRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public double getYaw() {
        return Math.toDegrees(getYawRadians());
    }

    /** Call once per TeleOp loop, including while driving manually. */
    public void sampleYaw() {
        long now = System.nanoTime();
        double yaw = getYawRadians();

        if (Double.isFinite(previousYawRadians) && previousYawNanos != 0) {
            double dt = (now - previousYawNanos) / 1e9;
            if (dt > 0.002 && dt < 0.25) {
                angularRateDegreesPerSecond = Math.toDegrees(
                        wrap(yaw - previousYawRadians) / dt);
            }
        }
        previousYawRadians = yaw;
        previousYawNanos = now;

        yawTimes[historyNext] = now;
        yawAngles[historyNext] = yaw;
        historyNext = (historyNext + 1) % HISTORY_LENGTH;
        historySize = Math.min(historySize + 1, HISTORY_LENGTH);
    }

    /** IMU yaw nearest to the approximate image capture instant. */
    private double yawAtNanos(long captureNanos) {
        if (historySize == 0) return getYawRadians();

        int first = (historyNext - historySize + HISTORY_LENGTH) % HISTORY_LENGTH;
        long beforeTime = yawTimes[first];
        double beforeAngle = yawAngles[first];
        if (captureNanos <= beforeTime) return beforeAngle;

        for (int j = 1; j < historySize; j++) {
            int index = (first + j) % HISTORY_LENGTH;
            long afterTime = yawTimes[index];
            double afterAngle = yawAngles[index];
            if (captureNanos <= afterTime) {
                double fraction = (double)(captureNanos - beforeTime) /
                        (double)(afterTime - beforeTime);
                return wrap(beforeAngle + fraction * wrap(afterAngle - beforeAngle));
            }
            beforeTime = afterTime;
            beforeAngle = afterAngle;
        }
        return beforeAngle;
    }

    public void resetAutoAim() {
        hasVisionLock = false;
        previousFrameTimestamp = Double.NaN;
        lastVisionNs = Long.MIN_VALUE;
        targetYawRadians = Double.NaN;
        aimSource = "INACTIVE";
        aimErrorDegrees = 0;
    }

    public void resetYaw() {
        imu.resetYaw();
        historySize = 0;
        historyNext = 0;
        previousYawRadians = Double.NaN;
        previousYawNanos = 0;
        angularRateDegreesPerSecond = 0;
        resetAutoAim();
    }

    public String getAimSource() { return aimSource; }
    public double getAimErrorDegrees() { return aimErrorDegrees; }
    public double getTargetYawDegrees() { return Math.toDegrees(targetYawRadians); }

    /**
     * Heading hold using the IMU. Before tags, use POSE only if the goal
     * coordinates and robot's field pose have been initialized correctly.
     * Vision.getTx() is corrected POI error in DEGREES, positive right.
     */
    public void autoAim(Vision vision, Pose robotPose,
                        double goalXInches, double goalYInches) {
        long now = System.nanoTime();
        double yaw = getYawRadians();

        boolean hasPoseTarget = robotPose != null &&
                Double.isFinite(robotPose.x()) && Double.isFinite(robotPose.y()) &&
                Double.isFinite(robotPose.heading()) &&
                Double.isFinite(goalXInches) && Double.isFinite(goalYInches) &&
                Math.hypot(goalXInches - robotPose.x(),
                           goalYInches - robotPose.y()) > 1.0;

        // Map a field-frame heading error into the independent IMU yaw frame.
        double poseTargetYaw = Double.NaN;
        if (hasPoseTarget) {
            double goalHeading = Math.atan2(goalYInches - robotPose.y(),
                                            goalXInches - robotPose.x());
            double poseHeadingError = -wrap(goalHeading - robotPose.heading());
            poseTargetYaw = wrap(yaw + poseHeadingError);
        }

        double timestamp = vision.getFrameTimestamp();
        double ageMs = vision.getFrameAgeMs();
        boolean newFrame = vision.hasTarget() && Double.isFinite(timestamp) &&
                (!Double.isFinite(previousFrameTimestamp) ||
                 timestamp != previousFrameTimestamp);

        if (newFrame && Double.isFinite(ageMs) && ageMs >= 0 &&
                ageMs <= MAX_FRAME_AGE_MS) {
            previousFrameTimestamp = timestamp;

            // getTimestamp() is Limelight-local: only used to identify new frames.
            // Use locally measured age and locally recorded yaw for compensation.
            long approximateCaptureTime = now - (long)(ageMs * 1_000_000.0);
            double captureYaw = yawAtNanos(approximateCaptureTime);

            // Your old -tx correction is preserved: positive tx means turn right.
            targetYawRadians = wrap(captureYaw - Math.toRadians(vision.getTx()));
            hasVisionLock = true;
            lastVisionNs = now;
        }

        if (hasVisionLock && now - lastVisionNs <= VISION_HOLD_NS) {
            aimSource = newFrame ? "VISION" : "VISION HOLD";
        } else if (hasPoseTarget) {
            hasVisionLock = false;
            targetYawRadians = poseTargetYaw;
            aimSource = "POSE";
        } else {
            hasVisionLock = false;
            targetYawRadians = Double.NaN;
            aimErrorDegrees = 0;
            aimSource = "NO POSE / NO TAG";
            driveRobotCentric(0, 0, 0);
            return;
        }

        aimErrorDegrees = Math.toDegrees(wrap(targetYawRadians - yaw));
        double rotate = kP * aimErrorDegrees -
                kD * angularRateDegreesPerSecond;

        if (Math.abs(aimErrorDegrees) <= aimToleranceDegrees &&
                Math.abs(angularRateDegreesPerSecond) < 8.0) {
            rotate = 0.0;
        }
        rotate = clamp(rotate, -maxAimPower, maxAimPower);
        driveRobotCentric(0, 0, rotate);
    }

    public void driveFieldCentric(double forward, double right, double rotate) {
        double theta = Math.atan2(forward, right);
        double magnitude = Math.hypot(right, forward);
        theta = wrap(theta - getYawRadians());
        driveRobotCentric(magnitude * Math.sin(theta),
                magnitude * Math.cos(theta), rotate);
    }

    public void driveRobotCentric(double forward, double right, double rotate) {
        double fl = forward + right + rotate;
        double fr = forward - right - rotate;
        double bl = forward - right + rotate;
        double br = forward + right - rotate;

        double denom = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                         Math.max(Math.abs(bl), Math.abs(br))));
        frontLeftSpeed = maxWheelSpeed * fl / denom;
        frontRightSpeed = maxWheelSpeed * fr / denom;
        backLeftSpeed = maxWheelSpeed * bl / denom;
        backRightSpeed = maxWheelSpeed * br / denom;

        frontLeftDrive.setVelocity(frontLeftSpeed);
        frontRightDrive.setVelocity(frontRightSpeed);
        backLeftDrive.setVelocity(backLeftSpeed);
        backRightDrive.setVelocity(backRightSpeed);
    }

    public double[] getVelocities() {
        return new double[]{frontLeftDrive.getVelocity(), frontRightDrive.getVelocity(),
                backLeftDrive.getVelocity(), backRightDrive.getVelocity()};
    }

    public double[] getTargetVelocities() {
        return new double[]{frontLeftSpeed, frontRightSpeed,
                backLeftSpeed, backRightSpeed};
    }
}
