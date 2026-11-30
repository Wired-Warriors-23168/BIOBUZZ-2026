
package org.firstinspires.ftc.teamcode.OpModes.Other;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Subsystems.Vision;

import java.util.Arrays;
import java.util.Locale;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * FTC Dashboard shot-map tuner: every 0.25m, from 0.50m through 5.00m.
 * Uses DIRECT addConfigVariable registration because automatic @Config
 * updates did not work reliably on this team's Robot Controller.
 *
 * Uses the unified POI and one Limelight pipeline for each alliance.
 * Defaults to the calibrated ground distance from Vision.getDistanceMeters().
 * Set BlueAlliance in Dashboard before tuning.
 */
@TeleOp(name = "Shot Map Tuner POI")
public class ShotMapTuner extends LinearOpMode {

    // CHANGE THESE TO THE MOTOR/SERVO NAMES IN YOUR ROBOT CONFIGURATION.
    private static final String FLYWHEEL_NAME = "flywheel";
    private static final String HOOD_NAME = "hood";

    private static final double MIN_DISTANCE_M = 0.2;
    private static final double MAX_DISTANCE_M = 1.25;
    private static final double STEP_M = 0.35;

    // Filtering is only used for shot-point selection; raw vision is preserved
    // and shown separately for diagnosing any underlying measurement issues.
    private static final double DISTANCE_FILTER_ALPHA = 0.25;
    private static final double SHOT_POINT_HYSTERESIS_M = 0.04;
    private static final int POINTS = (int) Math.round(
            (MAX_DISTANCE_M - MIN_DISTANCE_M) / STEP_M) + 1;

    private final double[] flywheelTPS = new double[POINTS];
    private final double[] hoodPosition = new double[POINTS];
    private final Object mapLock = new Object();

    private volatile boolean enableShooter = false;
    private volatile boolean useLimelight = true;
    private volatile boolean use3DDistance = false;
    private volatile double manualDistanceMeters = 1.50;
    private volatile int targetTagId = -1;
    // -1=auto, 30/34 red cells, 38/42 blue cells.
    private volatile int preferredClusterBase = -1;
    private volatile boolean blueAlliance = false;
    private volatile boolean exportMap = false;

    private static double clamp(double v, double low, double high) {
        return Math.max(low, Math.min(high, v));
    }

    private <T> void addSetting(FtcDashboard dashboard,
                                String category,
                                String name,
                                Supplier<T> getter,
                                Consumer<T> setter) {
        dashboard.addConfigVariable(category, name, new ValueProvider<T>() {
            @Override public T get() { return getter.get(); }
            @Override public void set(T value) { setter.accept(value); }
        });
    }

    private void registerDashboard(FtcDashboard dashboard) {
        addSetting(dashboard, "SHOT_MAP_CONTROL", "EnableShooter",
                () -> enableShooter, v -> enableShooter = v != null && v);
        addSetting(dashboard, "SHOT_MAP_CONTROL", "UseLimelight",
                () -> useLimelight, v -> useLimelight = v != null && v);
        addSetting(dashboard, "SHOT_MAP_CONTROL", "Use3DDistance",
                () -> use3DDistance, v -> use3DDistance = v != null && v);
        addSetting(dashboard, "SHOT_MAP_CONTROL", "ManualDistanceMeters",
                () -> manualDistanceMeters,
                v -> { if (v != null && Double.isFinite(v)) manualDistanceMeters = v; });
        addSetting(dashboard, "SHOT_MAP_CONTROL", "TargetTagID",
                () -> targetTagId, v -> { if (v != null) targetTagId = v; });
        addSetting(dashboard, "SHOT_MAP_CONTROL", "PreferredClusterBase",
                () -> preferredClusterBase,
                v -> { if (v != null) preferredClusterBase = v; });
        addSetting(dashboard, "SHOT_MAP_CONTROL", "BlueAlliance",
                () -> blueAlliance,
                v -> blueAlliance = v != null && v);
        addSetting(dashboard, "SHOT_MAP_CONTROL", "ExportMapToLogcat",
                () -> exportMap, v -> exportMap = v != null && v);

        for (int n = 0; n < POINTS; n++) {
            final int index = n;
            double distance = MIN_DISTANCE_M + n * STEP_M;
            String prefix = String.format(Locale.US, "D%.2fm_", distance)
                    .replace('.', '_');

            addSetting(dashboard, "SHOT_MAP_025_M", prefix + "FlywheelTPS",
                    () -> {
                        synchronized (mapLock) { return flywheelTPS[index]; }
                    },
                    v -> {
                        if (v != null && Double.isFinite(v)) {
                            synchronized (mapLock) {
                                flywheelTPS[index] = Math.max(0.0, v);
                            }
                        }
                    });

            addSetting(dashboard, "SHOT_MAP_025_M", prefix + "Hood",
                    () -> {
                        synchronized (mapLock) { return hoodPosition[index]; }
                    },
                    v -> {
                        if (v != null && Double.isFinite(v)) {
                            synchronized (mapLock) {
                                hoodPosition[index] = clamp(v, 0.0, 1.0);
                            }
                        }
                    });
        }
    }

    private int getPointIndex(double distanceMeters) {
        if (!Double.isFinite(distanceMeters) ||
                distanceMeters < MIN_DISTANCE_M - STEP_M / 2.0 ||
                distanceMeters > MAX_DISTANCE_M + STEP_M / 2.0) return -1;
        int index = (int) Math.round((distanceMeters - MIN_DISTANCE_M) / STEP_M);
        return Math.max(0, Math.min(POINTS - 1, index));
    }

    // Keep an already selected 0.25 m point until the filtered distance
    // has crossed the midpoint by an additional 4 cm. This prevents
    // alternating between neighboring points near the threshold.
    private int getStablePointIndex(double meters, int previousIndex) {
        int nearest = getPointIndex(meters);
        if (nearest < 0) return -1;
        if (previousIndex < 0 || previousIndex >= POINTS) return nearest;

        int index = previousIndex;
        while (index < POINTS - 1 &&
                meters > MIN_DISTANCE_M + (index + 0.5) * STEP_M
                        + SHOT_POINT_HYSTERESIS_M) {
            index++;
        }
        while (index > 0 &&
                meters < MIN_DISTANCE_M + (index - 0.5) * STEP_M
                        - SHOT_POINT_HYSTERESIS_M) {
            index--;
        }
        return index;
    }

    private void exportShotMap() {
        RobotLog.ii("SHOT_MAP", "// {distanceMeters, flywheelTicksPerSecond, hoodServoPosition}");
        RobotLog.ii("SHOT_MAP", "double[][] SHOT_MAP = {");
        synchronized (mapLock) {
            for (int n = 0; n < POINTS; n++) {
                double distance = MIN_DISTANCE_M + n * STEP_M;
                RobotLog.ii("SHOT_MAP", String.format(Locale.US,
                        "    {%.2f, %.2f, %.4f},",
                        distance, flywheelTPS[n], hoodPosition[n]));
            }
        }
        RobotLog.ii("SHOT_MAP", "};");
    }

    @Override
    public void runOpMode() {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        Servo hood = hardwareMap.get(Servo.class, HOOD_NAME);
        Vision vision = new Vision(hardwareMap);
        // Vision.selectAlliance() switches pipelines unconditionally.
        // Initialize it once, not on every update loop.
        vision.selectAlliance(blueAlliance);

        flywheel.setPower(0.0);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Arrays.fill(flywheelTPS, 0.0);  // all shot speeds start disabled
        Arrays.fill(hoodPosition, 0.5); // SET TO A KNOWN SAFE HOOD POSITION

        FtcDashboard dashboard = FtcDashboard.getInstance();
        registerDashboard(dashboard);
        telemetry.addLine("Verify red/blue Limelight pipeline slots before tuning!");
        telemetry.addLine("Shot map ready; shooter disabled by default");
        telemetry.update();

        boolean lastAlliance = blueAlliance;
        boolean last3DMode = use3DDistance;
        boolean lastUseLimelight = useLimelight;

        double lastFrameTimestamp = Double.NaN;
        double filteredMeters = Double.NaN;
        int lastVisionCluster = -1;
        int stablePointIndex = -1;
        try {
            waitForStart();
            while (opModeIsActive()) {
                // Changing alliance or distance mode requires re-enabling shooter.
                boolean selectedBlue = blueAlliance;
                boolean distance3D = use3DDistance;
                boolean allianceChanged = selectedBlue != lastAlliance;
                boolean distanceSourceChanged =
                        distance3D != last3DMode || useLimelight != lastUseLimelight;
                if (allianceChanged || distanceSourceChanged) {
                    enableShooter = false;
                    flywheel.setPower(0.0);
                    if (allianceChanged) {
                        vision.selectAlliance(selectedBlue);
                    }
                    lastAlliance = selectedBlue;
                    last3DMode = distance3D;
                    lastUseLimelight = useLimelight;
                    filteredMeters = Double.NaN;
                    lastFrameTimestamp = Double.NaN;
                    lastVisionCluster = -1;
                    stablePointIndex = -1;
                }

                vision.setTargetTagId(targetTagId);
                vision.setPreferredClusterBase(preferredClusterBase);
                vision.update();

                // Always display raw horizontal (TeleOp-equivalent) and 3D
                // ranges so an incorrect distance mode is immediately visible.
                double rawGroundMeters = vision.getDistanceMeters();
                double raw3DMeters = vision.getPoi3DDistanceMeters();
                double measuredMeters = distance3D
                        ? raw3DMeters : rawGroundMeters;

                // Only filter NEW Limelight frames, not repeated reads of the
                // same image. Never mix different hive cells in one filter.
                if (vision.hasTarget() && Double.isFinite(measuredMeters)) {
                    double timestamp = vision.getFrameTimestamp();
                    int cluster = vision.getSelectedClusterBase();
                    boolean newFrame = Double.isFinite(timestamp) &&
                            (!Double.isFinite(lastFrameTimestamp)
                                    || timestamp != lastFrameTimestamp);
                    boolean newCell = cluster != lastVisionCluster;
                    if (newCell || !Double.isFinite(filteredMeters)) {
                        filteredMeters = measuredMeters;
                        lastVisionCluster = cluster;
                        lastFrameTimestamp = timestamp;
                        stablePointIndex = -1;
                    } else if (newFrame) {
                        filteredMeters += DISTANCE_FILTER_ALPHA *
                                (measuredMeters - filteredMeters);
                        lastFrameTimestamp = timestamp;
                    }
                } else {
                    filteredMeters = Double.NaN;
                    lastFrameTimestamp = Double.NaN;
                    lastVisionCluster = -1;
                    stablePointIndex = -1;
                }

                double chosenMeters = useLimelight
                        ? filteredMeters : manualDistanceMeters;
                int index = useLimelight
                        ? getStablePointIndex(chosenMeters, stablePointIndex)
                        : getPointIndex(chosenMeters);
                stablePointIndex = index;

                double requestedTPS = 0.0;
                double requestedHood = Double.NaN;
                double pointMeters = Double.NaN;
                if (index >= 0) {
                    pointMeters = MIN_DISTANCE_M + index * STEP_M;
                    synchronized (mapLock) {
                        requestedTPS = flywheelTPS[index];
                        requestedHood = hoodPosition[index];
                    }
                }

                boolean active = enableShooter && index >= 0 && requestedTPS > 0;
                if (active) {
                    flywheel.setVelocity(requestedTPS);
                    hood.setPosition(requestedHood);
                } else {
                    flywheel.setPower(0.0);
                }

                double actualTPS = flywheel.getVelocity();
                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Shooter Enabled", active);
                packet.put("Target Flywheel TPS", active ? requestedTPS : 0.0);
                packet.put("Actual Flywheel TPS", actualTPS);
                packet.put("Profile", vision.getSelectedProfileName());
                packet.put("Expected LL Slot", vision.getSelectedPipelineSlot());
                packet.put("Reported LL Slot", vision.getResultPipelineSlot());
                packet.put("Detected Tag ID", vision.getDetectedTagId());
                packet.put("Selected Cluster Base", vision.getSelectedClusterBase());
                packet.put("Tags Used", vision.getUsedTagCount());
                if (vision.hasTarget()) {
                    packet.put("Corrected POI Tx deg", vision.getTx());
                    packet.put("Limelight Pipeline Tx deg", vision.getPipelineTx());
                }
                // A missing tag returns NaN: do not send non-finite JSON values.
                if (Double.isFinite(vision.getDistanceMeters())) {
                    packet.put("POI Horizontal m", vision.getDistanceMeters());
                }
                if (Double.isFinite(vision.getPoi3DDistanceMeters())) {
                    packet.put("POI 3D m", vision.getPoi3DDistanceMeters());
                }
                if (Double.isFinite(vision.getTagCenterDistanceMeters())) {
                    // This older diagnostic is camera-XZ, not true floor distance.
                    packet.put("Tag Center Camera XZ m", vision.getTagCenterDistanceMeters());
                }
                packet.put("Using 3D Distance", distance3D);
                packet.put("Distance Source", useLimelight ? "LIMELIGHT" : "MANUAL");
                packet.put("Vision Status", vision.getVisionStatus());
                if (Double.isFinite(rawGroundMeters)) {
                    packet.put("Raw Ground m (same as TeleOp)", rawGroundMeters);
                }
                if (Double.isFinite(filteredMeters)) {
                    packet.put("Filtered Distance m", filteredMeters);
                }
                packet.put("Distance Method", vision.getDistanceMethod());
                packet.put("Camera-POI Height m", vision.getCameraToPoiHeightMeters());
                if (Double.isFinite(chosenMeters)) {
                    packet.put("Selected Distance m", chosenMeters);
                }
                if (index >= 0) {
                    packet.put("Shot Map Point m", pointMeters);
                    packet.put("Hood Position", requestedHood);
                }
                dashboard.sendTelemetryPacket(packet);

                telemetry.addData("Profile", vision.getSelectedProfileName());
                telemetry.addData("LL Slot expected/actual", "%d / %d",
                        vision.getSelectedPipelineSlot(), vision.getResultPipelineSlot());
                telemetry.addData("Tag ID", vision.getDetectedTagId());
                telemetry.addData("Cluster / Tags", "%d / %d",
                        vision.getSelectedClusterBase(), vision.getUsedTagCount());
                telemetry.addData("Corrected Tx", vision.hasTarget() ? vision.getTx() : "NO TAG");
                telemetry.addData("Raw Ground m (TeleOp)", rawGroundMeters);
                telemetry.addData("Filtered Distance m", filteredMeters);
                telemetry.addData("Distance Source", useLimelight ? "LIMELIGHT" : "MANUAL");
                telemetry.addData("Using 3D Distance", distance3D);
                telemetry.addData("Vision Status", vision.getVisionStatus());
                telemetry.addData("Frame Age ms", "%.0f", vision.getFrameAgeMs());
                telemetry.addData("POI 3D m", vision.getPoi3DDistanceMeters());
                telemetry.addData("Tag Center Camera XZ m", vision.getTagCenterDistanceMeters());
                telemetry.addData("Distance Method", vision.getDistanceMethod());
                telemetry.addData("Camera-POI Height m", "%.3f",
                        vision.getCameraToPoiHeightMeters());
                telemetry.addData("Selected Shot Point m", Double.isFinite(pointMeters)
                        ? String.format(Locale.US, "%.2f", pointMeters)
                        : "NO VALID DISTANCE");
                telemetry.addData("Shooter Enabled", active);
                telemetry.addData("Target TPS", active ? requestedTPS : 0.0);
                telemetry.addData("Actual TPS", actualTPS);
                telemetry.update();

                if (exportMap) {
                    exportMap = false;
                    exportShotMap();
                }
                sleep(20);
            }
        } finally {
            enableShooter = false;
            flywheel.setPower(0.0);
            vision.limelight.stop();
        }
    }
}
