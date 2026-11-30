package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.ValueProvider;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;
import java.util.function.Supplier;
import java.util.function.Consumer;

/**
 * Single-POI BIOBUZZ aiming. Any one of 8 alliance tags can contribute.
 * Four-tag cell bases are RED: 30/34, BLUE: 38/42.
 * Every cell uses its FIRST tag (30, 34, 38 or 42) as the POI anchor.
 * The ONE shared Forward/Right/Up POI is adjusted relative to that anchor.
 *
 * Multiple detected tags on ONE cell are averaged. Different cells are
 * never mixed because the hive can tilt between cells.
 *
 * Limelight pipeline POI offsets should be zero; this code performs
 * all target-space POI transformations. Verify the physical aim point.
 */
public class Vision {

    public final Limelight3A limelight;

    // Use one physical Limelight pipeline per alliance.
    // These slots match the previous Red Close / Blue Close slots.
    // Confirm the red slot detects 30-37 and the blue slot 38-45.
    public static final int RED_PIPELINE_SLOT = 2;
    public static final int BLUE_PIPELINE_SLOT = 0;

    // Base/reference tags for the four cells, in meters.
    public static final int RED_CELL_A = 30;
    public static final int RED_CELL_B = 34;
    public static final int BLUE_CELL_A = 38;
    public static final int BLUE_CELL_B = 42;

    // Shared software POI relative to every cell's FIRST tag (index 0).
    // Initial values are your most recent Close-profile values.
    // They are NOT necessarily the correct offsets after moving the anchor
    // from red tag 33/37 to red tag 30/34. Recheck aiming physically.
    private static volatile double poiForwardMeters = -0.18;
    private static volatile double poiRightMeters = 0.165;
    private static volatile double poiUpMeters = -0.16;

    // Measure the vertical separation from the camera lens to the actual
    // POI on the hive with a ruler. 1.03 m is a PROVISIONAL value inferred
    // from two robot measurements; adjust before tuning a shot map.
    private static volatile double cameraToPoiHeightMeters = 1.03;

    // Tag centers along the printed cluster, in METERS.
    private static final double[] CENTER_X = {
            -6.50 * 0.0254,
            -2.75 * 0.0254,
            2.75 * 0.0254,
            6.50 * 0.0254
    };

    // A pose reconstruction error above this indicates incompatible/missing
    // target-space/camera-space 3D poses. Never use one to steer in that case.
    private static final double MAX_POSE_ERROR_METERS = 0.20;

    // Limelight Settings -> Camera Pose in Robot Space (from your screenshot).
    // If you change the mounting configuration in Limelight, update these.
    // Roll = 0, so only yaw and pitch are needed for this mount.
    private static final double LL_PITCH_DEG = 120.0;
    private static final double LL_YAW_DEG = 180.0;
    private static final double LL_FORWARD_METERS = 0.0;
    private static final double LL_RIGHT_METERS = 0.0;
    private static final double LL_UP_METERS = 0.0;

    // Limelight/SDK versions can differ in how pitch is interpreted.
    // The robot-space tag pose is used to select the interpretation that
    // agrees with the camera's own mounting transform. -1 is the fallback.
    private double pitchSign = -1.0;
    private double mountPoseErrorMeters = Double.NaN;
    private double cameraXZDistanceMeters = Double.NaN;
    private double tagCenterGroundDistanceMeters = Double.NaN;
    private String distanceMethod = "UNAVAILABLE";

    private boolean blueAlliance = false; // Default RED; selectAlliance() overrides this.
    private int targetTagId = -1; // Optional exact tag filter; -1 = any matching tag
    private volatile int preferredClusterBase = -1; // 30/34/38/42; -1 = automatic
    private int detectedTagId = -1;
    private int selectedClusterBase = -1;
    private int lastChosenClusterBase = -1;
    private int usedTagCount = 0;
    private int resultPipelineSlot = -1;
    private String rawTagIds = "none";
    private String acceptedTagIds = "none";
    private String visionStatus = "NOT STARTED";

    private double txDegrees = 0; // defaults to zero when there is no target
    private double pipelineTxDegrees = Double.NaN;
    private double distanceMeters = Double.NaN;
    private double threeDDistanceMeters = Double.NaN;
    private double tagCenterDistanceMeters = Double.NaN;
    private double poseConsistencyErrorMeters = Double.NaN;
    private double activeRightOffsetMeters = Double.NaN;

    // Timestamp identifies distinct Limelight frames (Limelight-local clock).
    // Age is estimated in Control Hub milliseconds for yaw compensation.
    private double frameTimestamp = Double.NaN;
    private double frameAgeMs = Double.NaN;
    private static final long MAX_STALENESS_MS = 250;

    public Vision(HardwareMap hwMap) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(getSelectedPipelineSlot());
        limelight.start();
        registerPoiControls();
    }

    private static <T> void addSetting(
            FtcDashboard dashboard,
            String name,
            Supplier<T> getter,
            Consumer<T> setter) {
        dashboard.addConfigVariable(
                "HIVE_POI",
                name,
                new ValueProvider<T>() {
                    @Override public T get() { return getter.get(); }
                    @Override public void set(T value) {
                        if (value != null) setter.accept(value);
                    }
                });
    }

    private void registerPoiControls() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        addSetting(dashboard, "ForwardMeters", () -> poiForwardMeters,
                v -> { if (Double.isFinite(v)) poiForwardMeters = v; });
        addSetting(dashboard, "RightMeters", () -> poiRightMeters,
                v -> { if (Double.isFinite(v)) poiRightMeters = v; });
        addSetting(dashboard, "UpMeters", () -> poiUpMeters,
                v -> { if (Double.isFinite(v)) poiUpMeters = v; });
        addSetting(dashboard, "CameraToPoiHeightMeters",
                () -> cameraToPoiHeightMeters,
                v -> { if (Double.isFinite(v) && v >= 0) cameraToPoiHeightMeters = v; });
        // -1: auto-select visible cell. 30/34/38/42: force one cell.
        addSetting(dashboard, "PreferredClusterBase", () -> preferredClusterBase,
                v -> {
                    if (v != null && (v == -1 || v == 30 || v == 34 || v == 38 || v == 42)) {
                        setPreferredClusterBase(v);
                    }
                });
    }

    /** Select RED or BLUE once when starting the OpMode or on alliance change. */
    public void selectAlliance(boolean blue) {
        // Always issue the pipeline command, even if selecting the default color.
        blueAlliance = blue;
        // Avoid carrying an old tag/cell restriction across alliance changes.
        preferredClusterBase = -1;
        targetTagId = -1;
        lastChosenClusterBase = -1;
        clearReading();
        limelight.pipelineSwitch(getSelectedPipelineSlot());
    }

    /** -1 = auto; otherwise use only one CELL cluster: 30, 34, 38, or 42. */
    public void setPreferredClusterBase(int base) {
        if (base != -1 && base != 30 && base != 34 && base != 38 && base != 42) return;
        if (preferredClusterBase != base) {
            preferredClusterBase = base;
            lastChosenClusterBase = -1;
        }
    }

    /** -1 = any tag in alliance; otherwise restrict to one ID. For debugging. */
    public void setTargetTagId(int id) { targetTagId = id; }

    public boolean isBlueAlliance() { return blueAlliance; }
    public int getPreferredClusterBase() { return preferredClusterBase; }
    public String getRawTagIds() { return rawTagIds; }
    public String getAcceptedTagIds() { return acceptedTagIds; }
    public String getVisionStatus() { return visionStatus; }
    public String getSelectedProfileName() { return blueAlliance ? "Blue" : "Red"; }
    public int getSelectedPipelineSlot() {
        return blueAlliance ? BLUE_PIPELINE_SLOT : RED_PIPELINE_SLOT;
    }
    public int getResultPipelineSlot() { return resultPipelineSlot; }
    public int getDetectedTagId() { return detectedTagId; }
    public int getSelectedClusterBase() { return selectedClusterBase; }
    public int getUsedTagCount() { return usedTagCount; }

    /** Computed horizontal error in DEGREES, positive = target right.
     *  Returns 0 if no valid target; check hasTarget() first. */
    public double getTx() { return txDegrees; }

    /** Limelight's ORIGINAL pipeline tx (not the corrected angle). */
    public double getPipelineTx() { return pipelineTxDegrees; }
    /** Estimated horizontal distance from CAMERA lens to POI, not robot center.
     * Uses 3D range and physical vertical camera-to-POI separation. */
    public double getDistanceMeters() { return distanceMeters; }
    /** Old, camera-relative X/Z distance, for comparison during testing. */
    public double getCameraXZDistanceMeters() { return cameraXZDistanceMeters; }
    /** Limelight's own robot-space ground distance to tag center, not the POI. */
    public double getTagCenterGroundDistanceMeters() { return tagCenterGroundDistanceMeters; }
    /** HEIGHT_CALIBRATED_3D or HEIGHT_EXCEEDS_RANGE (unavailable). */
    public String getDistanceMethod() { return distanceMethod; }
    /** Difference between our mount transform and Limelight's robot-space tag pose. */
    public double getMountPoseErrorMeters() { return mountPoseErrorMeters; }
    public double getMountPitchSign() { return pitchSign; }
    public double getDistanceInches() { return distanceMeters * 39.37007874015748; }
    public double getCameraToPoiHeightMeters() { return cameraToPoiHeightMeters; }
    public double getPoi3DDistanceMeters() { return threeDDistanceMeters; }
    public double getTagCenterDistanceMeters() { return tagCenterDistanceMeters; }
    public double getPoseConsistencyErrorMeters() { return poseConsistencyErrorMeters; }
    /** Shared POI right offset relative to this cell's base tag. */
    public double getActiveRightOffsetMeters() { return activeRightOffsetMeters; }
    public boolean hasTarget() { return usedTagCount > 0; }
    public double getFrameTimestamp() { return frameTimestamp; }
    public double getFrameAgeMs() { return frameAgeMs; }

    private void clearReading() {
        detectedTagId = -1;
        selectedClusterBase = -1;
        usedTagCount = 0;
        resultPipelineSlot = -1;
        txDegrees = 0;
        pipelineTxDegrees = Double.NaN;
        distanceMeters = Double.NaN;
        cameraXZDistanceMeters = Double.NaN;
        mountPoseErrorMeters = Double.NaN;
        tagCenterGroundDistanceMeters = Double.NaN;
        distanceMethod = "UNAVAILABLE";
        threeDDistanceMeters = Double.NaN;
        tagCenterDistanceMeters = Double.NaN;
        poseConsistencyErrorMeters = Double.NaN;
        activeRightOffsetMeters = Double.NaN;
        frameTimestamp = Double.NaN;
        frameAgeMs = Double.NaN;
        rawTagIds = "none";
        acceptedTagIds = "none";
        visionStatus = "NO RESULT";
    }

    private static int clusterBase(int id) {
        if (id < 30 || id > 45) return -1;
        return 30 + ((id - 30) / 4) * 4;
    }

    private static boolean validAllianceTag(int id, boolean red) {
        return red ? id >= 30 && id <= 37 : id >= 38 && id <= 45;
    }

    /**
     * Convert the SHARED POI (relative to the first tag of this cell)
     * into the local coordinates of whichever tag we actually detected.
     * Example: tag 33 (index 3) uses the same target as tag 30 (index 0).
     * No Close/Far profiles, cluster-specific flips, or mirrored anchors.
     */
    private static double[] poiInSeenTagSpace(int id) {
        int tagIndex = (id - 30) % 4;
        double right = poiRightMeters + CENTER_X[0] - CENTER_X[tagIndex];
        return new double[]{right, -poiUpMeters, poiForwardMeters};
    }

    private static double[] multiply(double[][] m, double[] v) {
        return new double[] {
                m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
                m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
                m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]
        };
    }

    private static double[][] mul(double[][] a, double[][] b) {
        double[][] c = new double[3][3];
        for (int row = 0; row < 3; row++)
            for (int col = 0; col < 3; col++)
                for (int k = 0; k < 3; k++)
                    c[row][col] += a[row][k] * b[k][col];
        return c;
    }

    private static double[][] rx(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[][] {{1,0,0},{0,c,-s},{0,s,c}};
    }
    private static double[][] ry(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[][] {{c,0,s},{0,1,0},{-s,0,c}};
    }
    private static double[][] rz(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[][] {{c,-s,0},{s,c,0},{0,0,1}};
    }

    /**
     * Camera XYZ -> robot Forward/Right/Up for the exact mounting shown in
     * Limelight: roll 0, pitch 120, yaw 180, position (0, 0, 0) meters.
     * Camera coordinates: X right, Y down, Z forward.
     * Pitch sign is checked against getTargetPoseRobotSpace() below.
     */
    private static double[] cameraToRobot(double[] camera, double pitchSign) {
        double p = Math.toRadians(LL_PITCH_DEG);
        double yaw = Math.toRadians(LL_YAW_DEG);

        // Camera basis at zero mounting rotation:
        // robot forward = camera Z, robot right = camera X,
        // robot up = -camera Y.
        double forward = camera[2];
        double right = camera[0];
        double up = -camera[1];

        // Rotate by camera pitch about the robot-right axis.
        double pitchedForward = Math.cos(p) * forward
                - pitchSign * Math.sin(p) * up;
        double pitchedUp = pitchSign * Math.sin(p) * forward
                + Math.cos(p) * up;

        // Rotate horizontally about robot up by mounting yaw.
        double robotForward = Math.cos(yaw) * pitchedForward
                + Math.sin(yaw) * right + LL_FORWARD_METERS;
        double robotRight = -Math.sin(yaw) * pitchedForward
                + Math.cos(yaw) * right + LL_RIGHT_METERS;
        double robotUp = pitchedUp + LL_UP_METERS;

        return new double[]{robotForward, robotRight, robotUp};
    }

    /**
     * Like cameraToRobot(), but rotates a displacement vector without adding
     * the camera's Forward/Right/Up translation. Important when adding the
     * small POI offset to Limelight's already-computed robot-space tag center.
     */
    private static double[] cameraVectorToRobot(double[] vector, double sign) {
        double[] p = cameraToRobot(vector, sign);
        return new double[]{
                p[0] - LL_FORWARD_METERS,
                p[1] - LL_RIGHT_METERS,
                p[2] - LL_UP_METERS
        };
    }

    /**
     * Calibrate the pitch sign from the robot-space pose that Limelight
     * already computes for the tag center. Not a field-map measurement.
     * We do not change the pose used to compute corrected tx.
     */
    private void validateMountAgainstLimelight(
            LLResultTypes.FiducialResult tag, double[] tagInCamera) {
        Pose3D robotSpacePose = tag.getTargetPoseRobotSpace();
        if (robotSpacePose == null || robotSpacePose.getPosition() == null) return;

        Position pos = robotSpacePose.getPosition().toUnit(DistanceUnit.METER);
        double[] actual = {pos.x, pos.y, pos.z};
        if (!Double.isFinite(pos.x) || !Double.isFinite(pos.y)
                || !Double.isFinite(pos.z)) return;

        double positiveError = distance(cameraToRobot(tagInCamera, +1.0), actual);
        double negativeError = distance(cameraToRobot(tagInCamera, -1.0), actual);
        double minError = Math.min(positiveError, negativeError);

        if (!Double.isFinite(mountPoseErrorMeters)
                || minError < mountPoseErrorMeters) {
            mountPoseErrorMeters = minError;
        }

        // Reject invalid/unconfigured target-pose-in-robot-space readings.
        // Avoid flipping interpretations when both fit almost equally well.
        if (minError < 0.25 && Math.abs(positiveError - negativeError) > 0.05) {
            pitchSign = positiveError < negativeError ? +1.0 : -1.0;
        }
    }

    private static double distance(double[] a, double[] b) {
        return Math.sqrt(Math.pow(a[0]-b[0],2) +
                Math.pow(a[1]-b[1],2) +
                Math.pow(a[2]-b[2],2));
    }

    /**
     * LL pose angles can be exposed with FTC's yaw/pitch/roll naming, whose
     * axis mappings need not equal mathematical roll-X/pitch-Y/yaw-Z.
     * Test the common Euler conventions and select the rotation which
     * actually maps the independently reported camera-in-tag position back
     * to the tag-in-camera origin. This also provides a pose validity test.
     */
    private static double[][] chooseTargetToCameraRotation(
            YawPitchRollAngles angles,
            double[] cameraInTag, double[] tagInCamera,
            double[] errorOut) {

        double yaw = angles.getYaw(AngleUnit.RADIANS);
        double pitch = angles.getPitch(AngleUnit.RADIANS);
        double roll = angles.getRoll(AngleUnit.RADIANS);

        double[][] z = rz(yaw);
        double[][] pY = ry(pitch), pX = rx(pitch);
        double[][] rX = rx(roll), rY = ry(roll);

        double[][][] rotations = {
                mul(mul(z, pY), rX), // mathematical ZYX (yaw-Z,pitch-Y,roll-X)
                mul(mul(z, pX), rY), // FTC-axis interpretation
                mul(mul(rX, pY), z),
                mul(mul(rY, pX), z)
        };

        double bestError = Double.POSITIVE_INFINITY;
        double[][] best = rotations[0];
        for (double[][] rotation : rotations) {
            double[] rotated = multiply(rotation, cameraInTag);
            double[] predictedTagOrigin = {
                    -rotated[0], -rotated[1], -rotated[2]
            };
            double error = distance(predictedTagOrigin, tagInCamera);
            if (error < bestError) {
                bestError = error;
                best = rotation;
            }
        }
        errorOut[0] = bestError;
        return best;
    }

    private static final class Candidate {
        final int tagId, base;
        final double area, error;
        final double[] aimCamera;
        final double tagCenterRange;
        final double[] robotTagCenter;  // provided by Limelight
        final double[] robotPoi;        // only if mounting transform agrees
        Candidate(int tagId, int base, double area, double error,
                  double[] aimCamera, double tagCenterRange,
                  double[] robotTagCenter, double[] robotPoi) {
            this.tagId = tagId;
            this.base = base;
            this.area = area;
            this.error = error;
            this.aimCamera = aimCamera;
            this.tagCenterRange = tagCenterRange;
            this.robotTagCenter = robotTagCenter;
            this.robotPoi = robotPoi;
        }
    }

    public void update() {
        clearReading();
        LLResult result = limelight.getLatestResult();
        if (result == null) return;

        // Read the raw IDs before applying alliance, cell, or pose filters.
        resultPipelineSlot = result.getPipelineIndex();
        List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();
        if (detections != null && !detections.isEmpty()) {
            StringBuilder ids = new StringBuilder();
            for (LLResultTypes.FiducialResult tag : detections) {
                if (ids.length() > 0) ids.append(",");
                ids.append(tag.getFiducialId());
            }
            rawTagIds = ids.toString();
        }

        if (!result.isValid()) {
            visionStatus = "RESULT INVALID";
            return;
        }
        // Don't re-use a frame indefinitely if Limelight stops updating.
        long staleMs = result.getStaleness();
        if (staleMs < 0 || staleMs > MAX_STALENESS_MS) {
            visionStatus = "STALE FRAME";
            return;
        }
        if (resultPipelineSlot != getSelectedPipelineSlot()) {
            visionStatus = "WRONG PIPELINE";
            return;
        }
        pipelineTxDegrees = result.getTx();
        if (detections == null || detections.isEmpty()) {
            visionStatus = "NO TAGS FROM PIPELINE";
            return;
        }

        java.util.ArrayList<Candidate> candidates = new java.util.ArrayList<>();
        // Sum visible tag area per CELL cluster. Never blend different CELLS:
        // the HIVE can tip, changing the pose of the two different cells.
        double[] groupScores = new double[4];
        StringBuilder acceptedIds = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : detections) {
            int id = tag.getFiducialId();
            if (!validAllianceTag(id, !blueAlliance)) continue;
            if (targetTagId != -1 && targetTagId != id) continue;
            int base = clusterBase(id);
            if (preferredClusterBase != -1 && base != preferredClusterBase) continue;

            Pose3D tagPose = tag.getTargetPoseCameraSpace();
            Pose3D camPose = tag.getCameraPoseTargetSpace();
            if (tagPose == null || camPose == null ||
                    tagPose.getPosition() == null || camPose.getPosition() == null ||
                    tagPose.getOrientation() == null) continue;

            Position t = tagPose.getPosition().toUnit(DistanceUnit.METER);
            Position c = camPose.getPosition().toUnit(DistanceUnit.METER);
            double[] tagInCamera = {t.x, t.y, t.z};
            double[] cameraInTag = {c.x, c.y, c.z};
            double[] poseError = {Double.POSITIVE_INFINITY};
            double[][] rotation = chooseTargetToCameraRotation(
                    tagPose.getOrientation(), cameraInTag, tagInCamera, poseError);

            // Keep the smallest observed error in telemetry even if every
            // candidate is rejected, to help diagnose pose frame issues.
            if (Double.isFinite(poseError[0]) &&
                    (!Double.isFinite(poseConsistencyErrorMeters) ||
                            poseError[0] < poseConsistencyErrorMeters)) {
                poseConsistencyErrorMeters = poseError[0];
            }
            if (!Double.isFinite(poseError[0]) ||
                    poseError[0] > MAX_POSE_ERROR_METERS) continue;

            validateMountAgainstLimelight(tag, tagInCamera);

            double[] poi = poiInSeenTagSpace(id);
            double[] offsetInCamera = multiply(rotation, poi);
            double[] aim = {
                    t.x + offsetInCamera[0],
                    t.y + offsetInCamera[1],
                    t.z + offsetInCamera[2]
            };
            if (!Double.isFinite(aim[0]) ||
                    !Double.isFinite(aim[1]) ||
                    !Double.isFinite(aim[2]) || aim[2] <= 0.05) continue;

            // Get tag center from Limelight IN ROBOT SPACE. This already
            // includes the configured pitch and yaw; do NOT rotate the whole
            // camera-to-tag range a second time.
            double[] robotTag = null;
            double[] robotPoi = null;
            Pose3D robotSpace = tag.getTargetPoseRobotSpace();
            if (robotSpace != null && robotSpace.getPosition() != null) {
                Position rp = robotSpace.getPosition().toUnit(DistanceUnit.METER);
                if (Double.isFinite(rp.x) && Double.isFinite(rp.y)
                        && Double.isFinite(rp.z)) {
                    robotTag = new double[]{rp.x, rp.y, rp.z};

                    // Only transform the SMALL offset from the tag center to
                    // the POI. The older implementation transformed the entire
                    // range with a guessed pitch sign, leading to backwards
                    // ground-distance trends.
                    double plusError = distance(cameraToRobot(tagInCamera, +1), robotTag);
                    double minusError = distance(cameraToRobot(tagInCamera, -1), robotTag);
                    double bestMountError = Math.min(plusError, minusError);
                    double localSign = plusError < minusError ? +1 : -1;

                    if (!Double.isFinite(mountPoseErrorMeters)
                            || bestMountError < mountPoseErrorMeters) {
                        mountPoseErrorMeters = bestMountError;
                    }

                    // A mismatch means our camera axis convention cannot yet
                    // be trusted for POI offset conversion. Use tag-center
                    // ground distance instead of inventing a POI distance.
                    if (bestMountError < 0.25) {
                        pitchSign = localSign;
                        double[] cameraOffset = {
                                aim[0] - tagInCamera[0],
                                aim[1] - tagInCamera[1],
                                aim[2] - tagInCamera[2]
                        };
                        double[] robotOffset = cameraVectorToRobot(cameraOffset, localSign);
                        robotPoi = new double[]{
                                robotTag[0] + robotOffset[0],
                                robotTag[1] + robotOffset[1],
                                robotTag[2] + robotOffset[2]
                        };
                    }
                }
            }

            double area = Math.max(0.0001, tag.getTargetArea());
            candidates.add(new Candidate(id, base, area, poseError[0], aim,
                    Math.hypot(c.x, c.z), robotTag, robotPoi));
            if (acceptedIds.length() > 0) acceptedIds.append(",");
            acceptedIds.append(id);
            groupScores[(base - 30) / 4] += area;
        }

        acceptedTagIds = acceptedIds.length() > 0 ? acceptedIds.toString() : "none";
        if (candidates.isEmpty()) {
            visionStatus = "ALL TAGS FILTERED OR POSE REJECTED";
            return;
        }

        int winningBase = -1;
        double bestScore = 0.0;
        for (int k = 0; k < 4; k++) {
            if (groupScores[k] > bestScore) {
                bestScore = groupScores[k];
                winningBase = 30 + 4 * k;
            }
        }
        if (winningBase == -1) return;

        // Avoid rapidly switching between two visible cells when their tag
        // areas are almost equal. Manual cluster selection overrides this.
        if (preferredClusterBase == -1 && lastChosenClusterBase != -1) {
            int oldIndex = (lastChosenClusterBase - 30) / 4;
            if (oldIndex >= 0 && oldIndex < 4 && groupScores[oldIndex] > 0
                    && bestScore < groupScores[oldIndex] * 1.35) {
                winningBase = lastChosenClusterBase;
            }
        }
        lastChosenClusterBase = winningBase;

        double totalWeight = 0, x = 0, y = 0, z = 0;
        double robotTagX = 0, robotTagY = 0, robotTagWeight = 0;
        double robotPoiX = 0, robotPoiY = 0, robotPoiWeight = 0;
        double err = 0, tagDistance = 0;
        Candidate strongest = null;
        for (Candidate c : candidates) {
            if (c.base != winningBase) continue;
            double w = c.area;
            totalWeight += w;
            x += c.aimCamera[0] * w;
            y += c.aimCamera[1] * w;
            z += c.aimCamera[2] * w;
            err += c.error * w;
            tagDistance += c.tagCenterRange * w;
            if (c.robotTagCenter != null) {
                robotTagX += c.robotTagCenter[0] * w;
                robotTagY += c.robotTagCenter[1] * w;
                robotTagWeight += w;
            }
            if (c.robotPoi != null) {
                robotPoiX += c.robotPoi[0] * w;
                robotPoiY += c.robotPoi[1] * w;
                robotPoiWeight += w;
            }
            usedTagCount++;
            if (strongest == null || c.area > strongest.area) strongest = c;
        }
        if (totalWeight <= 0 || strongest == null) return;
        x /= totalWeight;
        y /= totalWeight;
        z /= totalWeight;
        if (z <= 0.05) return;

        detectedTagId = strongest.tagId;
        selectedClusterBase = winningBase;
        activeRightOffsetMeters = poiRightMeters;
        txDegrees = Math.toDegrees(Math.atan2(x, z)); // + = right
        threeDDistanceMeters = Math.sqrt(x*x + y*y + z*z);
        // Old camera-relative distance is retained only as a diagnostic.
        cameraXZDistanceMeters = Math.hypot(x, z);

        // TRUST Limelight's tag-center pose in robot space for the large
        // absolute displacement. Only the short POI offset needs manual
        // rotation. This avoids the earlier non-monotonic distance result.
        if (robotTagWeight > 0) {
            tagCenterGroundDistanceMeters = Math.hypot(
                    robotTagX / robotTagWeight,
                    robotTagY / robotTagWeight);
        }
        // Do NOT use getTargetPoseRobotSpace() for the ground distance here:
        // the two field tests showed its X/Y norm stayed about 1.03m while
        // the actual camera-to-POI 3D range changed by 0.287m.
        // The 3D range itself is independent of camera pitch and yaw.
        // Remove the vertical component using the measured camera/POI heights.
        double height = cameraToPoiHeightMeters;
        if (Double.isFinite(height) && height >= 0
                && Double.isFinite(threeDDistanceMeters)
                && threeDDistanceMeters >= height) {
            distanceMeters = Math.sqrt(Math.max(0.0,
                    threeDDistanceMeters * threeDDistanceMeters
                    - height * height));
            distanceMethod = "HEIGHT_CALIBRATED_3D";
        } else {
            distanceMeters = Double.NaN;
            distanceMethod = "HEIGHT_EXCEEDS_RANGE";
        }
        tagCenterDistanceMeters = tagDistance / totalWeight;
        poseConsistencyErrorMeters = err / totalWeight;
        visionStatus = "TRACKING CELL " + winningBase;

        frameTimestamp = result.getTimestamp();
        // SDK capture/targeting latency is milliseconds. Staleness is the
        // approximate Control Hub receive-to-read delay in milliseconds.
        frameAgeMs = Math.max(0, result.getCaptureLatency())
                + Math.max(0, result.getTargetingLatency())
                + staleMs;
    }
}
