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
 * BIOBUZZ hive aiming using any tag from the selected alliance (30..37 red,
 * 38..45 blue). Each 4-tag CELL cluster is treated separately; multiple tags
 * within ONE cluster are averaged to reduce single-tag jitter.
 *
 * Existing pipeline POI offsets are treated as offsets relative to tag 33/37
 * (red) or tag 38/42 (blue). Published BIOBUZZ tag-center positions are
 * [-6.5, -2.75, +2.75, +6.5] inches within each 4-tag cluster.
 *
 * WARNING: the HIVE tilts. These offsets define a target rigidly attached
 * to each CELL/tag cluster, not a stationary field/world coordinate.
 * Confirm the chosen reference POI really is the desired opening/corner.
 */
public class Vision {

    public final Limelight3A limelight;

    public static final int RED_CLOSE = 2;
    public static final int RED_FAR = 3;
    public static final int BLUE_CLOSE = 0;
    public static final int BLUE_FAR = 1;

    // IMPORTANT: adjust these to the actual installed pipeline slots.
    public static final int RED_CLOSE_SLOT = 2;
    public static final int RED_FAR_SLOT = 3;
    public static final int BLUE_CLOSE_SLOT = 0;
    public static final int BLUE_FAR_SLOT = 1;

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

    private static final class Profile {
        final String name;
        final int slot;
        final boolean red;
        final double forward, right, up;

        Profile(String name, int slot, boolean red,
                double forward, double right, double up) {
            this.name = name;
            this.slot = slot;
            this.red = red;
            this.forward = forward;
            this.right = right;
            this.up = up;
        }
    }

    // Array indices MUST match the constants above: 0=Blue Close,
    // 1=Blue Far, 2=Red Close, 3=Red Far. Pipeline slots remain unchanged.
    // Tuned software POI offsets, in meters.
    private static final Profile[] PROFILES = {
            new Profile("Blue Close", BLUE_CLOSE_SLOT, false, 0.20, +0.33, 0.10),
            new Profile("Blue Far", BLUE_FAR_SLOT, false, 0.20, 0.0, 0.10),
            new Profile("Red Close", RED_CLOSE_SLOT, true, 0.20, 0.33 , 0.10),
            new Profile("Red Far", RED_FAR_SLOT, true, 0.20, 0.0, 0.10)
    };

    // Adjustable live through FTC Dashboard (manual registration, no @Config).
    // true = swap Close/Far on this cell; false = use original profile offsets.
    // Defaults preserve the previous Vision.java behavior.
    private static volatile boolean flipRed30 = true;
    private static volatile boolean flipBlue42 = true;

    private int selectedProfile = RED_CLOSE;
    private int targetTagId = -1; // Optional exact tag filter; -1 = any matching tag
    private int preferredClusterBase = -1; // 30/34/38/42; -1 = automatic
    private int detectedTagId = -1;
    private int selectedClusterBase = -1;
    private int lastChosenClusterBase = -1;
    private int usedTagCount = 0;
    private int resultPipelineSlot = -1;

    private double txDegrees = 0; // defaults to zero when there is no target
    private double pipelineTxDegrees = Double.NaN;
    private double distanceMeters = Double.NaN;
    private double threeDDistanceMeters = Double.NaN;
    private double tagCenterDistanceMeters = Double.NaN;
    private double poseConsistencyErrorMeters = Double.NaN;
    private double activeRightOffsetMeters = Double.NaN;

    public Vision(HardwareMap hwMap) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PROFILES[selectedProfile].slot);
        limelight.start();
        registerCornerControls();
    }

    private static <T> void addSetting(
            FtcDashboard dashboard,
            String name,
            Supplier<T> getter,
            Consumer<T> setter) {
        dashboard.addConfigVariable(
                "HIVE_CORNER_MAPPING",
                name,
                new ValueProvider<T>() {
                    @Override
                    public T get() {
                        return getter.get();
                    }

                    @Override
                    public void set(T value) {
                        if (value != null) setter.accept(value);
                    }
                });
    }

    private static void registerCornerControls() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        addSetting(dashboard, "FlipRed30",
                () -> flipRed30, v -> flipRed30 = v);
        addSetting(dashboard, "FlipBlue42",
                () -> flipBlue42, v -> flipBlue42 = v);
    }

    public boolean isFlipRed30() { return flipRed30; }
    public boolean isFlipBlue42() { return flipBlue42; }

    public void selectProfile(int profile) {
        if (profile < 0 || profile >= PROFILES.length) return;
        if (profile != selectedProfile) {
            selectedProfile = profile;
            lastChosenClusterBase = -1;
            clearReading();
            limelight.pipelineSwitch(PROFILES[selectedProfile].slot);
        }
    }

    /** -1 = auto; otherwise use only one CELL cluster: 30, 34, 38, or 42. */
    public void setPreferredClusterBase(int base) {
        preferredClusterBase = base;
    }

    /** -1 = any tag in alliance; otherwise restrict to one ID. For debugging. */
    public void setTargetTagId(int id) { targetTagId = id; }

    public int getSelectedProfile() { return selectedProfile; }
    public String getSelectedProfileName() { return PROFILES[selectedProfile].name; }
    public int getSelectedPipelineSlot() { return PROFILES[selectedProfile].slot; }
    public int getResultPipelineSlot() { return resultPipelineSlot; }
    public int getDetectedTagId() { return detectedTagId; }
    public int getSelectedClusterBase() { return selectedClusterBase; }
    public int getUsedTagCount() { return usedTagCount; }

    /** Computed horizontal error in DEGREES, positive = target right.
     *  Returns 0 if no valid target; check hasTarget() first. */
    public double getTx() { return txDegrees; }

    /** Limelight's ORIGINAL pipeline tx (not the corrected angle). */
    public double getPipelineTx() { return pipelineTxDegrees; }
    public double getDistanceMeters() { return distanceMeters; }
    public double getDistanceInches() { return distanceMeters * 39.37007874015748; }
    public double getPoi3DDistanceMeters() { return threeDDistanceMeters; }
    public double getTagCenterDistanceMeters() { return tagCenterDistanceMeters; }
    public double getPoseConsistencyErrorMeters() { return poseConsistencyErrorMeters; }
    /** Applied POI right offset for the selected cell, relative to the anchor tag. */
    public double getActiveRightOffsetMeters() { return activeRightOffsetMeters; }
    public boolean hasTarget() { return usedTagCount > 0; }

    public void aimClose() { selectProfile(RED_CLOSE); }
    public void aimFar() { selectProfile(RED_FAR); }
    public void aimBlueClose() { selectProfile(BLUE_CLOSE); }
    public void aimBlueFar() { selectProfile(BLUE_FAR); }

    private void clearReading() {
        detectedTagId = -1;
        selectedClusterBase = -1;
        usedTagCount = 0;
        resultPipelineSlot = -1;
        txDegrees = 0;
        pipelineTxDegrees = Double.NaN;
        distanceMeters = Double.NaN;
        threeDDistanceMeters = Double.NaN;
        tagCenterDistanceMeters = Double.NaN;
        poseConsistencyErrorMeters = Double.NaN;
        activeRightOffsetMeters = Double.NaN;
    }

    private static int clusterBase(int id) {
        if (id < 30 || id > 45) return -1;
        return 30 + ((id - 30) / 4) * 4;
    }

    private static boolean validAllianceTag(int id, boolean red) {
        return red ? id >= 30 && id <= 37 : id >= 38 && id <= 45;
    }

    // The corner is selected once per CELL, independent of which tag is seen.
    // The two Dashboard switches allow either opposite-face mapping to be
    // reversed independently. Neither changes the tag spacing / rotation math.
    private static double rightOffsetForCluster(Profile profile, int base) {
        if (base == 30 && flipRed30) {
            if (profile == PROFILES[RED_CLOSE]) return PROFILES[RED_FAR].right;
            if (profile == PROFILES[RED_FAR]) return PROFILES[RED_CLOSE].right;
        }

        if (base == 42 && flipBlue42) {
            if (profile == PROFILES[BLUE_CLOSE]) return PROFILES[BLUE_FAR].right;
            if (profile == PROFILES[BLUE_FAR]) return PROFILES[BLUE_CLOSE].right;
        }

        return profile.right;
    }

    /** Tag-local 3D POI relative to the observed tag center, in meters.
     *  The anchor is the outermost tag used by the team's original pipelines:
     *  red 33/37 (index 3), blue 38/42 (index 0). */
    private static double[] poiInSeenTagSpace(Profile profile, int id) {
        int tagIndex = (id - 30) % 4;
        int anchorIndex = profile.red ? 3 : 0;
        double calibratedRight = rightOffsetForCluster(profile, clusterBase(id));

        double right = calibratedRight
                + CENTER_X[anchorIndex]
                - CENTER_X[tagIndex];

        return new double[]{right, -profile.up, profile.forward};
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
        Candidate(int tagId, int base, double area, double error,
                  double[] aimCamera, double tagCenterRange) {
            this.tagId = tagId;
            this.base = base;
            this.area = area;
            this.error = error;
            this.aimCamera = aimCamera;
            this.tagCenterRange = tagCenterRange;
        }
    }

    public void update() {
        clearReading();
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;

        resultPipelineSlot = result.getPipelineIndex();
        Profile profile = PROFILES[selectedProfile];
        if (resultPipelineSlot != profile.slot) return;
        pipelineTxDegrees = result.getTx();

        List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();
        if (detections == null || detections.isEmpty()) return;

        java.util.ArrayList<Candidate> candidates = new java.util.ArrayList<>();
        // Sum visible tag area per CELL cluster. Never blend different CELLS:
        // the HIVE can tip, changing the pose of the two different cells.
        double[] groupScores = new double[4];

        for (LLResultTypes.FiducialResult tag : detections) {
            int id = tag.getFiducialId();
            if (!validAllianceTag(id, profile.red)) continue;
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

            double[] poi = poiInSeenTagSpace(profile, id);
            double[] offsetInCamera = multiply(rotation, poi);
            double[] aim = {
                    t.x + offsetInCamera[0],
                    t.y + offsetInCamera[1],
                    t.z + offsetInCamera[2]
            };
            if (!Double.isFinite(aim[0]) ||
                    !Double.isFinite(aim[1]) ||
                    !Double.isFinite(aim[2]) || aim[2] <= 0.05) continue;

            double area = Math.max(0.0001, tag.getTargetArea());
            candidates.add(new Candidate(id, base, area, poseError[0], aim,
                    Math.hypot(c.x, c.z)));
            groupScores[(base - 30) / 4] += area;
        }

        if (candidates.isEmpty()) return;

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
        activeRightOffsetMeters = rightOffsetForCluster(profile, winningBase);
        txDegrees = Math.toDegrees(Math.atan2(x, z)); // + = right
        threeDDistanceMeters = Math.sqrt(x*x + y*y + z*z);
        // Camera-centric X/Z distance, not necessarily field-horizontal
        // if the Limelight is mounted at an upward/downward angle.
        distanceMeters = Math.hypot(x, z);
        tagCenterDistanceMeters = tagDistance / totalWeight;
        poseConsistencyErrorMeters = err / totalWeight;
    }
}
