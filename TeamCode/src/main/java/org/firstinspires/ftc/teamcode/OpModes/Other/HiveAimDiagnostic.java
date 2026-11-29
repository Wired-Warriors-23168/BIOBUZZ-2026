package org.firstinspires.ftc.teamcode.OpModes.Other;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;

/** Test ONLY the camera (does not move the robot, turret, or flywheel). */
@TeleOp(name = "Hive MultiTag Aim Diagnostic")
public class HiveAimDiagnostic extends LinearOpMode {

    private volatile int profile = Vision.RED_CLOSE;
    // -1=auto, 30=red scoring,34=red audience,
    // 38=blue audience,42=blue scoring
    private volatile int preferredCluster = -1;
    private volatile int singleTagId = -1;

    @Override
    public void runOpMode() {
        Vision vision = new Vision(hardwareMap);
        FtcDashboard dashboard = FtcDashboard.getInstance();

        // Use the working direct config API, not @Config.
        dashboard.addConfigVariable("HIVE_AIM_TEST", "Profile_0RC_1RF_2BC_3BF",
                new ValueProvider<Integer>() {
                    public Integer get() { return profile; }
                    public void set(Integer value) {
                        if (value != null && value >= 0 && value <= 3) profile = value;
                    }
                });
        dashboard.addConfigVariable("HIVE_AIM_TEST", "PreferredClusterBase_-1Auto_30_34_38_42",
                new ValueProvider<Integer>() {
                    public Integer get() { return preferredCluster; }
                    public void set(Integer value) { if (value != null) preferredCluster = value; }
                });
        dashboard.addConfigVariable("HIVE_AIM_TEST", "SingleTagID_-1Any",
                new ValueProvider<Integer>() {
                    public Integer get() { return singleTagId; }
                    public void set(Integer value) { if (value != null) singleTagId = value; }
                });

        try {
            telemetry.addLine("Camera only: no motors will move");
            telemetry.addLine("Change HIVE_AIM_TEST in Dashboard");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                vision.selectProfile(profile);
                vision.setPreferredClusterBase(preferredCluster);
                vision.setTargetTagId(singleTagId);
                vision.update();

                telemetry.addData("Profile", vision.getSelectedProfileName());
                telemetry.addData("LL Pipeline expected / reported", "%d / %d",
                        vision.getSelectedPipelineSlot(), vision.getResultPipelineSlot());
                telemetry.addData("Has Target", vision.hasTarget());
                telemetry.addData("Tag ID / Cluster / Tag Count", "%d / %d / %d",
                        vision.getDetectedTagId(), vision.getSelectedClusterBase(),
                        vision.getUsedTagCount());
                telemetry.addData("Corrected POI TX (deg)", vision.hasTarget() ?
                        String.format("%.2f",vision.getTx()) : "NO TARGET");
                telemetry.addData("Original LL pipeline TX", vision.getPipelineTx());
                telemetry.addData("Camera-to-POI 3D distance (m)", vision.getPoi3DDistanceMeters());
                telemetry.addData("Camera X/Z plane distance (m)", vision.getDistanceMeters());
                telemetry.addData("Pose consistency error (m)", vision.getPoseConsistencyErrorMeters());
                telemetry.update();

                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Has Target", vision.hasTarget());
                packet.put("Selected Cluster", vision.getSelectedClusterBase());
                packet.put("Tags Used", vision.getUsedTagCount());
                if (vision.hasTarget()) {
                    packet.put("Corrected POI TX", vision.getTx());
                    if (Double.isFinite(vision.getPipelineTx()))
                        packet.put("Original LL Pipeline TX", vision.getPipelineTx());
                    packet.put("3D distance m", vision.getPoi3DDistanceMeters());
                    packet.put("Pose consistency error m", vision.getPoseConsistencyErrorMeters());
                }
                dashboard.sendTelemetryPacket(packet);
                sleep(60);
            }
        } finally {
            vision.limelight.stop();
        }
    }
}
