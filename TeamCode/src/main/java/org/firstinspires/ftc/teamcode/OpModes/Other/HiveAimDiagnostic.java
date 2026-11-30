package org.firstinspires.ftc.teamcode.OpModes.Other;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;

/** Camera-only diagnostic; no motors are driven. */
@TeleOp(name = "Hive Single POI Diagnostic")
public class HiveAimDiagnostic extends LinearOpMode {

    private volatile boolean blueAlliance = false;
    // -1=auto, 30/34 red, 38/42 blue
    private volatile int preferredCluster = -1;
    private volatile int singleTagId = -1;

    @Override
    public void runOpMode() {
        Vision vision = new Vision(hardwareMap);
        FtcDashboard dashboard = FtcDashboard.getInstance();

        dashboard.addConfigVariable("HIVE_AIM_TEST", "BlueAlliance",
                new ValueProvider<Boolean>() {
                    @Override public Boolean get() { return blueAlliance; }
                    @Override public void set(Boolean value) {
                        if (value != null) blueAlliance = value;
                    }
                });
        dashboard.addConfigVariable("HIVE_AIM_TEST", "PreferredClusterBase_-1Auto_30_34_38_42",
                new ValueProvider<Integer>() {
                    @Override public Integer get() { return preferredCluster; }
                    @Override public void set(Integer value) {
                        if (value != null) preferredCluster = value;
                    }
                });
        dashboard.addConfigVariable("HIVE_AIM_TEST", "SingleTagID_-1Any",
                new ValueProvider<Integer>() {
                    @Override public Integer get() { return singleTagId; }
                    @Override public void set(Integer value) {
                        if (value != null) singleTagId = value;
                    }
                });
        try {
            telemetry.addLine("Camera only: no motors will move");
            telemetry.addLine("Set HIVE_POI Forward/Right/Up in Dashboard");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                vision.selectAlliance(blueAlliance);
                vision.setPreferredClusterBase(preferredCluster);
                vision.setTargetTagId(singleTagId);
                vision.update();

                telemetry.addData("Alliance", vision.getSelectedProfileName());
                telemetry.addData("LL expected / reported", "%d / %d",
                        vision.getSelectedPipelineSlot(), vision.getResultPipelineSlot());
                telemetry.addData("Has Target", vision.hasTarget());
                telemetry.addData("Tag / Base / Tags Used", "%d / %d / %d",
                        vision.getDetectedTagId(), vision.getSelectedClusterBase(),
                        vision.getUsedTagCount());
                telemetry.addData("Corrected tx", vision.hasTarget() ? vision.getTx() : "NO TARGET");
                telemetry.addData("Original pipeline tx", vision.getPipelineTx());
                telemetry.addData("POI XZ distance m", vision.getDistanceMeters());
                telemetry.addData("POI 3D distance m", vision.getPoi3DDistanceMeters());
                telemetry.addData("Pose consistency error m", vision.getPoseConsistencyErrorMeters());
                telemetry.update();

                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Has Target", vision.hasTarget());
                packet.put("Cell Base", vision.getSelectedClusterBase());
                packet.put("Tags Used", vision.getUsedTagCount());
                if (vision.hasTarget()) {
                    packet.put("Corrected tx deg", vision.getTx());
                    packet.put("POI XZ distance m", vision.getDistanceMeters());
                    packet.put("POI 3D distance m", vision.getPoi3DDistanceMeters());
                }
                dashboard.sendTelemetryPacket(packet);
                sleep(60);
            }
        } finally {
            vision.limelight.stop();
        }
    }
}
