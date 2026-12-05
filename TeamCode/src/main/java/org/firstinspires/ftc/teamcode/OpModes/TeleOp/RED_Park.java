package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.LEDs;
import org.firstinspires.ftc.teamcode.Subsystems.Ramp;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "RED_Park", group = "Linear OpMode", preselectTeleOp = "TeleopRed")
    public class RED_Park extends LinearOpMode{
    private Follower follower;


        private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose park = poseFactory.of(9, 132.5, 0);
    private final Pose path1 = poseFactory.of(11.0278, 123.7215, 0);

    private Feeder feeder;
    private Intake intake;
    private Shooter flywheel;
    private Hood hood;
    private Ramp ramp;
    private Vision vision;
    private LEDs leds;
    private Command followWithTimeout(Path path, int timeoutMs, double speedFraction) {

        Path limitedPath = path.with(
                Constants.foresightConfig.maxPathSpeed.at(speedFraction)
        );

        return sequential(

                race(
                        follow(follower, limitedPath),
                        waitMs(timeoutMs)
                ),

                instant(() -> follower.stop())
        );
    }
    public Path path1() {
        return Paths.line(park, path1).linear(park, path1);
    }
    private void followPath(Path path) {
        if (!opModeIsActive()) {
            return;
        }

        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            idle();
        }
    }
//    @Override
//    public void runOpMode() throws InterruptedException {
public Command autoRoutine() {
    return sequential(
            follow(follower, path1())
    );
}

    // Initialize subsystems

@Override
public void runOpMode() {
    Scheduler.reset();

    boolean isRamen = false;
    boolean isBlue = false;

    follower = Constants.createFollower(hardwareMap);
    //follower.setPose(start);
    follower.update();

    feeder = new Feeder(hardwareMap, isRamen);
    intake = new Intake(hardwareMap, isRamen);
    flywheel = new Shooter(hardwareMap, isRamen);
    hood = new Hood(hardwareMap, isRamen);
    ramp = new Ramp(hardwareMap, isRamen);
    vision = new Vision(hardwareMap);
    vision.selectAlliance(isBlue);
    leds = new LEDs(hardwareMap, vision);

    waitForStart();
    schedule(autoRoutine());

    while (opModeIsActive()) {
     //   flywheel.shotmapSpeed(1.0);
        vision.update();
        double groundDistance = vision.getDistanceMeters();
        boolean validDistance = vision.hasTarget() && Double.isFinite(groundDistance);
        double distance = validDistance ? groundDistance : 1.0;
        if (validDistance) {
            flywheel.shotmapSpeed(distance);
            hood.shotmapHood(distance);
        } else {
            flywheel.shotmapSpeed(1.0);
            hood.shotmapHood(1.0);
        }
//        flywheel.shotmapSpeed(distance);
//        hood.shotmapHood(distance);
//

        follower.update();
        Scheduler.execute();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("Valid Distance", validDistance);
        telemetry.addData("Shot Distance", distance);
        telemetry.addData("Flywheel RPM", flywheel.getFlywheelSpeed());

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();
    }
}

}




