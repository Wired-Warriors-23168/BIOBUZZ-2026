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

@Autonomous(name = "RED_TipPark", group = "Linear OpMode", preselectTeleOp = "TeleopRed")
    public class RED_TipPark extends LinearOpMode{
    private Follower follower;


        private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(56, 9, 90);
    private final Pose firstCycle = poseFactory.of(26, 21, 47);
    private final Pose otwToFlowerStart = poseFactory.of(26, 21, 47);
    private final Pose otwToFlower = poseFactory.of(31.0727, 47, 180);
    private final Pose point3Start = poseFactory.of(31.0727, 47, 180);
    private final Pose point3 = poseFactory.of(15.35, 47, 180);
    private final Pose secondCycleStart = poseFactory.of(15.35, 47, 180);
    private final Pose secondCycle = poseFactory.of(38.57, 29.5808, 55);
    private final Pose park = poseFactory.of(15, 94, 68.6931);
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
    public Path firstCycle() {
        return Paths.line(start, firstCycle).linear(start, firstCycle);
    }

    public Path otwToFlower() {
        return Paths.line(otwToFlowerStart, otwToFlower).linear(otwToFlowerStart, otwToFlower);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path secondCycle() {
        return Paths.line(secondCycleStart, secondCycle).linear(secondCycleStart, secondCycle);
    }

    public Path park() {
        return Paths.line(secondCycle, park).linear(secondCycle, park);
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
            instant(() -> {
                ramp.setRampPosUp();
                    }),
            waitMs(1500),
            follow(follower, firstCycle()),
            waitMs(1000),
            instant(() -> {
                feeder.on();
                feeder.gateon();
                intake.on();
                    }),
            waitMs(2000),
            instant(() -> {
                feeder.feederOff();
                feeder.gateoff();
                intake.off();
            }),
            //First Cycle Fully Complete
            follow(follower, otwToFlower()),
            instant(() -> {
                intake.on();
                ramp.setRampPosDown();
                feeder.on();
                feeder.reverse();
            }),
//            follow(follower, path3().with(Constants.foresightConfig.maxPathSpeed.at(.25))),
            followWithTimeout(path3(), 2000, .25),
            waitMs(2000),
            follow(follower, secondCycle()),
            instant(() ->{
               ramp.setRampPosUp();
               intake.off();
               feeder.feederOff();
               feeder.gateoff();
            }),
            conditional(
                    () -> vision.hasTarget(),

                    // IF tags are detected
                    race(
                    sequential(
                            instant(() -> {
                                feeder.on();
                                feeder.gateon();
                                intake.on();

                            }),
                           waitMs(2000)
                    ),
                            waitMs(5000)
                            ),

                    // ELSE: no tags detected
                   instant(() ->{})
            ),
            instant(() ->{
               feeder.gateoff();
               feeder.feederOff();
               intake.off();
            }),
            follow(follower, park())


    );
}
    // Initialize subsystems

@Override
public void runOpMode() {
    Scheduler.reset();

    boolean isRamen = false;
    boolean isBlue = false;

    follower = Constants.createFollower(hardwareMap);
    follower.setPose(start);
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
        // Initialize Pedro
      //  follower = Constants.createFollower(hardwareMap);
      //  follower.setPose(start1pause1);


 //       waitForStart();



//
//        if (opModeIsActive()) {
//
//            // Your autonomous code goes here
//            followPath(path1());
//            double groundDistance = vision.getDistanceMeters();
//            boolean validDistance = vision.hasTarget() && Double.isFinite(groundDistance);
//            double distance = validDistance ? groundDistance : 1.0;
//            flywheel.shotmapSpeed(distance);
//            hood.shotmapHood(distance);
//            wait(1000);
//            feeder.on();
//            feeder.gateon();
//            wait(1500);
//            feeder.feederOff();
//            feeder.gateoff();
//            intake.on();
//            feeder.on();
//            feeder.reverse();
//            followPath(penStroke().with(Constants.foresightConfig.maxPathSpeed.at(.5)));
//            intake.off();
//            feeder.feederOff();
//            feeder.gateoff();
//            wait(15000);
//            feeder.on();
//            feeder.gateon();
//            wait(1500);
//            feeder.feederOff();
//            feeder.gateoff();
//            followPath(path3().with(Constants.foresightConfig.maxPathSpeed.at(.25)));
//            followPath(path4());
//            followPath(path5());
//            followPath(penStroke_2());
//            // Stop the follower when finished
//            follower.stop();
//            follower.update();

        }




