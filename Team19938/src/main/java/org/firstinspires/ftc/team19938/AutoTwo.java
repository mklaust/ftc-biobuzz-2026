package org.firstinspires.ftc.team19938;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "AutoTwo", group = "Autonomous")

public class AutoTwo extends OpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    //points
    private final Pose startPose = poseFactory.of(16.25, 7.5, 0);
    private final Pose launchOne = poseFactory.of(14, 14.5, -50);
    private final Pose floorPickup = poseFactory.of(72, 48, 90);
    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }


    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }


    private Path firstLaunching() {
        return line(startPose, launchOne).linear(startPose, launchOne);}
    private Path pickup(){
        return line(launchOne, floorPickup).linear(launchOne, floorPickup);}


    private Command autoRoutine() {
        return sequential(
                follow(follower, firstLaunching()),
                // Add mechanism commands here.
                follow(follower, pickup())
        );
    }
}
