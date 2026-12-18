package org.firstinspires.ftc.team19938;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Autonomous(name = "AutoTwo", group = "Autonomous")

public class AutoTwo extends OpMode {

    public static final double LAUNCH_SPEED = 1807.0;
    public static final double FLUSH_SPEED = 0.7;
    public static final double LAUNCHER_P_MULTIPLIER = 2.0;

    private DcMotorEx launcher;

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    //points
    private final Pose start = poseFactory.of(8.13, 30.6986, 90);
    private final Pose point1 = poseFactory.of(16.9428, 22.5451, 123);
    private final Pose point2Start = poseFactory.of(16.9428, 22.5451, 90);
    private final Pose point2 = poseFactory.of(8.0933, 8.0113, 90);
    private final Pose point2Control1 = poseFactory.of(8.9248, 17.4507, 0);
    private final Pose point3 = poseFactory.of(17.68, 118.74, 51);
    private final Pose point3Control1 = poseFactory.of(20.0756, 35.4089, 0);
    private final Pose point4 = poseFactory.of(46.94, 123.3907, 90);
    private final Pose point4Control1 = poseFactory.of(48.6632, 118.9488, 0);
    private final Pose point5 = poseFactory.of(17.68, 118.74, 51);
    private final Pose point6 = poseFactory.of(15.8634, 46.6954, 180);
    private final Pose point6Control1 = poseFactory.of(39.968, 44.6993, 0);
    //private final Pose point7 = poseFactory.of(10.1218, 91.7825, 90);
    private final Pose point7Control1 = poseFactory.of(22.0836, 60.0565, 0);

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        launcher = hardwareMap.get(DcMotorEx .class, "launcher");

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients launcherDefaultPidf = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                launcherDefaultPidf.p * LAUNCHER_P_MULTIPLIER,
                launcherDefaultPidf.i,
                launcherDefaultPidf.d,
                launcherDefaultPidf.f));

    }

    @Override
    public void start() {
        launcher.setVelocity(LAUNCH_SPEED);
        schedule(autoRoutine());
    }


    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }


    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).linear(point5, point6);
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, OpModeStorage.autonomousEndPose).linear(point6, OpModeStorage.autonomousEndPose);
    }


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(1000),
                follow(follower, path1()),
                waitMs(3000),
                follow(follower, path2()),
                waitMs(750),
                follow(follower, path3()),
                waitMs(3000),
                follow(follower, path4()),
                waitMs(750),
                follow(follower, path5()),
                waitMs(3000),
                follow(follower, path6()),
                waitMs(750),
                follow(follower, path7())
        );
    }
}
