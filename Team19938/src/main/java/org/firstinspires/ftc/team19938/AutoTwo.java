package org.firstinspires.ftc.team19938;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.concurrent.TimeUnit;

@Autonomous(name = "AutoTwo", group = "Autonomous")

public class AutoTwo extends OpMode {

    public static final double LAUNCH_SPEED = 1725.0;
    public static final double INDEXER_SPEED = 1.0;
    public static final double HOMING_SPEED = 0.08;
    public static final double FLUSH_SPEED = 0.7;
    public static final double LAUNCHER_P_MULTIPLIER = 2.0;
    public static final int TICKS_PER_FULL_360 = 288;
    public static final double SEGMENT_ANGLE_DEG = 36.0;
    public static final int TICK_THRESHOLD = 8;
    public static final double ARM_THRESHOLD_CM = 9.0;
    public static final int HOMING_TIMEOUT_MS = 1500;
    private double targetAngleDeg = 0.0;
    private static final double INTAKE_SPEED = 0.75;

    public static final double RIGHT_ARM_UP = 0.0;
    public static final double RIGHT_ARM_DOWN = 0.440;
    public static final double LEFT_ARM_UP = 0.460;
    public static final double LEFT_ARM_DOWN = 0.0;

    private DcMotorEx launcher;
    private DcMotorEx spindexer;
    private DcMotor feederRight;
    private DcMotor feederLeft;
    private DistanceSensor distanceSensorRight;
    private DistanceSensor distanceSensorLeft;
    private Servo armRight;
    private Servo armLeft;

    private SpindexerIndexer spindexerIndexer;

    private SpindexerIndexer.IntakeSide activeIntakeSide = SpindexerIndexer.IntakeSide.RIGHT;

    private Timer homingTimer = null;

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Timer commandTimer = new Timer();

    //points
    private final Pose start = poseFactory.of(8.13, 30.6986, 90);
    private final Pose launchPoint1 = poseFactory.of(16.0, 22.5451, 123);
    private final Pose point2Start = poseFactory.of(16.9428, 22.5451, -90);
    private final Pose pickupPoint1 = poseFactory.of(7.0933, 8.0113, -90);
    private final Pose point2Control1 = poseFactory.of(8.9248, 17.4507, 0);
    private final Pose launchPoint2 = poseFactory.of(17.68, 118.74, 51);
    private final Pose point3Control1 = poseFactory.of(20.0756, 35.4089, 0);
    private final Pose pickupPoint2 = poseFactory.of(47.0, 124.867, 90);
    private final Pose point4Control1 = poseFactory.of(48.6632, 118.9488, 0);
    private final Pose launchPoint3 = poseFactory.of(17.68, 118.74, 51);
    private final Pose pickupPoint3 = poseFactory.of(13.8634, 45.2, 180);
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
        spindexer = hardwareMap.get(DcMotorEx.class, "spindexer");

        distanceSensorRight = hardwareMap.get(DistanceSensor .class, "color_sensor_right");
        distanceSensorLeft = hardwareMap.get(DistanceSensor.class, "color_sensor_left");

        feederRight = hardwareMap.get(DcMotor.class, "frontFeed");
        feederLeft = hardwareMap.get(DcMotor.class, "backFeed");

        armRight = hardwareMap.get(Servo.class, "arm_right");
        armLeft = hardwareMap.get(Servo.class, "arm_left");

        spindexerIndexer = new SpindexerIndexer();

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients launcherDefaultPidf = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                launcherDefaultPidf.p * LAUNCHER_P_MULTIPLIER,
                launcherDefaultPidf.i,
                launcherDefaultPidf.d,
                launcherDefaultPidf.f));

        spindexer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        spindexer.setTargetPosition(0);
        spindexer.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        spindexer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spindexer.setVelocityPIDFCoefficients(5.46, 0.55, 0.0, 54.6);
        spindexer.setPositionPIDFCoefficients(5.0);
        spindexer.setPower(INDEXER_SPEED);

    }

    @Override
    public void start() {
        launcher.setVelocity(LAUNCH_SPEED);
        armRight.setPosition(RIGHT_ARM_UP);
        armLeft.setPosition(LEFT_ARM_UP);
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

    private void launchFull360() {
        targetAngleDeg -= 360.0;
        applyTargetAngleToMotor(FLUSH_SPEED);
    }
    private void rotateBySegments(int deltaSegments, double power) {
        targetAngleDeg += deltaSegments * SEGMENT_ANGLE_DEG;
        applyTargetAngleToMotor(power);
    }
    private void applyTargetAngleToMotor(double power) {
        int targetTicks = (int) Math.round((targetAngleDeg / 360.0) * TICKS_PER_FULL_360);
        spindexer.setTargetPosition(targetTicks);
        spindexer.setPower(power);
    }
    private boolean isAtTargetPosition() {
        int remainingTicks = Math.abs(spindexer.getTargetPosition() - spindexer.getCurrentPosition());
        return remainingTicks <= TICK_THRESHOLD;
    }

    public Path path1() {
        return Paths.line(start, launchPoint1).linear(start, launchPoint1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, pickupPoint1).linear(point2Start, pickupPoint1);
    }

    public Path path3() {
        return Paths.curve(pickupPoint1, point3Control1, launchPoint2).linear(pickupPoint1, launchPoint2);
    }

    public Path path4() {
        return Paths.curve(launchPoint2, point4Control1, pickupPoint2).linear(launchPoint2, pickupPoint2);
    }

    public Path path5() {
        return Paths.line(pickupPoint2, launchPoint3).linear(pickupPoint2, launchPoint3);
    }

    public Path path6() {
        return Paths.curve(launchPoint3, point6Control1, pickupPoint3).linear(launchPoint3, pickupPoint3);
    }

    public Path path7() {
        return Paths.curve(pickupPoint3, point7Control1, OpModeStorage.autonomousEndPose).linear(pickupPoint3, OpModeStorage.autonomousEndPose);
    }


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(1000),

                follow(follower, path1()),

                launchCommand,
                homeSpindexer,
                instant(() -> feederRight.setPower(-INTAKE_SPEED)),

                follow(follower, path2()),

                intakeSpin,
                instant(() -> feederRight.setPower(0.0)),

                follow(follower, path3()),

                launchCommand,
                homeSpindexer,
                instant(() -> feederRight.setPower(-INTAKE_SPEED)),
                instant(() -> {
                    armRight.setPosition(RIGHT_ARM_DOWN);
                    armLeft.setPosition(LEFT_ARM_DOWN);
                }),

                follow(follower, path4()),

                intakeSpin,
                instant(() -> feederRight.setPower(0.0)),

                follow(follower, path5()),

                instant(() -> {
                    armRight.setPosition(RIGHT_ARM_UP);
                    armLeft.setPosition(LEFT_ARM_UP);
                }),
                launchCommand,
                homeSpindexer,
                instant(() -> feederRight.setPower(-INTAKE_SPEED)),
                instant(() -> {
                    armRight.setPosition(RIGHT_ARM_DOWN);
                    armLeft.setPosition(LEFT_ARM_DOWN);
                }),

                follow(follower, path6()),

                intakeSpin,
                instant(() -> feederRight.setPower(0.0)),

                follow(follower, path7()),

                instant(() -> {
                    armRight.setPosition(RIGHT_ARM_UP);
                    armLeft.setPosition(LEFT_ARM_UP);
                })
        );
    }

    Command launchCommand = Command.build()
            .setStart(() -> {
                launchFull360();
            })
            .setDone(() -> isAtTargetPosition());

    Command homeSpindexer = Command.build()
            .setStart(() -> {
                spindexerIndexer.resetTracker();
                homingTimer = new Timer();
                homingTimer.reset();
                spindexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                spindexer.setPower(-HOMING_SPEED);
            })
            .setDone(() -> {
                boolean armDetected = distanceSensorLeft.getDistance(DistanceUnit.CM) < ARM_THRESHOLD_CM;
                boolean homingTimedOut = homingTimer != null
                        && homingTimer.get(TimeUnit.MILLISECONDS) > HOMING_TIMEOUT_MS;

                return (armDetected || homingTimedOut);
            })
            .setEnd(endCondition -> {
                spindexer.setPower(0.0);
                spindexer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                spindexer.setTargetPosition(0);
                spindexer.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                spindexer.setPower(INDEXER_SPEED);

                targetAngleDeg = 0.0;
                spindexerIndexer.resetTracker();
                homingTimer = null;
            });

    Command intakeSpin = Command.build()
            .setStart(() -> {
                commandTimer.reset();
                targetAngleDeg += -6 * SEGMENT_ANGLE_DEG;
                int targetTicks = (int) Math.round((targetAngleDeg / 360.0) * TICKS_PER_FULL_360);
                spindexer.setTargetPosition(targetTicks);
                spindexer.setPower(0.075);
            })
            .setDone(() -> {
                int remainingTicks = Math.abs(spindexer.getTargetPosition() - spindexer.getCurrentPosition());
                return (remainingTicks <= TICK_THRESHOLD) || (commandTimer.get(TimeUnit.MILLISECONDS) > 3000);
            });
}
