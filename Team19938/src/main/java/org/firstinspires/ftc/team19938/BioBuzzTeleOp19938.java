package org.firstinspires.ftc.team19938;

import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.concurrent.TimeUnit;

@TeleOp(name = "TeleOp-19938", group = "Robot")
public class BioBuzzTeleOp19938 extends OpMode {

    public static final double BALL_THRESHOLD = 8.5;
    public static final int TICKS_PER_FULL_360 = 288;
    public static final double SEGMENT_ANGLE_DEG = 36.0;
    public static final double INDEXER_SPEED = 1.0;
    public static final double FLUSH_SPEED = 0.7;
    public static final double LAUNCH_SPEED = 1807.0;
    public static final int TICK_THRESHOLD = 8;
    public static final int DETECTION_TIMEOUT_MS = 250;
    public static final double RIGHT_ARM_UP = 0.0;
    public static final double RIGHT_ARM_DOWN = 0.440;
    public static final double LEFT_ARM_UP = 0.460;
    public static final double LEFT_ARM_DOWN = 0.0;
    public static final double HOMING_SPEED = 0.08;
    public static final double ARM_THRESHOLD_CM = 9.0; // Tune on the robot for arm distance
    public static final int HOMING_TIMEOUT_MS = 1500;  // Safety fallback if arm isn't seen

    // Launcher settings
    public static final double LAUNCHER_P_MULTIPLIER = 2.0;

    // Pinpoint settings
    public static final double PINPOINT_X_OFFSET_MM = 7.0 * 25.4;
    public static final double PINPOINT_Y_OFFSET_MM = 0.0;

    // Indicator light settings
    public static final double LIGHT_OFF = 0.0;
    public static final double LIGHT_YELLOW = 0.388;

    public static final double TARGET_RIGHT_X_IN = 60.0;
    public static final double TARGET_RIGHT_Y_IN = 55.0;
    public static final double TARGET_LEFT_X_IN  = 60.0;
    public static final double TARGET_LEFT_Y_IN  = 90.0;

    public static final double AIM_KP = 0.5;
    public static final double AIM_MAX_TURN = 0.30;
    public static final double AIM_TOLERANCE_RAD = Math.toRadians(3.0);
    public static final double STICK_CANCEL_DEADBAND = 0.20;

    public enum AimTarget {
        NONE,
        RIGHT,
        LEFT
    }

    private AimTarget activeAimTarget = AimTarget.NONE;

    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;
    private DcMotor feederRight;
    private DcMotor feederLeft;
    private DcMotorEx launcher;
    private DcMotorEx spindexer;
    private GoBildaPinpointDriver pinpoint;
    private DistanceSensor distanceSensorRight;
    private DistanceSensor distanceSensorLeft;
    private final Servo[] ballLights = new Servo[4];
    private Servo armRight;
    private Servo armLeft;
    private int numLightsOn = -1;
    private double rightArmPosition = 0.0;
    private double leftArmPosition = 0.0;

    private SpindexerIndexer spindexerIndexer;
    private DirectionalIntaking directionalIntaking;
    private SpindexerState spindexerState;

    // Continuous angle target in degrees (clockwise = negative, counter-clockwise = positive).
    // Never calibrated from getCurrentPosition() to prevent drift during settling.
    private double targetAngleDeg = 0.0;
    private SpindexerIndexer.IntakeSide lastObservedSide = SpindexerIndexer.IntakeSide.RIGHT;
    private Timer detectionTimer = null;

    private boolean isUsingPinpoint = true;
    private double lastGoodHeadingRadians = 0.0;

    private Timer homingTimer = null;

    public enum SpindexerState {
        INDEXING,
        FIRING,
        HOMING,
        FILLED,
        IDLE
    }

    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right");

        feederRight = hardwareMap.get(DcMotor.class, "frontFeed");
        feederLeft = hardwareMap.get(DcMotor.class, "backFeed");

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        spindexer = hardwareMap.get(DcMotorEx.class, "spindexer");

        distanceSensorRight = hardwareMap.get(DistanceSensor.class, "color_sensor_right");
        distanceSensorLeft = hardwareMap.get(DistanceSensor.class, "color_sensor_left");

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        ballLights[0] = hardwareMap.get(Servo.class, "one");
        ballLights[1] = hardwareMap.get(Servo.class, "two");
        ballLights[2] = hardwareMap.get(Servo.class, "three");
        ballLights[3] = hardwareMap.get(Servo.class, "four");

        armRight = hardwareMap.get(Servo.class, "arm_right");
        armLeft = hardwareMap.get(Servo.class, "arm_left");

        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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

        pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        //pinpoint.resetPosAndIMU();

        // Wait for it to initialize
        while (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.update();
        }

        //pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 10.1218, 91.7825, AngleUnit.DEGREES, 90));
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, OpModeStorage.autonomousEndPose.x(), OpModeStorage.autonomousEndPose.y(), AngleUnit.RADIANS, OpModeStorage.autonomousEndPose.heading()));
        pinpoint.update();

        spindexerIndexer = new SpindexerIndexer();
        directionalIntaking = new DirectionalIntaking(
                frontLeftDrive,
                frontRightDrive,
                backLeftDrive,
                backRightDrive,
                feederRight,
                feederLeft
        );

        targetAngleDeg = 0.0;
        lastObservedSide = SpindexerIndexer.IntakeSide.RIGHT;
        spindexerState = SpindexerState.IDLE;
        armRight.setPosition(RIGHT_ARM_UP);
        armLeft.setPosition(LEFT_ARM_UP);

        updateLights();

        telemetry.addData("Current position X:     ", pinpoint.getPosition().getX(DistanceUnit.INCH));
        telemetry.addData("Current position Y:     ", pinpoint.getPosition().getY(DistanceUnit.INCH));
        telemetry.addData("Current Heading:        ", pinpoint.getPosition().getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    @Override
    public void loop() {

        // Read the controller inputs
        boolean launchRequested = gamepad1.b;

        //positive = down for arm_right
        if (gamepad1.yWasPressed()) {
            armRight.setPosition(RIGHT_ARM_DOWN);
            armLeft.setPosition(LEFT_ARM_DOWN);
        }

        if (gamepad1.xWasPressed()) {
            armRight.setPosition(RIGHT_ARM_UP);
            armLeft.setPosition(LEFT_ARM_UP);
        }

        if (gamepad1.rightBumperWasPressed()) {
            activeAimTarget = (activeAimTarget == AimTarget.RIGHT) ? AimTarget.NONE : AimTarget.RIGHT;
        }
        if (gamepad1.leftBumperWasPressed()) {
            activeAimTarget = (activeAimTarget == AimTarget.LEFT) ? AimTarget.NONE : AimTarget.LEFT;
        }
        if (Math.abs(gamepad1.right_stick_x) > STICK_CANCEL_DEADBAND) {
            activeAimTarget = AimTarget.NONE;
        }

        //armRight.getPosition()

        // Read pinpoint
        pinpoint.update();

        launcher.setVelocity(LAUNCH_SPEED);

        isUsingPinpoint = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (isUsingPinpoint) {
            lastGoodHeadingRadians = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        }

        double robotXInches = pinpoint.getPosition().getX(DistanceUnit.INCH);
        double robotYInches = pinpoint.getPosition().getY(DistanceUnit.INCH);

        double turnOverride = computeAimTurnOverride(robotXInches, robotYInches, lastGoodHeadingRadians);

        boolean isMoving = !isAtTargetPosition() || detectionTimer != null || spindexerState == SpindexerState.HOMING;
        directionalIntaking.update(gamepad1, spindexerIndexer, isMoving, lastGoodHeadingRadians, turnOverride);

        SpindexerIndexer.IntakeSide activeSide = directionalIntaking.getActiveSide();

        switch (spindexerState) {
            case INDEXING:
                if (isAtTargetPosition()) {
                    spindexerState = spindexerIndexer.isFull() ? SpindexerState.FILLED : SpindexerState.IDLE;
                }
                break;

            case FIRING:
                if (isAtTargetPosition()) {
                    spindexerIndexer.resetTracker();
                    homingTimer = new Timer();
                    homingTimer.reset();
                    spindexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    spindexer.setPower(-HOMING_SPEED); // Slowly rotate CW to find arm on left sensor
                    spindexerState = SpindexerState.HOMING;
                }
                break;

            case FILLED:
                lastObservedSide = activeSide;
                if (launchRequested) {
                    launchFull360();
                    spindexerState = SpindexerState.FIRING;
                }
                break;

            case IDLE:
                boolean ballDetectedRight = distanceSensorRight.getDistance(DistanceUnit.CM) < BALL_THRESHOLD;
                boolean ballDetectedLeft = distanceSensorLeft.getDistance(DistanceUnit.CM) < BALL_THRESHOLD;
                boolean activeSensorTriggered = (activeSide == SpindexerIndexer.IntakeSide.RIGHT)
                        ? ballDetectedRight
                        : ballDetectedLeft;

                if (launchRequested) {
                    launchFull360();
                    detectionTimer = null;
                    lastObservedSide = activeSide;
                    spindexerState = SpindexerState.FIRING;
                } else if (spindexerIndexer.isFull()) {
                    detectionTimer = null;
                    lastObservedSide = activeSide;
                    spindexerState = SpindexerState.FILLED;
                } else if (lastObservedSide != activeSide) {
                    detectionTimer = null;
                    int delta = spindexerIndexer.computeNextSegmentDelta(activeSide, false);
                    if (delta != 0) {
                        rotateBySegments(delta, INDEXER_SPEED);
                        spindexerState = SpindexerState.INDEXING;
                    }
                    lastObservedSide = activeSide;
                } else if (activeSensorTriggered) {
                    if (detectionTimer == null) {
                        detectionTimer = new Timer();
                        detectionTimer.reset();
                    } else if (detectionTimer.get(TimeUnit.MILLISECONDS) > DETECTION_TIMEOUT_MS) {
                        detectionTimer = null;
                        spindexerIndexer.recordCollectedBall(activeSide);
                        if (!spindexerIndexer.isFull()) {
                            int delta = spindexerIndexer.computeNextSegmentDelta(activeSide, true);
                            if (delta != 0) {
                                rotateBySegments(delta, INDEXER_SPEED);
                                spindexerState = SpindexerState.INDEXING;
                            }
                        } else {
                            spindexerState = SpindexerState.FILLED;
                        }
                        lastObservedSide = activeSide;
                    }
                } else {
                    detectionTimer = null;
                }
                break;

            case HOMING:
                boolean armDetected = distanceSensorLeft.getDistance(DistanceUnit.CM) < ARM_THRESHOLD_CM;
                boolean homingTimedOut = homingTimer != null
                        && homingTimer.get(TimeUnit.MILLISECONDS) > HOMING_TIMEOUT_MS;

                if (armDetected || homingTimedOut) {
                    spindexer.setPower(0.0);
                    spindexer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    spindexer.setTargetPosition(0);
                    spindexer.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    spindexer.setPower(INDEXER_SPEED);

                    targetAngleDeg = 0.0;
                    spindexerIndexer.resetTracker();
                    directionalIntaking.forceActiveSide(SpindexerIndexer.IntakeSide.RIGHT);
                    lastObservedSide = SpindexerIndexer.IntakeSide.RIGHT;
                    homingTimer = null;
                    spindexerState = SpindexerState.IDLE;
                }
                break;
        }

        updateLights();

        telemetry.addData("Current position X:     ", pinpoint.getPosition().getX(DistanceUnit.INCH));
        telemetry.addData("Current position Y:     ", pinpoint.getPosition().getY(DistanceUnit.INCH));
        telemetry.addData("Current Heading:        ", pinpoint.getPosition().getHeading(AngleUnit.DEGREES));
        telemetry.addData("Target Angle (deg):     ", "%.1f", targetAngleDeg);
        telemetry.addData("Spindexer Target Ticks: ", spindexer.getTargetPosition());
        telemetry.addData("Spindexer Actual Ticks: ", spindexer.getCurrentPosition());
        telemetry.addData("Spindexer State:        ", spindexerState);
        telemetry.addData("Ball Count:             ", spindexerIndexer.getBallCount());
        telemetry.addData("Left Distance (cm):     ", "%.3f", distanceSensorLeft.getDistance(DistanceUnit.CM));
        telemetry.addData("Right Distance (cm):    ", "%.3f", distanceSensorRight.getDistance(DistanceUnit.CM));
        telemetry.addData("Right Arm position      ", "%.3f", armRight.getPosition());
        telemetry.addData("Left Arm position       ", "%.3f", armLeft.getPosition());
        telemetry.addData("Active timer?           ", detectionTimer != null);
        telemetry.addData("At target position?     ", isAtTargetPosition());
        telemetry.addData("Is moving               ", isMoving);
        telemetry.addData("Active aim target:      ", activeAimTarget);
        telemetry.addData("Turn override:          ", turnOverride);
        telemetry.update();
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

    private void updateLights() {
        int count = spindexerIndexer.getBallCount();
        if (count == numLightsOn) {
            return;
        }
        for (int i = 0; i < ballLights.length; i++) {
            ballLights[i].setPosition((i + 1) <= count ? LIGHT_YELLOW : LIGHT_OFF);
        }
        numLightsOn = count;
    }

    private double computeAimTurnOverride(double robotXIn, double robotYIn, double headingRad) {
        if (activeAimTarget == AimTarget.NONE) {
            return Double.NaN;
        }

        double targetX = (activeAimTarget == AimTarget.RIGHT) ? TARGET_RIGHT_X_IN : TARGET_LEFT_X_IN;
        double targetY = (activeAimTarget == AimTarget.RIGHT) ? TARGET_RIGHT_Y_IN : TARGET_LEFT_Y_IN;

        double dx = targetX - robotXIn;
        double dy = targetY - robotYIn;
        if (Math.hypot(dx, dy) < 1e-6) {
            return 0.0;
        }

        double desiredHeadingRad = Math.atan2(dy, dx) + (Math.PI / 2.0);
        double errorRad = AngleUnit.normalizeRadians(desiredHeadingRad - headingRad);

        telemetry.addData("Heading: ", "%.3f", Math.toDegrees(headingRad));
        telemetry.addData("Desired heading: ", "%.3f", Math.toDegrees(desiredHeadingRad));
        telemetry.addData("Error: ", "%.3f", Math.toDegrees(errorRad));

        if (Math.abs(errorRad) <= AIM_TOLERANCE_RAD) {
            return 0.0;
        }

        double turnCmd = AIM_KP * errorRad;
        turnCmd = Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turnCmd));

        // If the robot spins away from the target on the first test, negate turnCmd (-turnCmd).
        return -turnCmd;
    }
}