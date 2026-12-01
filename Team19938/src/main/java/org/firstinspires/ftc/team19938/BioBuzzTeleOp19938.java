/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
package org.firstinspires.ftc.team19938;

import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.concurrent.TimeUnit;

/*
 * Controls (gamepad1):
 *   Left stick  - drive (field relative)      Right stick X - turn
 *   A           - reset heading (point robot away from you first). Only affects how the
 *                 left stick feels; saved goals are kept and still aim correctly.
 *   Triggers    - fire (either trigger): one full spindexer turn, ONE shot cycle per pull
 *   Dpad down   - tell the robot the spindexer is empty (fixes a wrong ball count)
 *   X           - retry after a jam (lights all red + rumble = it gave up)
 *   Dpad left   - SET the LEFT goal:  press while squared up against the wall in front of it,
 *                 launcher pointing at it. Goal = GOAL_DISTANCE_IN straight out of the launcher.
 *   Dpad right  - SET the RIGHT goal the same way. Press again any time you're at that wall
 *                 to wipe out drift (e.g. right after shooting from there).
 *   Left bumper (hold)  - turn so the launcher points at the LEFT goal
 *   Right bumper (hold) - turn so the launcher points at the RIGHT goal
 *                         (left stick still drives while aiming; rumble = that goal isn't saved yet)
 *
 * Intaking is automatic: drive forward to intake from the front, backward to intake from the back.
 */
@TeleOp(name = "TeleOp-19938", group = "Robot")
public class BioBuzzTeleOp19938 extends OpMode {

    public static final double  BALL_THRESHOLD_CM = 8;
    public static final int     TICKS_PER_FULL_360 = 288;
    public static final double  INDEXER_SPEED = 1.0;    // max; was 0.85
    public static final double  FLUSH_SPEED = 0.8;    // firing speed; was 0.2, then 0.5
    public static final double  LAUNCH_SPEED = 1800;        // ticks per second
    public static final double  LAUNCH_TOLERANCE = 100;     // ticks per second

    // Launcher velocity P = the hub's default P times this. Higher = wheel fights back harder
    // when a ball slows it down. If the wheel speed starts hunting/buzzing, lower it.
    public static final double  LAUNCHER_P_MULTIPLIER = 2.0;
    public static final boolean REQUIRE_LAUNCHER_READY = true;  // set false if B ever refuses to fire
    public static final int     TICK_THRESHOLD = 8;
    // Feeders restart when the pocket is within FEED_READY_TICKS, OR it's within TICK_THRESHOLD
    // and has stopped moving. (The motor often settles a few ticks off target, so waiting for
    // 3 ticks alone could leave the feeder off forever.)
    public static final int     FEED_READY_TICKS = 3;
    public static final double  SETTLED_VELOCITY = 10;    // ticks/sec: slower than this = stopped
    public static final double  TRIGGER_FIRE = 0.5;       // how far to pull a trigger to fire

    // ---- Seating kick before each indexing move ----
    // Back up a few degrees (opposite to the move) so an off-center ball drops into its
    // pocket, then make the real move. Set SEAT_BACKSTEP_DEG = 0 to turn it off.
    public static final double  SEAT_BACKSTEP_DEG = 0;   // off (was 10) to speed up feeding
    public static final int     SEAT_ARRIVE_TICKS = 2;      // close enough to the backstep spot
    public static final int     SEAT_TIMEOUT_MS = 150;      // don't wait longer than this for it
    public static final int     DETECTION_TIMEOUT_MS = 120;   // was 250; raise if balls catch at the top

    // When firing starts, run BOTH feeders backward to clear a trapped 5th ball
    public static final double  FIRE_EJECT_POWER = 0.3;
    public static final int     FIRE_EJECT_MS = 500;
    public static final boolean DUAL_INTAKE = true;         // false = front intake only (old behavior)

    // ---- Jam detection ----
    // If the spindexer moves less than STALL_PROGRESS_TICKS in STALL_TIME_MS while it still
    // has somewhere to go, call it jammed: back up, wait for the ball to drop, try again.
    public static final int     STALL_TIME_MS = 200;
    public static final int     STALL_PROGRESS_TICKS = 3;
    public static final int     UNJAM_DWELL_MS = 250;        // pause at the backed-up spot (feeder runs)
    public static final int     UNJAM_BACKUP_TIMEOUT_MS = 500;
    public static final int     FIRING_BACKOFF_TICKS = 30;   // how far to back up if it jams while firing
    public static final int     MAX_UNJAM_TRIES = 3;         // then stop, flash red, wait for X

    // ---- Homing at the start of TeleOp ----
    // Turn slowly until a spindexer leg passes the BACK sensor, then park on the middle of it.
    // Leg centered on the back sensor = pocket centered on the front intake = "front-aligned".
    // Readings: floor/empty pocket ~11.3 cm, leg 7-8 cm.
    public static final boolean HOME_AT_START = true;
    public static final double  HOMING_POWER = 0.15;
    public static final double  LEG_MIN_CM = 6.5;
    public static final double  LEG_MAX_CM = 9.5;
    public static final int     MIN_LEG_TICKS = 2;    // narrower = sensor noise, ignore
    public static final int     MAX_LEG_TICKS = 30;   // wider = probably a ball, not a leg, ignore
    public static final double  HOMING_TIMEOUT_S = 5.0;

    // One SpindexerIndexer "step" = this direction in encoder ticks.
    // The old code turned negative after a front intake, so keep -1.
    public static final int     STEP_DIRECTION = -1;

    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;
    private DcMotor feederRight;   // frontFeed
    private DcMotor feederLeft;    // backFeed
    private DcMotorEx launcher;
    private DcMotorEx spindexer;
    private DistanceSensor distanceSensorRight;   // front intake sensor
    private DistanceSensor distanceSensorLeft;    // back intake sensor
    private SpindexerIndexer spindexerIndexer;
    private DirectionalIntaking directionalIntaking;
    private SpindexerState spindexerState;
    private Timer detectionTimer = null;

    private boolean lastTrigger = false;
    private PIDFCoefficients launcherDefaultPidf;
    private final ElapsedTime fireEjectTimer = new ElapsedTime();
    private boolean fireEjecting = false;
    private boolean lastDpadDown = false;
    private boolean lastX = false;

    // Jam tracking
    private final ElapsedTime progressTimer = new ElapsedTime();
    private final ElapsedTime unjamTimer = new ElapsedTime();
    private int lastProgressPos = 0;
    private int moveStartTarget = 0;     // where the spindexer was lined up before this move
    private int moveGoalTarget = 0;      // where this move is trying to get to
    private double moveGoalPower = 0;
    private SpindexerState resumeState = SpindexerState.INDEXING;
    private boolean unjamBackingUp = false;
    private int unjamTries = 0;
    private final ElapsedTime seatTimer = new ElapsedTime();
    private int seatTarget = 0;

    // Homing
    private int homeOffset = 0;          // encoder position that counts as "front-aligned"
    private int homingStartPos = 0;
    private int legStartPos = 0;
    private boolean legSeen = false;
    private String homeResult = "not run";
    private final ElapsedTime homingTimer = new ElapsedTime();

    // goBILDA RGB Indicator Lights on expansion hub servo ports, named "one".."four".
    // They're driven like servos: the position picks the color.
    // If yellow comes out orange or green on your lights, nudge LIGHT_YELLOW by 0.01-0.02.
    public static final double LIGHT_OFF    = 0.0;
    public static final double LIGHT_YELLOW = 0.388;
    public static final double LIGHT_RED    = 0.277;   // jammed (same caveat: nudge if it's off)
    private final Servo[] ballLights = new Servo[4];
    private int lightsShowing = -1;   // so we only send new colors when the count changes

    public enum SpindexerState {
        INDEXING, // spindexer moving to line up an empty slot
        FIRING,   // spindexer doing a full turn past the launcher
        FILLED,   // 4 balls, launcher slot empty, waiting for a trigger
        IDLE,     // waiting for a ball (or a trigger)
        UNJAMMING,// stalled: backing up, letting the ball drop, then retrying
        JAMMED,   // gave up after MAX_UNJAM_TRIES: lights red, press X to retry
        SEATING,  // small backstep before an indexing move
        HOMING    // start of TeleOp: finding a leg with the back sensor
    }


    // ---- goBILDA Pinpoint (named "pinpoint") ----
    // The ONLY heading source (hub IMU is not used).
    // If the Pinpoint stops reporting READY, the drive holds the last good heading,
    // and auto-aim turns off until it recovers.
    // The offsets/directions only matter for X/Y position (autonomous), not heading:
    //   X offset = how far LEFT of center the forward pod is (left = +)
    //   Y offset = how far FORWARD of center the strafe pod is (forward = +)
    public static final double  PINPOINT_X_OFFSET_MM = 7 * 25.4;  // forward pod: 7" LEFT of center
    public static final double  PINPOINT_Y_OFFSET_MM = 0;         // strafe pod: even with center front-to-back
    // (its 7" to the right doesn't matter for a strafe pod)
    // ---- Starting pose (inches, Pinpoint coordinates) ----
    // Goals are saved during the match with the D-pad, so these can stay 0.
    public static final double  START_X_IN = 0;
    public static final double  START_Y_IN = 0;
    public static final double  START_HEADING_DEG = 0;

    // Which way the launcher shoots relative to the robot's front.
    // 0 = out the front, 180 = out the back, 90 = out the left side, -90 = out the right side.
    public static final double  LAUNCHER_DIRECTION_DEG = -90; // launcher side = Pinpoint -Y (was 90: put goals behind)

    // Aim turning control
    // If aiming spins in circles but the heading test below passes, set this true.
    public static final boolean AIM_TURN_REVERSED = false;
    public static final double  AIM_KP = 1.2;           // turn power per radian of error
    public static final double  AIM_MIN_POWER = 0.06;   // enough to overcome friction
    public static final double  AIM_MAX_POWER = 0.6;
    public static final double  AIM_TOLERANCE_DEG = 2.0;

    // Distance from the robot's center (squared up against the wall) to the goal, measured
    // along the launcher direction.
    public static final double  GOAL_DISTANCE_IN = 48;

    // Saved goal spots (inches). Not set until the driver presses the D-pad at each goal's wall.
    private boolean leftGoalSet = false, rightGoalSet = false;
    private double leftGoalX, leftGoalY, rightGoalX, rightGoalY;
    private boolean aimAtRight = false;   // which goal the held bumper is aiming at
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private boolean aiming = false;
    private boolean lastRightBumper = false, lastLeftBumper = false;
    private boolean onTarget = false;
    private double aimErrorDeg = 0;
    private double aimWantedDeg = 0;

    private GoBildaPinpointDriver pinpoint;
    private boolean usingPinpoint = false;
    private double lastGoodHeadingRad = 0;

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

        distanceSensorRight.resetDeviceConfigurationForOpMode();
        distanceSensorLeft.resetDeviceConfigurationForOpMode();

        // Left motors reversed for mecanum
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // setVelocity() needs the encoder mode
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Raise only P; keep the hub's default I, D and F
        launcherDefaultPidf = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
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

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();   // robot must be still during init (~0.25 s)

        spindexerIndexer = new SpindexerIndexer();
        directionalIntaking = new DirectionalIntaking(
                frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive,
                feederRight, feederLeft);
        directionalIntaking.setDualInputEnabled(DUAL_INTAKE);

        ballLights[0] = hardwareMap.get(Servo.class, "one");
        ballLights[1] = hardwareMap.get(Servo.class, "two");
        ballLights[2] = hardwareMap.get(Servo.class, "three");
        ballLights[3] = hardwareMap.get(Servo.class, "four");
        updateBallLights();   // all off at the start

        spindexerState = SpindexerState.IDLE;
    }

    /** Turn power that points the launcher at the selected aim point. */
    private double aimTurnPower(double headingRad) {
        Pose2D p = pinpoint.getPosition();
        double x = p.getX(DistanceUnit.INCH);
        double y = p.getY(DistanceUnit.INCH);
        double tx = aimAtRight ? rightGoalX : leftGoalX;
        double ty = aimAtRight ? rightGoalY : leftGoalY;

        double angleToTarget = Math.atan2(ty - y, tx - x);
        double wantedHeading = angleToTarget - Math.toRadians(LAUNCHER_DIRECTION_DEG);
        double error = AngleUnit.normalizeRadians(wantedHeading - headingRad);   // + = need to turn CCW
        aimErrorDeg = Math.toDegrees(error);
        aimWantedDeg = Math.toDegrees(AngleUnit.normalizeRadians(wantedHeading));

        if (Math.abs(aimErrorDeg) <= AIM_TOLERANCE_DEG) {
            onTarget = true;
            return 0.0;
        }
        double power = AIM_KP * Math.abs(error) + AIM_MIN_POWER;
        power = Math.min(power, AIM_MAX_POWER);
        // Turn input is + = clockwise, heading is + = counter-clockwise, so flip the sign
        double turnCmd = -Math.signum(error) * power;
        return AIM_TURN_REVERSED ? -turnCmd : turnCmd;
    }

    @Override
    public void start() {
        if (pinpoint != null) {
            // Where the robot starts on the field (resetPosAndIMU in init has finished by now)
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, START_X_IN, START_Y_IN,
                    AngleUnit.DEGREES, START_HEADING_DEG));
        }
        if (HOME_AT_START) {
            // Spin slowly (speed-controlled) in the normal indexing direction
            spindexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            spindexer.setPower(STEP_DIRECTION * HOMING_POWER);
            homingStartPos = spindexer.getCurrentPosition();
            legSeen = false;
            homingTimer.reset();
            spindexerState = SpindexerState.HOMING;
            homeResult = "homing...";
        }
    }

    @Override
    public void loop() {
        // ---- Read everything once per loop (sensor reads are slow) ----
        double frontCm = distanceSensorRight.getDistance(DistanceUnit.CM);
        double backCm  = distanceSensorLeft.getDistance(DistanceUnit.CM);

        // Buttons: true only on the loop the button goes down
        boolean currTrigger = gamepad1.right_trigger > TRIGGER_FIRE || gamepad1.left_trigger > TRIGGER_FIRE;
        boolean launchPressed = currTrigger && !lastTrigger;   // one shot cycle per pull
        lastTrigger = currTrigger;

        boolean currDpadDown = gamepad1.dpad_down;
        boolean resetPressed = currDpadDown && !lastDpadDown;
        lastDpadDown = currDpadDown;

        boolean currX = gamepad1.x;
        boolean retryPressed = currX && !lastX;
        lastX = currX;

        // Flywheel stays off while homing, in case a ball turns past the launcher
        launcher.setVelocity(spindexerState == SpindexerState.HOMING ? 0 : LAUNCH_SPEED);
        boolean launcherReady = !REQUIRE_LAUNCHER_READY
                || Math.abs(launcher.getVelocity() - LAUNCH_SPEED) <= LAUNCH_TOLERANCE;

        // ---- Heading from the Pinpoint ----
        pinpoint.update();
        usingPinpoint = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (usingPinpoint) {
            lastGoodHeadingRad = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        }
        double headingRad = lastGoodHeadingRad;   // holds last good value if Pinpoint drops out

        if (gamepad1.a) {
            // Zero heading only; keep X/Y. Faster than resetPosAndIMU and safe while moving.
            Pose2D p = pinpoint.getPosition();
            // Saved goals are rotated into the new heading frame so they stay correct.
            double oldHeading = p.getHeading(AngleUnit.RADIANS);
            double hx = p.getX(DistanceUnit.INCH), hy = p.getY(DistanceUnit.INCH);
            double c = Math.cos(-oldHeading), sn = Math.sin(-oldHeading);
            if (leftGoalSet) {
                double dx = leftGoalX - hx, dy = leftGoalY - hy;
                leftGoalX = hx + c * dx - sn * dy;
                leftGoalY = hy + sn * dx + c * dy;
            }
            if (rightGoalSet) {
                double dx = rightGoalX - hx, dy = rightGoalY - hy;
                rightGoalX = hx + c * dx - sn * dy;
                rightGoalY = hy + sn * dx + c * dy;
            }
            pinpoint.setPosition(new Pose2D(DistanceUnit.MM,
                    p.getX(DistanceUnit.MM), p.getY(DistanceUnit.MM), AngleUnit.RADIANS, 0));
            lastGoodHeadingRad = 0;
            headingRad = 0;
        }

        // ---- Set goal spots: press while squared against the wall, launcher at the goal ----
        boolean dpadLeftPressed  = gamepad1.dpad_left  && !lastDpadLeft;
        boolean dpadRightPressed = gamepad1.dpad_right && !lastDpadRight;
        lastDpadLeft  = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        if ((dpadLeftPressed || dpadRightPressed) && usingPinpoint) {
            Pose2D here = pinpoint.getPosition();
            double launchDir = here.getHeading(AngleUnit.RADIANS) + Math.toRadians(LAUNCHER_DIRECTION_DEG);
            double gx = here.getX(DistanceUnit.INCH) + GOAL_DISTANCE_IN * Math.cos(launchDir);
            double gy = here.getY(DistanceUnit.INCH) + GOAL_DISTANCE_IN * Math.sin(launchDir);
            if (dpadLeftPressed) {
                leftGoalX = gx;
                leftGoalY = gy;
                leftGoalSet = true;
            } else {
                rightGoalX = gx;
                rightGoalY = gy;
                rightGoalSet = true;
            }
            gamepad1.rumble(150);   // quick buzz = saved
        }

        // ---- Drive + feeders ----
        // Feeder keeps pushing while a ball is being confirmed (holds it seated);
        // it only pauses while the spindexer is actually turning.
        // (During the unjam pause the feeder is allowed to run, to push the ball down into the slot.)
        int spindexerError = Math.abs(spindexer.getTargetPosition() - spindexer.getCurrentPosition());
        boolean pocketReady = spindexerError <= FEED_READY_TICKS
                || (spindexerError <= TICK_THRESHOLD && Math.abs(spindexer.getVelocity()) < SETTLED_VELOCITY);
        boolean spindexerMoving = !pocketReady
                || spindexerState == SpindexerState.INDEXING
                || spindexerState == SpindexerState.FIRING
                || spindexerState == SpindexerState.JAMMED
                || spindexerState == SpindexerState.HOMING
                || spindexerState == SpindexerState.SEATING
                || (spindexerState == SpindexerState.UNJAMMING && unjamBackingUp);
        double turnOverride = Double.NaN;
        // Right bumper -> right goal, left bumper -> left goal (right wins if both held)
        boolean wantRight = gamepad1.right_bumper;
        boolean wantLeft  = gamepad1.left_bumper && !wantRight;
        aimAtRight = wantRight;
        boolean goalSaved = wantRight ? rightGoalSet : (wantLeft && leftGoalSet);
        aiming = (wantRight || wantLeft) && goalSaved && usingPinpoint;
        onTarget = false;
        if (aiming) {
            turnOverride = aimTurnPower(headingRad);
        }
        boolean bumperPressed = (gamepad1.right_bumper && !lastRightBumper)
                || (gamepad1.left_bumper && !lastLeftBumper);
        if (bumperPressed && (wantRight || wantLeft) && !goalSaved) {
            gamepad1.rumbleBlips(2);   // that goal hasn't been saved yet
        }
        lastRightBumper = gamepad1.right_bumper;
        lastLeftBumper  = gamepad1.left_bumper;
        if (fireEjecting && fireEjectTimer.milliseconds() > FIRE_EJECT_MS) {
            fireEjecting = false;
        }
        directionalIntaking.setEjectAll(fireEjecting ? FIRE_EJECT_POWER : 0.0);
        directionalIntaking.update(gamepad1, spindexerIndexer, spindexerMoving, headingRad, turnOverride);

        SpindexerIndexer.Side side = directionalIntaking.getActiveSide();
        boolean ballAtIntake = (side == SpindexerIndexer.Side.FRONT)
                ? frontCm < BALL_THRESHOLD_CM
                : backCm  < BALL_THRESHOLD_CM;

        // ---- Spindexer state machine ----
        switch (spindexerState) {
            case INDEXING:
                if (isAtTargetPosition()) {
                    unjamTries = 0;
                    spindexerState = spindexerIndexer.isFull() ? SpindexerState.FILLED : SpindexerState.IDLE;
                } else if (isStalled()) {
                    startUnjam(SpindexerState.INDEXING);
                }
                break;

            case FIRING:
                if (isAtTargetPosition()) {
                    unjamTries = 0;
                    spindexer.setPower(INDEXER_SPEED);
                    spindexerState = SpindexerState.IDLE;
                } else if (isStalled()) {
                    startUnjam(SpindexerState.FIRING);
                }
                break;

            case SEATING:
                if (Math.abs(spindexer.getCurrentPosition() - seatTarget) <= SEAT_ARRIVE_TICKS
                        || seatTimer.milliseconds() > SEAT_TIMEOUT_MS) {
                    spindexer.setTargetPosition(moveGoalTarget);   // now the real move
                    spindexer.setPower(moveGoalPower);
                    resetProgress();
                    spindexerState = SpindexerState.INDEXING;
                }
                break;

            case UNJAMMING:
                if (unjamBackingUp) {
                    // Wait until it's backed up (or give up backing after a timeout), then pause
                    if (isAtTargetPosition() || unjamTimer.milliseconds() > UNJAM_BACKUP_TIMEOUT_MS) {
                        unjamBackingUp = false;
                        unjamTimer.reset();
                    }
                } else if (unjamTimer.milliseconds() > UNJAM_DWELL_MS) {
                    retryMove();   // ball should have dropped: try the original move again
                }
                break;

            case HOMING: {
                int pos = spindexer.getCurrentPosition();
                boolean legAtBack = backCm >= LEG_MIN_CM && backCm <= LEG_MAX_CM;

                if (legAtBack && !legSeen) {
                    legSeen = true;
                    legStartPos = pos;                   // leading edge of the leg
                } else if (!legAtBack && legSeen) {
                    legSeen = false;                     // trailing edge
                    int width = Math.abs(pos - legStartPos);
                    if (width >= MIN_LEG_TICKS && width <= MAX_LEG_TICKS) {
                        finishHoming((legStartPos + pos) / 2, "found leg (" + width + " ticks wide)");
                        break;
                    }
                }
                if (Math.abs(pos - homingStartPos) > TICKS_PER_FULL_360 * 1.5
                        || homingTimer.seconds() > HOMING_TIMEOUT_S) {
                    finishHoming(pos, "FAILED - no leg found, using current spot");
                }
                break;
            }

            case JAMMED:
                // Spindexer sits at the backed-up spot. Driver clears it, then presses X.
                if (retryPressed) {
                    unjamTries = 0;
                    retryMove();
                }
                break;

            case FILLED:
                if (launchPressed && launcherReady) {
                    fire();
                } else if (resetPressed) {
                    spindexerIndexer.resetCount();
                    spindexerState = SpindexerState.IDLE;
                }
                break;

            case IDLE:
                if (launchPressed && launcherReady) {
                    fire();   // a trigger always does a full turn, even if we think it's empty (clears jams)
                    break;
                }
                if (resetPressed) {
                    spindexerIndexer.resetCount();
                    detectionTimer = null;
                }
                if (spindexerIndexer.isFull()) {
                    detectionTimer = null;
                    spindexerState = SpindexerState.FILLED;
                    break;
                }

                // Driver switched direction: line up an empty slot on the new side first
                if (side != spindexerIndexer.getPreparedSide()) {
                    detectionTimer = null;
                    if (spindexerIndexer.prepareFor(side)) {
                        startIndexMove();
                    }
                    break;
                }

                // Ball must be seen the WHOLE time for DETECTION_TIMEOUT_MS before we count it
                if (ballAtIntake) {
                    if (detectionTimer == null) {
                        detectionTimer = new Timer();
                        detectionTimer.reset();
                    } else if (detectionTimer.get(TimeUnit.MILLISECONDS) > DETECTION_TIMEOUT_MS) {
                        detectionTimer = null;
                        spindexerIndexer.ballLoaded(side);
                        if (spindexerIndexer.isFull()) {
                            spindexerState = SpindexerState.FILLED;   // no move: launcher slot already empty
                        } else {
                            startIndexMove();
                        }
                    }
                } else {
                    detectionTimer = null;   // ball gone: cancel
                }
                break;
        }

        updateBallLights();

        telemetry.addData("State", spindexerState);
        telemetry.addData("Home", homeResult);
        telemetry.addData("Pinpoint", usingPinpoint ? "READY"
                : pinpoint.getDeviceStatus() + "  (holding last heading, aim off)");
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(headingRad));
        {
            Pose2D p = pinpoint.getPosition();
            telemetry.addData("Left goal",  leftGoalSet
                    ? String.format("%.1f, %.1f", leftGoalX, leftGoalY) : "not set (dpad left at its wall)");
            telemetry.addData("Right goal", rightGoalSet
                    ? String.format("%.1f, %.1f", rightGoalX, rightGoalY) : "not set (dpad right at its wall)");
            telemetry.addData("Aim", !aiming ? "off (hold a bumper)"
                    : String.format("%s  want %.0f deg, error %.1f deg",
                    onTarget ? "ON TARGET" : "turning", aimWantedDeg, aimErrorDeg));
            telemetry.addData("Pinpoint X / Y (in)", "%.1f / %.1f",
                    p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH));
        }
        telemetry.addData("BALLS", spindexerIndexer.getBallCount());
        telemetry.addData("Unjam tries", unjamTries);
        telemetry.addData("Intake side / ready side", "%s / %s", side, spindexerIndexer.getPreparedSide());
        telemetry.addData("Spindexer target / actual", "%d / %d",
                spindexer.getTargetPosition(), spindexer.getCurrentPosition());
        telemetry.addData("Launcher vel / ready", "%.0f / %b", launcher.getVelocity(), launcherReady);
        PIDFCoefficients lp = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry.addData("Launcher PIDF (default P)", "%.2f %.2f %.2f %.2f  (%.2f)",
                lp.p, lp.i, lp.d, lp.f, launcherDefaultPidf.p);
        telemetry.addData("Front / back distance (cm)", "%.1f / %.1f", frontCm, backCm);
        telemetry.update();
    }

    /** One yellow light per ball: 1 ball = light "one", 4 balls = all four. */
    private void updateBallLights() {
        boolean jammed = spindexerState == SpindexerState.JAMMED;
        int count = spindexerIndexer.getBallCount();
        int show = jammed ? -2 : count;
        if (show == lightsShowing) {
            return;   // nothing changed, don't spam the hub
        }
        for (int i = 0; i < ballLights.length; i++) {
            if (jammed) {
                ballLights[i].setPosition(LIGHT_RED);
            } else {
                ballLights[i].setPosition(i < count ? LIGHT_YELLOW : LIGHT_OFF);
            }
        }
        lightsShowing = show;
    }

    private void fire() {
        detectionTimer = null;
        fireEjectTimer.reset();   // both feeders reverse for FIRE_EJECT_MS
        fireEjecting = true;
        spindexerIndexer.fired();
        moveSpindexer(FLUSH_SPEED);
        spindexerState = SpindexerState.FIRING;
    }

    /** Park on the leg center and call that "front-aligned" from now on. */
    private void finishHoming(int center, String result) {
        homeOffset = center;
        homeResult = result;
        moveStartTarget = center;
        moveGoalTarget = center;
        moveGoalPower = INDEXER_SPEED;
        spindexer.setTargetPosition(center);               // target first, then mode
        spindexer.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        spindexer.setPower(INDEXER_SPEED);
        resetProgress();
        spindexerState = SpindexerState.INDEXING;          // waits to arrive, with jam protection
    }

    /** True if we still have somewhere to go but haven't moved for STALL_TIME_MS. */
    private boolean isStalled() {
        int pos = spindexer.getCurrentPosition();
        if (Math.abs(pos - lastProgressPos) >= STALL_PROGRESS_TICKS) {
            lastProgressPos = pos;
            progressTimer.reset();
            return false;
        }
        return progressTimer.milliseconds() > STALL_TIME_MS;
    }

    private void resetProgress() {
        lastProgressPos = spindexer.getCurrentPosition();
        progressTimer.reset();
    }

    /** Stalled: back up so the ball can drop, then retry. */
    private void startUnjam(SpindexerState stateToResume) {
        unjamTries++;
        resumeState = stateToResume;

        int backup;
        if (stateToResume == SpindexerState.INDEXING) {
            backup = moveStartTarget;   // all the way back: slot lines up with the intake again
        } else {
            int pos = spindexer.getCurrentPosition();
            backup = pos - (int) Math.signum(moveGoalTarget - pos) * FIRING_BACKOFF_TICKS;
        }
        spindexer.setTargetPosition(backup);
        spindexer.setPower(INDEXER_SPEED);
        unjamBackingUp = true;
        unjamTimer.reset();

        if (unjamTries > MAX_UNJAM_TRIES) {
            spindexerState = SpindexerState.JAMMED;
            gamepad1.rumble(500);
        } else {
            spindexerState = SpindexerState.UNJAMMING;
        }
    }

    /** Head back to the original goal of the move that jammed. */
    private void retryMove() {
        spindexer.setTargetPosition(moveGoalTarget);
        spindexer.setPower(moveGoalPower);
        resetProgress();
        spindexerState = resumeState;
    }

    /** Indexing move with a small backstep first (see SEAT_BACKSTEP_DEG). */
    private void startIndexMove() {
        moveSpindexer(INDEXER_SPEED);   // sets moveStartTarget / moveGoalTarget and starts moving
        int backTicks = (int) Math.round(SEAT_BACKSTEP_DEG / 360.0 * TICKS_PER_FULL_360);
        int dir = (int) Math.signum(moveGoalTarget - moveStartTarget);
        if (backTicks <= 0 || dir == 0) {
            spindexerState = SpindexerState.INDEXING;
            return;
        }
        seatTarget = moveStartTarget - dir * backTicks;   // opposite way to the move
        spindexer.setTargetPosition(seatTarget);
        seatTimer.reset();
        spindexerState = SpindexerState.SEATING;
    }

    /** Send the spindexer to wherever SpindexerIndexer says it should be. */
    private void moveSpindexer(double power) {
        // Steps are half-slots (36 deg = 28.8 ticks); round the TOTAL so error never builds up.
        int target = homeOffset + STEP_DIRECTION * (int) Math.round(
                spindexerIndexer.getSteps() * (double) TICKS_PER_FULL_360 / SpindexerIndexer.HALF_STEPS_PER_REV);
        moveStartTarget = moveGoalTarget;   // last place it was lined up (safe spot to back up to)
        moveGoalTarget = target;
        moveGoalPower = power;
        spindexer.setTargetPosition(target);
        spindexer.setPower(power);
        resetProgress();
    }

    private boolean isAtTargetPosition() {
        return Math.abs(spindexer.getTargetPosition() - spindexer.getCurrentPosition()) <= TICK_THRESHOLD;
    }
}