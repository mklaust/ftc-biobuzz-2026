package org.firstinspires.ftc.team19938;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Field-relative mecanum drive + picks which intake to run based on which way the robot is driving.
 *
 *   Driving forward  -> front intake (frontFeed, called feederRight here)
 *   Driving backward -> back intake  (backFeed,  called feederLeft here) when dual input is on
 *
 * The active side's feeder stays on (even when the robot is stopped) until there are 4 balls.
 * It pauses only while the spindexer is turning. The other side's feeder runs slowly
 * backward the whole time to push out any ball trying to come in that end.
 */
public class DirectionalIntaking {

    private static final double VELOCITY_THRESHOLD = 0.1;  // stick amount before an intake turns on
    private static final double INTAKE_SPEED = 0.8;
    private static final double FRONT_FEED_SIGN = -1.0;    // front feeder pulls in at negative power
    private static final double BACK_FEED_SIGN  = +1.0;    // GUESS: flip if the back feeder pushes balls away

    private static final double REJECT_SPEED = 0.12;  // other side, slow reverse. If it doesn't turn at all, raise to ~0.15-0.2

    // Active feeder power once we have 4 balls. 0 = stop.
    // Try a small negative (e.g. -0.3) to push a 5th ball back out of the rollers.
    private static final double FULL_POWER = 0.0;

    // true = active feeder pauses while the spindexer is turning, so a ball can't get
    // shoved into the gap between slots and jam. Set false to test fully continuous feeding.
    private static final boolean PAUSE_WHILE_SPINDEXER_MOVES = true;

    // false = frontFeed runs when driving BACKWARD (how this robot is wired/named).
    // If the wrong feeder ever runs again, flip this one value.
    private static final boolean FRONT_FEED_IS_DRIVE_FORWARD = false;

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final DcMotor feederRight;   // "frontFeed"
    private final DcMotor feederLeft;    // "backFeed"

    private boolean dualInputEnabled = false;
    private SpindexerIndexer.Side activeSide = SpindexerIndexer.Side.FRONT;

    public DirectionalIntaking(DcMotor fl, DcMotor fr, DcMotor bl, DcMotor br, DcMotor fR, DcMotor fL) {
        this.frontLeft = fl;
        this.frontRight = fr;
        this.backLeft = bl;
        this.backRight = br;
        this.feederRight = fR;
        this.feederLeft = fL;
    }

    public void setDualInputEnabled(boolean enabled) {
        this.dualInputEnabled = enabled;
        if (!enabled) {
            activeSide = SpindexerIndexer.Side.FRONT;
        }
    }

    /** While > 0, both feeders run backward at this power (clears extra balls). 0 = normal. */
    private double ejectAllPower = 0.0;

    public void setEjectAll(double power) {
        this.ejectAllPower = power;
    }

    public boolean isDualInputEnabled() {
        return dualInputEnabled;
    }

    /** Which intake the driver is heading toward. Sticks to the last direction when stopped. */
    public SpindexerIndexer.Side getActiveSide() {
        return activeSide;
    }

    /** headingRad = robot heading in radians (e.g. from the Pinpoint). */
    public void update(Gamepad driverGamepad, SpindexerIndexer tracker, boolean isSpindexerMoving,
                       double headingRad) {
        update(driverGamepad, tracker, isSpindexerMoving, headingRad, Double.NaN);
    }

    /**
     * turnOverride: if not NaN, use this turn power (-1..1, + = clockwise like the right stick)
     * instead of the driver's right stick. Used for auto-aim. Driving still works normally.
     */
    public void update(Gamepad driverGamepad, SpindexerIndexer tracker, boolean isSpindexerMoving,
                       double headingRad, double turnOverride) {
        double drive  = -driverGamepad.left_stick_y;
        double strafe =  driverGamepad.left_stick_x;
        double turn   =  driverGamepad.right_stick_x;

        // Field relative: rotate the stick direction by the robot's heading
        double theta = Math.atan2(drive, strafe);
        double r = Math.hypot(strafe, drive);
        theta = AngleUnit.normalizeRadians(theta -
                headingRad);
        double newDrive  = r * Math.sin(theta);   // robot-relative forward (raw, used for intake side)
        double newStrafe = r * Math.cos(theta);   // robot-relative right

        // Cube the stick for fine control at low speed. Cube the LENGTH of the move stick
        // (not x and y separately) so diagonals still go the direction you push.
        double rClip = Math.min(r, 1.0);
        double moveScale = (r > 1e-6) ? (rClip * rClip * rClip) / r : 0.0;
        double driveCmd  = newDrive  * moveScale;
        double strafeCmd = newStrafe * moveScale;
        double turnCmd   = Double.isNaN(turnOverride) ? turn * turn * turn : turnOverride;

        // 1. Mecanum drive
        double flPower = driveCmd + strafeCmd + turnCmd;
        double blPower = driveCmd - strafeCmd + turnCmd;
        double frPower = driveCmd - strafeCmd - turnCmd;
        double brPower = driveCmd + strafeCmd - turnCmd;

        double max = Math.max(Math.abs(flPower), Math.max(Math.abs(blPower),
                Math.max(Math.abs(frPower), Math.abs(brPower))));
        if (max > 1.0) {
            flPower /= max;
            blPower /= max;
            frPower /= max;
            brPower /= max;
        }

        frontLeft.setPower(flPower);
        backLeft.setPower(blPower);
        frontRight.setPower(frPower);
        backRight.setPower(brPower);

        // 2. Which side are we heading toward? (keeps the last side when stopped/strafing,
        //    so the spindexer doesn't flip back and forth)
        boolean drivingForward  = newDrive >  VELOCITY_THRESHOLD;
        boolean drivingBackward = newDrive < -VELOCITY_THRESHOLD;

        // "FRONT" = the frontFeed motor + color_sensor_right end of the spindexer.
        // On this robot that end is the REAR when the driver pushes the stick forward.
        boolean towardFrontFeed = FRONT_FEED_IS_DRIVE_FORWARD ? drivingForward  : drivingBackward;
        boolean towardBackFeed  = FRONT_FEED_IS_DRIVE_FORWARD ? drivingBackward : drivingForward;

        if (towardFrontFeed) {
            activeSide = SpindexerIndexer.Side.FRONT;
        } else if (towardBackFeed && dualInputEnabled) {
            activeSide = SpindexerIndexer.Side.BACK;
        }

        // 3. Feeders
        //    Active side: stays ON (even when stopped) until we have 4.
        //    Other side:  runs slowly BACKWARD to spit out anything trying to come in.
        boolean paused = PAUSE_WHILE_SPINDEXER_MOVES && isSpindexerMoving;
        boolean slotReady = tracker.getPreparedSide() == activeSide;   // empty slot lined up on this side

        double activePower;
        if (tracker.isFull()) {
            activePower = FULL_POWER;          // 4 balls: stop (or slow eject, see FULL_POWER)
        } else if (paused || !slotReady) {
            activePower = 0.0;                 // spindexer turning: don't shove a ball into a gap
        } else {
            activePower = INTAKE_SPEED;
        }

        if (ejectAllPower > 0) {
            // Both sides backward: push out any ball stuck in the rollers
            feederRight.setPower(-FRONT_FEED_SIGN * ejectAllPower);
            feederLeft.setPower(-BACK_FEED_SIGN * ejectAllPower);
        } else if (activeSide == SpindexerIndexer.Side.FRONT) {
            feederRight.setPower(FRONT_FEED_SIGN * activePower);
            feederLeft.setPower(-BACK_FEED_SIGN * REJECT_SPEED);
        } else {
            feederLeft.setPower(BACK_FEED_SIGN * activePower);
            feederRight.setPower(-FRONT_FEED_SIGN * REJECT_SPEED);
        }
    }
}