package org.firstinspires.ftc.team19938;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DirectionalIntaking {

    private static final double MOVE_DEADBAND = 0.12;
    // Switch active intake only when travel angle relative to RIGHT intake (0 deg)
    // passes beyond +/-100 deg (past +/-90 deg lateral strafe) to prevent chatter.
    private static final double SWITCH_ANGLE_DEG = 130.0;
    private static final double INTAKE_SPEED = 0.75;
    private static final double REJECT_SPEED = 0.2;

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final DcMotor feederRight;
    private final DcMotor feederLeft;

    private SpindexerIndexer.IntakeSide activeSide = SpindexerIndexer.IntakeSide.RIGHT;
    private boolean dualInputEnabled = true;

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
            activeSide = SpindexerIndexer.IntakeSide.RIGHT;
        }
    }

    public boolean isDualInputEnabled() {
        return dualInputEnabled;
    }

    public SpindexerIndexer.IntakeSide getActiveSide() {
        return activeSide;
    }

    public void update(
            Gamepad driverGamepad,
            SpindexerIndexer tracker,
            boolean isSpindexerMoving,
            double headingRadians) {
        update(driverGamepad, tracker, isSpindexerMoving, headingRadians, Double.NaN);
    }

    public void update(
            Gamepad driverGamepad,
            SpindexerIndexer tracker,
            boolean isSpindexerMoving,
            double headingRadians,
            double turnOverride) {

        double drive = -driverGamepad.left_stick_y;
        double strafe = driverGamepad.left_stick_x;
        double turn = driverGamepad.right_stick_x;

        double theta = Math.atan2(drive, strafe);
        double r = Math.hypot(strafe, drive);

        // Rotate field-relative joystick vector by robot heading
        theta = AngleUnit.normalizeRadians(theta - headingRadians - (Math.PI));
        //theta = AngleUnit.normalizeRadians(theta - headingRadians);

        double newDrive = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        // Cube stick magnitude for smooth low-speed control while preserving angle
        double rClip = Math.min(r, 1.0);
        double moveScale = (r > 1e-6) ? (rClip * rClip * rClip) / r : 0.0;
        double driveCmd = newDrive * moveScale;
        double strafeCmd = newStrafe * moveScale;
        double turnCmd = Double.isNaN(turnOverride) ? turn * turn * turn : turnOverride;

        // 1. Mecanum Drive Calculation
        double flPower = driveCmd + strafeCmd + turnCmd;
        double blPower = driveCmd - strafeCmd + turnCmd;
        double frPower = driveCmd - strafeCmd - turnCmd;
        double brPower = driveCmd + strafeCmd - turnCmd;

        double max = Math.max(
                Math.abs(flPower),
                Math.max(Math.abs(blPower), Math.max(Math.abs(frPower), Math.abs(brPower)))
        );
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

        // 2. Update Active Intake Side with Hysteresis
        // 0 deg = moving toward RIGHT intake; +/-180 deg = moving toward LEFT intake.
        if (dualInputEnabled && r > MOVE_DEADBAND) {
            double angleFromLeftDeg = Math.toDegrees(Math.atan2(newStrafe, newDrive));
            double absAngle = Math.abs(angleFromLeftDeg);

            if (activeSide == SpindexerIndexer.IntakeSide.RIGHT && absAngle < (180.0 - SWITCH_ANGLE_DEG)) {
                activeSide = SpindexerIndexer.IntakeSide.LEFT;
            } else if (activeSide == SpindexerIndexer.IntakeSide.LEFT && absAngle > SWITCH_ANGLE_DEG) {
                activeSide = SpindexerIndexer.IntakeSide.RIGHT;
            }
        } else if (!dualInputEnabled) {
            activeSide = SpindexerIndexer.IntakeSide.RIGHT;
        }

        // 3. Feeder Control (off when full or spindexer moving/positioning)
        if (tracker.isFull() || isSpindexerMoving) {
            feederRight.setPower(0.0);
            feederLeft.setPower(0.0);
        } else if (activeSide == SpindexerIndexer.IntakeSide.RIGHT) {
            feederRight.setPower(-INTAKE_SPEED);
            feederLeft.setPower(-REJECT_SPEED);
        } else {
            feederRight.setPower(REJECT_SPEED);
            feederLeft.setPower(INTAKE_SPEED);
        }
    }

    public void forceActiveSide(SpindexerIndexer.IntakeSide side) {
        this.activeSide = side;
    }
}