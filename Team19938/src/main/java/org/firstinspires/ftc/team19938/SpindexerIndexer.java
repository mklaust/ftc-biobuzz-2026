package org.firstinspires.ftc.team19938;

/**
 * Tracks the balls in the 5-slot spindexer and decides where it has to turn.
 *
 * Everything is measured in HALF-SLOTS (36 degrees), because the two intakes are 180 degrees
 * apart and 180 / 72 = 2.5 slots. When a slot lines up with the front intake, the back intake
 * is sitting between two slots, so the spindexer has to shift 36 degrees to serve the back.
 *
 * Fixed positions around the robot, in half-slots (0-9, 36 degrees each):
 *
 *     0 = launcher       -> a ball here gets shot, so only during firing
 *     2 = front intake   (72 degrees from the launcher)
 *     7 = back intake    (180 degrees from the front intake)
 *
 * Slots are 2 half-slots apart. "Front-aligned" puts slots on 0,2,4,6,8.
 * "Back-aligned" puts slots on 1,3,5,7,9.
 *
 * Rules:
 *   - Balls always sit together in one group (the "block"), slots next to each other.
 *   - No ball is ever turned through position 0 except when firing.
 *   - Front-ready: block starts at 4  -> position 2 open, new ball joins the block.
 *   - Back-ready:  block ends at 5    -> position 7 open, new ball joins the block.
 *   - Firing turns a full 360 (10 half-slots) and every ball passes the launcher.
 *
 * One positive step turns balls from the front intake toward the back intake
 * (away from the launcher on the front side).
 */
public class SpindexerIndexer {

    public enum Side { FRONT, BACK }

    public static final int SLOTS = 5;
    public static final int HALF_STEPS_PER_REV = 10;
    public static final int SPINDEXER_CAPACITY = 4;   // G407: robot may not control more than 4

    public static final int FRONT_INTAKE = 2;
    public static final int BACK_INTAKE  = 7;

    // Loading 4 balls from the BACK leaves one ball 36 degrees from the launcher (position 1).
    // Hand-test that: if a ball there gets grabbed by the flywheel, set this false.
    // Then the back intake takes at most 3 balls and the 4th has to come in the front.
    public static final boolean BALL_36_FROM_LAUNCHER_IS_SAFE = true;

    private int ballCount = 0;
    private int blockStart = 4;              // lowest position the block occupies (when ballCount > 0)
    private int steps = 0;                   // total half-slots commanded since the OpMode started
    private Side preparedSide = Side.FRONT;  // intake with an empty slot waiting (null = none)

    public int getBallCount()      { return ballCount; }
    public boolean isFull()        { return ballCount >= SPINDEXER_CAPACITY; }
    public int getSteps()          { return steps; }
    public Side getPreparedSide()  { return preparedSide; }
    public int getBlockStart()     { return blockStart; }

    /** Can this side take another ball right now (given how many we have)? */
    public boolean canLoadFrom(Side side) {
        if (isFull()) return false;
        if (side == Side.BACK && !BALL_36_FROM_LAUNCHER_IS_SAFE) {
            return ballCount <= 2;   // a 4th ball from the back would sit at position 1
        }
        return true;
    }

    /**
     * Line up an empty slot with this intake.
     * Returns true if the spindexer has to move (the OpMode sends it to the new target).
     */
    public boolean prepareFor(Side side) {
        if (!canLoadFrom(side)) {
            preparedSide = null;     // no side is ready (full, or back can't take this one)
            return false;
        }

        int desiredStart;
        if (ballCount == 0) {
            // Nothing to protect: just get the alignment right for this intake.
            // Track the alignment through blockStart's odd/even so we know where slots are.
            int alignedNow = Math.floorMod(steps, 2);            // 0 = front-aligned, 1 = back-aligned
            int alignedWanted = (side == Side.FRONT) ? 0 : 1;
            preparedSide = side;
            if (alignedNow == alignedWanted) {
                return false;
            }
            steps += (side == Side.FRONT) ? -1 : +1;              // shift 36 degrees
            return true;
        }

        desiredStart = (side == Side.FRONT) ? 4 : BACK_INTAKE - 2 - 2 * (ballCount - 1);
        int shift = desiredStart - blockStart;
        steps += shift;
        blockStart = desiredStart;
        preparedSide = side;
        return shift != 0;
    }

    /**
     * Call once a ball has settled in the intake on this side.
     * Records it and lines up the next empty slot (unless now full).
     */
    public boolean ballLoaded(Side side) {
        if (isFull()) {
            return false;
        }
        if (side == Side.FRONT) {
            blockStart = FRONT_INTAKE;   // new ball at 2 is the new start of the block
        } else if (ballCount == 0) {
            blockStart = BACK_INTAKE;    // first ball, came in the back
        }                                // back with balls already in: block just grows to 7
        ballCount++;
        prepareFor(side);
        return true;
    }

    /** Call when firing starts: a full 360 empties every slot. Alignment stays the same. */
    public void fired() {
        steps += HALF_STEPS_PER_REV;
        ballCount = 0;
        blockStart = 4;
    }

    /** Driver override: "the spindexer is actually empty." Does not move anything. */
    public void resetCount() {
        ballCount = 0;
        blockStart = 4;
    }

    // ---- Old method names, kept so any other OpModes (autonomous) still compile ----

    /** @deprecated use ballLoaded(Side.FRONT); the caller must still move the spindexer. */
    @Deprecated
    public void indexBallClockwise() { ballLoaded(Side.FRONT); }

    /** @deprecated use fired() or resetCount(). */
    @Deprecated
    public void resetTracker() { resetCount(); }
}