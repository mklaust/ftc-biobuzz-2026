package org.firstinspires.ftc.team19938;

import java.util.Arrays;

public class SpindexerIndexer {

    public enum IntakeSide {
        RIGHT, // 12 o'clock (0 deg reference)
        LEFT   // 6 o'clock (180 deg / 5 slots away)
    }

    public static final int NUM_SLOTS = 5;
    public static final int SPINDEXER_CAPACITY = 4; // Capped strictly at 4 balls
    public static final int SEGMENTS_PER_REV = 10;  // 36 deg per segment
    public static final double SEGMENT_ANGLE_DEG = 360.0 / SEGMENTS_PER_REV;

    // 5 slots around 360 deg = 72 deg per slot (2 segments per slot).
    // Even segment indices (0, 2, 4, 6, 8) align a slot with RIGHT (12 o'clock).
    // Odd segment indices (1, 3, 5, 7, 9) align a slot with LEFT (6 o'clock).
    // Launcher is at 9 o'clock (-90 deg / 270 deg relative to RIGHT = 0 deg).
    // In clockwise-negative angle convention (CW decreases angle, CCW increases angle):
    // Moving CW from 0 deg goes 0 -> -36 -> -72 -> -90 (launcher) -> -180 (LEFT intake).

    private final boolean[] slotOccupied = new boolean[NUM_SLOTS];
    private int ballCount = 0;

    // Current logical segment index in [0..9] (unwrapped step count is tracked by caller)
    private int currentSegment = 0;

    // Slot index [0..4] currently positioned in front of the active intake
    private int slotAtActiveIntake = 0;

    public int getBallCount() {
        return ballCount;
    }

    public boolean isFull() {
        return ballCount >= SPINDEXER_CAPACITY;
    }

    public int getCurrentSegment() {
        return currentSegment;
    }

    public boolean[] getSlotsState() {
        return Arrays.copyOf(slotOccupied, slotOccupied.length);
    }

    public void resetTracker() {
        Arrays.fill(slotOccupied, false);
        ballCount = 0;
        slotAtActiveIntake = 0;
    }

    /**
     * Marks the slot currently in front of `side` as having just collected a ball.
     */
    public void recordCollectedBall(IntakeSide side) {
        int slotIdx = getSlotAtIntake(side, currentSegment);
        if (!slotOccupied[slotIdx] && ballCount < SPINDEXER_CAPACITY) {
            slotOccupied[slotIdx] = true;
            ballCount++;
        }
        slotAtActiveIntake = slotIdx;
    }

    /**
     * Returns which of the 5 slots [0..4] is currently aligned with the given intake
     * when the spindexer is at `segment`.
     */
    public int getSlotAtIntake(IntakeSide side, int segment) {
        int segMod = Math.floorMod(segment, SEGMENTS_PER_REV);
        int intakeOffsetSegments = (side == IntakeSide.RIGHT) ? 0 : 5;
        int alignedSeg = Math.floorMod(segMod + intakeOffsetSegments, SEGMENTS_PER_REV);
        // Every 2 segments advances 1 slot clockwise around the 5-slot carousel
        return Math.floorMod(-(alignedSeg / 2), NUM_SLOTS);
    }

    /**
     * Checks whether a segment is valid for placing an open slot at `side`.
     * RIGHT requires even segment (0,2,4,6,8); LEFT requires odd segment (1,3,5,7,9).
     */
    public static boolean isSegmentAlignedToIntake(IntakeSide side, int segment) {
        int parity = Math.floorMod(segment, 2);
        return (side == IntakeSide.RIGHT) ? (parity == 0) : (parity == 1);
    }

    /**
     * Computes the signed segment delta (negative = clockwise, positive = counter-clockwise)
     * to bring an EMPTY slot in front of `targetSide` while keeping collected balls contiguous
     * and avoiding sweeping occupied slots over the launcher (9 o'clock).
     *
     * Returns 0 if no move is needed or if full (4 balls).
     */
    public int computeNextSegmentDelta(IntakeSide targetSide, boolean afterPickup) {
        if (isFull()) {
            return 0;
        }

        // If 0 balls are held, any valid segment for targetSide works; pick minimal step from current.
        if (ballCount == 0) {
            int targetSegMod = (targetSide == IntakeSide.RIGHT) ? 0 : 1;
            int currentMod = Math.floorMod(currentSegment, SEGMENTS_PER_REV);
            int cwSteps = Math.floorMod(currentMod - targetSegMod, SEGMENTS_PER_REV);
            int ccwSteps = Math.floorMod(targetSegMod - currentMod, SEGMENTS_PER_REV);
            int delta = (cwSteps <= ccwSteps) ? -cwSteps : ccwSteps;
            applySegmentDelta(delta, targetSide);
            return delta;
        }

        // With 1..3 balls held, find the best valid segment [0..9] matching `targetSide`
        // whose aligned slot is empty and keeps occupied slots adjacent.
        int bestDelta = 0;
        int bestCost = Integer.MAX_VALUE;

        for (int candidateMod = 0; candidateMod < SEGMENTS_PER_REV; candidateMod++) {
            if (!isSegmentAlignedToIntake(targetSide, candidateMod)) {
                continue;
            }
            int slotAtTarget = getSlotAtIntake(targetSide, candidateMod);
            if (slotOccupied[slotAtTarget]) {
                continue; // Must be an open slot
            }

            // Compute clockwise (-steps) and counter-clockwise (+steps) deltas from currentSegment
            int currentMod = Math.floorMod(currentSegment, SEGMENTS_PER_REV);
            int cwSteps = Math.floorMod(currentMod - candidateMod, SEGMENTS_PER_REV);
            int ccwSteps = Math.floorMod(candidateMod - currentMod, SEGMENTS_PER_REV);

            int[] candidateDeltas = (cwSteps == 0)
                    ? new int[]{0}
                    : new int[]{-cwSteps, ccwSteps};

            for (int delta : candidateDeltas) {
                if (wouldSweepBallPastLauncher(targetSide, delta)) {
                    continue;
                }
                // Prefer smaller rotations and keeping balls clustered together
                int adjacencyPenalty = contiguousPenalty(slotAtTarget, afterPickup);
                int cost = Math.abs(delta) * 10 + adjacencyPenalty;
                if (cost < bestCost) {
                    bestCost = cost;
                    bestDelta = delta;
                }
            }
        }

        applySegmentDelta(bestDelta, targetSide);
        return bestDelta;
    }

    /**
     * Guards against sweeping an occupied slot across the 9 o'clock launcher during a move.
     * In the RIGHT=0 deg reference frame:
     *   - RIGHT intake = 0 deg
     *   - CW rotation decreases angle (0 -> -90 deg hits launcher at 9 o'clock)
     *   - CCW rotation increases angle (0 -> +270 deg hits launcher at 9 o'clock)
     */
    private boolean wouldSweepBallPastLauncher(IntakeSide referenceSide, int deltaSegments) {
        if (deltaSegments == 0 || ballCount == 0) {
            return false;
        }

        double intakeOffsetDeg = (referenceSide == IntakeSide.RIGHT) ? 0.0 : 180.0;
        double moveDeg = deltaSegments * SEGMENT_ANGLE_DEG; // negative = CW, positive = CCW

        for (int s = 0; s < NUM_SLOTS; s++) {
            if (!slotOccupied[s]) {
                continue;
            }
            // Slot spacing is 72 deg; determine slot's current angle relative to RIGHT=0
            // relative to the slot currently facing `referenceSide`.
            int slotDeltaFromCurrent = Math.floorMod(s - slotAtActiveIntake, NUM_SLOTS);
            // If slotDeltaFromCurrent is 1..4 in CW order, angle is negative from current intake
            double slotStartDegFromRight = intakeOffsetDeg - (slotDeltaFromCurrent * 72.0);
            double slotEndDegFromRight = slotStartDegFromRight + moveDeg;

            // Launcher sits at -90 deg (and equivalent 270 deg / -450 deg)
            if (crossesLauncherAngle(slotStartDegFromRight, slotEndDegFromRight)) {
                return true;
            }
        }
        return false;
    }

    private boolean crossesLauncherAngle(double startDeg, double endDeg) {
        double minDeg = Math.min(startDeg, endDeg);
        double maxDeg = Math.max(startDeg, endDeg);
        // Check launcher positions at -90, 270, -450 deg
        double[] launcherPositions = {-450.0, -90.0, 270.0};
        for (double launcherDeg : launcherPositions) {
            if (launcherDeg >= minDeg && launcherDeg <= maxDeg) {
                return true;
            }
        }
        return false;
    }

    private int contiguousPenalty(int openSlotAtTarget, boolean afterPickup) {
        // Penalize leaving empty gaps between occupied slots
        int gaps = 0;
        for (int i = 0; i < NUM_SLOTS; i++) {
            int next = (i + 1) % NUM_SLOTS;
            if (slotOccupied[i] && !slotOccupied[next] && next != openSlotAtTarget) {
                gaps++;
            }
        }
        return afterPickup ? gaps * 5 : gaps * 3;
    }

    private void applySegmentDelta(int deltaSegments, IntakeSide activeSide) {
        currentSegment = Math.floorMod(currentSegment + deltaSegments, SEGMENTS_PER_REV);
        slotAtActiveIntake = getSlotAtIntake(activeSide, currentSegment);
    }
}