package org.firstinspires.ftc.team19938;

import java.util.Arrays;

public class SpindexerIndexer {

    public enum IntakeSide {
        RIGHT,
        LEFT
    }

    public static final int NUM_SLOTS = 5;
    public static final int SPINDEXER_CAPACITY = 4; // Capped strictly at 4 balls
    public static final int SEGMENTS_PER_REV = 10;  // 36 deg per segment
    public static final double SEGMENT_ANGLE_DEG = 360.0 / SEGMENTS_PER_REV;

    // CW = negative segment delta (-36 deg per segment)
    // CCW = positive segment delta (+36 deg per segment)
    private final boolean[] slotOccupied = new boolean[NUM_SLOTS];
    private int ballCount = 0;
    private int currentSegment = 0;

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
        currentSegment = 0;
    }

    /**
     * Returns which slot [0..4] is aligned with `side` at `segment`.
     * RIGHT is at segment offset 0; LEFT is opposite at segment offset +5 (180 deg).
     * Every 2 segments (72 deg) advances one slot around the 5-slot carousel.
     */
    public int getSlotAtIntake(IntakeSide side, int segment) {
        int segMod = Math.floorMod(segment, SEGMENTS_PER_REV);
        int sideSeg = (side == IntakeSide.RIGHT)
                ? segMod
                : Math.floorMod(segMod + 5, SEGMENTS_PER_REV);
        // Align to nearest even segment for slot index (0..4)
        int slotIndex = Math.floorMod(-(sideSeg / 2), NUM_SLOTS);
        return slotIndex;
    }

    public void recordCollectedBall(IntakeSide side) {
        if (isFull()) {
            return;
        }
        int slotIdx = getSlotAtIntake(side, currentSegment);
        if (!slotOccupied[slotIdx]) {
            slotOccupied[slotIdx] = true;
            ballCount++;
        }
    }

    /**
     * Computes signed segment delta (- = CW, + = CCW).
     * Returns 0 whenever full (4 balls).
     */
    public int computeNextSegmentDelta(IntakeSide targetSide, boolean afterPickup) {
        if (isFull()) {
            return 0;
        }

        int currentMod = Math.floorMod(currentSegment, SEGMENTS_PER_REV);

        // 0 balls held: align to nearest valid segment for targetSide
        // (even for RIGHT: 0,2,4,6,8; odd for LEFT: 1,3,5,7,9)
        if (ballCount == 0) {
            int desiredParity = (targetSide == IntakeSide.RIGHT) ? 0 : 1;
            int delta = nearestSegmentWithParity(currentMod, desiredParity);
            currentSegment += delta;
            return delta;
        }

        // After picking up a ball on active side (1..3 balls held):
        // move 1 slot (2 segments) away from launcher: CW (-2) for RIGHT, CCW (+2) for LEFT
        if (afterPickup) {
            int delta = (targetSide == IntakeSide.RIGHT) ? -2 : 2;
            currentSegment += delta;
            return delta;
        }

        // Switching intake sides with 1..3 balls held:
        // try safe 1-segment or 3-segment moves that land on an open slot
        int[] preferredDeltas = (targetSide == IntakeSide.LEFT)
                ? new int[]{-1, 1, 3, -3}
                : new int[]{1, -1, -3, 3};

        for (int candidateDelta : preferredDeltas) {
            int nextSeg = currentSegment + candidateDelta;
            int nextMod = Math.floorMod(nextSeg, SEGMENTS_PER_REV);
            int desiredParity = (targetSide == IntakeSide.RIGHT) ? 0 : 1;
            if (Math.floorMod(nextMod, 2) != desiredParity) {
                continue;
            }
            int openSlot = getSlotAtIntake(targetSide, nextSeg);
            if (!slotOccupied[openSlot] && isAdjacentToOccupiedSlot(openSlot)) {
                currentSegment = nextSeg;
                return candidateDelta;
            }
        }

        // Fallback to any open slot matching targetSide parity
        for (int candidateDelta : preferredDeltas) {
            int nextSeg = currentSegment + candidateDelta;
            int nextMod = Math.floorMod(nextSeg, SEGMENTS_PER_REV);
            int desiredParity = (targetSide == IntakeSide.RIGHT) ? 0 : 1;
            if (Math.floorMod(nextMod, 2) != desiredParity) {
                continue;
            }
            int openSlot = getSlotAtIntake(targetSide, nextSeg);
            if (!slotOccupied[openSlot]) {
                currentSegment = nextSeg;
                return candidateDelta;
            }
        }

        return 0;
    }

    private int nearestSegmentWithParity(int currentMod, int desiredParity) {
        if (Math.floorMod(currentMod, 2) == desiredParity) {
            return 0;
        }
        // Moving -1 (CW) or +1 (CCW) both flip parity
        return (desiredParity == 0) ? -1 : 1;
    }

    private boolean isAdjacentToOccupiedSlot(int slotIndex) {
        if (ballCount == 0) {
            return true;
        }
        int prev = Math.floorMod(slotIndex - 1, NUM_SLOTS);
        int next = Math.floorMod(slotIndex + 1, NUM_SLOTS);
        return slotOccupied[prev] || slotOccupied[next];
    }
}