package org.trajectory.radar.tracking;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

class TrackAssignerTest {
    private final TrackAssigner assigner = new TrackAssigner();

    @Test
    void findsGlobalMinimumWhenGreedyChoiceWouldBlockTheSecondTrack() {
        double[][] costs = {
                {1.0, 2.0},
                {1.1, Double.POSITIVE_INFINITY}
        };

        int[] assignments = assigner.assign(costs, 5.0);

        assertArrayEquals(new int[] {1, 0}, assignments);
    }

    @Test
    void leavesTracksUnassignedWhenMissCostIsLowerThanEveryCandidate() {
        double[][] costs = {
                {6.0, Double.POSITIVE_INFINITY},
                {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY}
        };

        int[] assignments = assigner.assign(costs, 5.0);

        assertArrayEquals(new int[] {-1, -1}, assignments);
    }

    @Test
    void neverAssignsOnePlotToTwoTracks() {
        double[][] costs = {
                {1.0},
                {2.0}
        };

        int[] assignments = assigner.assign(costs, 10.0);

        assertArrayEquals(new int[] {0, -1}, assignments);
    }
}
