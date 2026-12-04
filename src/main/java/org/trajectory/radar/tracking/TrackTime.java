package org.trajectory.radar.tracking;

import java.time.Instant;

/** Time conversions shared by scan grouping, filtering and kinematics. */
final class TrackTime {
    private static final double NANOS_PER_SECOND = 1_000_000_000.0;

    private TrackTime() {
    }

    static double secondsBetween(Instant from, Instant to) {
        return to.getEpochSecond() - from.getEpochSecond()
                + (to.getNano() - from.getNano()) / NANOS_PER_SECOND;
    }
}
