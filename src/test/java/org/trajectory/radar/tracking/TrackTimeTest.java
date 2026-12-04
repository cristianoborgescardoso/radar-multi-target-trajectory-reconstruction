package org.trajectory.radar.tracking;

import org.junit.jupiter.api.Test;

import java.time.Instant;

import static org.junit.jupiter.api.Assertions.assertEquals;

class TrackTimeTest {
    @Test
    void handlesNanosecondRolloverAcrossSecondBoundary() {
        Instant from = Instant.ofEpochSecond(10L, 900_000_000L);
        Instant to = Instant.ofEpochSecond(11L, 100_000_000L);

        assertEquals(0.2, TrackTime.secondsBetween(from, to), 1e-12);
    }
}
