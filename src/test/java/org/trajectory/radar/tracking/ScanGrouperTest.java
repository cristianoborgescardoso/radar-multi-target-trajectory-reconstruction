package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.junit.jupiter.api.Test;

import java.time.Instant;
import java.util.List;
import java.util.stream.Collectors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ScanGrouperTest {
    @Test
    void returnsNoScansForEmptyInput() {
        assertTrue(ScanGrouper.group(List.of(), 1.0).isEmpty());
    }

    @Test
    void groupsAgainstScanStartAndIncludesTheWindowBoundary() {
        List<Plot> plots = List.of(plot(1, 0.0), plot(2, 5.0), plot(3, 8.0));

        List<List<Plot>> scans = ScanGrouper.group(plots, 5.0);

        assertEquals(List.of(1L, 2L), scans.get(0).stream().map(Plot::getId).collect(Collectors.toList()));
        assertEquals(List.of(3L), scans.get(1).stream().map(Plot::getId).collect(Collectors.toList()));
    }

    private static Plot plot(long id, double elapsedSeconds) {
        long wholeSeconds = (long) elapsedSeconds;
        long nanoseconds = Math.round((elapsedSeconds - wholeSeconds) * 1_000_000_000.0);
        Instant time = Instant.ofEpochSecond(wholeSeconds, nanoseconds);
        return new Plot(id, time.toString(), time, 0.0, 0.0, 0.0);
    }
}
