package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;

import java.time.Instant;
import java.util.ArrayList;
import java.util.List;

/** Groups chronological plots whose timestamps fit inside a scan window. */
final class ScanGrouper {
    private static final int FIRST_PLOT_INDEX = 0;

    private ScanGrouper() {
    }

    static List<List<Plot>> group(List<Plot> sortedPlots, double scanWindowSeconds) {
        List<List<Plot>> scans = new ArrayList<>();
        if (sortedPlots.isEmpty()) {
            return scans;
        }

        List<Plot> currentScan = new ArrayList<>();
        Instant scanStart = sortedPlots.get(FIRST_PLOT_INDEX).getTime();
        for (Plot plot : sortedPlots) {
            boolean startsNewScan = !currentScan.isEmpty()
                    && TrackTime.secondsBetween(scanStart, plot.getTime()) > scanWindowSeconds;
            if (startsNewScan) {
                scans.add(currentScan);
                currentScan = new ArrayList<>();
                scanStart = plot.getTime();
            }
            currentScan.add(plot);
        }

        if (!currentScan.isEmpty()) {
            scans.add(currentScan);
        }
        return scans;
    }

}
