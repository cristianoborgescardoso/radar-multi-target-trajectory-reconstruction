package org.trajectory.radar.tracking;

import net.sf.geographiclib.Geodesic;
import net.sf.geographiclib.GeodesicData;
import org.junit.jupiter.api.Test;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.PredictedPoint;
import org.trajectory.radar.domain.PredictionHistoryFrame;
import org.trajectory.radar.domain.PredictionHistoryTrack;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackPrediction;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.io.PlotJsonReader;

import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.time.Instant;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.Set;
import java.util.stream.Collectors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class MultiTargetTrackerIntegrationTest {

    @Test
    void returnsEmptyResultForEmptyInput() {
        MultiTargetTracker tracker = new MultiTargetTracker();
        ReconstructionResult result = tracker.reconstruct(List.of());

        assertTrue(result.getConfirmed().isEmpty());
        assertTrue(result.getRejected().isEmpty());
        assertTrue(result.getOutputTracks().isEmpty());
        assertTrue(result.getPredictions().isEmpty());
        assertTrue(result.getPredictionHistory().isEmpty());
    }

    @Test
    void rejectsInvalidGeodeticCoordinatesBeforeTracking() {
        MultiTargetTracker tracker = new MultiTargetTracker();
        Instant t0 = Instant.parse("2026-01-01T00:00:00Z");

        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(1L, "t", t0, 90.1, 0.0, 10.0))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(2L, "t", t0, -90.1, 0.0, 10.0))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(3L, "t", t0, Double.NaN, 0.0, 10.0))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(4L, "t", t0, 0.0, 180.1, 10.0))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(5L, "t", t0, 0.0, -180.1, 10.0))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(6L, "t", t0, 0.0, Double.POSITIVE_INFINITY, 10.0))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(7L, "t", t0, 0.0, 0.0, Double.NaN))));
        assertThrows(IllegalArgumentException.class,
                () -> tracker.reconstruct(List.of(new Plot(8L, "t", t0, 0.0, 0.0, Double.NEGATIVE_INFINITY))));
    }

    @Test
    void capturesPredictionHistoryAndRelabelsConfirmedVsCandidateTracks() {
        List<Plot> plots = new ArrayList<>();
        for (int i = 0; i < 6; i++) {
            plots.add(plotAtEnu(i + 1L, i, 20.0 * i, 0.0, 0.0));
        }
        // Single isolated clutter plot creates a rejected candidate track.
        plots.add(plotAtEnu(99L, 2.0, 600.0, 600.0, 50.0));

        TrackerConfig config = TrackerConfig.builder()
                .predictionHorizonS(4.0)
                .predictionStepS(1.0)
                .build();
        MultiTargetTracker tracker = new MultiTargetTracker(config);
        tracker.setCapturePredictionHistory(true);

        ReconstructionResult result = tracker.reconstruct(plots);

        assertEquals(1, result.getOutputTracks().size());
        assertEquals(1, result.getRejected().size());
        assertEquals(6, result.getPredictionHistory().size());

        // Check that confirmed track gets "T1" and unconfirmed track gets "Candidate <id>" in history.
        boolean sawConfirmedLabel = false;
        boolean sawCandidateLabel = false;
        for (PredictionHistoryFrame frame : result.getPredictionHistory()) {
            for (PredictionHistoryTrack hTrack : frame.getTracks()) {
                assertNotNull(hTrack.getTrackId());
                if ("T1".equals(hTrack.getTrackId())) {
                    sawConfirmedLabel = true;
                }
                if (hTrack.getTrackId().startsWith("Candidate ")) {
                    sawCandidateLabel = true;
                }
            }
        }
        assertTrue(sawConfirmedLabel);
        assertTrue(sawCandidateLabel);

        // Verify rejected clutter plot annotations.
        Plot clutter = result.getRejected().get(0).getPlots().get(0);
        assertEquals("CLUTTER", clutter.getTrackId());
        assertEquals(0.0, clutter.getConfidence(), 0.0);
        assertNull(clutter.getSpeedMps());
        assertNull(clutter.getHeadingDeg());

        // Verify forecast snapshot points advance along the East axis.
        assertFalse(result.getPredictions().isEmpty());
        TrackPrediction mainPrediction = result.getPredictions().stream()
                .filter(TrackPrediction::isConfirmed)
                .findFirst()
                .orElseThrow();
        assertEquals(5, mainPrediction.getPoints().size());
        PredictedPoint firstStep = mainPrediction.getPoints().get(0);
        PredictedPoint lastStep = mainPrediction.getPoints().get(4);
        assertEquals(0.0, firstStep.getOffsetS(), 1e-6);
        assertEquals(4.0, lastStep.getOffsetS(), 1e-6);
        assertTrue(lastStep.getX() > firstStep.getX());
        assertTrue(Double.isFinite(lastStep.getLatitude()));
        assertTrue(Double.isFinite(lastStep.getLongitude()));
    }

    @Test
    void disablesForecastGenerationWhenPredictionHorizonIsZero() {
        List<Plot> plots = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            plots.add(plotAtEnu(i + 1L, i, 15.0 * i, 10.0 * i, 0.0));
        }

        TrackerConfig config = TrackerConfig.builder()
                .predictionHorizonS(0.0)
                .build();
        MultiTargetTracker tracker = new MultiTargetTracker(config);
        ReconstructionResult result = tracker.reconstruct(plots);

        assertEquals(1, result.getOutputTracks().size());
        assertTrue(result.getPredictions().isEmpty());
        assertTrue(tracker.getPredictions().isEmpty());
        assertTrue(tracker.getPredictionHistory().isEmpty());
    }

    @Test
    void finishesExpiredTrackAfterMaxCoastGapAndStartsNewTrack() {
        List<Plot> plots = new ArrayList<>();
        // First segment: t = 0..4s (5 hits -> confirmed)
        for (int i = 0; i < 5; i++) {
            plots.add(plotAtEnu(i + 1L, i, 20.0 * i, 0.0, 0.0));
        }
        // Gap of 15 seconds exceeds maxCoastS = 6.0s -> original track closes; new track starts.
        for (int i = 0; i < 5; i++) {
            double t = 20.0 + i;
            plots.add(plotAtEnu(100L + i, t, 20.0 * t, 0.0, 0.0));
        }

        ReconstructionResult result = new MultiTargetTracker(TrackerConfig.defaults()).reconstruct(plots);

        assertEquals(2, result.getOutputTracks().size());
        assertEquals("T1", result.getOutputTracks().get(0).getTrackId());
        assertEquals("T2", result.getOutputTracks().get(1).getTrackId());
        assertEquals(5, result.getOutputTracks().get(0).getPlotIds().size());
        assertEquals(5, result.getOutputTracks().get(1).getPlotIds().size());
    }

    @Test
    void reconstructsThreeDistinctTargetsDeterministicallyRegardlessOfInputOrder() {
        List<Plot> ordered = new ArrayList<>();
        long id = 1;
        for (int step = 0; step < 10; step++) {
            double t = step;
            // Target 1: Eastbound at 25 m/s
            ordered.add(plotAtEnu(id++, t, -200.0 + 25.0 * t, 100.0, 0.0));
            // Target 2: Northbound at 20 m/s
            ordered.add(plotAtEnu(id++, t + 0.01, 300.0, -200.0 + 20.0 * t, 80.0));
            // Target 3: Southwestbound at ~28.3 m/s
            ordered.add(plotAtEnu(id++, t + 0.02, -400.0 - 20.0 * t, -300.0 - 20.0 * t, -40.0));
        }
        // Add isolated clutter points far from all targets.
        ordered.add(plotAtEnu(901L, 3.0, 1200.0, 1200.0, 300.0));
        ordered.add(plotAtEnu(902L, 7.0, -1200.0, 1100.0, 250.0));

        List<Plot> shuffled = new ArrayList<>(ordered);
        Collections.shuffle(shuffled, new Random(12345));

        ReconstructionResult r1 = new MultiTargetTracker().reconstruct(ordered);
        ReconstructionResult r2 = new MultiTargetTracker().reconstruct(shuffled);

        assertEquals(3, r1.getOutputTracks().size());
        assertEquals(3, r2.getOutputTracks().size());
        assertEquals(2, r1.getRejected().size());
        assertEquals(2, r2.getRejected().size());

        Set<List<Long>> sets1 = r1.getOutputTracks().stream()
                .map(ReconstructedTrack::getPlotIds)
                .collect(Collectors.toSet());
        Set<List<Long>> sets2 = r2.getOutputTracks().stream()
                .map(ReconstructedTrack::getPlotIds)
                .collect(Collectors.toSet());
        assertEquals(sets1, sets2);
    }

    @Test
    void processesBundledSyntheticExampleDatasetsEndToEnd() throws Exception {
        Path smallExample = Paths.get("examples/synthetic-plots.json");
        if (Files.isRegularFile(smallExample)) {
            List<Plot> smallPlots = new PlotJsonReader().read(smallExample);
            ReconstructionResult smallResult = new MultiTargetTracker(
                    TrackerConfig.builder().minConfirmedHits(2).build()).reconstruct(smallPlots);
            assertFalse(smallResult.getOutputTracks().isEmpty());
        }

        Path largeExample = Paths.get("examples/plots.json");
        if (Files.isRegularFile(largeExample)) {
            List<Plot> largePlots = new PlotJsonReader().read(largeExample);
            ReconstructionResult largeResult = new MultiTargetTracker().reconstruct(largePlots);

            assertFalse(largeResult.getOutputTracks().isEmpty());
            int confirmedCount = largeResult.getConfirmed().stream()
                    .mapToInt(t -> t.getPlots().size()).sum();
            int rejectedCount = largeResult.getRejected().stream()
                    .mapToInt(t -> t.getPlots().size()).sum();
            assertEquals(largePlots.size(), confirmedCount + rejectedCount);
            for (ReconstructedTrack track : largeResult.getOutputTracks()) {
                assertTrue(Double.isFinite(track.getAverageSpeedMps()));
                assertTrue(track.getConfidence() >= 0.0 && track.getConfidence() <= 1.0);
                assertTrue(track.getCertainty() >= 0.0 && track.getCertainty() <= 100.0);
            }
        }
    }

    private static Plot plotAtEnu(long id, double t, double east, double north, double up) {
        double distance = Math.hypot(east, north);
        double azimuth = Math.toDegrees(Math.atan2(east, north));
        GeodesicData position = Geodesic.WGS84.Direct(0.0, 0.0, azimuth, distance);
        Instant timestamp = Instant.ofEpochSecond(
                1700000000L + (long) Math.floor(t),
                Math.round((t - Math.floor(t)) * 1e9));
        return new Plot(id, Double.toString(1700000000.0 + t), timestamp,
                position.lat2, position.lon2, 150.0 + up);
    }
}
