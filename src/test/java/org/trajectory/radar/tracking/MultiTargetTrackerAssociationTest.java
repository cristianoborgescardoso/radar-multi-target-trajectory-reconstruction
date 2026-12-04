package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.PredictionHistoryFrame;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.domain.TrackPrediction;
import net.sf.geographiclib.Geodesic;
import net.sf.geographiclib.GeodesicData;
import org.junit.jupiter.api.Test;

import java.time.Instant;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Phase 3 parity tests for the association semantics of
 * {@link MultiTargetTracker} against the Python source of truth
 * ({@code radar_tracker/tracker.py}): the tentative cost penalty (15), the
 * per-track "miss" (dummy) option with the 0.70x nominal-period guard,
 * confirmed/rejected classification with plot side effects, and the
 * prediction snapshot / history labelling.
 *
 * <p>Tests 1-4 call {@code associateScan} directly on hand-built tracks, so the
 * plots carry ENU coordinates directly (no projection). Test 5 runs the full
 * {@code reconstruct()} path, which projects WGS-84 into a local ENU frame, so
 * its plots are built geodetically (mirroring {@code MultiTargetTrackerTest}).
 */
class MultiTargetTrackerAssociationTest {

    private static final TrackerConfig CFG = TrackerConfig.defaults();
    private static final double TENTATIVE_COST_PENALTY = 15.0;
    private static final double MISS_PENALTY = 7.0;
    private static final double INITIAL_CERTAINTY = 30.0;

    /** Plot with explicit ENU coordinates (for direct associateScan tests). */
    private static Plot enuPlot(long id, double tS, double east, double north, double up) {
        Instant time = tS == Math.floor(tS)
                ? Instant.ofEpochSecond((long) tS)
                : Instant.ofEpochMilli((long) (tS * 1000.0));
        Plot p = new Plot(id, "t=" + tS, time, -18.0, -48.0, 0.0);
        p.setEnu(east, north, up);
        return p;
    }

    /** Plot whose WGS-84 geodetic position reproduces the given ENU offset (projected by reconstruct). */
    private static Plot geoPlot(long id, double tS, double east, double north, double up) {
        double distance = Math.hypot(east, north);
        double azimuth = Math.toDegrees(Math.atan2(east, north));
        GeodesicData position = Geodesic.WGS84.Direct(0.0, 0.0, azimuth, distance);
        Instant timestamp = Instant.ofEpochSecond(
                1700000000L + (long) Math.floor(tS),
                Math.round((tS - Math.floor(tS)) * 1e9));
        return new Plot(
                id,
                Double.toString(1700000000.0 + tS),
                timestamp,
                position.lat2,
                position.lon2,
                150.0 + up);
    }

    /** Three-hit (established) straight track at 10 m/s east, t=0..2, certainty 70. */
    private static RadarTrack3D establishedTrack() {
        RadarTrack3D t = new RadarTrack3D(1, enuPlot(1, 0.0, 0.0, 0.0, 0.0), CFG);
        t.update(enuPlot(2, 1.0, 10.0, 0.0, 0.0), 0.0);
        t.update(enuPlot(3, 2.0, 20.0, 0.0, 0.0), 0.0);
        return t;
    }

    /** Two-hit (tentative) straight track at 10 m/s east, t=0..1, certainty 50. */
    private static RadarTrack3D tentativeTrack() {
        RadarTrack3D t = new RadarTrack3D(2, enuPlot(11, 0.0, 0.0, 0.0, 0.0), CFG);
        t.update(enuPlot(12, 1.0, 10.0, 0.0, 0.0), 0.0);
        return t;
    }

    @Test
    void establishedTrackWinsContestedPlotOverTentativeTrack() {
        // Both tracks predict east=30 at t=3; the plot at east=32 is slightly
        // closer in raw cost for the tentative track (bigger covariance), so the
        // 15-point tentative penalty is what flips the decision to the
        // established track -- exactly the tracker.py _associate_scan rule.
        List<RadarTrack3D> tracks = new ArrayList<>(List.of(establishedTrack(), tentativeTrack()));
        Plot contested = enuPlot(100, 3.0, 32.0, 0.0, 0.0);

        double costEstablished = tracks.get(0).evaluateCandidate(contested).cost;
        double costTentative = tracks.get(1).evaluateCandidate(contested).cost;
        assertTrue(costTentative < costEstablished,
                "precondition: the tentative track has the lower raw cost");
        assertTrue(costEstablished - costTentative < TENTATIVE_COST_PENALTY,
                "precondition: the raw cost gap is smaller than the tentative penalty");

        new MultiTargetTracker().associateScan(tracks, List.of(contested), 3);

        RadarTrack3D established = tracks.get(0);
        RadarTrack3D tentative = tracks.get(1);
        assertEquals(4, established.getPlots().size());
        assertEquals(100L, established.getPlots().get(3).getId());
        assertEquals(2, tentative.getPlots().size(),
                "the tentative track must not absorb the contested plot");
        // The unmatched tentative track takes one miss penalty (50 -> 43).
        assertEquals(43.0, tentative.getCertainty(), 1e-12);
    }

    @Test
    void unmatchedTrackTakesMissPenaltyAndOrphanPlotSpawnsNewTrack() {
        List<RadarTrack3D> tracks = new ArrayList<>(List.of(establishedTrack()));
        // 510 m away in one second: rejected by the speed/gate checks.
        new MultiTargetTracker().associateScan(tracks, List.of(enuPlot(200, 3.0, 530.0, 0.0, 0.0)), 3);

        RadarTrack3D established = tracks.get(0);
        assertEquals(3, established.getPlots().size(), "the track keeps its original plots");
        assertEquals(1, established.getMissedScans());
        assertEquals(70.0 - MISS_PENALTY, established.getCertainty(), 1e-12);

        // The orphan plot spawns a brand-new one-hit track.
        assertEquals(2, tracks.size());
        RadarTrack3D orphan = tracks.get(1);
        assertEquals(1, orphan.getHits());
        assertEquals(1, orphan.getPlots().size());
        assertEquals(200L, orphan.getPlots().get(0).getId());
        assertEquals(INITIAL_CERTAINTY, orphan.getCertainty(), 1e-12);
    }

    @Test
    void missPenaltyIsRateLimitedToSeventyPercentOfNominalPeriod() {
        List<RadarTrack3D> tracks = new ArrayList<>(List.of(establishedTrack()));
        MultiTargetTracker tracker = new MultiTargetTracker();
        // Two orphan scans 0.5 s apart (guard = 0.70 x 1.0 s nominal period).
        tracker.associateScan(tracks, List.of(enuPlot(300, 3.0, 530.0, 0.0, 0.0)), 2);
        tracker.associateScan(tracks, List.of(enuPlot(301, 3.5, 540.0, 0.0, 0.0)), 3);

        RadarTrack3D established = tracks.get(0);
        assertEquals(1, established.getMissedScans(), "only one penalty within the guard window");
        assertEquals(70.0 - MISS_PENALTY, established.getCertainty(), 1e-12);
    }

    @Test
    void missPenaltyAppliesAgainAfterTheGuardWindow() {
        List<RadarTrack3D> tracks = new ArrayList<>(List.of(establishedTrack()));
        MultiTargetTracker tracker = new MultiTargetTracker();
        // Orphan scans 0.8 s apart (beyond the 0.70 s guard).
        tracker.associateScan(tracks, List.of(enuPlot(310, 3.0, 530.0, 0.0, 0.0)), 2);
        tracker.associateScan(tracks, List.of(enuPlot(311, 3.8, 545.0, 0.0, 0.0)), 3);

        RadarTrack3D established = tracks.get(0);
        assertEquals(2, established.getMissedScans());
        assertEquals(70.0 - 2 * MISS_PENALTY, established.getCertainty(), 1e-12);
    }

    @Test
    void reconstructAnnotatesRejectedPlotsAndLabelsPredictionHistory() {
        // One confirmed six-hit track plus one isolated clutter plot, mirroring
        // the existing end-to-end scenario (geodetic plots, projected in-place).
        List<Plot> plots = new ArrayList<>();
        double[] times = {0, 1, 2, 5, 6, 7};
        for (int i = 0; i < times.length; i++) {
            plots.add(geoPlot(i + 1, times[i], 20 * times[i], 0, 0));
        }
        plots.add(geoPlot(50, 3.5, 500, 400, 0));
        Collections.shuffle(plots, new java.util.Random(42));

        MultiTargetTracker tracker = new MultiTargetTracker();
        tracker.setCapturePredictionHistory(true);
        ReconstructionResult result = tracker.reconstruct(plots);

        assertEquals(1, result.getConfirmed().size());
        assertEquals(1, result.getRejected().size());
        List<ReconstructedTrack> out = result.getOutputTracks();
        assertEquals(1, out.size());
        assertEquals("T1", out.get(0).getTrackId());

        // Plot side effects on the rejected (clutter) track.
        RadarTrack3D rejected = result.getRejected().get(0);
        assertEquals(1, rejected.getPlots().size());
        Plot clutterPlot = rejected.getPlots().get(0);
        assertEquals("CLUTTER", clutterPlot.getTrackId());
        assertNull(clutterPlot.getSpeedMps());
        assertNull(clutterPlot.getHeadingDeg());
        assertEquals(0.0, clutterPlot.getConfidence(), 1e-12);
        assertEquals(rejected.getCertainty(), clutterPlot.getCertainty(), 1e-12);

        // Final prediction snapshot: both live tracks, six points (offsets 0..5).
        List<TrackPrediction> predictions = result.getPredictions();
        assertEquals(2, predictions.size());
        for (TrackPrediction prediction : predictions) {
            assertEquals(6, prediction.getPoints().size());
            assertEquals(0.0, prediction.getPoints().get(0).getOffsetS(), 1e-12);
            assertEquals(5.0, prediction.getPoints().get(5).getOffsetS(), 1e-12);
        }

        // History frames (one per scan) get T1 / Candidate N labels.
        List<PredictionHistoryFrame> history = result.getPredictionHistory();
        assertEquals(7, history.size());
        PredictionHistoryFrame last = history.get(history.size() - 1);
        assertEquals(2, last.getTracks().size());
        List<String> labels = new ArrayList<>();
        last.getTracks().forEach(track -> labels.add(track.getTrackId()));
        labels.sort(String::compareTo);
        assertEquals(List.of("Candidate 2", "T1"), labels);
    }
}
