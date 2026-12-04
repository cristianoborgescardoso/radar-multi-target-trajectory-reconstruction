package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;
import org.junit.jupiter.api.Test;

import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Phase 2 parity tests for {@link RadarTrack3D} against the Python source of
 * truth ({@code radar_tracker/track.py}). Expected values use the canonical
 * defaults (initial_certainty=30, +20/hit, cap 100, -7/miss, floor 0,
 * sigma_pos_xy=2, sigma_pos_z=2, sigma_accel_xy=12, sigma_accel_z=6).
 */
class RadarTrack3DTest {

    private static final TrackerConfig CFG = TrackerConfig.defaults();
    private static final double REJECT = RadarTrack3D.GATE_REJECT_COST;

    private static Plot plot(long id, double tS, double east, double north, double up) {
        Instant time = tS == Math.floor(tS)
                ? Instant.ofEpochSecond((long) tS)
                : Instant.ofEpochMilli((long) (tS * 1000.0));
        Plot p = new Plot(id, "t=" + tS, time, -18.0, -48.0, 0.0);
        p.setEnu(east, north, up);
        return p;
    }

    private static RadarTrack3D freshTrack(Plot first) {
        return new RadarTrack3D(1, first, CFG);
    }

    /** Two-hit straight track: (100,0,5) t=0 -> (110,0,5) t=1 => state [110,10,0,0,5,0]. */
    private static RadarTrack3D twoHitTrack() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));
        t.update(plot(1, 1.0, 110.0, 0.0, 5.0), 0.0);
        return t;
    }

    // ------------------------------------------------------------------
    // SPRT certainty lifecycle
    // ------------------------------------------------------------------

    @Test
    void firstHitInitializesLifecycleAndState() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        assertEquals(1, t.getHits());
        assertEquals(30.0, t.getCertainty(), 1e-12);
        assertEquals(30.0, t.getMaxCertaintyReached(), 1e-12);
        assertEquals(0.0, t.getLastT(), 1e-12);
        assertEquals(0.0, t.getLastPenalizedT(), 1e-12);
        assertEquals(List.of(0.0), t.getMahalanobisHistory());
        assertEquals(List.of(30.0), t.getCertaintyHistory());
        double[] st = t.getState();
        assertEquals(100.0, st[0], 1e-12);
        assertEquals(0.0, st[1], 1e-12);
        assertEquals(0.0, st[2], 1e-12);
        assertEquals(0.0, st[3], 1e-12);
        assertEquals(5.0, st[4], 1e-12);
        assertEquals(0.0, st[5], 1e-12);
        assertFalse(t.isConfirmed());
    }

    @Test
    void certaintyIncrementsBy20AndCapsAt100() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        for (int i = 1; i <= 5; i++) {
            t.update(plot(i, (double) i, 10.0 * i, 0.0, 0.0), 0.0);
        }

        assertEquals(List.of(30.0, 50.0, 70.0, 90.0, 100.0, 100.0), t.getCertaintyHistory());
        assertEquals(100.0, t.getMaxCertaintyReached(), 1e-12);
        assertEquals(6, t.getHits());
        assertEquals(6, t.getMahalanobisHistory().size());
    }

    @Test
    void certaintyDecaysBy7PerMissDownToZero() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        for (int i = 0; i < 5; i++) {
            t.penalizeMissedScan();
        }

        assertEquals(5, t.getMissedScans());
        assertEquals(0.0, t.getCertainty(), 1e-12);
        assertEquals(30.0, t.getMaxCertaintyReached(), 1e-12);
        // Misses do not touch hits, certainty history or the last detection time.
        assertEquals(1, t.getHits());
        assertEquals(List.of(30.0), t.getCertaintyHistory());
        assertEquals(0.0, t.getLastT(), 1e-12);
    }

    @Test
    void confirmationRequiresCertainty50AndFourHits() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        t.update(plot(1, 1.0, 10.0, 0.0, 0.0), 0.0);   // hits=2, certainty=50
        t.update(plot(2, 2.0, 20.0, 0.0, 0.0), 0.0);   // hits=3, certainty=70

        assertFalse(t.isConfirmed(), "3 hits is below min_confirmed_hits=4");

        t.update(plot(3, 3.0, 30.0, 0.0, 0.0), 0.0);   // hits=4, certainty=90
        assertTrue(t.isConfirmed());
    }

    @Test
    void maxCertaintyReachedKeepsPeakAfterDecay() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        t.update(plot(1, 1.0, 10.0, 0.0, 0.0), 0.0);   // 50
        t.update(plot(2, 2.0, 20.0, 0.0, 0.0), 0.0);   // 70
        t.penalizeMissedScan();                          // 63
        t.penalizeMissedScan();                          // 56

        assertEquals(70.0, t.getMaxCertaintyReached(), 1e-12);
        assertEquals(56.0, t.getCertainty(), 1e-12);
    }

    // ------------------------------------------------------------------
    // Two-hit Wiener update
    // ------------------------------------------------------------------

    @Test
    void twoPointWienerUsesUnitWeightWhenMeasVarBelowPrior() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));
        t.update(plot(1, 1.0, 110.0, 0.0, 5.0), 0.0);

        // rawVelXyVar = 4*4/1 = 16 < 625 -> w = 1; rawVelZVar = max(4, 4) = 4 < 25 -> w = 1.
        double[] st = t.getState();
        assertEquals(110.0, st[0], 1e-12);
        assertEquals(10.0, st[1], 1e-12);
        assertEquals(0.0, st[2], 1e-12);
        assertEquals(0.0, st[3], 1e-12);
        assertEquals(5.0, st[4], 1e-12);
        assertEquals(0.0, st[5], 1e-12);
    }

    @Test
    void twoPointWienerWeightsTowardMeasurementWhenMeasVarExceedsPrior() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        t.update(plot(1, 0.1, 2.0, 0.0, 0.2), 0.0);

        // xy: raw = 4*4/0.01 = 1600 > 625 -> w = 625/2225 = 25/89, vx = (25/89)*(2/0.1) = 500/89.
        // z:  raw = max(4, 4/0.01) = 400 > 25 -> w = 25/425 = 1/17, vz = (1/17)*(0.2/0.1) = 2/17.
        double[] st = t.getState();
        assertEquals(2.0, st[0], 1e-12);
        assertEquals(500.0 / 89.0, st[1], 1e-12);
        assertEquals(0.2, st[4], 1e-12);
        assertEquals(2.0 / 17.0, st[5], 1e-12);
    }

    // ------------------------------------------------------------------
    // Initiation gate (hits == 1)
    // ------------------------------------------------------------------

    @Test
    void initiationAcceptsWithinInitSpeedAndCostsHalfEuclid() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(1, 1.0, 110.0, 0.0, 5.0));

        assertTrue(r.accepted);
        // Predicted position stays [100, 0, 5] (v = 0): euclid = 10, cost = 0.5 * 10.
        assertEquals(5.0, r.cost, 1e-12);
        // S[0][0] = 9 + 625 + 144/3 = 682, + R 4 = 686.
        assertEquals(10.0 / Math.sqrt(686.0), r.mahal, 1e-12);
    }

    @Test
    void initiationRejectsAboveInitSpeedXy() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(1, 1.0, 170.0, 0.0, 5.0));

        assertFalse(r.accepted, "70 m/s > init_speed_xy_mps=55");
        assertEquals(REJECT, r.cost, 0.0);
    }

    @Test
    void initiationRejectsAbovePreGateSpeedXy() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(1, 1.0, 200.0, 0.0, 5.0));

        assertFalse(r.accepted, "100 m/s > max_speed_xy_mps=80");
        assertEquals(REJECT, r.cost, 0.0);
    }

    @Test
    void initiationRejectsAboveInitSpeedZButPassesPreGate() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        // |dz|/dt = 20: passes max_speed_z_mps=20, exceeds init_speed_z_mps=10.
        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(1, 1.0, 100.0, 0.0, 25.0));

        assertFalse(r.accepted, "20 m/s > init_speed_z_mps=10");
        assertEquals(REJECT, r.cost, 0.0);
    }

    @Test
    void rejectsCandidatesOutsideTimeWindow() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        assertFalse(t.evaluateCandidate(plot(1, 0.1, 110.0, 0.0, 5.0)).accepted,
                "dt=0.1s <= scan_window_s=0.15");
        assertFalse(t.evaluateCandidate(plot(1, 6.1, 110.0, 0.0, 5.0)).accepted,
                "dt=6.1s > max_coast_s=6.0");
    }

    // ------------------------------------------------------------------
    // Mature gate (hits >= 2)
    // ------------------------------------------------------------------

    @Test
    void matureAcceptsOnPredictedPathWithZeroCost() {
        RadarTrack3D t = twoHitTrack();

        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(2, 2.0, 120.0, 0.0, 5.0));

        assertTrue(r.accepted);
        assertEquals(0.0, r.cost, 1e-12);
        assertEquals(0.0, r.mahal, 1e-12);
    }

    @Test
    void matureAcceptsAtEuclidBoundaryWithWeightedCost() {
        RadarTrack3D t = twoHitTrack();

        // euclid = 45 = base_pred_err_m (dt = 1s -> no slope); cost = euclid + 3*mahal.
        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(2, 2.0, 165.0, 0.0, 5.0));

        assertTrue(r.accepted);
        double mahal = 45.0 / Math.sqrt(72.0); // S[0][0] = 4 + 16 + 48 + 4 = 72 -> mahal = 3.75*sqrt(2)
        assertEquals(3.75 * Math.sqrt(2.0), mahal, 1e-12);
        assertEquals(45.0 + 3.0 * mahal, r.cost, 1e-12);
    }

    @Test
    void matureSlopeRaisesEuclidBoundForLongerDt() {
        RadarTrack3D t = twoHitTrack();

        // dt = 2.5s: bound = 45 + 12*1.5 = 63; euclid = 60 passes.
        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(2, 3.5, 195.0, 0.0, 5.0));

        assertTrue(r.accepted);
        double mahal = 60.0 / Math.sqrt(858.0); // S[0][0] = 4 + 16*6.25 + 48*6.25 + 4 = 858.
        assertEquals(60.0 + 3.0 * mahal, r.cost, 1e-12);
    }

    @Test
    void matureRejectsBeyondEuclidBound() {
        RadarTrack3D t = twoHitTrack();

        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(2, 2.0, 170.0, 0.0, 5.0));

        assertFalse(r.accepted, "euclid = 50 > 45 + 12*max(0, 1-1)");
        assertEquals(REJECT, r.cost);
    }

    @Test
    void matureAcceptsExactlyAtMaxCoastBoundary() {
        RadarTrack3D t = twoHitTrack();

        // dt = 6.0s is allowed (only dt > 6 rejects); predicted position = 110 + 10*6 = 170.
        RadarTrack3D.CandidateResult r = t.evaluateCandidate(plot(2, 7.0, 170.0, 0.0, 5.0));

        assertTrue(r.accepted);
        assertEquals(0.0, r.cost, 1e-12);
    }

    @Test
    void mahalanobisGateRejectsNonzeroInnovationWhenTightenedToZero() {
        TrackerConfig zeroGate = TrackerConfig.builder().mahalanobisGate(0.0).build();
        RadarTrack3D t = new RadarTrack3D(1, plot(0, 0.0, 100.0, 0.0, 5.0), zeroGate);
        t.update(plot(1, 1.0, 110.0, 0.0, 5.0), 0.0);

        assertFalse(t.evaluateCandidate(plot(2, 2.0, 110.0, 0.0, 5.0)).accepted,
                "nonzero Mahalanobis distance with gate = 0");
        assertTrue(t.evaluateCandidate(plot(2, 2.0, 120.0, 0.0, 5.0)).accepted,
                "zero innovation passes any gate");
    }

    // ------------------------------------------------------------------
    // Forecast
    // ------------------------------------------------------------------

    @Test
    void forecastReturnsOffsetsInclusiveOfHorizonOnStraightLine() {
        RadarTrack3D t = twoHitTrack();

        List<RadarTrack3D.ForecastPoint> pts = t.forecast(1.0);

        assertEquals(6, pts.size()); // arange(0, 5, 1) + append(5)
        assertEquals(1.0, pts.get(0).timestamp, 1e-12);
        assertEquals(6.0, pts.get(5).timestamp, 1e-12);
        for (int i = 0; i < 6; i++) {
            RadarTrack3D.ForecastPoint p = pts.get(i);
            assertEquals(i, p.offsetS, 1e-12);
            assertEquals(110.0 + 10.0 * i, p.x, 1e-9);
            assertEquals(0.0, p.y, 1e-9);
            assertEquals(5.0, p.z, 1e-9);
            assertEquals(10.0, p.vx, 1e-9);
        }
        assertEquals(4.0, pts.get(0).positionCovarianceEnuM2[0][0], 1e-9);
        // Position variance = 4 + 16*dt^2 + (144/3)*dt^3; dt = 5 -> 4 + 400 + 6000 = 6404.
        assertEquals(6404.0, pts.get(5).positionCovarianceEnuM2[0][0], 1e-9);
    }

    @Test
    void forecastRejectsTimeBeforeLastDetection() {
        RadarTrack3D t = twoHitTrack();

        assertThrows(IllegalArgumentException.class, () -> t.forecast(0.9));
    }

    @Test
    void forecastDoesNotMutateFilterState() {
        RadarTrack3D t = twoHitTrack();
        double[] before = t.getState().clone();
        int hitsBefore = t.getHits();
        double lastTBefore = t.getLastT();

        t.forecast(3.0);

        assertArrayEquals(before, t.getState(), 1e-15);
        assertEquals(hitsBefore, t.getHits());
        assertEquals(lastTBefore, t.getLastT(), 1e-15);
    }

    @Test
    void forecastReturnsEmptyListWhenHorizonIsZero() {
        TrackerConfig zeroHorizon = TrackerConfig.builder().predictionHorizonS(0.0).build();
        RadarTrack3D t = new RadarTrack3D(1, plot(0, 0.0, 100.0, 0.0, 5.0), zeroHorizon);

        assertTrue(t.forecast(1.0).isEmpty());
    }

    // ------------------------------------------------------------------
    // RTS smoothing (Huber forward pass + backward pass)
    // ------------------------------------------------------------------

    @Test
    void rtsWithSinglePlotReturnsInitialState() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 100.0, 0.0, 5.0));

        double[][] out = t.smoothStatesRts();

        assertEquals(1, out.length);
        assertArrayEquals(new double[] {100.0, 0.0, 0.0, 0.0, 5.0, 0.0}, out[0], 1e-12);
    }

    @Test
    void rtsOnTwoPointStraightLineRecoversVelocity() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        t.update(plot(1, 1.0, 10.0, 0.0, 0.0), 0.0);

        double[][] out = t.smoothStatesRts();

        // OLS init slope = 10; zero innovations -> forward states exact; RTS deltas = 0.
        assertArrayEquals(new double[] {0.0, 10.0, 0.0, 0.0, 0.0, 0.0}, out[0], 1e-9);
        assertArrayEquals(new double[] {10.0, 10.0, 0.0, 0.0, 0.0, 0.0}, out[1], 1e-9);
    }

    @Test
    void rtsOnFivePointStraightLineMatchesMeasurements() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        for (int i = 1; i <= 4; i++) {
            t.update(plot(i, (double) i, 10.0 * i, 0.0, 0.0), 0.0);
        }

        double[][] out = t.smoothStatesRts();

        for (int i = 0; i < 5; i++) {
            assertEquals(10.0 * i, out[i][0], 1e-9);
            assertEquals(10.0, out[i][1], 1e-9);
            assertEquals(0.0, out[i][2], 1e-9);
        }
    }

    @Test
    void huberClipLimitsPullOfGrossXyOutlier() {
        RadarTrack3D t = freshTrack(plot(0, 0.0, 0.0, 0.0, 0.0));
        t.update(plot(1, 1.0, 10.0, 0.0, 0.0), 0.0);
        t.update(plot(2, 2.0, 20.0, 0.0, 0.0), 0.0);
        t.update(plot(3, 3.0, 150.0, 0.0, 0.0), 0.0);

        double[][] out = t.smoothStatesRts();

        // The raw measurement (150 m) must not be absorbed: the clipped forward
        // pass keeps the smoothed position near the line extrapolation (~130),
        // far from the measurement and above the true line (30).
        assertTrue(out[3][0] < 140.0, "expected clipped pull, got " + out[3][0]);
        assertTrue(out[3][0] > 100.0, "expected partial pull, got " + out[3][0]);
    }
}
