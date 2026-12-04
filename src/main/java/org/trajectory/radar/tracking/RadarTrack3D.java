package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;

import java.time.Instant;
import java.util.ArrayList;
import java.util.List;

/**
 * Single-target 3D constant-velocity Kalman track with a Certainty (SPRT)
 * lifecycle, mirroring the Python source of truth
 * {@code radar_tracker/track.py} ({@code RadarTrack3D}).
 *
 * <p>State vector ordering (block-diagonal per axis, metric ENU coordinates):
 * {@code x = [east, v_east, north, v_north, up, v_up]^T}.
 *
 * <p>All gate thresholds, cost weights and prior variances are identical to the
 * Python constants; the Kalman predict/update and the 3D RTS smoother reproduce
 * the FilterPy semantics used by the reference implementation.
 */
public final class RadarTrack3D {

    // ---- constants (identical to track.py) ----
    public static final double GATE_REJECT_COST = 1e9;
    private static final double INITIATION_COST_SCALE = 0.5;
    private static final double MAHALANOBIS_COST_WEIGHT = 3.0;
    private static final double MIN_SIGMA_DENOMINATOR = 1e-6;
    private static final double INIT_PRIOR_POS_VAR_M2 = 9.0;
    private static final double INIT_PRIOR_VEL_XY_VAR_MPS2 = 625.0;
    private static final double INIT_PRIOR_VEL_Z_VAR_MPS2 = 25.0;
    private static final double TWO_POINT_VEL_VAR_FACTOR = 4.0;
    private static final double MIN_TWO_POINT_VEL_Z_VAR_MPS2 = 4.0;
    private static final int RTS_INIT_WINDOW_POINTS = 12;
    private static final double RTS_INIT_VEL_VAR_MPS2 = 9.0;
    private static final double RTS_HUBER_CLIP_SIGMA = 1.5;
    private static final double MIN_RTS_DT_S = 1e-3;

    private static final int STATE_DIM = 6;
    private static final int POS_DIM = 3;
    private static final double NANOS_PER_SECOND = 1_000_000_000.0;

    private final int internalId;
    private final TrackerConfig config;
    private final List<Plot> plots = new ArrayList<>();
    private final List<Double> mahalanobisHistory = new ArrayList<>();
    private final List<Double> certaintyHistory = new ArrayList<>();
    private final List<double[]> stateHistory = new ArrayList<>();

    private double lastT;
    private int hits = 1;
    private int missedScans = 0;
    private double lastPenalizedT;
    private double certainty;
    private double maxCertaintyReached;

    // Kalman state (mutable, FilterPy semantics)
    private double[] x = new double[STATE_DIM];
    private double[][] P = new double[STATE_DIM][STATE_DIM];
    private final double[][] H = {
            {1, 0, 0, 0, 0, 0},
            {0, 0, 1, 0, 0, 0},
            {0, 0, 0, 0, 1, 0}
    };
    private final double[][] R = new double[POS_DIM][POS_DIM];

    public RadarTrack3D(int internalId, Plot plot, TrackerConfig config) {
        this.internalId = internalId;
        this.config = config;
        plots.add(plot);
        lastT = unixSeconds(plot.getTime());
        mahalanobisHistory.add(0.0);
        lastPenalizedT = lastT;
        certainty = config.getInitialCertainty();
        maxCertaintyReached = config.getInitialCertainty();
        certaintyHistory.add(config.getInitialCertainty());

        double sx2 = config.getSigmaPosXyM() * config.getSigmaPosXyM();
        double sz2 = config.getSigmaPosZM() * config.getSigmaPosZM();
        x = new double[] {plot.getEast(), 0.0, plot.getNorth(), 0.0, plot.getUp(), 0.0};
        P = diag6(
                INIT_PRIOR_POS_VAR_M2, INIT_PRIOR_VEL_XY_VAR_MPS2,
                INIT_PRIOR_POS_VAR_M2, INIT_PRIOR_VEL_XY_VAR_MPS2,
                INIT_PRIOR_POS_VAR_M2, INIT_PRIOR_VEL_Z_VAR_MPS2);
        R[0][0] = sx2;
        R[1][1] = sx2;
        R[2][2] = sz2;
        stateHistory.add(x.clone());
    }

    // ------------------------------------------------------------------
    // Accessors (read-only views for the tracker / output layers)
    // ------------------------------------------------------------------
    public int getInternalId() { return internalId; }
    public TrackerConfig getConfig() { return config; }
    public List<Plot> getPlots() { return plots; }
    public double getLastT() { return lastT; }
    public int getHits() { return hits; }
    public int getMissedScans() { return missedScans; }
    public double getCertainty() { return certainty; }
    public double getMaxCertaintyReached() { return maxCertaintyReached; }
    public double getLastPenalizedT() { return lastPenalizedT; }
    public void setLastPenalizedT(double t) { this.lastPenalizedT = t; }
    public List<Double> getMahalanobisHistory() { return mahalanobisHistory; }
    public List<Double> getCertaintyHistory() { return certaintyHistory; }
    public double[] getState() { return x; }
    public List<double[]> getStateHistory() { return stateHistory; }

    public boolean isConfirmed() {
        return maxCertaintyReached >= config.getConfirmationCertaintyThreshold()
                && hits >= config.getMinConfirmedHits();
    }

    /** Result of {@link #evaluateCandidate(Plot)}. */
    public static final class CandidateResult {
        public final boolean accepted;
        public final double cost;
        public final double mahal;

        private CandidateResult(boolean accepted, double cost, double mahal) {
            this.accepted = accepted;
            this.cost = cost;
            this.mahal = mahal;
        }

        static CandidateResult reject() {
            return new CandidateResult(false, GATE_REJECT_COST, GATE_REJECT_COST);
        }

        static CandidateResult accept(double cost, double mahal) {
            return new CandidateResult(true, cost, mahal);
        }
    }

    // ------------------------------------------------------------------
    // F(dt) and Q(dt)
    // ------------------------------------------------------------------
    private double[][] transitionFor(double dt) {
        double[][] F = new double[STATE_DIM][STATE_DIM];
        for (int axis = 0; axis < POS_DIM; axis++) {
            int p = 2 * axis;
            int v = 2 * axis + 1;
            F[p][p] = 1.0;
            F[p][v] = dt;
            F[v][v] = 1.0;
        }
        return F;
    }

    /** Continuous white-noise acceleration process noise, per-axis spectral density. */
    private double[][] processNoiseFor(double dt) {
        double[][] Q = new double[STATE_DIM][STATE_DIM];
        double[] spectral = {
                config.getSigmaAccelXy() * config.getSigmaAccelXy(),
                config.getSigmaAccelXy() * config.getSigmaAccelXy(),
                config.getSigmaAccelZ() * config.getSigmaAccelZ()
        };
        for (int axis = 0; axis < POS_DIM; axis++) {
            int p = 2 * axis;
            int v = 2 * axis + 1;
            double q = spectral[axis];
            double dt2 = dt * dt;
            double dt3 = dt2 * dt;
            Q[p][p] = q * dt3 / 3.0;
            Q[p][v] = q * dt2 / 2.0;
            Q[v][p] = q * dt2 / 2.0;
            Q[v][v] = q * dt;
        }
        return Q;
    }

    // ------------------------------------------------------------------
    // Kalman predict / update (FilterPy standard form)
    // ------------------------------------------------------------------
    private void predict(double dt) {
        double[][] F = transitionFor(dt);
        double[][] Q = processNoiseFor(dt);
        x = matVec(F, x);
        P = addMat(matMul(matMul(F, P), transpose(F)), Q);
    }

    private void kfUpdate(double[] z) {
        double[] hxp = matVec(H, x);
        double[] y = new double[POS_DIM];
        for (int i = 0; i < POS_DIM; i++) {
            y[i] = z[i] - hxp[i];
        }
        double[][] hp = matMul(H, P);
        double[][] s = addMat(matMul(hp, transpose(H)), R);
        double[][] k = matMul(matMul(P, transpose(H)), inverse(s));
        x = addVec(x, matVec(k, y));
        // Joseph form (FilterPy KalmanFilter.update):
        // P = (I - K H) P (I - K H)' + K R K'
        double[][] iK = subMat(identity(STATE_DIM), matMul(k, H));
        P = addMat(matMul(matMul(iK, P), transpose(iK)), matMul(matMul(k, R), transpose(k)));
    }

    // ------------------------------------------------------------------
    // Public API (mirrors track.py)
    // ------------------------------------------------------------------

    /** Gate a candidate plot using physical speed bounds and the 3D Mahalanobis gate. */
    public CandidateResult evaluateCandidate(Plot plot) {
        double dt = unixSeconds(plot.getTime()) - lastT;
        if (dt <= config.getScanWindowS() || dt > config.getMaxCoastS()) {
            return CandidateResult.reject();
        }

        Plot prev = plots.get(plots.size() - 1);
        double dx = plot.getEast() - prev.getEast();
        double dy = plot.getNorth() - prev.getNorth();
        double dz = plot.getUp() - prev.getUp();
        double spdXy = Math.hypot(dx, dy) / dt;
        double spdZ = Math.abs(dz) / dt;

        if (spdXy > config.getMaxSpeedXyMps() || spdZ > config.getMaxSpeedZMps()) {
            return CandidateResult.reject();
        }

        double[][] F = transitionFor(dt);
        double[][] Q = processNoiseFor(dt);
        double[] xPred = matVec(F, x);
        double[][] pPred = addMat(matMul(matMul(F, P), transpose(F)), Q);

        double[] zMeas = {plot.getEast(), plot.getNorth(), plot.getUp()};
        double[] zPred = matVec(H, xPred);
        double[][] s = addMat(matMul(matMul(H, pPred), transpose(H)), R);
        double[][] sInv = inverse(s);

        double[] err = subVec(zMeas, zPred);
        double mahal = Math.sqrt(vecMatVec(err, sInv, err));
        double zScale = config.getSigmaPosXyM() / Math.max(MIN_SIGMA_DENOMINATOR, config.getSigmaPosZM());
        double euclidErr = Math.sqrt(err[0] * err[0] + err[1] * err[1] + (err[2] * zScale) * (err[2] * zScale));

        if (hits == 1) {
            if (spdXy > config.getInitSpeedXyMps() || spdZ > config.getInitSpeedZMps()) {
                return CandidateResult.reject();
            }
            return CandidateResult.accept(euclidErr * INITIATION_COST_SCALE, mahal);
        }

        double maxPredErr = config.getBasePredErrM()
                + config.getPredErrSlopeMps() * Math.max(0.0, dt - config.getNominalScanPeriodS());
        if (euclidErr > maxPredErr || mahal > config.getMahalanobisGate()) {
            return CandidateResult.reject();
        }
        return CandidateResult.accept(euclidErr + MAHALANOBIS_COST_WEIGHT * mahal, mahal);
    }

    /** Advance the track with an associated plot, applying the SPRT certainty update. */
    public void update(Plot plot, double mahal) {
        double dt = unixSeconds(plot.getTime()) - lastT;
        if (hits == 1) {
            double dtSq = Math.max(MIN_RTS_DT_S, dt) * Math.max(MIN_RTS_DT_S, dt);
            double sXy2 = config.getSigmaPosXyM() * config.getSigmaPosXyM();
            double sZ2 = config.getSigmaPosZM() * config.getSigmaPosZM();
            double rawVelXyVar = TWO_POINT_VEL_VAR_FACTOR * sXy2 / dtSq;
            double rawVelZVar = Math.max(MIN_TWO_POINT_VEL_Z_VAR_MPS2, sZ2 / dtSq);

            double wXy;
            double velXyVar;
            if (rawVelXyVar > INIT_PRIOR_VEL_XY_VAR_MPS2) {
                wXy = INIT_PRIOR_VEL_XY_VAR_MPS2 / (INIT_PRIOR_VEL_XY_VAR_MPS2 + rawVelXyVar);
                velXyVar = wXy * rawVelXyVar;
            } else {
                wXy = 1.0;
                velXyVar = rawVelXyVar;
            }

            double wZ;
            double velZVar;
            if (rawVelZVar > INIT_PRIOR_VEL_Z_VAR_MPS2) {
                wZ = INIT_PRIOR_VEL_Z_VAR_MPS2 / (INIT_PRIOR_VEL_Z_VAR_MPS2 + rawVelZVar);
                velZVar = Math.max(MIN_TWO_POINT_VEL_Z_VAR_MPS2, wZ * rawVelZVar);
            } else {
                wZ = 1.0;
                velZVar = rawVelZVar;
            }

            Plot prev = plots.get(plots.size() - 1);
            double vx = wXy * ((plot.getEast() - prev.getEast()) / dt);
            double vy = wXy * ((plot.getNorth() - prev.getNorth()) / dt);
            double vz = wZ * ((plot.getUp() - prev.getUp()) / dt);

            x = new double[] {plot.getEast(), vx, plot.getNorth(), vy, plot.getUp(), vz};
            P = diag6(sXy2, velXyVar, sXy2, velXyVar, sZ2, velZVar);
        } else {
            predict(dt);
            kfUpdate(new double[] {plot.getEast(), plot.getNorth(), plot.getUp()});
        }

        stateHistory.add(x.clone());
        lastT = unixSeconds(plot.getTime());
        lastPenalizedT = lastT;
        plots.add(plot);
        hits += 1;
        mahalanobisHistory.add(mahal);

        certainty = Math.min(config.getMaxCertainty(), certainty + config.getCertaintyHitIncrement());
        maxCertaintyReached = Math.max(maxCertaintyReached, certainty);
        certaintyHistory.add(certainty);
    }

    /** Apply the configured certainty penalty (called by the tracker on a missed scan). */
    public void penalizeMissedScan() {
        missedScans += 1;
        certainty = Math.max(0.0, certainty - config.getCertaintyMissPenalty());
    }

    /**
     * Project the posterior without mutating the filter or lifecycle clocks.
     * Covariance describes latent position uncertainty (does not add R).
     */
    public List<ForecastPoint> forecast(double asOfT) {
        if (!Double.isFinite(asOfT) || asOfT < lastT) {
            throw new IllegalArgumentException(
                    "Forecast time must be finite and not precede the last detection");
        }
        double horizon = config.getPredictionHorizonS();
        if (horizon == 0.0) {
            return new ArrayList<>();
        }
        List<Double> offsets = new ArrayList<>();
        int steps = (int) Math.ceil(horizon / config.getPredictionStepS() - 1e-12);
        for (int i = 0; i < steps; i++) {
            double offset = i * config.getPredictionStepS();
            if (offset < horizon) {
                offsets.add(offset);
            }
        }
        offsets.add(horizon);

        List<ForecastPoint> points = new ArrayList<>();
        for (double offset : offsets) {
            double timestamp = asOfT + offset;
            double dt = timestamp - lastT;
            double[][] F = transitionFor(dt);
            double[][] Q = processNoiseFor(dt);
            double[] state = matVec(F, x);
            double[][] cov = addMat(matMul(matMul(F, P), transpose(F)), Q);
            int[] idx = {0, 2, 4};
            double[][] posCov = new double[POS_DIM][POS_DIM];
            for (int i = 0; i < POS_DIM; i++) {
                for (int j = 0; j < POS_DIM; j++) {
                    posCov[i][j] = cov[idx[i]][idx[j]];
                }
            }
            points.add(new ForecastPoint(timestamp, offset, state[0], state[2], state[4],
                    state[1], state[3], state[5], posCov));
        }
        return points;
    }

    /** One forecast point in ENU coordinates with its 3x3 position covariance. */
    public static final class ForecastPoint {
        public final double timestamp;
        public final double offsetS;
        public final double x;
        public final double y;
        public final double z;
        public final double vx;
        public final double vy;
        public final double vz;
        public final double[][] positionCovarianceEnuM2;

        ForecastPoint(double timestamp, double offsetS, double x, double y, double z,
                      double vx, double vy, double vz, double[][] positionCovarianceEnuM2) {
            this.timestamp = timestamp;
            this.offsetS = offsetS;
            this.x = x;
            this.y = y;
            this.z = z;
            this.vx = vx;
            this.vy = vy;
            this.vz = vz;
            this.positionCovarianceEnuM2 = positionCovarianceEnuM2;
        }
    }

    /**
     * 3D Huber-Kalman + Rauch-Tung-Striebel smoothed states {@code [x, vx, y, vy, z, vz]},
     * one row per associated plot, mirroring {@code smooth_states_rts}.
     */
    public double[][] smoothStatesRts() {
        int n = plots.size();
        if (n == 0) {
            return new double[0][STATE_DIM];
        }
        if (n == 1) {
            double[][] out = new double[1][STATE_DIM];
            System.arraycopy(stateHistory.get(0), 0, out[0], 0, STATE_DIM);
            return out;
        }

        double[] ts = new double[n];
        double[] xs = new double[n];
        double[] ys = new double[n];
        double[] zs = new double[n];
        for (int i = 0; i < n; i++) {
            Plot p = plots.get(i);
            ts[i] = unixSeconds(p.getTime());
            xs[i] = p.getEast();
            ys[i] = p.getNorth();
            zs[i] = p.getUp();
        }

        int kInit = Math.min(RTS_INIT_WINDOW_POINTS, n);
        double dtSpan = ts[kInit - 1] - ts[0];
        double vx0 = 0.0, vy0 = 0.0, vz0 = 0.0;
        if (kInit >= 2 && dtSpan > MIN_RTS_DT_S) {
            vx0 = polyfitSlope(ts, xs, kInit);
            vy0 = polyfitSlope(ts, ys, kInit);
            vz0 = polyfitSlope(ts, zs, kInit);
        }

        double sXy2 = config.getSigmaPosXyM() * config.getSigmaPosXyM();
        double sZ2 = config.getSigmaPosZM() * config.getSigmaPosZM();
        double clipXy = RTS_HUBER_CLIP_SIGMA * config.getSigmaPosXyM();
        double clipZ = RTS_HUBER_CLIP_SIGMA * config.getSigmaPosZM();

        double[] xf = {xs[0], vx0, ys[0], vy0, zs[0], vz0};
        double[][] pf = diag6(sXy2, RTS_INIT_VEL_VAR_MPS2, sXy2, RTS_INIT_VEL_VAR_MPS2, sZ2, RTS_INIT_VEL_VAR_MPS2);
        kfUpdate(new double[] {xs[0], ys[0], zs[0]});

        double[][] xsF = new double[n][STATE_DIM];
        double[][][] psF = new double[n][][];
        double[][][] fsL = new double[n][][];
        double[][][] qsL = new double[n][][];
        xsF[0] = xf.clone();
        psF[0] = copyMat(pf);
        fsL[0] = identity(STATE_DIM);
        qsL[0] = new double[STATE_DIM][STATE_DIM];

        for (int k = 1; k < n; k++) {
            double dt = Math.max(MIN_RTS_DT_S, ts[k] - ts[k - 1]);
            double[][] F = transitionFor(dt);
            double[][] Q = processNoiseFor(dt);
            xf = matVec(F, xf);
            pf = addMat(matMul(matMul(F, pf), transpose(F)), Q);

            double[] z = {xs[k], ys[k], zs[k]};
            double[] zPred = matVec(H, xf);
            double[] innov = subVec(z, zPred);
            double normXy = Math.hypot(innov[0], innov[1]);
            if (normXy > clipXy && normXy > 0.0) {
                double scale = clipXy / normXy;
                z[0] = zPred[0] + innov[0] * scale;
                z[1] = zPred[1] + innov[1] * scale;
            }
            if (Math.abs(innov[2]) > clipZ) {
                z[2] = zPred[2] + Math.signum(innov[2]) * clipZ;
            }
            double[][] hp = matMul(H, pf);
            double[][] s = addMat(matMul(hp, transpose(H)), R);
            double[][] kk = matMul(matMul(pf, transpose(H)), inverse(s));
            double[] y = subVec(z, zPred);
            xf = addVec(xf, matVec(kk, y));
            // Joseph form (FilterPy KalmanFilter.update)
            double[][] iK = subMat(identity(STATE_DIM), matMul(kk, H));
            pf = addMat(matMul(matMul(iK, pf), transpose(iK)), matMul(matMul(kk, R), transpose(kk)));

            xsF[k] = xf.clone();
            psF[k] = copyMat(pf);
            fsL[k] = F;
            qsL[k] = Q;
        }

        return rtsSmooth(xsF, psF, fsL, qsL);
    }

    /** Standard RTS backward smoothing (FilterPy {@code rts_smoother} semantics). */
    private static double[][] rtsSmooth(
            double[][] xsF, double[][][] psF, double[][][] fsL, double[][][] qsL) {
        int n = xsF.length;
        double[][] xsS = new double[n][STATE_DIM];
        double[][][] psS = new double[n][][];
        for (int i = 0; i < n; i++) {
            System.arraycopy(xsF[i], 0, xsS[i], 0, STATE_DIM);
            psS[i] = copyMat(psF[i]);
        }
        for (int k = n - 1; k > 0; k--) {
            double[][] F = fsL[k];
            double[][] Q = qsL[k];
            double[][] pPred = addMat(matMul(matMul(F, psF[k - 1]), transpose(F)), Q);
            double[][] g = matMul(matMul(psF[k - 1], transpose(F)), inverse(pPred));
            double[] xPredK = matVec(F, xsF[k - 1]);
            double[] delta = subVec(xsS[k], xPredK);
            xsS[k - 1] = addVec(xsS[k - 1], matVec(g, delta));
            double[][] pdelta = subMat(psS[k], pPred);
            psS[k - 1] = addMat(psS[k - 1], matMul(matMul(g, pdelta), transpose(g)));
        }
        return xsS;
    }

    // ------------------------------------------------------------------
    // Matrix / vector helpers (dense, small fixed sizes)
    // ------------------------------------------------------------------
    private static double unixSeconds(Instant time) {
        return time.getEpochSecond() + time.getNano() / NANOS_PER_SECOND;
    }

    private static double polyfitSlope(double[] t, double[] v, int count) {
        double sumT = 0.0, sumV = 0.0;
        for (int i = 0; i < count; i++) {
            sumT += t[i];
            sumV += v[i];
        }
        double meanT = sumT / count;
        double meanV = sumV / count;
        double num = 0.0, den = 0.0;
        for (int i = 0; i < count; i++) {
            double dt = t[i] - meanT;
            double dv = v[i] - meanV;
            num += dt * dv;
            den += dt * dt;
        }
        return den == 0.0 ? 0.0 : num / den;
    }

    private static double[][] diag6(double... values) {
        double[][] m = new double[STATE_DIM][STATE_DIM];
        for (int i = 0; i < STATE_DIM && i < values.length; i++) {
            m[i][i] = values[i];
        }
        return m;
    }

    private static double[][] identity(int dim) {
        double[][] m = new double[dim][dim];
        for (int i = 0; i < dim; i++) {
            m[i][i] = 1.0;
        }
        return m;
    }

    private static double[][] copyMat(double[][] m) {
        double[][] c = new double[m.length][];
        for (int i = 0; i < m.length; i++) {
            c[i] = m[i].clone();
        }
        return c;
    }

    private static double[][] transpose(double[][] m) {
        int rows = m.length;
        int cols = m[0].length;
        double[][] t = new double[cols][rows];
        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < cols; j++) {
                t[j][i] = m[i][j];
            }
        }
        return t;
    }

    private static double[] matVec(double[][] m, double[] v) {
        int rows = m.length;
        int cols = m[0].length;
        double[] out = new double[rows];
        for (int i = 0; i < rows; i++) {
            double acc = 0.0;
            for (int j = 0; j < cols; j++) {
                acc += m[i][j] * v[j];
            }
            out[i] = acc;
        }
        return out;
    }

    private static double[][] matMul(double[][] a, double[][] b) {
        int rows = a.length;
        int mid = a[0].length;
        int cols = b[0].length;
        double[][] out = new double[rows][cols];
        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < cols; j++) {
                double acc = 0.0;
                for (int k = 0; k < mid; k++) {
                    acc += a[i][k] * b[k][j];
                }
                out[i][j] = acc;
            }
        }
        return out;
    }

    private static double[][] addMat(double[][] a, double[][] b) {
        int rows = a.length;
        int cols = a[0].length;
        double[][] out = new double[rows][cols];
        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < cols; j++) {
                out[i][j] = a[i][j] + b[i][j];
            }
        }
        return out;
    }

    private static double[][] subMat(double[][] a, double[][] b) {
        int rows = a.length;
        int cols = a[0].length;
        double[][] out = new double[rows][cols];
        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < cols; j++) {
                out[i][j] = a[i][j] - b[i][j];
            }
        }
        return out;
    }

    private static double[] addVec(double[] a, double[] b) {
        double[] out = new double[a.length];
        for (int i = 0; i < a.length; i++) {
            out[i] = a[i] + b[i];
        }
        return out;
    }

    private static double[] subVec(double[] a, double[] b) {
        double[] out = new double[a.length];
        for (int i = 0; i < a.length; i++) {
            out[i] = a[i] - b[i];
        }
        return out;
    }

    private static double vecMatVec(double[] v, double[][] m, double[] w) {
        double[] mw = matVec(m, w);
        double acc = 0.0;
        for (int i = 0; i < v.length; i++) {
            acc += v[i] * mw[i];
        }
        return acc;
    }

    /** Gauss-Jordan inverse with partial pivoting. */
    private static double[][] inverse(double[][] m) {
        int n = m.length;
        double[][] aug = new double[n][2 * n];
        for (int i = 0; i < n; i++) {
            System.arraycopy(m[i], 0, aug[i], 0, n);
            aug[i][i + n] = 1.0;
        }
        for (int col = 0; col < n; col++) {
            int pivot = col;
            for (int r = col + 1; r < n; r++) {
                if (Math.abs(aug[r][col]) > Math.abs(aug[pivot][col])) {
                    pivot = r;
                }
            }
            if (Math.abs(aug[pivot][col]) < 1e-15) {
                throw new IllegalStateException("Singular matrix encountered in inverse");
            }
            double[] tmp = aug[col];
            aug[col] = aug[pivot];
            aug[pivot] = tmp;

            double diag = aug[col][col];
            for (int j = 0; j < 2 * n; j++) {
                aug[col][j] /= diag;
            }
            for (int r = 0; r < n; r++) {
                if (r == col) {
                    continue;
                }
                double factor = aug[r][col];
                if (factor == 0.0) {
                    continue;
                }
                for (int j = 0; j < 2 * n; j++) {
                    aug[r][j] -= factor * aug[col][j];
                }
            }
        }
        double[][] inv = new double[n][n];
        for (int i = 0; i < n; i++) {
            System.arraycopy(aug[i], n, inv[i], 0, n);
        }
        return inv;
    }
}
