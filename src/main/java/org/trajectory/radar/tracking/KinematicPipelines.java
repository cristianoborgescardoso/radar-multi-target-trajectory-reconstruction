package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import org.hipparchus.filtering.kalman.KalmanSmoother;
import org.hipparchus.filtering.kalman.ProcessEstimate;
import org.hipparchus.filtering.kalman.linear.LinearKalmanFilter;
import org.hipparchus.linear.CholeskyDecomposer;
import org.hipparchus.linear.RealVector;

/** Selectable horizontal velocity estimators. Values are in ENU metres and seconds. */
final class KinematicPipelines {
    static final Set<String> METHODS = Set.of("raw", "moving_average", "alpha_beta", "savgol",
            "kalman_rts", "huber_kalman_rts", "median_only", "hampel_moving_avg",
            "hampel_savgol", "hampel_kalman_rts", "hampel_directional");

    private KinematicPipelines() { }

    static void validate(TrackerConfig config) {
        if (!METHODS.contains(config.getKinematicFilterMethod())) throw new IllegalArgumentException("Unknown kinematic_filter_method: " + config.getKinematicFilterMethod() + "; valid options: " + METHODS);
        if (config.getMedianWindowSize() < 1 || config.getSmoothNeighborRadius() < 0 || !Double.isFinite(config.getSpeedOutlierRelTol()) || config.getSpeedOutlierRelTol() < 0 || !Double.isFinite(config.getMaxHeadingDiffDeg()) || config.getMaxHeadingDiffDeg() <= 0)
            throw new IllegalArgumentException("Invalid kinematic filter window, radius or outlier tolerance");
    }

    static double[][] velocities(List<Plot> plots, TrackerConfig config) {
        String method = config.getKinematicFilterMethod();
        validate(config);
        int n = plots.size();
        double[][] v = new double[n][2];
        if (n < 2) return v;
        double[] dt = new double[n];
        for (int i = 1; i < n; i++) {
            double seconds = TrackTime.secondsBetween(plots.get(i - 1).getTime(), plots.get(i).getTime());
            if (seconds < 0) throw new IllegalArgumentException("Plot timestamps must be ordered");
            dt[i] = Math.max(1e-6, seconds);
            v[i][0] = (plots.get(i).getEast() - plots.get(i - 1).getEast()) / dt[i];
            v[i][1] = (plots.get(i).getNorth() - plots.get(i - 1).getNorth()) / dt[i];
        }
        if (method.equals("alpha_beta")) return alphaBeta(plots, dt, v);
        if (method.equals("kalman_rts") || method.equals("huber_kalman_rts")) {
            return kalman(plots, dt, null, method.startsWith("huber"), config);
        }
        if (method.startsWith("hampel") || method.equals("median_only")) v = hampel(v, config);
        return switch (method) {
            case "raw", "median_only" -> v;
            case "moving_average", "hampel_moving_avg" -> movingAverage(v, method.startsWith("hampel"));
            case "savgol", "hampel_savgol" -> savgol(v);
            case "hampel_directional" -> directional(v, config);
            case "hampel_kalman_rts" -> kalman(plots, dt, v, false, config);
            default -> throw new IllegalArgumentException("Unknown pipeline: " + method);
        };
    }

    private static double[][] alphaBeta(List<Plot> plots, double[] dt, double[][] raw) {
        double[][] out = new double[plots.size()][2];
        double[] pos = {plots.get(0).getEast(), plots.get(0).getNorth()};
        double[] vel = raw[1].clone();
        for (int i = 1; i < plots.size(); i++) {
            double[] z = {plots.get(i).getEast(), plots.get(i).getNorth()};
            for (int a = 0; a < 2; a++) {
                double predicted = pos[a] + vel[a] * dt[i];
                double error = z[a] - predicted;
                pos[a] = predicted + .45 * error;
                vel[a] += .12 * error / dt[i];
                out[i][a] = vel[a];
            }
        }
        return out;
    }

    private static int mirror(int i, int n) {
        if (n <= 1) return 0;
        while (i < 0 || i >= n) i = i < 0 ? -i : 2 * n - 2 - i;
        return i;
    }

    private static double[][] hampel(double[][] input, TrackerConfig config) {
        int m = input.length - 1;
        double[][] out = copy(input);
        if (m < 2) return out;
        int window = Math.max(1, Math.min(config.getMedianWindowSize(), m));
        int half = window / 2;
        double[] speed = new double[m];
        for (int i = 0; i < m; i++) speed[i] = Math.hypot(input[i + 1][0], input[i + 1][1]);
        for (int i = 0; i < m; i++) {
            double[] sample = new double[window];
            for (int j = 0; j < window; j++) sample[j] = speed[mirror(i + j - half, m)];
            Arrays.sort(sample);
            double median = sample[window / 2];
            double tolerance = config.getSpeedOutlierRelTol() * median;
            if (median <= 1e-3 || Math.abs(speed[i] - median) <= tolerance) continue;
            int best = -1;
            for (int k = Math.max(0, i - config.getMedianWindowSize() / 2); k <= Math.min(m - 1, i + config.getMedianWindowSize() / 2); k++) {
                if (Math.abs(speed[k] - median) <= tolerance && (best < 0 || Math.abs(k - i) < Math.abs(best - i)
                        || (Math.abs(k - i) == Math.abs(best - i) && k > best))) best = k;
            }
            if (best >= 0) out[i + 1] = input[best + 1].clone();
        }
        return out;
    }

    private static double[][] movingAverage(double[][] v, boolean reflected) {
        int m = v.length - 1;
        double[][] out = copy(v);
        for (int i = 0; i < m; i++) for (int axis = 0; axis < 2; axis++) {
            double sum = 0;
            for (int j = -2; j <= 2; j++) {
                int k = reflected ? mirror(i + j, m) : Math.max(0, Math.min(m - 1, i + j));
                sum += v[k + 1][axis];
            }
            out[i + 1][axis] = sum / 5;
        }
        return out;
    }

    /** Fit a quadratic to each local window, including one-sided endpoint fits. */
    private static double[][] savgol(double[][] v) {
        int m = v.length - 1, window = Math.min(7, m);
        if (window % 2 == 0) window--;
        if (window < 3) return copy(v);
        double[][] out = copy(v);
        for (int i = 0; i < m; i++) {
            int start = Math.max(0, Math.min(i - window / 2, m - window));
            for (int axis = 0; axis < 2; axis++) {
                double[][] a = new double[3][4];
                for (int j = 0; j < window; j++) {
                    double x = start + j - i, y = v[start + j + 1][axis];
                    double[] powers = {1, x, x*x, x*x*x, x*x*x*x};
                    for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) a[r][c] += powers[r+c]; a[r][3] += y * powers[r]; }
                }
                for (int r = 0; r < 3; r++) {
                    double pivot = a[r][r];
                    for (int c = r; c < 4; c++) a[r][c] /= pivot;
                    for (int k = 0; k < 3; k++) if (k != r) {
                        double factor = a[k][r];
                        for (int c = r; c < 4; c++) a[k][c] -= factor * a[r][c];
                    }
                }
                out[i + 1][axis] = a[0][3];
            }
        }
        return out;
    }

    private static double[][] directional(double[][] v, TrackerConfig config) {
        double[][] out = copy(v);
        for (int i = 1; i < v.length; i++) {
            double x = 0, y = 0; int count = 0;
            double angle = Math.atan2(v[i][0], v[i][1]);
            for (int k = Math.max(1, i - config.getSmoothNeighborRadius()); k <= Math.min(v.length - 1, i + config.getSmoothNeighborRadius()); k++) {
                double diff = Math.atan2(Math.sin(Math.atan2(v[k][0], v[k][1]) - angle), Math.cos(Math.atan2(v[k][0], v[k][1]) - angle));
                if (Math.abs(Math.toDegrees(diff)) < config.getMaxHeadingDiffDeg()) { x += v[k][0]; y += v[k][1]; count++; }
            }
            if (count > 0) { out[i][0] = x / count; out[i][1] = y / count; }
        }
        return out;
    }

    private static double[][] copy(double[][] values) {
        double[][] out = new double[values.length][];
        for (int i = 0; i < values.length; i++) out[i] = values[i].clone();
        return out;
    }

    private static double[][] kalman(List<Plot> plots, double[] dt, double[][] cleaned, boolean robust, TrackerConfig config) {
        int n = plots.size();
        double[][] output = new double[n][2];
        Plot first = plots.get(0);
        ConstantVelocityProcess process = new ConstantVelocityProcess(config, first.getTime());
        CholeskyDecomposer solver = new CholeskyDecomposer(1e-10, 1e-15);
        double x = first.getEast(), y = first.getNorth();
        double vx = cleaned == null ? (plots.get(1).getEast() - x) / dt[1] : cleaned[1][0];
        double vy = cleaned == null ? (plots.get(1).getNorth() - y) / dt[1] : cleaned[1][1];
        ProcessEstimate initial = new ProcessEstimate(0, HipparchusMatrices.vector(x, y, first.getUp(), vx, vy, 0), process.initialCovariance());
        LinearKalmanFilter<RadarMeasurement> filter = new LinearKalmanFilter<>(solver, process, initial);
        KalmanSmoother smoother = new KalmanSmoother(solver);
        filter.setObserver(smoother);
        double cleanX = x, cleanY = y;
        for (int i = 1; i < n; i++) {
            Plot original = plots.get(i);
            double mx = original.getEast(), my = original.getNorth();
            if (cleaned != null) {
                cleanX += cleaned[i][0] * dt[i];
                cleanY += cleaned[i][1] * dt[i];
                mx = cleanX; my = cleanY;
            }
            if (robust) {
                RealVector state = filter.getCorrected().getState();
                double px = state.getEntry(0) + state.getEntry(3) * dt[i];
                double py = state.getEntry(1) + state.getEntry(4) * dt[i];
                double dx = mx - px, dy = my - py, distance = Math.hypot(dx, dy);
                double limit = Math.max(6.0, 3 * config.getPositionStdM());
                if (distance > limit) { mx = px + dx * limit / distance; my = py + dy * limit / distance; }
            }
            Plot measurement = new Plot(original.getId(), original.getTimestamp(), original.getTime(), original.getLatitude(), original.getLongitude(), original.getAltitude());
            measurement.setEnu(mx, my, original.getUp());
            filter.estimationStep(new RadarMeasurement(measurement, process.secondsSinceStart(original.getTime()), process.measurementCovariance()));
            process.accept(original);
        }
        List<ProcessEstimate> smoothed = smoother.backwardsSmooth();
        if (smoothed.size() != n) throw new IllegalStateException("Unexpected Kalman smoother result length: " + smoothed.size());
        for (int i = 1; i < n; i++) {
            output[i][0] = smoothed.get(i).getState().getEntry(3);
            output[i][1] = smoothed.get(i).getState().getEntry(4);
        }
        return output;
    }
}
