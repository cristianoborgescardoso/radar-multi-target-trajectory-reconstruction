package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.domain.TrackPoint;
import org.trajectory.radar.geography.LocalEnuProjector;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Serializes a confirmed {@link RadarTrack3D} into the required output record,
 * mirroring the Python source of truth
 * {@code tracker.py::_format_confirmed_track} plus
 * {@code kinematics/estimator.py::estimate_track_kinematics}.
 *
 * <p>Horizontal velocities are supplied by the selected kinematic pipeline.
 */
final class KinematicsEstimator {
    // ---- velocity components and numeric guards ----
    private static final int EAST_VEL_COMPONENT = 1;
    private static final int NORTH_VEL_COMPONENT = 3;
    private static final int EAST_POS_COMPONENT = 0;
    private static final int NORTH_POS_COMPONENT = 2;
    private static final int UP_POS_COMPONENT = 4;
    private static final int FIRST_OBSERVATION_HAS_NO_INTERVAL = 1;
    private static final double MINIMUM_MOVING_SPEED_MPS = 1e-12;
    private static final double MINIMUM_DIRECTIONAL_RESULTANT = 1e-12;
    private static final double DEGREES_IN_FULL_CIRCLE = 360.0;
    private static final double ZERO_DURATION_SECONDS = 0.0;
    private static final double ZERO_WEIGHTED_SPEED = 0.0;
    private static final double ZERO_HEADING_COMPONENT = 0.0;

    // ---- confidence/certainty contract (identical constants to tracker.py) ----
    private static final double MAHALANOBIS_CONFIDENCE_DECAY = 0.08;
    private static final double NEUTRAL_INITIATION_CONFIDENCE = 0.500;
    private static final int CONFIDENCE_DECIMALS = 3;
    private static final int CERTAINTY_DECIMALS = 1;
    private static final double TRACK_CONFIDENCE_WEIGHT = 0.5;
    private static final double MINIMUM_DURATION_SECONDS = 1.0;
    private static final double MINIMUM_SCAN_PERIOD_SECONDS = 1e-3;
    private static final Set<String> RTS_COORDINATE_METHODS = new HashSet<>(Arrays.asList(
            "kalman_rts", "huber_kalman_rts", "hampel_kalman_rts"));

    private KinematicsEstimator() {
    }

    /**
     * Serializes a confirmed track into the full output record (same fields, order
     * and formulas as the Python {@code _format_confirmed_track}).
     */
    static ReconstructedTrack format(String trackId, RadarTrack3D track,
                                     LocalEnuProjector projector, TrackerConfig config) {
        List<Plot> rawPlots = track.getPlots();
        int n = rawPlots.size();
        if (n == 0) {
            throw new IllegalArgumentException("A reconstructed track must contain at least one plot");
        }
        double[][] states = track.smoothStatesRts();
        if (states.length != n) {
            throw new IllegalArgumentException("A smoothed state is required for each plot");
        }

        double[] latitudes = new double[n];
        double[] longitudes = new double[n];
        double[] altitudes = new double[n];
        if (RTS_COORDINATE_METHODS.contains(config.getKinematicFilterMethod())) {
            for (int i = 0; i < n; i++) {
                double[] geodetic = projector.enu2geodetic(
                        states[i][EAST_POS_COMPONENT], states[i][NORTH_POS_COMPONENT],
                        states[i][UP_POS_COMPONENT]);
                latitudes[i] = geodetic[0];
                longitudes[i] = geodetic[1];
                altitudes[i] = geodetic[2];
            }
        } else {
            for (int i = 0; i < n; i++) {
                latitudes[i] = rawPlots.get(i).getLatitude();
                longitudes[i] = rawPlots.get(i).getLongitude();
                altitudes[i] = rawPlots.get(i).getAltitude();
            }
        }

        double[][] velocities = KinematicPipelines.velocities(rawPlots, config);
        double[][] kinematicStates = new double[n][6];
        for (int i = 0; i < n; i++) {
            kinematicStates[i][EAST_VEL_COMPONENT] = velocities[i][0];
            kinematicStates[i][NORTH_VEL_COMPONENT] = velocities[i][1];
        }
        Estimate estimate = estimate(rawPlots, kinematicStates);
        List<TrackPoint> points = new ArrayList<>();
        List<Double> pointConfidences = new ArrayList<>();
        List<Long> ids = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            Plot plot = rawPlots.get(i);
            double confidence = pointConfidence(i, track.getMahalanobisHistory().get(i));
            pointConfidences.add(confidence);
            points.add(new TrackPoint(
                    plot, latitudes[i], longitudes[i], altitudes[i],
                    estimate.speeds.get(i), estimate.headings.get(i),
                    confidence, track.getCertaintyHistory().get(i)));
            ids.add(plot.getId());
        }

        double durationS = TrackTime.secondsBetween(rawPlots.get(0).getTime(), rawPlots.get(n - 1).getTime());
        double trackConfidence = trackConfidence(
                n, durationS, config.getNominalScanPeriodS(), pointConfidences);
        double trackCertainty = roundTo(track.getCertainty(), CERTAINTY_DECIMALS);

        return new ReconstructedTrack(trackId, trackConfidence, trackCertainty,
                Collections.unmodifiableList(ids), estimate.averageSpeed,
                estimate.averageHeading, Collections.unmodifiableList(points));
    }

    /** Per-point speed/heading plus track averages (mirrors {@code estimate_track_kinematics}). */
    static final class Estimate {
        final List<Double> speeds;
        final List<Double> headings;
        final double averageSpeed;
        final Double averageHeading;

        Estimate(List<Double> speeds, List<Double> headings,
                 double averageSpeed, Double averageHeading) {
            this.speeds = speeds;
            this.headings = headings;
            this.averageSpeed = averageSpeed;
            this.averageHeading = averageHeading;
        }
    }

    /** Pure core: speed/heading from plots and per-plot 6-component states. */
    static Estimate estimate(List<Plot> plots, double[][] states) {
        if (plots.size() != states.length) {
            throw new IllegalArgumentException("A smoothed state is required for each plot");
        }
        if (plots.isEmpty()) {
            throw new IllegalArgumentException("A reconstructed track must contain at least one plot");
        }
        List<Double> speeds = new ArrayList<>();
        List<Double> headings = new ArrayList<>();
        double weightedSpeed = ZERO_WEIGHTED_SPEED;
        double duration = ZERO_DURATION_SECONDS;
        double headingEast = ZERO_HEADING_COMPONENT;
        double headingNorth = ZERO_HEADING_COMPONENT;
        for (int i = 0; i < plots.size(); i++) {
            Plot plot = plots.get(i);
            Double speed = null;
            Double heading = null;
            if (i >= FIRST_OBSERVATION_HAS_NO_INTERVAL) {
                double dt = TrackTime.secondsBetween(
                        plots.get(i - FIRST_OBSERVATION_HAS_NO_INTERVAL).getTime(),
                        plot.getTime());
                double east = states[i][EAST_VEL_COMPONENT];
                double north = states[i][NORTH_VEL_COMPONENT];
                speed = Math.hypot(east, north);
                if (speed > MINIMUM_MOVING_SPEED_MPS) {
                    heading = (Math.toDegrees(Math.atan2(east, north)) + DEGREES_IN_FULL_CIRCLE)
                            % DEGREES_IN_FULL_CIRCLE;
                    headingEast += Math.sin(Math.toRadians(heading)) * dt;
                    headingNorth += Math.cos(Math.toRadians(heading)) * dt;
                }
                weightedSpeed += speed * dt;
                duration += dt;
            }
            speeds.add(speed);
            headings.add(heading);
        }
        Double meanHeading = null;
        if (Math.hypot(headingEast, headingNorth) > MINIMUM_DIRECTIONAL_RESULTANT) {
            meanHeading = (Math.toDegrees(Math.atan2(headingEast, headingNorth))
                    + DEGREES_IN_FULL_CIRCLE) % DEGREES_IN_FULL_CIRCLE;
        }
        double averageSpeed = duration == ZERO_DURATION_SECONDS
                ? ZERO_WEIGHTED_SPEED : weightedSpeed / duration;
        return new Estimate(speeds, headings, averageSpeed, meanHeading);
    }

    /**
     * Plot-level association confidence in (0, 1]: Gaussian likelihood decay
     * {@code exp(-0.08 * d_M^2)}; on the 1st hit (initiation) the spatial
     * innovation is undefined, so confidence defaults to neutral 0.500.
     */
    static double pointConfidence(int pointIndex, double mahalanobis) {
        if (pointIndex == 0) {
            return roundTo(NEUTRAL_INITIATION_CONFIDENCE, CONFIDENCE_DECIMALS);
        }
        return roundTo(
                Math.exp(-MAHALANOBIS_CONFIDENCE_DECAY * mahalanobis * mahalanobis),
                CONFIDENCE_DECIMALS);
    }

    /**
     * Track confidence: {@code 0.5 * density_score + 0.5 * mean_spatial_confidence},
     * where the initiation plot (index 0) is excluded from the spatial mean.
     */
    static double trackConfidence(int nPoints, double durationS, double nominalScanPeriodS,
                                  List<Double> pointConfidences) {
        double duration = Math.max(MINIMUM_DURATION_SECONDS, durationS);
        double expectedScans = Math.max(
                1.0, duration / Math.max(MINIMUM_SCAN_PERIOD_SECONDS, nominalScanPeriodS));
        double densityScore = Math.min(1.0, nPoints / (expectedScans + 1.0));
        double meanSpatialConfidence = NEUTRAL_INITIATION_CONFIDENCE;
        if (pointConfidences.size() > 1) {
            double sum = 0.0;
            for (int i = 1; i < pointConfidences.size(); i++) {
                sum += pointConfidences.get(i);
            }
            meanSpatialConfidence = sum / (pointConfidences.size() - 1);
        }
        return roundTo(
                TRACK_CONFIDENCE_WEIGHT * densityScore
                        + TRACK_CONFIDENCE_WEIGHT * meanSpatialConfidence,
                CONFIDENCE_DECIMALS);
    }

    /** Python-compatible decimal rounding (ties broken at 1e-6 acceptance tolerance). */
    static double roundTo(double value, int decimals) {
        double scale = Math.pow(10, decimals);
        return Math.round(value * scale) / scale;
    }
}
