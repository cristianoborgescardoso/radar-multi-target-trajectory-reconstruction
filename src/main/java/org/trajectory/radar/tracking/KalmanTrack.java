package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;
import org.hipparchus.filtering.kalman.KalmanSmoother;
import org.hipparchus.filtering.kalman.ProcessEstimate;
import org.hipparchus.filtering.kalman.linear.LinearKalmanFilter;
import org.hipparchus.linear.CholeskyDecomposer;
import org.hipparchus.linear.RealMatrix;
import org.hipparchus.linear.RealVector;

import java.util.ArrayList;
import java.util.List;

/** A radar track filtered by Hipparchus and smoothed with its RTS implementation. */
final class KalmanTrack {
    private static final int POSITION_DIMENSION = 3;
    private static final int STATE_DIMENSION = POSITION_DIMENSION * 2;
    private static final int EAST_AXIS = 0;
    private static final int NORTH_AXIS = 1;
    private static final int UP_AXIS = POSITION_DIMENSION - 1;
    private static final int VELOCITY_OFFSET = POSITION_DIMENSION;
    private static final double INITIAL_VELOCITY_MPS = 0.0;
    private static final double CHOLESKY_RELATIVE_SYMMETRY_THRESHOLD = 1e-10;
    private static final double CHOLESKY_ABSOLUTE_POSITIVITY_THRESHOLD = 1e-15;

    private final ConstantVelocityProcess process;
    private final RealMatrix measurementCovariance;
    private final CholeskyDecomposer covarianceDecomposer;
    private final InnovationGate innovationGate;
    private final KalmanSmoother smoother;
    private final List<Plot> plots = new ArrayList<>();
    private LinearKalmanFilter<RadarMeasurement> filter;
    private Plot lastPlot;

    KalmanTrack(Plot initial, TrackerConfig config) {
        process = new ConstantVelocityProcess(config, initial.getTime());
        measurementCovariance = process.measurementCovariance();
        covarianceDecomposer = new CholeskyDecomposer(
                CHOLESKY_RELATIVE_SYMMETRY_THRESHOLD,
                CHOLESKY_ABSOLUTE_POSITIVITY_THRESHOLD);
        innovationGate = new InnovationGate(config.getGateProbability(), covarianceDecomposer);
        smoother = new KalmanSmoother(covarianceDecomposer);
        RealVector initialState = HipparchusMatrices.vector(
                initial.getEast(), initial.getNorth(), initial.getUp(),
                INITIAL_VELOCITY_MPS, INITIAL_VELOCITY_MPS, INITIAL_VELOCITY_MPS);
        ProcessEstimate initialEstimate = new ProcessEstimate(
                0.0,
                initialState,
                process.initialCovariance());
        filter = new LinearKalmanFilter<>(covarianceDecomposer, process, initialEstimate);
        filter.setObserver(smoother);
        plots.add(initial);
        lastPlot = initial;
    }

    int hits() {
        return plots.size();
    }

    List<Plot> plots() {
        return plots;
    }

    Plot lastPlot() {
        return lastPlot;
    }

    double evaluate(Plot plot) {
        double measurementTime = process.secondsSinceStart(plot.getTime());
        RadarMeasurement measurement = new RadarMeasurement(
                plot,
                measurementTime,
                measurementCovariance);
        LinearKalmanFilter<RadarMeasurement> candidateFilter = new LinearKalmanFilter<>(
                covarianceDecomposer,
                process,
                filter.getCorrected());
        ProcessEstimate estimate = candidateFilter.estimationStep(measurement);
        ProcessEstimate predicted = candidateFilter.getPredicted();
        RealVector innovation = measurement.getValue().subtract(
                process.measurementMatrix().operate(predicted.getState()));
        return innovationGate.squaredDistanceOrInfinity(
                innovation,
                estimate.getInnovationCovariance());
    }

    double gateSquared() {
        return innovationGate.maximumSquaredDistance();
    }

    void update(Plot plot) {
        double measurementTime = process.secondsSinceStart(plot.getTime());
        RadarMeasurement measurement = new RadarMeasurement(
                plot,
                measurementTime,
                measurementCovariance);
        filter.estimationStep(measurement);
        process.accept(plot);
        lastPlot = plot;
        plots.add(plot);
    }

    double[][] smoothVelocities() {
        List<ProcessEstimate> smoothed = smoother.backwardsSmooth();
        double[][] velocities = new double[smoothed.size()][POSITION_DIMENSION];
        for (int index = 0; index < smoothed.size(); index++) {
            RealVector state = smoothed.get(index).getState();
            velocities[index] = new double[] {
                    state.getEntry(EAST_AXIS + VELOCITY_OFFSET),
                    state.getEntry(NORTH_AXIS + VELOCITY_OFFSET),
                    state.getEntry(UP_AXIS + VELOCITY_OFFSET)
            };
        }
        return velocities;
    }
}
