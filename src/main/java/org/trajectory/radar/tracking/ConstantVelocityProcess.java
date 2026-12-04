package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;
import org.hipparchus.filtering.kalman.linear.LinearEvolution;
import org.hipparchus.filtering.kalman.linear.LinearProcess;
import org.hipparchus.linear.RealMatrix;

import java.time.Instant;

/** Variable-step constant-velocity process with continuous white-acceleration noise. */
final class ConstantVelocityProcess implements LinearProcess<RadarMeasurement> {
    private static final int POSITION_DIMENSION = 3;
    private static final int STATE_DIMENSION = POSITION_DIMENSION * 2;
    private static final int VELOCITY_OFFSET = POSITION_DIMENSION;
    private static final double HALF = 1.0 / 2.0;
    private static final double THIRD = 1.0 / 3.0;

    private final TrackerConfig config;
    private final Instant startTime;
    private final RealMatrix measurementMatrix;
    private double previousTime;

    ConstantVelocityProcess(TrackerConfig config, Instant startTime) {
        this.config = config;
        this.startTime = startTime;
        this.measurementMatrix = HipparchusMatrices.matrix(new double[][] {
                {1, 0, 0, 0, 0, 0},
                {0, 1, 0, 0, 0, 0},
                {0, 0, 1, 0, 0, 0}
        });
    }

    @Override
    public LinearEvolution getEvolution(RadarMeasurement measurement) {
        double elapsedTime = measurement.getTime() - previousTime;
        RealMatrix transition = transitionFor(elapsedTime);
        RealMatrix processNoise = processNoiseFor(elapsedTime);
        return new LinearEvolution(transition, null, null, processNoise, measurementMatrix);
    }

    void accept(Plot plot) {
        previousTime = secondsSinceStart(plot.getTime());
    }

    double secondsSinceStart(Instant time) {
        return TrackTime.secondsBetween(startTime, time);
    }

    RealMatrix initialCovariance() {
        double positionVariance = square(config.getPositionStdM());
        double velocityVariance = square(config.getInitialVelocityStdMps());
        return HipparchusMatrices.diagonal(
                positionVariance,
                positionVariance,
                positionVariance,
                velocityVariance,
                velocityVariance,
                velocityVariance);
    }

    RealMatrix measurementCovariance() {
        double variance = square(config.getPositionStdM());
        return HipparchusMatrices.diagonal(variance, variance, variance);
    }

    RealMatrix measurementMatrix() {
        return measurementMatrix;
    }

    RealMatrix transitionFor(double elapsedTime) {
        RealMatrix transition = HipparchusMatrices.identity(STATE_DIMENSION);
        for (int axis = 0; axis < POSITION_DIMENSION; axis++) {
            transition.setEntry(axis, axis + VELOCITY_OFFSET, elapsedTime);
        }
        return transition;
    }

    RealMatrix processNoiseFor(double elapsedTime) {
        double spectralDensity = config.getAccelerationSpectralDensity();
        double timeSquared = square(elapsedTime);
        double timeCubed = timeSquared * elapsedTime;
        RealMatrix processNoise = HipparchusMatrices.matrix(new double[STATE_DIMENSION][STATE_DIMENSION]);

        for (int axis = 0; axis < POSITION_DIMENSION; axis++) {
            int velocityIndex = axis + VELOCITY_OFFSET;
            processNoise.setEntry(axis, axis, spectralDensity * timeCubed * THIRD);
            processNoise.setEntry(axis, velocityIndex, spectralDensity * timeSquared * HALF);
            processNoise.setEntry(velocityIndex, axis, spectralDensity * timeSquared * HALF);
            processNoise.setEntry(velocityIndex, velocityIndex, spectralDensity * elapsedTime);
        }
        return processNoise;
    }

    private static double square(double value) {
        return value * value;
    }
}
