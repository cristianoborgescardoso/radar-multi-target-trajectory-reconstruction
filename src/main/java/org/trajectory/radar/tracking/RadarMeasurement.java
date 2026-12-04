package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.hipparchus.filtering.kalman.Measurement;
import org.hipparchus.linear.RealMatrix;
import org.hipparchus.linear.RealVector;

/** Hipparchus measurement adapter for one position-only radar plot. */
final class RadarMeasurement implements Measurement {
    private final double time;
    private final RealVector value;
    private final RealMatrix covariance;

    RadarMeasurement(Plot plot, double time, RealMatrix covariance) {
        this.time = time;
        this.value = HipparchusMatrices.vector(plot.getEast(), plot.getNorth(), plot.getUp());
        this.covariance = covariance;
    }

    @Override
    public double getTime() {
        return time;
    }

    @Override
    public RealVector getValue() {
        return value;
    }

    @Override
    public RealMatrix getCovariance() {
        return covariance;
    }
}
