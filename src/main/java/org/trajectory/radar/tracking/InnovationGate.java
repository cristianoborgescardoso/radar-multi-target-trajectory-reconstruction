package org.trajectory.radar.tracking;

import org.hipparchus.distribution.continuous.ChiSquaredDistribution;
import org.hipparchus.linear.CholeskyDecomposer;
import org.hipparchus.linear.RealMatrix;
import org.hipparchus.linear.RealVector;

/** Applies a chi-square gate to squared Mahalanobis innovation distance. */
final class InnovationGate {
    private static final double THREE_POSITION_DIMENSIONS = 3.0;

    private final CholeskyDecomposer decomposer;
    private final double maximumSquaredDistance;

    InnovationGate(double probability, CholeskyDecomposer decomposer) {
        this.decomposer = decomposer;
        maximumSquaredDistance = new ChiSquaredDistribution(THREE_POSITION_DIMENSIONS)
                .inverseCumulativeProbability(probability);
    }

    double squaredDistanceOrInfinity(RealVector innovation, RealMatrix innovationCovariance) {
        RealVector normalizedInnovation = decomposer.decompose(innovationCovariance).solve(innovation);
        double squaredDistance = innovation.dotProduct(normalizedInnovation);
        if (squaredDistance <= maximumSquaredDistance) {
            return squaredDistance;
        }
        return Double.POSITIVE_INFINITY;
    }

    double maximumSquaredDistance() {
        return maximumSquaredDistance;
    }
}
