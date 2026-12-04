package org.trajectory.radar.tracking;

import org.hipparchus.linear.CholeskyDecomposer;
import org.hipparchus.linear.MatrixUtils;
import org.hipparchus.linear.RealMatrix;
import org.hipparchus.linear.RealVector;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class InnovationGateTest {
    private static final double TOLERANCE = 1e-10;

    @Test
    void returnsSquaredMahalanobisDistanceInsideGate() {
        InnovationGate gate = new InnovationGate(0.9973, decomposer());
        RealVector innovation = MatrixUtils.createRealVector(new double[] {2.0, 6.0, 1.0});
        RealMatrix covariance = MatrixUtils.createRealDiagonalMatrix(new double[] {4.0, 9.0, 1.0});

        double squaredDistance = gate.squaredDistanceOrInfinity(innovation, covariance);

        assertEquals(6.0, squaredDistance, TOLERANCE);
    }

    @Test
    void rejectsInnovationOutsideChiSquareGate() {
        InnovationGate gate = new InnovationGate(0.5, decomposer());
        RealVector innovation = MatrixUtils.createRealVector(new double[] {5.0, 0.0, 0.0});
        RealMatrix covariance = MatrixUtils.createRealIdentityMatrix(3);

        double squaredDistance = gate.squaredDistanceOrInfinity(innovation, covariance);

        assertTrue(Double.isInfinite(squaredDistance));
    }

    private static CholeskyDecomposer decomposer() {
        return new CholeskyDecomposer(1e-10, 1e-15);
    }
}
