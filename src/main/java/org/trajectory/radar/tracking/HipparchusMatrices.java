package org.trajectory.radar.tracking;

import org.hipparchus.linear.MatrixUtils;
import org.hipparchus.linear.RealMatrix;
import org.hipparchus.linear.RealVector;

/** Shared constructors for the small dense matrices used by the tracker. */
final class HipparchusMatrices {
    private HipparchusMatrices() {
    }

    static RealMatrix identity(int dimension) {
        return MatrixUtils.createRealIdentityMatrix(dimension);
    }

    static RealMatrix diagonal(double... values) {
        return MatrixUtils.createRealDiagonalMatrix(values);
    }

    static RealMatrix matrix(double[][] values) {
        return MatrixUtils.createRealMatrix(values);
    }

    static RealVector vector(double... values) {
        return MatrixUtils.createRealVector(values);
    }
}
