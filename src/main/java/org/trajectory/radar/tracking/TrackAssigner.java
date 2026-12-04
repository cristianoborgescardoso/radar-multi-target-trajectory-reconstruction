package org.trajectory.radar.tracking;

import org.ojalgo.optimisation.Expression;
import org.ojalgo.optimisation.ExpressionsBasedModel;
import org.ojalgo.optimisation.Optimisation;
import org.ojalgo.optimisation.Variable;

import java.util.Arrays;

/** Finds a minimum-cost one-to-one assignment, with one private miss option per track. */
final class TrackAssigner {
    private static final double SELECTED_BINARY_VALUE_THRESHOLD = 0.5;
    private static final int UNASSIGNED_PLOT_INDEX = -1;
    private static final double MINIMUM_ASSOCIATION_COST = 0.0;

    int[] assign(double[][] associationCosts, double missedDetectionCost) {
        int trackCount = associationCosts.length;
        int[] assignments = new int[trackCount];
        Arrays.fill(assignments, UNASSIGNED_PLOT_INDEX);
        if (trackCount == 0) {
            return assignments;
        }
        if (!Double.isFinite(missedDetectionCost) || missedDetectionCost < MINIMUM_ASSOCIATION_COST) {
            throw new IllegalArgumentException("Missed-detection cost must be finite and nonnegative");
        }

        int plotCount = associationCosts[0].length;
        validateRectangularCosts(associationCosts, plotCount);
        ExpressionsBasedModel model = new ExpressionsBasedModel();
        Variable[][] matches = new Variable[trackCount][plotCount];

        for (int trackIndex = 0; trackIndex < trackCount; trackIndex++) {
            Expression trackChoice = model.newExpression("track-" + trackIndex).level(1);
            for (int plotIndex = 0; plotIndex < plotCount; plotIndex++) {
                double cost = associationCosts[trackIndex][plotIndex];
                if (Double.isFinite(cost)) {
                    if (cost < MINIMUM_ASSOCIATION_COST) {
                        throw new IllegalArgumentException("Association costs must be nonnegative");
                    }
                    Variable match = model.newVariable("match-" + trackIndex + "-" + plotIndex)
                            .binary()
                            .weight(cost);
                    matches[trackIndex][plotIndex] = match;
                    trackChoice.set(match, 1);
                }
            }
            Variable miss = model.newVariable("miss-" + trackIndex)
                    .binary()
                    .weight(missedDetectionCost);
            trackChoice.set(miss, 1);
        }

        for (int plotIndex = 0; plotIndex < plotCount; plotIndex++) {
            Expression plotLimit = model.newExpression("plot-" + plotIndex).upper(1);
            for (int trackIndex = 0; trackIndex < trackCount; trackIndex++) {
                Variable match = matches[trackIndex][plotIndex];
                if (match != null) {
                    plotLimit.set(match, 1);
                }
            }
        }

        try {
            Optimisation.Result result = model.minimise();
            if (!result.getState().isOptimal()) {
                throw new IllegalStateException("Could not solve track assignment: " + result.getState());
            }
            for (int trackIndex = 0; trackIndex < trackCount; trackIndex++) {
                for (int plotIndex = 0; plotIndex < plotCount; plotIndex++) {
                    Variable match = matches[trackIndex][plotIndex];
                    if (match != null && match.getValue().doubleValue() > SELECTED_BINARY_VALUE_THRESHOLD) {
                        assignments[trackIndex] = plotIndex;
                        break;
                    }
                }
            }
        } finally {
            model.dispose();
        }
        return assignments;
    }

    private static void validateRectangularCosts(double[][] costs, int plotCount) {
        for (double[] trackCosts : costs) {
            if (trackCosts.length != plotCount) {
                throw new IllegalArgumentException("Association cost matrix must be rectangular");
            }
        }
    }
}
