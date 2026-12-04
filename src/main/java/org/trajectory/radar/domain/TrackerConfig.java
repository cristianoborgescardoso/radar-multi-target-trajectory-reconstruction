package org.trajectory.radar.domain;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Immutable configuration mirroring the Python {@code TrackerConfig} dataclass
 * ({@code radar_tracker/config.py}): same 30 parameters, same defaults, same
 * validation rules ({@code __post_init__}).
 *
 * <p>Instances are created through {@link #builder()} or from a documented
 * {@code .properties} file via {@code org.trajectory.radar.config.PropertiesLoader}.
 */
public final class TrackerConfig {

    @FunctionalInterface
    private interface PropApplier {
        void apply(Builder b, String rawValue);
    }

    // Canonical property registry: snake_case key (identical to the Python
    // dataclass field names) -> builder applier. Also defines the set of valid
    // properties used in the "Unknown property" error message.
    private static final Map<String, PropApplier> APPLIERS;

    static {
        Map<String, PropApplier> m = new LinkedHashMap<>();
        m.put("scan_window_s", (b, v) -> b.scanWindowS(Double.parseDouble(v)));
        m.put("nominal_scan_period_s", (b, v) -> b.nominalScanPeriodS(Double.parseDouble(v)));
        m.put("max_coast_s", (b, v) -> b.maxCoastS(Double.parseDouble(v)));
        m.put("prediction_horizon_s", (b, v) -> b.predictionHorizonS(Double.parseDouble(v)));
        m.put("prediction_step_s", (b, v) -> b.predictionStepS(Double.parseDouble(v)));
        m.put("min_confirmed_hits", (b, v) -> b.minConfirmedHits(Integer.parseInt(v)));
        m.put("initial_certainty", (b, v) -> b.initialCertainty(Double.parseDouble(v)));
        m.put("certainty_hit_increment", (b, v) -> b.certaintyHitIncrement(Double.parseDouble(v)));
        m.put("certainty_miss_penalty", (b, v) -> b.certaintyMissPenalty(Double.parseDouble(v)));
        m.put("max_certainty", (b, v) -> b.maxCertainty(Double.parseDouble(v)));
        m.put("confirmation_certainty_threshold", (b, v) -> b.confirmationCertaintyThreshold(Double.parseDouble(v)));
        m.put("max_speed_xy_mps", (b, v) -> b.maxSpeedXyMps(Double.parseDouble(v)));
        m.put("max_speed_z_mps", (b, v) -> b.maxSpeedZMps(Double.parseDouble(v)));
        m.put("init_speed_xy_mps", (b, v) -> b.initSpeedXyMps(Double.parseDouble(v)));
        m.put("init_speed_z_mps", (b, v) -> b.initSpeedZMps(Double.parseDouble(v)));
        m.put("mahalanobis_gate", (b, v) -> b.mahalanobisGate(Double.parseDouble(v)));
        m.put("base_pred_err_m", (b, v) -> b.basePredErrM(Double.parseDouble(v)));
        m.put("pred_err_slope_mps", (b, v) -> b.predErrSlopeMps(Double.parseDouble(v)));
        m.put("tentative_cost_penalty", (b, v) -> b.tentativeCostPenalty(Double.parseDouble(v)));
        m.put("unassigned_cost_threshold", (b, v) -> b.unassignedCostThreshold(Double.parseDouble(v)));
        m.put("sigma_pos_xy_m", (b, v) -> b.sigmaPosXyM(Double.parseDouble(v)));
        m.put("sigma_pos_z_m", (b, v) -> b.sigmaPosZM(Double.parseDouble(v)));
        m.put("sigma_accel_xy", (b, v) -> b.sigmaAccelXy(Double.parseDouble(v)));
        m.put("sigma_accel_z", (b, v) -> b.sigmaAccelZ(Double.parseDouble(v)));
        m.put("kinematic_filter_method", (b, v) -> b.kinematicFilterMethod(stripQuotes(v)));
        m.put("median_window_size", (b, v) -> b.medianWindowSize(Integer.parseInt(v)));
        m.put("speed_outlier_rel_tol", (b, v) -> b.speedOutlierRelTol(Double.parseDouble(v)));
        m.put("smooth_neighbor_radius", (b, v) -> b.smoothNeighborRadius(Integer.parseInt(v)));
        m.put("max_heading_diff_deg", (b, v) -> b.maxHeadingDiffDeg(Double.parseDouble(v)));
        m.put("output_decimals", (b, v) -> b.outputDecimals(Integer.parseInt(v)));
        APPLIERS = Collections.unmodifiableMap(m);
    }

    private final double scanWindowS;
    private final double nominalScanPeriodS;
    private final double maxCoastS;
    private final double predictionHorizonS;
    private final double predictionStepS;
    private final int minConfirmedHits;
    private final double initialCertainty;
    private final double certaintyHitIncrement;
    private final double certaintyMissPenalty;
    private final double maxCertainty;
    private final double confirmationCertaintyThreshold;
    private final double maxSpeedXyMps;
    private final double maxSpeedZMps;
    private final double initSpeedXyMps;
    private final double initSpeedZMps;
    private final double mahalanobisGate;
    private final double basePredErrM;
    private final double predErrSlopeMps;
    private final double tentativeCostPenalty;
    private final double unassignedCostThreshold;
    private final double sigmaPosXyM;
    private final double sigmaPosZM;
    private final double sigmaAccelXy;
    private final double sigmaAccelZ;
    private final String kinematicFilterMethod;
    private final int medianWindowSize;
    private final double speedOutlierRelTol;
    private final int smoothNeighborRadius;
    private final double maxHeadingDiffDeg;
    private final int outputDecimals;

    private TrackerConfig(Builder b) {
        this.scanWindowS = b.scanWindowS;
        this.nominalScanPeriodS = b.nominalScanPeriodS;
        this.maxCoastS = b.maxCoastS;
        this.predictionHorizonS = b.predictionHorizonS;
        this.predictionStepS = b.predictionStepS;
        this.minConfirmedHits = b.minConfirmedHits;
        this.initialCertainty = b.initialCertainty;
        this.certaintyHitIncrement = b.certaintyHitIncrement;
        this.certaintyMissPenalty = b.certaintyMissPenalty;
        this.maxCertainty = b.maxCertainty;
        this.confirmationCertaintyThreshold = b.confirmationCertaintyThreshold;
        this.maxSpeedXyMps = b.maxSpeedXyMps;
        this.maxSpeedZMps = b.maxSpeedZMps;
        this.initSpeedXyMps = b.initSpeedXyMps;
        this.initSpeedZMps = b.initSpeedZMps;
        this.mahalanobisGate = b.mahalanobisGate;
        this.basePredErrM = b.basePredErrM;
        this.predErrSlopeMps = b.predErrSlopeMps;
        this.tentativeCostPenalty = b.tentativeCostPenalty;
        this.unassignedCostThreshold = b.unassignedCostThreshold;
        this.sigmaPosXyM = b.sigmaPosXyM;
        this.sigmaPosZM = b.sigmaPosZM;
        this.sigmaAccelXy = b.sigmaAccelXy;
        this.sigmaAccelZ = b.sigmaAccelZ;
        this.kinematicFilterMethod = b.kinematicFilterMethod;
        this.medianWindowSize = b.medianWindowSize;
        this.speedOutlierRelTol = b.speedOutlierRelTol;
        this.smoothNeighborRadius = b.smoothNeighborRadius;
        this.maxHeadingDiffDeg = b.maxHeadingDiffDeg;
        this.outputDecimals = b.outputDecimals;

        // Mirror of Python __post_init__: only these two validations exist.
        if (!Double.isFinite(predictionHorizonS) || predictionHorizonS < 0.0) {
            throw new IllegalArgumentException("prediction_horizon_s must be finite and nonnegative");
        }
        if (!Double.isFinite(predictionStepS) || predictionStepS <= 0.0) {
            throw new IllegalArgumentException("prediction_step_s must be finite and positive");
        }
    }

    /** Sorted list of valid property keys (same as Python's {@code sorted(field_types.keys())}). */
    public static List<String> validProperties() {
        List<String> keys = new ArrayList<>(APPLIERS.keySet());
        Collections.sort(keys);
        return keys;
    }

    /**
     * Build a config from already-parsed raw key/value items (keys must already be
     * lower-cased by the loader), mirroring the tail of Python
     * {@code TrackerConfig.from_properties}: unknown key -> ValueError listing the
     * valid properties, otherwise typed conversion.
     */
    public static TrackerConfig fromRawItems(Map<String, String> rawItems, String sourceLabel) {
        Builder b = builder();
        for (Map.Entry<String, String> entry : rawItems.entrySet()) {
            String key = entry.getKey().trim().toLowerCase(Locale.ROOT);
            PropApplier applier = APPLIERS.get(key);
            if (applier == null) {
                throw new IllegalArgumentException(
                        "Unknown property '" + key + "' in " + sourceLabel + ". "
                                + "Valid properties: " + validProperties());
            }
            try {
                applier.apply(b, entry.getValue().trim());
            } catch (NumberFormatException ex) {
                throw new IllegalArgumentException(
                        "Invalid value for property '" + key + "': " + entry.getValue(), ex);
            }
        }
        return b.build();
    }

    public static Builder builder() {
        return new Builder();
    }

    /** Config with all Python defaults. */
    public static TrackerConfig defaults() {
        return builder().build();
    }

    // ------------------------------------------------------------------
    // Phase 1 bridges for the legacy (pre-parity) configuration API. They
    // keep KalmanTrack / ConstantVelocityProcess compiling unchanged and are
    // removed in Phase 2, when the consumers are ported to the Python model.
    // ------------------------------------------------------------------

    /** @deprecated Phase 1 bridge; use {@link #defaults()} instead. */
    @Deprecated
    public TrackerConfig() {
        this(builder());
    }

    /** @deprecated Phase 1 bridge; use {@link #getScanWindowS()}. */
    @Deprecated
    public double getScanWindowSeconds() {
        return scanWindowS;
    }

    /** @deprecated Phase 1 bridge; use {@link #getMaxCoastS()}. */
    @Deprecated
    public double getMaxCoastSeconds() {
        return maxCoastS;
    }

    /** @deprecated Phase 1 bridge; use {@link #getSigmaPosXyM()}. */
    @Deprecated
    public double getPositionStdM() {
        return sigmaPosXyM;
    }

    /** @deprecated Phase 1 bridge; use {@link #getInitSpeedXyMps()}. */
    @Deprecated
    public double getInitialVelocityStdMps() {
        return initSpeedXyMps;
    }

    /** @deprecated Phase 1 bridge; legacy spectral density = sigma_accel_xy squared. */
    @Deprecated
    public double getAccelerationSpectralDensity() {
        return sigmaAccelXy * sigmaAccelXy;
    }

    /** @deprecated Phase 1 bridge; legacy gate probability used by InnovationGate. */
    @Deprecated
    public double getGateProbability() {
        return 0.9973;
    }

    private static String stripQuotes(String value) {
        int start = 0;
        int end = value.length();
        while (start < end && (value.charAt(start) == '"' || value.charAt(start) == '\'')) {
            start++;
        }
        while (end > start && (value.charAt(end - 1) == '"' || value.charAt(end - 1) == '\'')) {
            end--;
        }
        return value.substring(start, end);
    }

    public double getScanWindowS() { return scanWindowS; }
    public double getNominalScanPeriodS() { return nominalScanPeriodS; }
    public double getMaxCoastS() { return maxCoastS; }
    public double getPredictionHorizonS() { return predictionHorizonS; }
    public double getPredictionStepS() { return predictionStepS; }
    public int getMinConfirmedHits() { return minConfirmedHits; }
    public double getInitialCertainty() { return initialCertainty; }
    public double getCertaintyHitIncrement() { return certaintyHitIncrement; }
    public double getCertaintyMissPenalty() { return certaintyMissPenalty; }
    public double getMaxCertainty() { return maxCertainty; }
    public double getConfirmationCertaintyThreshold() { return confirmationCertaintyThreshold; }
    public double getMaxSpeedXyMps() { return maxSpeedXyMps; }
    public double getMaxSpeedZMps() { return maxSpeedZMps; }
    public double getInitSpeedXyMps() { return initSpeedXyMps; }
    public double getInitSpeedZMps() { return initSpeedZMps; }
    public double getMahalanobisGate() { return mahalanobisGate; }
    public double getBasePredErrM() { return basePredErrM; }
    public double getPredErrSlopeMps() { return predErrSlopeMps; }
    public double getTentativeCostPenalty() { return tentativeCostPenalty; }
    public double getUnassignedCostThreshold() { return unassignedCostThreshold; }
    public double getSigmaPosXyM() { return sigmaPosXyM; }
    public double getSigmaPosZM() { return sigmaPosZM; }
    public double getSigmaAccelXy() { return sigmaAccelXy; }
    public double getSigmaAccelZ() { return sigmaAccelZ; }
    public String getKinematicFilterMethod() { return kinematicFilterMethod; }
    public int getMedianWindowSize() { return medianWindowSize; }
    public double getSpeedOutlierRelTol() { return speedOutlierRelTol; }
    public int getSmoothNeighborRadius() { return smoothNeighborRadius; }
    public double getMaxHeadingDiffDeg() { return maxHeadingDiffDeg; }
    public int getOutputDecimals() { return outputDecimals; }

    /** Fluent builder; defaults are identical to the Python dataclass defaults. */
    public static final class Builder {
        private double scanWindowS = 0.15;
        private double nominalScanPeriodS = 1.0;
        private double maxCoastS = 6.0;
        private double predictionHorizonS = 5.0;
        private double predictionStepS = 1.0;
        private int minConfirmedHits = 4;
        private double initialCertainty = 30.0;
        private double certaintyHitIncrement = 20.0;
        private double certaintyMissPenalty = 7.0;
        private double maxCertainty = 100.0;
        private double confirmationCertaintyThreshold = 50.0;
        private double maxSpeedXyMps = 80.0;
        private double maxSpeedZMps = 20.0;
        private double initSpeedXyMps = 55.0;
        private double initSpeedZMps = 10.0;
        private double mahalanobisGate = 9.0;
        private double basePredErrM = 45.0;
        private double predErrSlopeMps = 12.0;
        private double tentativeCostPenalty = 15.0;
        private double unassignedCostThreshold = 500.0;
        private double sigmaPosXyM = 2.0;
        private double sigmaPosZM = 2.0;
        private double sigmaAccelXy = 12.0;
        private double sigmaAccelZ = 6.0;
        private String kinematicFilterMethod = "hampel_directional";
        private int medianWindowSize = 9;
        private double speedOutlierRelTol = 0.12;
        private int smoothNeighborRadius = 1;
        private double maxHeadingDiffDeg = 12.0;
        private int outputDecimals = 2;

        private Builder() {
        }

        public Builder scanWindowS(double v) { this.scanWindowS = v; return this; }
        public Builder nominalScanPeriodS(double v) { this.nominalScanPeriodS = v; return this; }
        public Builder maxCoastS(double v) { this.maxCoastS = v; return this; }
        public Builder predictionHorizonS(double v) { this.predictionHorizonS = v; return this; }
        public Builder predictionStepS(double v) { this.predictionStepS = v; return this; }
        public Builder minConfirmedHits(int v) { this.minConfirmedHits = v; return this; }
        public Builder initialCertainty(double v) { this.initialCertainty = v; return this; }
        public Builder certaintyHitIncrement(double v) { this.certaintyHitIncrement = v; return this; }
        public Builder certaintyMissPenalty(double v) { this.certaintyMissPenalty = v; return this; }
        public Builder maxCertainty(double v) { this.maxCertainty = v; return this; }
        public Builder confirmationCertaintyThreshold(double v) { this.confirmationCertaintyThreshold = v; return this; }
        public Builder maxSpeedXyMps(double v) { this.maxSpeedXyMps = v; return this; }
        public Builder maxSpeedZMps(double v) { this.maxSpeedZMps = v; return this; }
        public Builder initSpeedXyMps(double v) { this.initSpeedXyMps = v; return this; }
        public Builder initSpeedZMps(double v) { this.initSpeedZMps = v; return this; }
        public Builder mahalanobisGate(double v) { this.mahalanobisGate = v; return this; }
        public Builder basePredErrM(double v) { this.basePredErrM = v; return this; }
        public Builder predErrSlopeMps(double v) { this.predErrSlopeMps = v; return this; }
        public Builder tentativeCostPenalty(double v) { this.tentativeCostPenalty = v; return this; }
        public Builder unassignedCostThreshold(double v) { this.unassignedCostThreshold = v; return this; }
        public Builder sigmaPosXyM(double v) { this.sigmaPosXyM = v; return this; }
        public Builder sigmaPosZM(double v) { this.sigmaPosZM = v; return this; }
        public Builder sigmaAccelXy(double v) { this.sigmaAccelXy = v; return this; }
        public Builder sigmaAccelZ(double v) { this.sigmaAccelZ = v; return this; }
        public Builder kinematicFilterMethod(String v) { this.kinematicFilterMethod = v; return this; }
        public Builder medianWindowSize(int v) { this.medianWindowSize = v; return this; }
        public Builder speedOutlierRelTol(double v) { this.speedOutlierRelTol = v; return this; }
        public Builder smoothNeighborRadius(int v) { this.smoothNeighborRadius = v; return this; }
        public Builder maxHeadingDiffDeg(double v) { this.maxHeadingDiffDeg = v; return this; }
        public Builder outputDecimals(int v) { this.outputDecimals = v; return this; }

        public TrackerConfig build() {
            return new TrackerConfig(this);
        }
    }
}
