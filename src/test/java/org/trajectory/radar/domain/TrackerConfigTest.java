package org.trajectory.radar.domain;

import org.junit.jupiter.api.Test;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TrackerConfigTest {

    @Test
    void defaultsMatchDocumentedCanonicalValues() {
        TrackerConfig config = TrackerConfig.defaults();

        assertEquals(0.15, config.getScanWindowS(), 0.0);
        assertEquals(1.0, config.getNominalScanPeriodS(), 0.0);
        assertEquals(6.0, config.getMaxCoastS(), 0.0);
        assertEquals(5.0, config.getPredictionHorizonS(), 0.0);
        assertEquals(1.0, config.getPredictionStepS(), 0.0);
        assertEquals(4, config.getMinConfirmedHits());
        assertEquals(30.0, config.getInitialCertainty(), 0.0);
        assertEquals(20.0, config.getCertaintyHitIncrement(), 0.0);
        assertEquals(7.0, config.getCertaintyMissPenalty(), 0.0);
        assertEquals(100.0, config.getMaxCertainty(), 0.0);
        assertEquals(50.0, config.getConfirmationCertaintyThreshold(), 0.0);
        assertEquals(80.0, config.getMaxSpeedXyMps(), 0.0);
        assertEquals(20.0, config.getMaxSpeedZMps(), 0.0);
        assertEquals(55.0, config.getInitSpeedXyMps(), 0.0);
        assertEquals(10.0, config.getInitSpeedZMps(), 0.0);
        assertEquals(9.0, config.getMahalanobisGate(), 0.0);
        assertEquals(45.0, config.getBasePredErrM(), 0.0);
        assertEquals(12.0, config.getPredErrSlopeMps(), 0.0);
        assertEquals(15.0, config.getTentativeCostPenalty(), 0.0);
        assertEquals(500.0, config.getUnassignedCostThreshold(), 0.0);
        assertEquals(2.0, config.getSigmaPosXyM(), 0.0);
        assertEquals(2.0, config.getSigmaPosZM(), 0.0);
        assertEquals(12.0, config.getSigmaAccelXy(), 0.0);
        assertEquals(6.0, config.getSigmaAccelZ(), 0.0);
        assertEquals("hampel_directional", config.getKinematicFilterMethod());
        assertEquals(9, config.getMedianWindowSize());
        assertEquals(0.12, config.getSpeedOutlierRelTol(), 0.0);
        assertEquals(1, config.getSmoothNeighborRadius());
        assertEquals(12.0, config.getMaxHeadingDiffDeg(), 0.0);
        assertEquals(2, config.getOutputDecimals());
    }

    @Test
    void validPropertiesContainsAllThirtySortedKeys() {
        List<String> properties = TrackerConfig.validProperties();

        assertEquals(30, properties.size());
        for (int i = 1; i < properties.size(); i++) {
            assertTrue(properties.get(i - 1).compareTo(properties.get(i)) < 0,
                    "Expected strictly sorted property list at index " + i);
        }
        assertEquals("base_pred_err_m", properties.get(0));
        assertEquals("unassigned_cost_threshold", properties.get(properties.size() - 1));
    }

    @Test
    void fromRawItemsAppliesEveryCanonicalPropertyAndStripsQuotes() {
        Map<String, String> items = new LinkedHashMap<>();
        items.put("scan_window_s", "0.25");
        items.put("nominal_scan_period_s", "1.5");
        items.put("max_coast_s", "10.0");
        items.put("prediction_horizon_s", "12.5");
        items.put("prediction_step_s", "0.5");
        items.put("min_confirmed_hits", "6");
        items.put("initial_certainty", "25.0");
        items.put("certainty_hit_increment", "18.0");
        items.put("certainty_miss_penalty", "5.5");
        items.put("max_certainty", "95.0");
        items.put("confirmation_certainty_threshold", "60.0");
        items.put("max_speed_xy_mps", "110.0");
        items.put("max_speed_z_mps", "35.0");
        items.put("init_speed_xy_mps", "40.0");
        items.put("init_speed_z_mps", "8.0");
        items.put("mahalanobis_gate", "12.25");
        items.put("base_pred_err_m", "30.0");
        items.put("pred_err_slope_mps", "9.5");
        items.put("tentative_cost_penalty", "22.0");
        items.put("unassigned_cost_threshold", "450.0");
        items.put("sigma_pos_xy_m", "3.5");
        items.put("sigma_pos_z_m", "4.0");
        items.put("sigma_accel_xy", "14.0");
        items.put("sigma_accel_z", "7.5");
        items.put("KINEMATIC_FILTER_METHOD", "  \"kalman_rts\"  ");
        items.put("median_window_size", "7");
        items.put("speed_outlier_rel_tol", "0.2");
        items.put("smooth_neighbor_radius", "2");
        items.put("max_heading_diff_deg", "18.5");
        items.put("output_decimals", "4");

        TrackerConfig config = TrackerConfig.fromRawItems(items, "test-source");

        assertEquals(0.25, config.getScanWindowS(), 0.0);
        assertEquals(1.5, config.getNominalScanPeriodS(), 0.0);
        assertEquals(10.0, config.getMaxCoastS(), 0.0);
        assertEquals(12.5, config.getPredictionHorizonS(), 0.0);
        assertEquals(0.5, config.getPredictionStepS(), 0.0);
        assertEquals(6, config.getMinConfirmedHits());
        assertEquals(25.0, config.getInitialCertainty(), 0.0);
        assertEquals(18.0, config.getCertaintyHitIncrement(), 0.0);
        assertEquals(5.5, config.getCertaintyMissPenalty(), 0.0);
        assertEquals(95.0, config.getMaxCertainty(), 0.0);
        assertEquals(60.0, config.getConfirmationCertaintyThreshold(), 0.0);
        assertEquals(110.0, config.getMaxSpeedXyMps(), 0.0);
        assertEquals(35.0, config.getMaxSpeedZMps(), 0.0);
        assertEquals(40.0, config.getInitSpeedXyMps(), 0.0);
        assertEquals(8.0, config.getInitSpeedZMps(), 0.0);
        assertEquals(12.25, config.getMahalanobisGate(), 0.0);
        assertEquals(30.0, config.getBasePredErrM(), 0.0);
        assertEquals(9.5, config.getPredErrSlopeMps(), 0.0);
        assertEquals(22.0, config.getTentativeCostPenalty(), 0.0);
        assertEquals(450.0, config.getUnassignedCostThreshold(), 0.0);
        assertEquals(3.5, config.getSigmaPosXyM(), 0.0);
        assertEquals(4.0, config.getSigmaPosZM(), 0.0);
        assertEquals(14.0, config.getSigmaAccelXy(), 0.0);
        assertEquals(7.5, config.getSigmaAccelZ(), 0.0);
        assertEquals("kalman_rts", config.getKinematicFilterMethod());
        assertEquals(7, config.getMedianWindowSize());
        assertEquals(0.2, config.getSpeedOutlierRelTol(), 0.0);
        assertEquals(2, config.getSmoothNeighborRadius());
        assertEquals(18.5, config.getMaxHeadingDiffDeg(), 0.0);
        assertEquals(4, config.getOutputDecimals());
    }

    @Test
    void fromRawItemsStripsSingleQuotedStringsAndTrimsKeys() {
        TrackerConfig config = TrackerConfig.fromRawItems(
                Map.of("  kinematic_filter_method  ", "'raw_velocity'"),
                "inline");

        assertEquals("raw_velocity", config.getKinematicFilterMethod());
    }

    @Test
    void fromRawItemsRejectsUnknownAndMalformedEntries() {
        IllegalArgumentException unknown = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerConfig.fromRawItems(Map.of("not_a_param", "1"), "my.properties"));
        assertTrue(unknown.getMessage().contains("Unknown property 'not_a_param' in my.properties"));
        assertTrue(unknown.getMessage().contains("scan_window_s"));

        IllegalArgumentException badInt = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerConfig.fromRawItems(Map.of("min_confirmed_hits", "3.5"), "my.properties"));
        assertTrue(badInt.getMessage().contains("Invalid value for property 'min_confirmed_hits'"));

        IllegalArgumentException badDouble = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerConfig.fromRawItems(Map.of("mahalanobis_gate", "abc"), "my.properties"));
        assertTrue(badDouble.getMessage().contains("Invalid value for property 'mahalanobis_gate'"));
    }

    @Test
    void validatesPredictionHorizonAndStepBoundaries() {
        TrackerConfig zeroHorizon = TrackerConfig.builder()
                .predictionHorizonS(0.0)
                .predictionStepS(0.25)
                .build();
        assertEquals(0.0, zeroHorizon.getPredictionHorizonS(), 0.0);
        assertEquals(0.25, zeroHorizon.getPredictionStepS(), 0.0);

        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionHorizonS(-0.001).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionHorizonS(Double.NaN).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionHorizonS(Double.POSITIVE_INFINITY).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionHorizonS(Double.NEGATIVE_INFINITY).build());

        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionStepS(0.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionStepS(-1.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionStepS(Double.NaN).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionStepS(Double.POSITIVE_INFINITY).build());
    }

    @Test
    @SuppressWarnings("deprecation")
    void deprecatedLegacyBridgeGettersMirrorCanonicalFields() {
        TrackerConfig legacyDefault = new TrackerConfig();
        assertEquals(0.15, legacyDefault.getScanWindowSeconds(), 0.0);
        assertEquals(6.0, legacyDefault.getMaxCoastSeconds(), 0.0);
        assertEquals(2.0, legacyDefault.getPositionStdM(), 0.0);
        assertEquals(55.0, legacyDefault.getInitialVelocityStdMps(), 0.0);
        assertEquals(144.0, legacyDefault.getAccelerationSpectralDensity(), 0.0);
        assertEquals(0.9973, legacyDefault.getGateProbability(), 0.0);

        TrackerConfig custom = TrackerConfig.builder()
                .scanWindowS(0.4)
                .maxCoastS(9.0)
                .sigmaPosXyM(5.0)
                .initSpeedXyMps(30.0)
                .sigmaAccelXy(8.0)
                .build();
        assertEquals(0.4, custom.getScanWindowSeconds(), 0.0);
        assertEquals(9.0, custom.getMaxCoastSeconds(), 0.0);
        assertEquals(5.0, custom.getPositionStdM(), 0.0);
        assertEquals(30.0, custom.getInitialVelocityStdMps(), 0.0);
        assertEquals(64.0, custom.getAccelerationSpectralDensity(), 0.0);
    }
}
