package org.trajectory.radar.config;

import org.trajectory.radar.domain.TrackerConfig;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class PropertiesLoaderTest {
    @TempDir
    Path temporaryDirectory;

    @Test
    void parsesFlatFileWithInlineCommentsAndLowercasedKeys() throws Exception {
        Path file = temporaryDirectory.resolve("flat.properties");
        Files.writeString(file,
                "# full line comment\n"
                        + "; another full line comment\n"
                        + "Scan_Window_S = 0.25   # inline comment\n"
                        + "MIN_CONFIRMED_HITS : 5\n"
                        + "kinematic_filter_method = hampel_directional ; trailing\n"
                        + "sigma_pos_xy_m = 3.0\n");

        TrackerConfig config = PropertiesLoader.load(file.toString());

        assertEquals(0.25, config.getScanWindowS(), 0.0);
        assertEquals(5, config.getMinConfirmedHits());
        assertEquals("hampel_directional", config.getKinematicFilterMethod());
        assertEquals(3.0, config.getSigmaPosXyM(), 0.0);
        // untouched fields keep their defaults
        assertEquals(9.0, config.getMahalanobisGate(), 0.0);
    }

    @Test
    void parsesIniSectionsAndFlattensKeys() throws Exception {
        Path file = temporaryDirectory.resolve("ini.properties");
        Files.writeString(file,
                "# header docs\n"
                        + "[scan]\n"
                        + "scan_window_s = 0.3\n"
                        + "\n"
                        + "[gating]\n"
                        + "mahalanobis_gate = 11\n"
                        + "sigma_pos_z_m = 4.5\n"
                        + "[prediction]\n"
                        + "prediction_horizon_s = 8\n");

        TrackerConfig config = PropertiesLoader.load(file.toString());

        assertEquals(0.3, config.getScanWindowS(), 0.0);
        assertEquals(11.0, config.getMahalanobisGate(), 0.0);
        assertEquals(4.5, config.getSigmaPosZM(), 0.0);
        assertEquals(8.0, config.getPredictionHorizonS(), 0.0);
    }

    @Test
    void rejectsUnknownPropertyListingValidOnes() throws Exception {
        Path file = temporaryDirectory.resolve("bad.properties");
        Files.writeString(file, "scan_window_s = 0.15\nbogus_key = 1\n");

        IllegalArgumentException ex = assertThrows(
                IllegalArgumentException.class, () -> PropertiesLoader.load(file.toString()));

        assertTrue(ex.getMessage().startsWith("Unknown property 'bogus_key' in "));
        assertTrue(ex.getMessage().contains("Valid properties: ["));
        // valid list is sorted, mirroring Python sorted(field_types.keys())
        assertTrue(ex.getMessage().contains("base_pred_err_m"));
    }

    @Test
    void rejectsInvalidNumericValue() throws Exception {
        Path file = temporaryDirectory.resolve("badvalue.properties");
        Files.writeString(file, "scan_window_s = fast\n");

        IllegalArgumentException ex = assertThrows(
                IllegalArgumentException.class, () -> PropertiesLoader.load(file.toString()));

        assertTrue(ex.getMessage().contains("Invalid value for property 'scan_window_s'"));
    }

    @Test
    void missingExplicitFileThrows() {
        PropertiesFileNotFoundException ex = assertThrows(
                PropertiesFileNotFoundException.class,
                () -> PropertiesLoader.load(temporaryDirectory.resolve("nope.properties").toString()));

        assertEquals("Properties file not found: " + temporaryDirectory.resolve("nope.properties"),
                ex.getMessage());
    }

    @Test
    void appliesOverridesOnTopOfFile() throws Exception {
        Path file = temporaryDirectory.resolve("base.properties");
        Files.writeString(file, "scan_window_s = 0.3\nmin_confirmed_hits = 5\n");

        TrackerConfig config = PropertiesLoader.load(file.toString(),
                Map.of("scan_window_s", "0.9", "mahalanobis_gate", "7"));

        assertEquals(0.9, config.getScanWindowS(), 0.0);
        assertEquals(5, config.getMinConfirmedHits());
        assertEquals(7.0, config.getMahalanobisGate(), 0.0);
    }

    @Test
    void defaultResolutionFallsBackToProjectFileOrBuiltInDefaults() {
        Path projectFile = Path.of("tracker.properties");
        assumeTrue(Files.isRegularFile(projectFile), "run with the project tracker.properties present");

        TrackerConfig loaded = PropertiesLoader.load(null);
        TrackerConfig defaults = TrackerConfig.defaults();

        assertEquals(defaults.getScanWindowS(), loaded.getScanWindowS(), 0.0);
        assertEquals(defaults.getMinConfirmedHits(), loaded.getMinConfirmedHits());
        assertEquals(defaults.getMahalanobisGate(), loaded.getMahalanobisGate(), 0.0);
        assertEquals(defaults.getSigmaPosXyM(), loaded.getSigmaPosXyM(), 0.0);
        assertEquals(defaults.getSigmaAccelXy(), loaded.getSigmaAccelXy(), 0.0);
        assertEquals(defaults.getKinematicFilterMethod(), loaded.getKinematicFilterMethod());
        assertEquals(defaults.getOutputDecimals(), loaded.getOutputDecimals());
        assertEquals(defaults.getPredictionHorizonS(), loaded.getPredictionHorizonS(), 0.0);
        assertEquals(defaults.getPredictionStepS(), loaded.getPredictionStepS(), 0.0);
    }
}
