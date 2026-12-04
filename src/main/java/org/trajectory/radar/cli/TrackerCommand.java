package org.trajectory.radar.cli;

import org.trajectory.radar.config.PropertiesLoader;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.io.PlotJsonReader;
import org.trajectory.radar.io.PlotImageWriter;
import org.trajectory.radar.io.PredictionsWriter;
import org.trajectory.radar.io.TrackCsvWriter;
import org.trajectory.radar.io.TrackFolderExporter;
import org.trajectory.radar.io.TrackJsonWriter;
import org.trajectory.radar.tracking.MultiTargetTracker;
import org.trajectory.radar.tracking.ReconstructionResult;

import java.io.File;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.stream.Collectors;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Command-line adapter mirroring Python {@code radar_tracker/cli.py}:
 * positional input/output/image, {@code -c/--config} for the properties file
 * (default {@code tracker.properties} next to the CWD or the jar, otherwise
 * built-in defaults) and {@code --<property> <value>} overrides for any of the
 * 30 canonical configuration properties. Business logic stays in
 * {@link MultiTargetTracker}.
 */
public final class TrackerCommand {
    private static final int USAGE_ERROR_EXIT_CODE = 2;
    private static final String DEFAULT_CONFIG_LABEL = "tracker.properties (default)";
    private static final Set<String> OVERRIDABLE_PROPERTIES =
            new HashSet<>(TrackerConfig.validProperties());

    private TrackerCommand() {
    }

    public static void main(String[] args) {
        try {
            run(args);
        } catch (Exception ex) {
            System.err.println("[Tracker] " + ex.getMessage());
            System.exit(USAGE_ERROR_EXIT_CODE);
        }
    }

    static void run(String[] args) throws Exception {
        ParsedArgs parsed = parseArgs(args);
        TrackerConfig config = PropertiesLoader.load(parsed.configPath, parsed.overrides);
        List<Plot> plots = new PlotJsonReader().read(Paths.get(parsed.input));
        MultiTargetTracker tracker = new MultiTargetTracker(config);
        tracker.setCapturePredictionHistory(true);
        ReconstructionResult result = tracker.reconstruct(plots);
        List<ReconstructedTrack> tracks = result.getOutputTracks();

        // ---- output files (same set and order as cli.py, minus the Phase 6 visuals) ----
        String baseStem = parsed.output.toLowerCase(Locale.ROOT).endsWith(".json")
                ? parsed.output.substring(0, parsed.output.length() - 5)
                : parsed.output;
        Path csvFile = Paths.get(baseStem + ".csv");
        Path predictionsFile = Paths.get(baseStem + "_predictions.json");
        Path tracksFolder = tracksFolderFor(parsed.output);

        new TrackJsonWriter().write(Paths.get(parsed.output), tracks);
        new TrackCsvWriter().write(csvFile, tracks);
        new PredictionsWriter().write(predictionsFile, result.getPredictions());
        new TrackFolderExporter().export(tracks, tracksFolder);
        if (parsed.image != null) {
            new PlotImageWriter().write(Paths.get(parsed.image), plots, result);
        }

        // ---- CLI summary (verbatim cli.py wording) ----
        int assigned = tracks.stream().mapToInt(t -> t.getPlotIds().size()).sum();
        int rejectedPts = result.getRejected().stream()
                .mapToInt(t -> t.getPlots().size()).sum();
        System.out.println(
                "[Tracker] Config: " + parsed.configLabel() + " | Filter: "
                        + config.getKinematicFilterMethod() + "\n"
                + "[Tracker] Processed " + plots.size() + " plots -> Reconstructed "
                        + result.getConfirmed().size() + " confirmed tracks (" + assigned
                        + " plots assigned, " + rejectedPts + " clutter plots rejected).");
        for (ReconstructedTrack track : tracks) {
            double heading = track.getAverageHeadingDeg() == null ? 0.0 : track.getAverageHeadingDeg();
            System.out.printf(
                    Locale.US,
                    "  - %s: %d plots | avg_speed=%.2f m/s | avg_heading=%.2f deg"
                            + " | certainty=%.0f | confidence=%.3f\n",
                    track.getTrackId(),
                    track.getPlotIds().size(),
                    track.getAverageSpeedMps(),
                    heading,
                    track.getCertainty(),
                    track.getConfidence());
        }
        String trackIds = tracks.stream()
                .map(ReconstructedTrack::getTrackId)
                .collect(Collectors.joining(", "));
        System.out.println(
                "[Tracker] Generated files:\n"
                + "  -> JSON Tracks      : " + parsed.output + "\n"
                + "  -> CSV Tracks       : " + csvFile + "\n"
                + "  -> Track Logs       : " + tracksFolder + File.separator + "[" + trackIds + "]");
    }

    /**
     * Mirrors the {@code cli.py} rule: when the output lives in the project root
     * (the CWD) the per-track logs go to {@code diagnostics/tracks}, otherwise to
     * {@code <output_prefix>/tracks}.
     */
    static Path tracksFolderFor(String outputFile) {
        Path output = Paths.get(outputFile);
        Path outDir = output.toAbsolutePath().normalize().getParent();
        String outPrefix = output.getParent() == null ? "" : output.getParent().toString();
        Path rootDir = Paths.get(System.getProperty("user.dir")).toAbsolutePath().normalize();
        boolean inRoot = outDir != null && outDir.equals(rootDir);
        return inRoot
                ? Paths.get(outPrefix).resolve("diagnostics").resolve("tracks")
                : Paths.get(outPrefix).resolve("tracks");
    }

    private static final class ParsedArgs {
        String input = "plots.json";
        String output = "tracks.json";
        String image = null;
        String configPath = null;
        Map<String, String> overrides = new HashMap<>();
        int positionalCount = 0;

        String configLabel() {
            return configPath != null ? configPath : DEFAULT_CONFIG_LABEL;
        }
    }

    private static ParsedArgs parseArgs(String[] args) {
        ParsedArgs parsed = new ParsedArgs();
        for (int i = 0; i < args.length; i++) {
            String arg = args[i];
            if ("--help".equals(arg) || "-h".equals(arg)) {
                printHelp();
                System.exit(0);
            }
            if (arg.startsWith("-")) {
                String name = arg;
                String value = null;
                int equals = arg.indexOf('=');
                if (equals >= 0) {
                    value = arg.substring(equals + 1);
                    name = arg.substring(0, equals);
                }
                if (!isConfigOption(name) && !OVERRIDABLE_PROPERTIES.contains(normalizeOption(name))) {
                    throw new IllegalArgumentException("Unknown option: " + name);
                }
                if (value == null) {
                    if (i + 1 >= args.length || args[i + 1].startsWith("--")) {
                        throw new IllegalArgumentException("Missing value for " + name);
                    }
                    value = args[++i];
                }
                if (isConfigOption(name)) {
                    parsed.configPath = value;
                } else {
                    parsed.overrides.put(normalizeOption(name), value);
                }
                continue;
            }
            if (parsed.positionalCount == 0) {
                parsed.input = arg;
            } else if (parsed.positionalCount == 1) {
                parsed.output = arg;
            } else if (parsed.positionalCount == 2) {
                parsed.image = arg;
            } else {
                throw new IllegalArgumentException("Too many positional arguments");
            }
            parsed.positionalCount++;
        }
        return parsed;
    }

    private static boolean isConfigOption(String name) {
        return "-c".equals(name) || "--config".equals(name);
    }

    /** Accepts both {@code --scan-window-s} and the canonical key {@code scan_window_s}. */
    private static String normalizeOption(String name) {
        String option = name.startsWith("--") ? name.substring(2) : name;
        return option.replace('-', '_').toLowerCase(Locale.ROOT);
    }

    private static void printHelp() {
        System.out.println(
                "Usage: java -jar radar-tracker.jar [input.json] [output.json] [image.png] [options]\n"
                + "\n"
                + "Reconstruct radar target tracks from plots.json using tracker.properties.\n"
                + "\n"
                + "Positional arguments:\n"
                + "  input.json          Path to input plots (default: plots.json)\n"
                + "  output.json         Path to output tracks.json (default: tracks.json)\n"
                + "  image.png           Optional diagnostic PNG path\n"
                + "\n"
                + "Options:\n"
                + "  -c, --config FILE   Configuration .properties file (default: tracker.properties\n"
                + "                      in the current directory or next to the jar, otherwise\n"
                + "                      built-in defaults)\n"
                + "  --NAME VALUE        Override any configuration property, e.g.\n"
                + "                      --scan-window-s 0.15 or --scan_window_s=0.15\n"
                + "  -h, --help          Show this help and exit\n"
                + "\n"
                + "The 30 canonical property names and their physical documentation are\n"
                + "listed in tracker.properties (identical to the Python implementation).");
    }
}
