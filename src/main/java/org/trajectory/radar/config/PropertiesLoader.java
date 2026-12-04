package org.trajectory.radar.config;

import org.trajectory.radar.domain.TrackerConfig;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Loads a {@link TrackerConfig} from a {@code .properties} file, mirroring the
 * semantics of Python {@code TrackerConfig.from_properties}
 * ({@code radar_tracker/config.py}):
 *
 * <ul>
 *   <li>supports both flat {@code key=value} files and INI-style files with
 *       {@code [section]} headers (sections are detected, then flattened — keys
 *       from all sections end up in one map, last occurrence wins);</li>
 *   <li>full-line comments start with {@code #} or {@code ;}; inline comments
 *       (a {@code #}/{@code ;} at the start of the value or preceded by
 *       whitespace) are stripped, like
 *       {@code configparser.ConfigParser(inline_comment_prefixes=("#", ";"))};</li>
 *   <li>keys are lower-cased (Python {@code configparser} applies
 *       {@code optionxform = str.lower});</li>
 *   <li>an explicit path that does not exist raises
 *       {@link PropertiesFileNotFoundException} ("Properties file not found: ...");</li>
 *   <li>with no explicit path, {@code tracker.properties} is looked up in the
 *       current working directory, then next to the running jar; if it is not
 *       found, all defaults are returned (Python returns {@code cls()} in that case).</li>
 * </ul>
 */
public final class PropertiesLoader {

    private static final String DEFAULT_FILE_NAME = "tracker.properties";

    private PropertiesLoader() {
    }

    /**
     * Load a config from {@code path}; {@code path == null} triggers the default
     * resolution (CWD, then jar location, then built-in defaults).
     */
    public static TrackerConfig load(String path) {
        return load(path, null);
    }

    /**
     * Load a config from {@code path} (see {@link #load(String)}) and then apply
     * {@code overrides} (canonical lower-cased property names), mirroring the
     * CLI {@code --name value} flags on top of the properties file.
     */
    public static TrackerConfig load(String path, Map<String, String> overrides) {
        Map<String, String> items = new LinkedHashMap<>();
        String sourceLabel = "built-in defaults";
        Path file = (path == null) ? resolveDefaultPath() : Paths.get(path);
        if (file != null) {
            if (!Files.isRegularFile(file)) {
                throw new PropertiesFileNotFoundException(path == null ? file.toString() : path);
            }
            items.putAll(parse(file));
            sourceLabel = file.toString();
        }
        if (overrides != null) {
            for (Map.Entry<String, String> entry : overrides.entrySet()) {
                items.put(entry.getKey().trim().toLowerCase(Locale.ROOT), entry.getValue());
            }
        }
        return TrackerConfig.fromRawItems(items, sourceLabel);
    }

    /** CWD first, then the directory containing the running jar; {@code null} if neither exists. */
    static Path resolveDefaultPath() {
        Path cwd = Paths.get(DEFAULT_FILE_NAME);
        if (Files.isRegularFile(cwd)) {
            return cwd;
        }
        Path nextToJar = jarDirectory();
        if (nextToJar != null) {
            Path candidate = nextToJar.resolve(DEFAULT_FILE_NAME);
            if (Files.isRegularFile(candidate)) {
                return candidate;
            }
        }
        return null;
    }

    private static Path jarDirectory() {
        try {
            Path location = Paths.get(PropertiesLoader.class.getProtectionDomain()
                    .getCodeSource().getLocation().toURI());
            if (Files.isRegularFile(location)) {
                return location.getParent();
            }
            if (Files.isDirectory(location)) {
                return location;
            }
        } catch (Exception ignored) {
            // non-file code source (e.g. custom classloader): no jar directory
        }
        return null;
    }

    /**
     * Parse a properties/INI file into lower-cased key/value items, flattening
     * sections exactly like Python does before building the config.
     */
    static Map<String, String> parse(Path file) {
        List<String> lines;
        try {
            lines = Files.readAllLines(file, StandardCharsets.UTF_8);
        } catch (IOException ex) {
            throw new UncheckedIOException("Unable to read properties file: " + file, ex);
        }
        Map<String, String> items = new LinkedHashMap<>();
        for (String rawLine : lines) {
            String line = rawLine.trim();
            if (line.isEmpty()) {
                continue;
            }
            char first = line.charAt(0);
            if (first == '#' || first == ';') {
                continue;
            }
            if (line.endsWith("]") && first == '[') {
                continue; // section header: flattened, like Python parser.items(section)
            }
            int delimiter = delimiterIndex(line);
            if (delimiter < 0) {
                throw new IllegalArgumentException(
                        "Malformed properties line (expected key=value): " + line);
            }
            String key = line.substring(0, delimiter).trim().toLowerCase(Locale.ROOT);
            String value = stripInlineComment(line.substring(delimiter + 1)).trim();
            if (!key.isEmpty()) {
                items.put(key, value);
            }
        }
        return items;
    }

    /** First {@code =} or {@code :} (configparser default delimiters), whichever comes first. */
    private static int delimiterIndex(String line) {
        int equals = line.indexOf('=');
        int colon = line.indexOf(':');
        if (equals < 0) {
            return colon;
        }
        if (colon < 0) {
            return equals;
        }
        return Math.min(equals, colon);
    }

    /**
     * Strip an inline comment: a {@code #} or {@code ;} at the start of the value
     * or preceded by whitespace ends the value (configparser inline comments).
     */
    private static String stripInlineComment(String value) {
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            if ((c == '#' || c == ';') && (i == 0 || Character.isWhitespace(value.charAt(i - 1)))) {
                return value.substring(0, i);
            }
        }
        return value;
    }
}
