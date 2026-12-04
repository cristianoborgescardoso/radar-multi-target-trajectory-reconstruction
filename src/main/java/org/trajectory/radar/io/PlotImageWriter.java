package org.trajectory.radar.io;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.tracking.RadarTrack3D;
import org.trajectory.radar.tracking.ReconstructionResult;

import javax.imageio.ImageIO;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.time.Instant;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.function.ToDoubleFunction;

/** Offline, headless diagnostic rendering of every input detection. */
public final class PlotImageWriter {
    private static final int WIDTH = 1400;
    private static final int HEIGHT = 760;
    private static final int TOP = 105;
    private static final int BOTTOM = 585;
    private static final int LEFT = 85;
    private static final int PANEL_WIDTH = 480;
    private static final int RIGHT = 785;
    private static final Color INK = new Color(30, 35, 42);

    /** Writes PNG; the ENU origin is the mean geodetic position used by the tracker. */
    public void write(Path path, List<Plot> plots, ReconstructionResult result) throws IOException {
        BufferedImage image = new BufferedImage(WIDTH, HEIGHT, BufferedImage.TYPE_INT_RGB);
        Graphics2D graphics = image.createGraphics();
        try {
            graphics.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
            graphics.setColor(Color.WHITE);
            graphics.fillRect(0, 0, WIDTH, HEIGHT);
            graphics.setColor(INK);
            graphics.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 22));
            graphics.drawString("Input plot diagnostics", LEFT, 34);
            graphics.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 14));
            graphics.drawString("Points: " + plots.size() + " | ENU origin: mean input latitude, longitude and altitude", LEFT, 58);
            if (plots.isEmpty()) {
                graphics.drawString("No input plots", LEFT, 100);
            } else {
                render(graphics, plots, result);
            }
        } finally {
            graphics.dispose();
        }
        Path parent = path.toAbsolutePath().getParent();
        if (parent != null) Files.createDirectories(parent);
        if (!ImageIO.write(image, "png", path.toFile())) throw new IOException("PNG writer unavailable");
    }

    private void render(Graphics2D g, List<Plot> plots, ReconstructionResult result) {
        Instant first = plots.stream().map(Plot::getTime).min(Instant::compareTo).orElseThrow();
        ToDoubleFunction<Plot> time = p -> {
            Duration duration = Duration.between(first, p.getTime());
            return duration.getSeconds() + duration.getNano() / 1e9;
        };
        Range east = Range.of(plots, Plot::getEast);
        Range north = Range.of(plots, Plot::getNorth);
        Range altitude = Range.of(plots, Plot::getAltitude);
        Range elapsed = Range.of(plots, time);
        Range[] square = equalScale(east, north);
        Set<Plot> confirmed = identitySet(result.getConfirmed());
        Set<Plot> rejected = identitySet(result.getRejected());
        panel(g, LEFT, "East vs North", "East (m)", "North (m)", square[0], square[1]);
        Range timeAxis = elapsed.axis();
        Range altitudeAxis = altitude.axis();
        panel(g, RIGHT, "Altitude vs time", "Time from first plot (s)", "Altitude (m)", timeAxis, altitudeAxis);
        for (Plot plot : plots) {
            int shape = confirmed.contains(plot) ? 0 : rejected.contains(plot) ? 1 : 2;
            point(g, x(LEFT, square[0], plot.getEast()), y(square[1], plot.getNorth()),
                    color(elapsed.fraction(time.applyAsDouble(plot))), shape);
            point(g, x(RIGHT, timeAxis, time.applyAsDouble(plot)), y(altitudeAxis, plot.getAltitude()),
                    color(east.fraction(plot.getEast())), shape);
        }
        colorBar(g, LEFT, "Relative time (s)", elapsed);
        colorBar(g, RIGHT, "East (m)", east);
        g.setColor(INK);
        g.drawString("Circle: confirmed   Cross: rejected   Square: unconfirmed / unassigned", LEFT, 715);
        g.drawString("Rejected or unconfirmed does not imply proven clutter. Overlapping points may obscure each other.", LEFT, 739);
    }

    private static Set<Plot> identitySet(List<RadarTrack3D> tracks) {
        Set<Plot> plots = Collections.newSetFromMap(new IdentityHashMap<>());
        for (RadarTrack3D track : tracks) plots.addAll(track.getPlots());
        return plots;
    }

    private static Range[] equalScale(Range x, Range y) {
        double span = Math.max(x.span(), y.span());
        return new Range[] { x.centered(span), y.centered(span) };
    }

    private static void panel(Graphics2D g, int left, String title, String xLabel, String yLabel, Range x, Range y) {
        g.setColor(INK);
        g.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 17));
        g.drawString(title, left, 90);
        g.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 13));
        g.drawRect(left, TOP, PANEL_WIDTH, BOTTOM - TOP);
        for (int i = 0; i <= 4; i++) {
            double fraction = i / 4.0;
            int px = left + (int) (fraction * PANEL_WIDTH);
            int py = BOTTOM - (int) (fraction * (BOTTOM - TOP));
            g.setColor(new Color(225, 229, 232));
            g.drawLine(px, TOP, px, BOTTOM);
            g.drawLine(left, py, left + PANEL_WIDTH, py);
            g.setColor(INK);
            g.drawString(format(x.value(fraction)), px - 15, BOTTOM + 20);
            g.drawString(format(y.value(fraction)), left - 65, py + 4);
        }
        g.drawString(xLabel, left + 175, BOTTOM + 45);
        g.rotate(-Math.PI / 2);
        g.drawString(yLabel, -TOP - 290, left - 68);
        g.rotate(Math.PI / 2);
    }

    private static void point(Graphics2D g, int x, int y, Color color, int shape) {
        g.setColor(color);
        g.setStroke(new BasicStroke(2));
        if (shape == 0) g.fillOval(x - 3, y - 3, 7, 7);
        else if (shape == 1) {
            g.drawLine(x - 4, y - 4, x + 4, y + 4);
            g.drawLine(x - 4, y + 4, x + 4, y - 4);
        } else g.drawRect(x - 4, y - 4, 8, 8);
    }

    private static void colorBar(Graphics2D g, int left, String label, Range range) {
        for (int i = 0; i < 240; i++) {
            g.setColor(color(i / 239.0));
            g.drawLine(left + i, 655, left + i, 669);
        }
        g.setColor(INK);
        g.drawString(label + ": " + format(range.min) + " to " + format(range.max), left, 691);
    }

    private static Color color(double fraction) {
        float f = (float) Math.max(0, Math.min(1, fraction));
        return Color.getHSBColor((1 - f) * 0.68f, 0.85f, 0.80f);
    }

    private static int x(int left, Range range, double value) {
        return left + (int) Math.round(range.fraction(value) * PANEL_WIDTH);
    }

    private static int y(Range range, double value) {
        return BOTTOM - (int) Math.round(range.fraction(value) * (BOTTOM - TOP));
    }

    private static String format(double value) {
        return String.format(Locale.ROOT, "%.2f", value);
    }

    private record Range(double min, double max) {
        static Range of(List<Plot> plots, ToDoubleFunction<Plot> getter) {
            double min = plots.stream().mapToDouble(getter).min().orElseThrow();
            double max = plots.stream().mapToDouble(getter).max().orElseThrow();
            if (!Double.isFinite(min) || !Double.isFinite(max)) throw new IllegalArgumentException("Plot values must be finite");
            return new Range(min, max);
        }
        double span() { return max == min ? 1 : max - min; }
        Range axis() { return max == min ? centered(1) : this; }
        Range centered(double span) {
            double middle = min + (max - min) / 2;
            return new Range(middle - span / 2, middle + span / 2);
        }
        double fraction(double value) { return max == min ? 0.5 : (value - min) / (max - min); }
        double value(double fraction) { return min + (max - min) * fraction; }
    }
}
