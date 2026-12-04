package org.trajectory.radar.geography;

import org.trajectory.radar.domain.Plot;

import java.util.List;

/** Projects WGS-84 geodetic positions to a local east-north-up frame and back. */
public final class LocalEnuProjector {
    private static final double WGS84_SEMI_MAJOR_AXIS_METERS = 6_378_137.0;
    private static final double WGS84_FLATTENING = 1.0 / 298.257223563;
    private static final double WGS84_ECCENTRICITY_SQUARED =
            WGS84_FLATTENING * (2.0 - WGS84_FLATTENING);
    private static final double WGS84_SEMI_MINOR_AXIS_METERS =
            WGS84_SEMI_MAJOR_AXIS_METERS * (1.0 - WGS84_FLATTENING);
    private static final double DEGREES_TO_RADIANS = Math.PI / 180.0;
    private static final double RADIANS_TO_DEGREES = 180.0 / Math.PI;
    private static final int X_AXIS = 0;
    private static final int Y_AXIS = 1;
    private static final int Z_AXIS = 2;
    private static final double MINIMUM_LATITUDE_ITERATION_DELTA = 1e-14;
    private static final int MAXIMUM_LATITUDE_ITERATIONS = 50;
    private static final double MINIMUM_SAFE_COSINE = 1e-9;

    private double originLatitudeDegrees;
    private double originLongitudeDegrees;
    private double originAltitudeMeters;
    private double originLatitudeRadians;
    private double originLongitudeRadians;
    private double[] originEcef;

    public void project(List<Plot> plots) {
        if (plots.isEmpty()) {
            return;
        }

        double latitudeOrigin = plots.stream()
                .mapToDouble(Plot::getLatitude)
                .average()
                .orElseThrow(IllegalStateException::new);
        double longitudeOrigin = plots.stream()
                .mapToDouble(Plot::getLongitude)
                .average()
                .orElseThrow(IllegalStateException::new);
        double altitudeOrigin = plots.stream()
                .mapToDouble(Plot::getAltitude)
                .average()
                .orElseThrow(IllegalStateException::new);

        originLatitudeDegrees = latitudeOrigin;
        originLongitudeDegrees = longitudeOrigin;
        originAltitudeMeters = altitudeOrigin;
        originLatitudeRadians = latitudeOrigin * DEGREES_TO_RADIANS;
        originLongitudeRadians = longitudeOrigin * DEGREES_TO_RADIANS;
        originEcef = geodeticToEcef(
                originLatitudeRadians,
                originLongitudeRadians,
                altitudeOrigin);

        double sinLatitude = Math.sin(originLatitudeRadians);
        double cosLatitude = Math.cos(originLatitudeRadians);
        double sinLongitude = Math.sin(originLongitudeRadians);
        double cosLongitude = Math.cos(originLongitudeRadians);

        for (Plot plot : plots) {
            double[] pointEcef = geodeticToEcef(
                    plot.getLatitude() * DEGREES_TO_RADIANS,
                    plot.getLongitude() * DEGREES_TO_RADIANS,
                    plot.getAltitude());
            double deltaX = pointEcef[X_AXIS] - originEcef[X_AXIS];
            double deltaY = pointEcef[Y_AXIS] - originEcef[Y_AXIS];
            double deltaZ = pointEcef[Z_AXIS] - originEcef[Z_AXIS];

            double east = -sinLongitude * deltaX
                    + cosLongitude * deltaY;
            double north = -sinLatitude * cosLongitude * deltaX
                    - sinLatitude * sinLongitude * deltaY
                    + cosLatitude * deltaZ;
            double up = cosLatitude * cosLongitude * deltaX
                    + cosLatitude * sinLongitude * deltaY
                    + sinLatitude * deltaZ;

            plot.setEnu(east, north, up);
        }
    }

    /** Geodetic reference origin of the last {@link #project(List)} call. */
    public EnuOrigin getOrigin() {
        if (originEcef == null) {
            throw new IllegalStateException("project(plots) has not been called yet");
        }
        return new EnuOrigin(originLatitudeDegrees, originLongitudeDegrees, originAltitudeMeters);
    }

    /** Inverse projection: local ENU meters to WGS-84 {@code [latDeg, lonDeg, altM]}. */
    public double[] enu2geodetic(double east, double north, double up) {
        if (originEcef == null) {
            throw new IllegalStateException("project(plots) has not been called yet");
        }

        double sinLatitude = Math.sin(originLatitudeRadians);
        double cosLatitude = Math.cos(originLatitudeRadians);
        double sinLongitude = Math.sin(originLongitudeRadians);
        double cosLongitude = Math.cos(originLongitudeRadians);

        double deltaX = -sinLongitude * east - sinLatitude * cosLongitude * north + cosLatitude * cosLongitude * up;
        double deltaY = cosLongitude * east - sinLatitude * sinLongitude * north + cosLatitude * sinLongitude * up;
        double deltaZ = cosLatitude * north + sinLatitude * up;

        double x = originEcef[X_AXIS] + deltaX;
        double y = originEcef[Y_AXIS] + deltaY;
        double z = originEcef[Z_AXIS] + deltaZ;

        double longitudeRadians = Math.atan2(y, x);
        double horizontal = Math.hypot(x, y);
        double latitudeRadians = Math.atan2(z, horizontal * (1.0 - WGS84_ECCENTRICITY_SQUARED));

        for (int iteration = 0; iteration < MAXIMUM_LATITUDE_ITERATIONS; iteration++) {
            double sinLatitudeIterated = Math.sin(latitudeRadians);
            double cosLatitudeIterated = Math.cos(latitudeRadians);
            double primeVerticalRadius = WGS84_SEMI_MAJOR_AXIS_METERS
                    / Math.sqrt(1.0 - WGS84_ECCENTRICITY_SQUARED * sinLatitudeIterated * sinLatitudeIterated);
            double height;
            if (Math.abs(cosLatitudeIterated) < MINIMUM_SAFE_COSINE) {
                height = Math.abs(z) - WGS84_SEMI_MINOR_AXIS_METERS;
            } else {
                height = horizontal / cosLatitudeIterated - primeVerticalRadius;
            }
            double nextLatitude = Math.atan2(z, horizontal * (1.0
                    - WGS84_ECCENTRICITY_SQUARED * primeVerticalRadius / (primeVerticalRadius + height)));
            if (Math.abs(nextLatitude - latitudeRadians) < MINIMUM_LATITUDE_ITERATION_DELTA) {
                latitudeRadians = nextLatitude;
                break;
            }
            latitudeRadians = nextLatitude;
        }

        double sinLatitudeFinal = Math.sin(latitudeRadians);
        double cosLatitudeFinal = Math.cos(latitudeRadians);
        double primeVerticalRadiusFinal = WGS84_SEMI_MAJOR_AXIS_METERS
                / Math.sqrt(1.0 - WGS84_ECCENTRICITY_SQUARED * sinLatitudeFinal * sinLatitudeFinal);
        double heightFinal;
        if (Math.abs(cosLatitudeFinal) < MINIMUM_SAFE_COSINE) {
            heightFinal = Math.abs(z) - WGS84_SEMI_MINOR_AXIS_METERS;
        } else {
            heightFinal = horizontal / cosLatitudeFinal - primeVerticalRadiusFinal;
        }

        return new double[] {
                latitudeRadians * RADIANS_TO_DEGREES,
                longitudeRadians * RADIANS_TO_DEGREES,
                heightFinal
        };
    }

    private static double[] geodeticToEcef(double latitudeRadians, double longitudeRadians, double altitudeMeters) {
        double sinLatitude = Math.sin(latitudeRadians);
        double cosLatitude = Math.cos(latitudeRadians);
        double primeVerticalRadius = WGS84_SEMI_MAJOR_AXIS_METERS
                / Math.sqrt(1.0 - WGS84_ECCENTRICITY_SQUARED * sinLatitude * sinLatitude);

        return new double[] {
                (primeVerticalRadius + altitudeMeters) * cosLatitude * Math.cos(longitudeRadians),
                (primeVerticalRadius + altitudeMeters) * cosLatitude * Math.sin(longitudeRadians),
                (primeVerticalRadius * (1.0 - WGS84_ECCENTRICITY_SQUARED) + altitudeMeters) * sinLatitude
        };
    }
}
