package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.PredictionHistoryFrame;
import org.trajectory.radar.domain.PredictionHistoryTrack;
import org.trajectory.radar.domain.PredictedPoint;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.domain.TrackPrediction;
import org.trajectory.radar.geography.LocalEnuProjector;

import java.time.Instant;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Offline multi-target tracker mirroring the Python source of truth
 * {@code radar_tracker/tracker.py} ({@code MultiTargetTracker}):
 * scan batching, global one-to-one plot-to-track assignment (with a dummy
 * "miss" option) and the Track Certainty (0-100) lifecycle.
 */
public final class MultiTargetTracker {
    // ---- constants (identical to tracker.py) ----
    private static final double INVALID_ASSIGNMENT_SENTINEL = 1e6;
    private static final int MIN_ESTABLISHED_HITS = 3;
    private static final int MAX_PRIORITY_HITS_CAP = 5;
    private static final double MISS_PENALTY_INTERVAL_FRACTION = 0.70;

    // ---- input validation ----
    private static final int FIRST_PLOT_INDEX = 0;
    private static final double MIN_LATITUDE_DEGREES = -90.0;
    private static final double MAX_LATITUDE_DEGREES = 90.0;
    private static final double MIN_LONGITUDE_DEGREES = -180.0;
    private static final double MAX_LONGITUDE_DEGREES = 180.0;

    private final TrackerConfig config;
    private final LocalEnuProjector projector;
    private final TrackAssigner assigner = new TrackAssigner();

    private List<TrackPrediction> predictions = new ArrayList<>();
    private boolean capturePredictionHistory;
    private List<PredictionHistoryFrame> predictionHistory = new ArrayList<>();

    public MultiTargetTracker() {
        this(new TrackerConfig(), new LocalEnuProjector(), false);
    }

    public MultiTargetTracker(TrackerConfig config) {
        this(config, new LocalEnuProjector(), false);
    }

    public MultiTargetTracker(TrackerConfig config, LocalEnuProjector projector) {
        this(config, projector, false);
    }

    public MultiTargetTracker(TrackerConfig config, LocalEnuProjector projector,
                              boolean capturePredictionHistory) {
        this.config = config;
        this.projector = projector;
        this.capturePredictionHistory = capturePredictionHistory;
    }

    public List<TrackPrediction> getPredictions() {
        return predictions;
    }

    public List<PredictionHistoryFrame> getPredictionHistory() {
        return predictionHistory;
    }

    public void setCapturePredictionHistory(boolean capture) {
        this.capturePredictionHistory = capture;
    }

    /** Run end-to-end track reconstruction on raw radar plots. */
    public ReconstructionResult reconstruct(List<Plot> input) {
        KinematicPipelines.validate(config);
        predictions = new ArrayList<>();
        predictionHistory = new ArrayList<>();
        if (input.isEmpty()) {
            return ReconstructionResult.empty();
        }

        for (Plot plot : input) {
            validate(plot);
        }

        List<Plot> plots = new ArrayList<>(input);
        plots.sort(Comparator.comparing(Plot::getTime).thenComparingLong(Plot::getId));
        projector.project(plots);

        List<RadarTrack3D> allTracks = runTracking(plots);
        List<RadarTrack3D> confirmed = new ArrayList<>();
        List<RadarTrack3D> rejected = new ArrayList<>();
        for (RadarTrack3D track : allTracks) {
            if (track.isConfirmed()) {
                confirmed.add(track);
            } else {
                rejected.add(track);
            }
        }
        confirmed.sort(Comparator
                .comparingDouble((RadarTrack3D track) -> unixSeconds(
                        track.getPlots().get(FIRST_PLOT_INDEX).getTime()))
                .thenComparingLong(track -> track.getPlots().get(FIRST_PLOT_INDEX).getId()));

        Map<Integer, String> labels = new HashMap<>();
        int label = 1;
        for (RadarTrack3D track : confirmed) {
            labels.put(track.getInternalId(), "T" + label);
            label++;
        }
        for (PredictionHistoryFrame frame : predictionHistory) {
            for (PredictionHistoryTrack prediction : frame.getTracks()) {
                String found = labels.get(prediction.getInternalTrackId());
                prediction.setTrackId(found != null
                        ? found
                        : "Candidate " + prediction.getInternalTrackId());
            }
        }

        List<ReconstructedTrack> outputTracks = new ArrayList<>();
        int idx = 1;
        for (RadarTrack3D track : confirmed) {
            outputTracks.add(KinematicsEstimator.format("T" + idx, track, projector, config));
            idx++;
        }

        for (RadarTrack3D track : rejected) {
            for (Plot plot : track.getPlots()) {
                plot.setTrackId("CLUTTER");
                plot.setSpeedMps(null);
                plot.setHeadingDeg(null);
                plot.setConfidence(0.0);
                plot.setCertainty(track.getCertainty());
            }
        }

        return new ReconstructionResult(
                confirmed, rejected, plots, predictions, predictionHistory, outputTracks);
    }

    /** Associate prepared plots across scans; the temporal-policy core. */
    private List<RadarTrack3D> runTracking(List<Plot> plots) {
        List<List<Plot>> scans = ScanGrouper.group(plots, config.getScanWindowS());

        List<RadarTrack3D> activeTracks = new ArrayList<>();
        List<RadarTrack3D> finishedTracks = new ArrayList<>();
        int nextId = 1;

        for (List<Plot> scan : scans) {
            double tScan = unixSeconds(scan.get(FIRST_PLOT_INDEX).getTime());
            List<RadarTrack3D> stillActive = new ArrayList<>();
            for (RadarTrack3D track : activeTracks) {
                if (tScan - track.getLastT() > config.getMaxCoastS()
                        || track.getCertainty() <= 0.0) {
                    finishedTracks.add(track);
                } else {
                    stillActive.add(track);
                }
            }
            activeTracks = stillActive;
            activeTracks.sort(Comparator
                    .comparingInt((RadarTrack3D track) ->
                            -Math.min(track.getHits(), MAX_PRIORITY_HITS_CAP))
                    .thenComparingInt(RadarTrack3D::getInternalId));
            nextId = associateScan(activeTracks, scan, nextId);
            double asOfT = scan.stream()
                    .mapToDouble(plot -> unixSeconds(plot.getTime()))
                    .max()
                    .orElse(tScan);
            refreshPredictions(activeTracks, asOfT);
        }

        finishedTracks.addAll(activeTracks);
        return finishedTracks;
    }

    /** Solve global one-to-one plot-to-track assignment for a single radar scan. */
    int associateScan(List<RadarTrack3D> activeTracks, List<Plot> scan, int nextId) {
        if (activeTracks.isEmpty()) {
            for (Plot plot : scan) {
                activeTracks.add(new RadarTrack3D(nextId, plot, config));
                nextId++;
            }
            return nextId;
        }

        int nTr = activeTracks.size();
        int nPl = scan.size();
        double[][] costMatrix = new double[nTr][nPl];
        double[][] mahalMatrix = new double[nTr][nPl];
        boolean[][] validMask = new boolean[nTr][nPl];

        for (int i = 0; i < nTr; i++) {
            RadarTrack3D track = activeTracks.get(i);
            for (int j = 0; j < nPl; j++) {
                RadarTrack3D.CandidateResult result = track.evaluateCandidate(scan.get(j));
                if (result.accepted) {
                    boolean established = track.isConfirmed()
                            || track.getHits() >= Math.max(
                                    MIN_ESTABLISHED_HITS, config.getMinConfirmedHits() - 1);
                    double penalty = established ? 0.0 : config.getTentativeCostPenalty();
                    costMatrix[i][j] = result.cost + penalty;
                    mahalMatrix[i][j] = result.mahal;
                    validMask[i][j] = true;
                } else {
                    costMatrix[i][j] = INVALID_ASSIGNMENT_SENTINEL;
                }
            }
        }

        int[] assignments = assigner.assign(costMatrix, config.getUnassignedCostThreshold());
        Set<Integer> assignedPlots = new HashSet<>();
        Set<Integer> matchedTracks = new HashSet<>();
        for (int r = 0; r < nTr; r++) {
            int c = assignments[r];
            if (c >= 0 && validMask[r][c]) {
                activeTracks.get(r).update(scan.get(c), mahalMatrix[r][c]);
                assignedPlots.add(c);
                matchedTracks.add(r);
            }
        }

        double missInterval = MISS_PENALTY_INTERVAL_FRACTION * config.getNominalScanPeriodS();
        double tScan = unixSeconds(scan.get(FIRST_PLOT_INDEX).getTime());
        for (int r = 0; r < nTr; r++) {
            if (!matchedTracks.contains(r)) {
                RadarTrack3D track = activeTracks.get(r);
                double lastEventT = track.getLastPenalizedT();
                if (tScan - lastEventT >= missInterval) {
                    track.penalizeMissedScan();
                    track.setLastPenalizedT(tScan);
                }
            }
        }

        for (int j = 0; j < nPl; j++) {
            if (!assignedPlots.contains(j)) {
                activeTracks.add(new RadarTrack3D(nextId, scan.get(j), config));
                nextId++;
            }
        }
        return nextId;
    }

    /** Replace the latest forecast snapshot after a batch has been associated. */
    private void refreshPredictions(List<RadarTrack3D> tracks, double asOfT) {
        List<TrackPrediction> snapshot = new ArrayList<>();
        if (config.getPredictionHorizonS() > 0) {
            for (RadarTrack3D track : tracks) {
                if (track.getCertainty() <= 0 || asOfT - track.getLastT() > config.getMaxCoastS()) {
                    continue;
                }
                List<PredictedPoint> points = new ArrayList<>();
                for (RadarTrack3D.ForecastPoint point : track.forecast(asOfT)) {
                    double[] geodetic = projector.enu2geodetic(point.x, point.y, point.z);
                    points.add(new PredictedPoint(
                            point.timestamp, point.offsetS,
                            point.x, point.y, point.z,
                            point.vx, point.vy, point.vz,
                            point.positionCovarianceEnuM2,
                            geodetic[0], geodetic[1], geodetic[2]));
                }
                snapshot.add(new TrackPrediction(
                        track.getInternalId(), track.isConfirmed(),
                        track.getLastT(), asOfT,
                        config.getPredictionHorizonS(), points));
            }
        }
        predictions = snapshot;

        if (capturePredictionHistory) {
            List<PredictionHistoryTrack> historyTracks = new ArrayList<>();
            for (RadarTrack3D track : tracks) {
                if (track.getCertainty() > 0
                        && asOfT - track.getLastT() <= config.getMaxCoastS()) {
                    historyTracks.add(new PredictionHistoryTrack(
                            track.getInternalId(), track.isConfirmed(),
                            track.getLastT(), track.getState().clone()));
                }
            }
            predictionHistory.add(new PredictionHistoryFrame(asOfT, historyTracks));
        }
    }

    private static double unixSeconds(Instant time) {
        return time.getEpochSecond() + time.getNano() / 1_000_000_000.0;
    }

    private static void validate(Plot plot) {
        if (!Double.isFinite(plot.getLatitude())
                || plot.getLatitude() < MIN_LATITUDE_DEGREES
                || plot.getLatitude() > MAX_LATITUDE_DEGREES) {
            throw new IllegalArgumentException(
                    "Latitude must be finite and between " + MIN_LATITUDE_DEGREES + " and "
                            + MAX_LATITUDE_DEGREES + " for plot " + plot.getId());
        }
        if (!Double.isFinite(plot.getLongitude())
                || plot.getLongitude() < MIN_LONGITUDE_DEGREES
                || plot.getLongitude() > MAX_LONGITUDE_DEGREES) {
            throw new IllegalArgumentException(
                    "Longitude must be finite and between " + MIN_LONGITUDE_DEGREES + " and "
                            + MAX_LONGITUDE_DEGREES + " for plot " + plot.getId());
        }
        if (!Double.isFinite(plot.getAltitude())) {
            throw new IllegalArgumentException("Altitude must be finite for plot " + plot.getId());
        }
    }
}
