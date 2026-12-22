package org.firstinspires.ftc.teamcode.types.apriltags;

/**
 * An April tag cluster result as returned by our Limelight Snap Script
 */
public class AprilTagClusterMeasurements {
    // TODO - in future years, evaluate if we can use a Record class to reduce boilerplate; that is not currently
    //  enabled though in this version of Android
    public final int clusterBaseId;
    public final int tagCount;
    public final double rangeToTargetInInches;
    public final double targetBearingInDegrees;
    public final double targetHeightInInches;
    public final double targetElevationInDegrees;
    public final double stickerPitchInDegrees;
    public final double stickerRollInDegrees;

    public AprilTagClusterMeasurements(int clusterBaseId, int tagCount, double rangeToTargetInInches, double targetBearingInDegrees, double targetHeightInInches, double targetElevationInDegrees, double stickerPitchInDegrees, double stickerRollInDegrees) {
        this.clusterBaseId = clusterBaseId;
        this.tagCount = tagCount;
        this.rangeToTargetInInches = rangeToTargetInInches;
        this.targetBearingInDegrees = targetBearingInDegrees;
        this.targetHeightInInches = targetHeightInInches;
        this.targetElevationInDegrees = targetElevationInDegrees;
        this.stickerPitchInDegrees = stickerPitchInDegrees;
        this.stickerRollInDegrees = stickerRollInDegrees;
    }

    public String clusterName() {
        switch (this.clusterBaseId) {
            case 30: return "Red Scoring";
            case 34: return "Red Audience";
            case 38: return "Blue Audience";
            case 42: return "Blue Scoring";
            default: return "Unknown";
        }
    }

    /**
     * Convert raw Python results from a Snap Script into an AprilTagClusterMeasurements Java class
     * @param pythonMeasurements The raw measurements recorded as an array of doubles
     * @return The parsed AprilTagClusterMeasurements object representing those measurements
     */
    public static AprilTagClusterMeasurements fromPythonResults(double[] pythonMeasurements) {
        return new AprilTagClusterMeasurements(
            (int) pythonMeasurements[0],
            (int) pythonMeasurements[1],
            pythonMeasurements[2],
            pythonMeasurements[3],
            pythonMeasurements[4],
            pythonMeasurements[5],
            pythonMeasurements[6],
            pythonMeasurements[7]
        );
    }
}
