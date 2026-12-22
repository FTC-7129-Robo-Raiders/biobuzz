package org.firstinspires.ftc.teamcode.types.apriltags;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.types.Alliance;

/**
 * An adapter class used to communicate with the Limelight Snap Script for April Tag
 * cluster detection
 */
public class AprilTagClusterLimelightAdapter {
    private final Limelight3A limelight;

    public AprilTagClusterLimelightAdapter(Limelight3A limelight) {
        this.limelight = limelight;
    }

    /**
     * Get the numeric representation of an alliance to feed to the snap script
     * @param alliance The alliance to get the numeric code for
     * @return The numeric code for the provided alliance
     */
    private int getAllianceNumericValue(Alliance alliance) {
        switch (alliance) {
            case Any: return 0;
            case Blue: return 1;
            case Red: return 2;
            default: throw new RuntimeException("Unknown alliance provided: " + alliance);
        }
    }

    /**
     * Send pipeline configuration to the Limelight
     */
    public void sendPipelineConfiguration(Alliance alliance, double cameraPitchInDegrees, boolean shouldDrawOutputs) {
        // Always use robot inputs on control hub
        double useRobotInputsBit = 1.0;
        double allianceNumericValue = getAllianceNumericValue(alliance);
        double shouldDrawOutputsBit = shouldDrawOutputs ? 1.0 : 0.0;
        double[] limelightInputs = {
                useRobotInputsBit, allianceNumericValue, cameraPitchInDegrees, shouldDrawOutputsBit
        };
        limelight.updatePythonInputs(limelightInputs);
    }

    /**
     * Read data from the Limelight pipeline and convert it into an April tag cluster result.
     * This result can be one of three states:
     * 1. PipelineResultInvalid: The Limelight pipeline found no results
     * 2. PythonResultInvalid: The Limelight pipeline found results, but the Python script couldn't convert those
     * results into cluster measurements
     * 3. ClusterLocated: The Limelight pipeline successfully found a cluster; this path includes information &
     * measurements about the located cluster
     *
     * @return An April tag cluster result which includes the status along with measurements to the cluster if
     * successful in locating a cluster
     */
    public AprilTagClusterResult getClusterResult() {
        LLResult limelightResult = limelight.getLatestResult();
        if (limelightResult == null || !limelightResult.isValid()) {
            return new AprilTagClusterResult(AprilTagClusterPipelineOutcome.PipelineResultInvalid, limelightResult);
        }

        double[] pythonResults = limelightResult.getPythonOutput();
        if (pythonResults == null || pythonResults.length < 8 || pythonResults[0] < 0) {
            return new AprilTagClusterResult(AprilTagClusterPipelineOutcome.PythonResultInvalid, limelightResult);
        }

        return new AprilTagClusterResult(
                AprilTagClusterPipelineOutcome.ClusterLocated,
                AprilTagClusterMeasurements.fromPythonResults(pythonResults),
                limelightResult
        );
    }
}
