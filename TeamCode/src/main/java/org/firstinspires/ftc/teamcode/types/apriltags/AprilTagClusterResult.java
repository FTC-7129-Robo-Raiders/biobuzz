package org.firstinspires.ftc.teamcode.types.apriltags;

import com.qualcomm.hardware.limelightvision.LLResult;

public class AprilTagClusterResult {
    public final AprilTagClusterPipelineOutcome outcome;
    public final AprilTagClusterMeasurements measurements;
    public final LLResult rawResult;

    public AprilTagClusterResult(AprilTagClusterPipelineOutcome outcome, AprilTagClusterMeasurements measurements, LLResult rawResult) {
        this.outcome = outcome;
        this.measurements = measurements;
        this.rawResult = rawResult;
    }

    public AprilTagClusterResult(AprilTagClusterPipelineOutcome outcome, LLResult rawResult) {
        this(outcome, null, rawResult);
    }
}
