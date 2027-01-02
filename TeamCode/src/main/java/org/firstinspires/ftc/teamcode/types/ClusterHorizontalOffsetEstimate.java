package org.firstinspires.ftc.teamcode.types;

/**
 * An estimate (using April tags) of how far away the camera is from the center
 * of an April tag cluster
 */
public class ClusterHorizontalOffsetEstimate {
    // + right, - left from camera axis
    public double lateralOffsetInInches;
    // Forward distance to cluster plane
    public double forwardDistanceToClusterInInches;
    // Angle to feed into heading P/PID
    public double degreesToCluster;
    // How many tags were used to calculate this estimate?
    public int tagsUsed;

    public ClusterHorizontalOffsetEstimate(double lateralOffsetInInches, double forwardDistanceToClusterInInches, double degreesToCluster, int tagsUsed) {
        this.lateralOffsetInInches = lateralOffsetInInches;
        this.forwardDistanceToClusterInInches = forwardDistanceToClusterInInches;
        this.degreesToCluster = degreesToCluster;
        this.tagsUsed = tagsUsed;
    }
}
