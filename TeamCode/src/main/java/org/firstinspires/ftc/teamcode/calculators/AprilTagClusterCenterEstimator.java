package org.firstinspires.ftc.teamcode.calculators;

import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.types.ClusterHorizontalOffsetEstimate;
import org.firstinspires.ftc.teamcode.types.HiveCellWithFiducialResults;

/**
 * This calculator is used to take Limelight results and information about the hive
 * to estimate the center of a given April tag cluster
 */
public class AprilTagClusterCenterEstimator {
    private static double metersToInches(double meters) {
        return meters * 39.3700787;
    }

    public static ClusterHorizontalOffsetEstimate estimateCenter(HiveCellWithFiducialResults hiveCellWithFiducialResults) {
        double weightedCenterX = 0.0;
        double weightedDepthZ = 0.0;
        double totalWeight = 0.0;
        int tagsUsed = 0;

        for (FiducialResult tag : hiveCellWithFiducialResults.fiducialResults) {
            int id = tag.getFiducialId();
            double offsetInInches = hiveCellWithFiducialResults.hiveCell.getOffsetInInchesFromClusterCenterForTag(id);

            Pose3D targetPose = tag.getTargetPoseCameraSpace();
            double zInInches;
            double xInInches;
            double effectiveOffsetIn = offsetInInches;

            if (targetPose != null && targetPose.getPosition() != null) {
                Position pos = targetPose.getPosition();
                zInInches = metersToInches(pos.z);
                xInInches = metersToInches(pos.x);

                YawPitchRollAngles targetOrientation = targetPose.getOrientation();
                if (targetOrientation != null) {
                    double yawInRadians = Math.toRadians(targetOrientation.getYaw());
                    effectiveOffsetIn = offsetInInches * Math.cos(yawInRadians);
                }
            } else {
                double txRad = Math.toRadians(tag.getTargetXDegrees());
                double ta = tag.getTargetArea();
                if (ta <= 1e-6 || Double.isNaN(ta)) continue;
                zInInches = estimateTargetZInInchesFromArea(ta);
                xInInches = zInInches * Math.tan(txRad);
            }

            if (Double.isNaN(xInInches) || Double.isNaN(zInInches) || zInInches <= 1.0) continue;

            double weight = 1.0 / (zInInches * zInInches);
            double impliedCenterX = xInInches - effectiveOffsetIn;

            weightedCenterX += weight * impliedCenterX;
            weightedDepthZ += weight * zInInches;
            totalWeight += weight;
            tagsUsed++;
        }

        if (tagsUsed == 0 || totalWeight <= 1e-9) {
            return new ClusterHorizontalOffsetEstimate(0.0, 0.0, 0.0, 0);
        }

        double avgCenterX = weightedCenterX / totalWeight;
        double avgDepthZ = weightedDepthZ / totalWeight;
        double txClusterDeg = Math.toDegrees(Math.atan2(avgCenterX, avgDepthZ));

        return new ClusterHorizontalOffsetEstimate(avgCenterX, avgDepthZ, txClusterDeg, tagsUsed);
    }

    /**
     * Fallback method when full 3d targeting not available; estimate the depth of a target
     * based on the area it takes up on the camera
     * @param ta The ta (area) value for the target
     * @return An estimate of the z distance (depth) of the target in inches
     */
    private static double estimateTargetZInInchesFromArea(double ta) {
        // TODO - calibrate this constant using observed depth from area on mounted camera
        final double area_depth_conversion_factor = 120.0;
        return area_depth_conversion_factor / Math.sqrt(ta);
    }
}
