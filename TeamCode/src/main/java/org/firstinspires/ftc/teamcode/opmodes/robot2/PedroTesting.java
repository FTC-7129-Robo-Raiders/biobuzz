package org.firstinspires.ftc.teamcode.opmodes.robot2;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.pedro.PedroCommands;
import static com.pedropathing.ivy.groups.Groups.sequential;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class PedroTesting extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(59.7626, 6.6872, 90);
    private final Pose gardenPose = poseFactory.of(7.6705, 8.0658, 180);
    private final Pose parkPose = poseFactory.of(9.6527, 89.2962, 180);
    private final Pose oppositeFlowerShootingSpotPose = poseFactory.of(59.3933, 132.6409, 270);
    private Follower follower;

    /**
     * Get a path that goes from the starting location to the garden
     *
     * @return A path from the starting location to the garden
     */
    private Path startToGardenPath() {
        // Define the curve and turn points
        Pose controlPoint1 = poseFactory.of(50.9169, 40.6242, 0);
        Pose controlPoint2 = poseFactory.of(37.5685, 19.1493, 0);
        Pose controlPoint3 = poseFactory.of(54.0878, 6.5048, 0);
        Pose path1FirstTurnStart = poseFactory.of(7.6705, 8.0658, 90);
        Pose path1FirstTurnEnd = poseFactory.of(7.6705, 8.0658, 180);
        Pose path1Segment2Start = poseFactory.of(7.6705, 8.0658, 180);
        return Paths.curve(startPose, controlPoint1, controlPoint2, controlPoint3, gardenPose)
                .heading(Interpolator.piecewise().until(0.5, Interpolator.linear(path1FirstTurnStart, path1FirstTurnEnd)).until(1, Interpolator.linear(path1Segment2Start, gardenPose)));
    }

    /**
     * Get a path from the starting garden to the shooting point at the opposite flower
     *
     * @return A path from the starting garden to the shooting point at the opposite flower
     */
    private Path gardenToOppositeFlowerPath() {
        // Define the curve control points
        Pose point2Control1 = poseFactory.of(37.1886, 45.3797, 0);
        Pose point2Control2 = poseFactory.of(16.4104, 125.1107, 0);
        Pose point2Control3 = poseFactory.of(59.9839, 104.1295, 0);
        return Paths.curve(gardenPose, point2Control1, point2Control2, point2Control3, oppositeFlowerShootingSpotPose)
                .linear(gardenPose, oppositeFlowerShootingSpotPose);
    }

    /**
     * Get a path from the shooting point opposite flower to the park location
     *
     * @return A path from the flower to park
     */
    private Path flowerToParkPath() {
        // Define the curve control points
        Pose point3Control1 = poseFactory.of(38.1569, 86.4375, 0);
        return Paths.curve(oppositeFlowerShootingSpotPose, point3Control1, parkPose).linear(oppositeFlowerShootingSpotPose, parkPose);
    }

    /**
     * Run an auto routine that goes from:
     * 1. The starting location
     * 2. The close-by garden
     * 3. A shooting spot near the opposite flower
     * 4. Park
     * @return A command that goes to each location
     */
    private Command autoRoutine() {
        Command goToGarden = PedroCommands.follow(follower, startToGardenPath());
        Command goToOppositeFlower = PedroCommands.follow(follower, gardenToOppositeFlowerPath());
        Command park = PedroCommands.follow(follower, flowerToParkPath());
        return sequential(goToGarden, goToOppositeFlower, park);
    }

    private void recordTelemetry() {
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        if (follower == null) {
            throw new RuntimeException("Expected follower to be created from hardware map; cannot proceed");
        }
        follower.setPose(startPose);

        waitForStart();

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            recordTelemetry();
        }
    }
}
