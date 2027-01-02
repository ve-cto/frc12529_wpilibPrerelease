// MIT License
//
// Copyright (c) 2026 - FRC 12529 (Lucas Fletcher)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

// Large portions of this class is derived from PhotonVision's Pose Estimator Example.

/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package first.team12529.robot.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.drivers.vision.limelight.FieldMap;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.vision.apriltag.AprilTagDetection;

import first.team12529.robot.Robot;

public class VisionIO {
    public static final Field _apriltagMap = Field.loadField(Fields.FRC_2025_REEFSCAPE_WELDED);

    // private record cameraEntry(
    //     String name,
    //     PhotonCamera device,
    //     PhotonPoseEstimator poseEstimator
    // ) {}
    
    private final EstimateConsumer estimateConsumer;
    @FunctionalInterface
    public static interface EstimateConsumer {
        public void accept(Pose2d pose, double timestamp, Matrix<N3, N1> estimationStdDevs);
    }

    private Pose2d simRawPose = new Pose2d();

    private VisionSystemSim visionSim;
    
    private record CameraEntry(
        String name,
        PhotonCamera camera,
        PhotonPoseEstimator poseEstimator,
        Transform3d robotToCam,
        Matrix<N3, N1> singleTagStdDevs,
        Matrix<N3, N1> multiTagStdDevs,
        PhotonCameraSim sim
    ) {
        public CameraEntry( //constructor
            String name,
            PhotonCamera cam,
            Transform3d robotToCam,
            Field apriltagLayout,
            Matrix<N3, N1> singleTagStdDevs,
            Matrix<N3, N1> multiTagStdDevs,
            PhotonCameraSim sim
        ) {
            this(
                name,
                cam,
                new PhotonPoseEstimator(apriltagLayout, robotToCam),
                robotToCam,
                singleTagStdDevs,
                multiTagStdDevs,
                sim
            );
        }
    }
    protected final List<CameraEntry> cameras = Collections.synchronizedList(new ArrayList<>());
    
    public void registerCamera(String name, Transform3d transform, Matrix<N3, N1> singleTagStdDevs, Matrix<N3, N1> multiTagStdDevs) {
        PhotonCameraSim sim = null;
        PhotonCamera cam = new PhotonCamera(name);
        if (Robot.isSimulation()) {
            var simProperties = new SimCameraProperties();
            simProperties.setCalibration(960, 720, Rotation2d.fromDegrees(90));
            simProperties.setCalibError(0.35, 0.10);
            simProperties.setFPS(15);
            simProperties.setAvgLatencyMs(50);
            simProperties.setLatencyStdDevMs(15);
            sim = new PhotonCameraSim(cam, simProperties);
            visionSim.addCamera(sim, transform);
            sim.enableDrawWireframe(true);
        }

        CameraEntry entry = new CameraEntry(name, cam, transform, _apriltagMap, singleTagStdDevs, multiTagStdDevs, sim);
        cameras.add(entry);
    }

    public VisionIO(EstimateConsumer estimateConsumer) {
        this.estimateConsumer = estimateConsumer;
        
        if (RobotBase.isSimulation()) {
            visionSim = new VisionSystemSim("main");
            visionSim.addAprilTags(_apriltagMap);

        }
    }

    public void periodic() { 
        if (RobotBase.isSimulation()) return;

        for (CameraEntry entry : cameras) {

            Optional<EstimatedRobotPose> poseEstimate = Optional.empty();
            
            for (PhotonPipelineResult result : entry.camera().getAllUnreadResults()) {
                poseEstimate = entry.poseEstimator().estimateCoprocMultiTagPose(result);
                if (poseEstimate.isEmpty()) {
                    poseEstimate = entry.poseEstimator().estimateLowestAmbiguityPose(result);
                }
            
                if (Robot.isSimulation()) {
                    poseEstimate.ifPresentOrElse(
                        est -> getSimDebugField().getObject("VisionEstimation").setPose(est.estimatedPose.toPose2d()),
                        () -> {
                            getSimDebugField().getObject("VisionEstimation").setPoses();
                        } 
                    );
                }
                Matrix<N3,N1> estimatedStdDevs = updateEstimationStdDevs(entry, poseEstimate, result.getTargets());

                poseEstimate.ifPresent(
                    est -> {
                        estimateConsumer.accept(est.estimatedPose.toPose2d(), est.timestampSeconds, estimatedStdDevs);
                    }
                );
            }
        }
    }

    /**
     * Calculates new standard deviations This algorithm is a heuristic that creates dynamic
     * standard deviations based on number of tags, estimation strategy, and distance from the tags.
     *
     * @param estimatedPose The estimated pose to guess standard deviations for.
     * @param targets All targets in this camera frame
     */
    private Matrix<N3, N1> updateEstimationStdDevs(CameraEntry entry, Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) return entry.singleTagStdDevs();

        // Pose present. Start running Heuristic
        var estStdDevs = entry.singleTagStdDevs();
        int numTags = 0;
        double avgDist = 0;

        // Precalculation - see how many tags we found, and calculate an average-distance metric
        for (var tgt : targets) {
            var tagPose = entry.poseEstimator().getFieldTags().getTagPose(tgt.getFiducialId());
            if (tagPose.isEmpty()) continue;
            numTags++;
            avgDist += tagPose.get().toPose2d().getTranslation().getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
        }
        if (numTags == 0) return entry.singleTagStdDevs();

        avgDist /= numTags;
        
        // Decrease std devs if multiple targets are visible
        if (numTags > 1) estStdDevs = entry.multiTagStdDevs();
        
        // Increase std devs based on (average) distance
        if (numTags == 1 && avgDist > 4) {
            estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
        } else {
            estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
        }

        return estStdDevs;
    }

    public void simulationPeriodic(Pose2d robotSimPose) {
        visionSim.update(robotSimPose);
        // resetSimPose(robotSimPose);
    }

    public Field2d getSimDebugField() {
        if (!Robot.isSimulation()) return null;
        return visionSim.getDebugField();
    }

    public void resetSimPose(Pose2d pose) {
        if (Robot.isSimulation()) visionSim.resetRobotPose(pose);
    }
    
}
