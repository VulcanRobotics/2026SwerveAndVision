// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/** IO implementation for physics sim using PhotonVision simulator. */
public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {
  private static VisionSystemSim visionSim;

  private final Supplier<Pose2d> poseSupplier;
  private final PhotonCameraSim cameraSim;

  /**
   * Creates a new VisionIOPhotonVisionSim.
   *
   * @param name The name of the camera.
   * @param poseSupplier Supplier for the robot pose to use in simulation.
   */
  public VisionIOPhotonVisionSim(
      String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
    super(name, robotToCamera);
    this.poseSupplier = poseSupplier;

    // Initialize vision sim
    if (visionSim == null) {
      visionSim = new VisionSystemSim("main");
      visionSim.addAprilTags(aprilTagLayout);
    }

    // Add sim camera
    var cameraProperties = new SimCameraProperties();

    // Set Properties for Camera because default is ideal (i.e. 960x720, 90 deg diagonal FOV, 0
    // noise,)
    // 4:3 Aspect Ratio, OV2311 has 75 Horizontal FOV, which is 87.6110 deg or 1.5291 radians
    // Diagonal FOV
    cameraProperties.setCalibration(
        CAMERA_PX_WIDTH, CAMERA_PX_HEIGHT, Rotation2d.fromRadians(calculatedDiagFOV));

    cameraProperties.setCalibError(CAMERA_PX_ERROR_MEAN, CAMERA_PX_ERROR_STD);
    cameraProperties.setFPS(CAMERA_FPS);
    cameraProperties.setAvgLatencyMs(CAMERA_MS_LATENCY_MEAN);
    cameraProperties.setLatencyStdDevMs(CAMERA_MS_LATENCY_STD);

    // Add Camera
    cameraSim =
        new PhotonCameraSim(
            camera, cameraProperties, MIN_TARGET_AREA, MAX_DETECTION_DIST_640_480, aprilTagLayout);
    visionSim.addCamera(cameraSim, robotToCamera);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    visionSim.update(poseSupplier.get());
    super.updateInputs(inputs);
  }
}
