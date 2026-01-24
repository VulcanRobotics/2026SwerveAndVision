// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class VisionConstants {
  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  // Camera names, must match names configured on coprocessor
  public static String cameraNameFL = "FrontLeftCam";
  public static String cameraNameFR = "FrontRightCam";
  public static String cameraNameBL = "BackLeftCam";
  public static String cameraNameBR = "BackRightCam";

  // SIMULATED - Camera Properties - OV2311 2MP - 50 FPS
  // Only used in VisionIOPhotonVisionSim for initial design
  public static int CAMERA_PX_WIDTH = 800;
  public static int CAMERA_PX_HEIGHT = 600;
  public static double HORZ_FOV_RAD = 75.0 * Math.PI / 180.0;
  public static double CAMERA_PX_ERROR_MEAN = 0.4;
  public static double CAMERA_PX_ERROR_STD = 0.1;
  public static double CAMERA_MS_LATENCY_MEAN = 12;
  public static double CAMERA_MS_LATENCY_STD = 1;
  public static double CAMERA_FPS = 30;

  // Camera Calibration Calculations
  public static double ASPECT_RATIO = (double) CAMERA_PX_WIDTH / (double) CAMERA_PX_HEIGHT;
  public static double DIAG_HORIZ_RATIO = Math.sqrt(ASPECT_RATIO * ASPECT_RATIO + 1) / ASPECT_RATIO;
  public static double calculatedDiagFOV =
      2 * Math.atan(Math.tan(HORZ_FOV_RAD / 2) * DIAG_HORIZ_RATIO);

  // Robot to camera transforms
  // (Not used by Limelight, configure in web UI instead)
  // X Y Measures of the corners on 25 inch square bot with our caps
  public static double CAMERA_CORNER_XY_MEASURE = 11.073;
  public static double CAMERA_CORNER_Z_MEASURE = 7.903;
  public static Transform3d robotToCameraFL =
      new Transform3d(
          Inches.of(CAMERA_CORNER_XY_MEASURE),
          Inches.of(CAMERA_CORNER_XY_MEASURE),
          Inches.of(CAMERA_CORNER_Z_MEASURE),
          new Rotation3d(Degrees.of(0.0), Degrees.of(-20), Degrees.of(45)));
  public static Transform3d robotToCameraFR =
      new Transform3d(
          Inches.of(CAMERA_CORNER_XY_MEASURE),
          Inches.of(-CAMERA_CORNER_XY_MEASURE),
          Inches.of(CAMERA_CORNER_Z_MEASURE),
          new Rotation3d(Degrees.of(0.0), Degrees.of(-20), Degrees.of(-45)));
  public static Transform3d robotToCameraBL =
      new Transform3d(
          Inches.of(-CAMERA_CORNER_XY_MEASURE),
          Inches.of(CAMERA_CORNER_XY_MEASURE),
          Inches.of(CAMERA_CORNER_Z_MEASURE),
          new Rotation3d(Degrees.of(0.0), Degrees.of(-20), Degrees.of(135)));
  public static Transform3d robotToCameraBR =
      new Transform3d(
          Inches.of(-CAMERA_CORNER_XY_MEASURE),
          Inches.of(-CAMERA_CORNER_XY_MEASURE),
          Inches.of(CAMERA_CORNER_Z_MEASURE),
          new Rotation3d(Degrees.of(0.0), Degrees.of(-20), Degrees.of(-135)));

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;

  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.1; // Meters
  public static double angularStdDevBaseline = 0.3; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera
        1.0, // Camera
        1.0, // Camera
        1.0 // Camera
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  // Settings to Improve Simulation Realism
  public static double MIN_TARGET_AREA = 0.05; // Percent - Match Contour Filtering
  public static double MAX_DETECTION_DIST_800_600 = 6.0; // Meters - Set based on In Lab Testing
  public static double MAX_DETECTION_DIST_640_480 = 5.0; // Meters - Set based on In Lab Testing
  public static double MAX_DETECTION_DIST_320_240 = 4.0; // Meters - Set based on In Lab Testing
}
