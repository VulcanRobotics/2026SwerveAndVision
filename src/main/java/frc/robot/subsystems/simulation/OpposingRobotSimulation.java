package frc.robot.subsystems.simulation;

import static edu.wpi.first.units.Units.*;

import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.Supplier;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SelfControlledSwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.utils.FieldMirroringUtils;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class OpposingRobotSimulation extends SubsystemBase {
  /* OLD METHOD: If an opponent robot is not on the field, it is placed in a queening position for performance. */
  public static final Pose2d[] INIT_ROBOT_POSITIONS =
      new Pose2d[] {
        new Pose2d(3.42, 2, new Rotation2d()),
        new Pose2d(3.42, 6, new Rotation2d()),
        new Pose2d(13.1, 2, new Rotation2d()),
        new Pose2d(13.1, 4, new Rotation2d()),
        new Pose2d(13.1, 6, new Rotation2d())
      };

  /* The robots will be teleported to these positions when teleop begins. */
  public static final Pose2d[] ROBOTS_STARTING_POSITIONS =
      new Pose2d[] {
        new Pose2d(3.42, 2, Rotation2d.fromDegrees(180)),
        new Pose2d(3.42, 6, Rotation2d.fromDegrees(180)),
        new Pose2d(13.1, 2, Rotation2d.fromDegrees(180)),
        new Pose2d(13.1, 4, new Rotation2d()),
        new Pose2d(13.1, 6, new Rotation2d())
      };

  /* Store instances of AI robots in a static array. */
  public static final OpposingRobotSimulation[] instances = new OpposingRobotSimulation[2];

  private final SelfControlledSwerveDriveSimulation driveSimulation;
  private final Pose2d initPose;
  private final int id;

  // private PathPlannerPath autoPath;
  // Set up auto menu
  private final LoggedDashboardChooser<Command> pathChooser =
      new LoggedDashboardChooser<>("Path Choices");

  // Optional: track selected name
  private final Map<Command, String> cmdToName = new IdentityHashMap<>();
  private String selectedPathName = "None";

  /* The drivetrain configuration for the opponent robots in the maple-sim simulation. */
  private static final DriveTrainSimulationConfig DRIVETRAIN_CONFIG =
      DriveTrainSimulationConfig.Default().withRobotMass(Kilograms.of(55));

  /* The PathPlanner configuration for the opponent robots. */
  private static final RobotConfig PP_CONFIG =
      new RobotConfig(
          Kilograms.of(55),
          KilogramSquareMeters.of(6),
          new ModuleConfig(
              Meters.convertFrom(2.0, Inches), // Units.inchesToMeters(2),
              3.5,
              1.2,
              DCMotor.getFalcon500(1).withReduction(8.14),
              60,
              1),
          Meters.of(0.6));

  private static final PPHolonomicDriveController driveController =
      new PPHolonomicDriveController(new PIDConstants(5.0, 0.02), new PIDConstants(7.0, 0.05));

  public static void startOpponentRobotSimulations() {
    try {
      // Creates an instance of the first AI robot
      instances[0] = new OpposingRobotSimulation(0);
      // Builds the behavior chooser for the first AI robot
      instances[0].configureRobot(
          new XboxController(2)); // , PathPlannerPath.fromPathFile("opponent robot cycle path 0"));

      // Same of the following:
      instances[1] = new OpposingRobotSimulation(1);
      instances[1].configureRobot(
          new XboxController(3)); // , PathPlannerPath.fromPathFile("opponent robot cycle path 1"));

      // instances[2] = new OpposingRobotSimulation(2);
      // instances[2].configureRobot(new XboxController(4));

      /* instances[3] = new AIRobotInSimulation2024(3);
      instances[3].buildBehaviorChooser(
              PathPlannerPath.fromPathFile("opponent robot cycle path 3"),
              instances[3].feedShotLow(),
              PathPlannerPath.fromPathFile("opponent robot cycle path 3 backwards"),
              Commands.none(),
              new XboxController(5));

      instances[4] = new AIRobotInSimulation2024(4);
      instances[4].buildBehaviorChooser(
              PathPlannerPath.fromPathFile("opponent robot cycle path 4"),
              instances[4].feedShotHigh(),
              PathPlannerPath.fromPathFile("opponent robot cycle path 4 backwards"),
              Commands.none(),
              new XboxController(6)); */
    } catch (Exception e) {
      DriverStation.reportError(
          "failed to load opponent robot simulation, error:" + e.getMessage(), false);
    }
  }

  public OpposingRobotSimulation(int id) {
    this.id = id;
    this.initPose = INIT_ROBOT_POSITIONS[id];
    this.driveSimulation =
        new SelfControlledSwerveDriveSimulation(
            new SwerveDriveSimulation(DRIVETRAIN_CONFIG, initPose));

    SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation.getDriveTrainSimulation());
  }

  public void configureRobot(XboxController joystick) {
    // SendableChooser<Command> behaviorChooser = new SendableChooser<>();

    // Supplier to disable the robot: sets the robot's pose to the queening position and stops its
    // movement
    final Supplier<Command> disable =
        () ->
            Commands.runOnce(() -> driveSimulation.setSimulationWorldPose(initPose), this)
                .andThen(
                    Commands.runOnce(
                        () ->
                            driveSimulation.runChassisSpeeds(
                                new ChassisSpeeds(), new Translation2d(), false, false)))
                .ignoringDisable(true);

    pathChooser.addDefaultOption("Disable", disable.get());
    cmdToName.put(disable.get(), "Disable");

    pathChooser.addOption("Joystick Drive", joystickDrive(joystick));
    cmdToName.put(joystickDrive(joystick), "Joystick Drive");

    for (String pathName : listDeployedPathPlannerPaths()) {
      try {
        PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
        Command cmd = opponentRobotFollowPath(path);
        pathChooser.addOption(pathName, cmd);
        cmdToName.put(cmd, pathName);
      } catch (Exception e) {
        // If a file is malformed or can't be loaded, skip it
        System.out.println("Failed to load path '" + pathName + "': " + e.getMessage());
      }
    }

    pathChooser.onChange(
        cmd -> {
          selectedPathName = cmdToName.getOrDefault(cmd, "Unknown");
          Logger.recordOutput("Path/SelectedName", selectedPathName);

          try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(selectedPathName);
            Optional<Pose2d> pathStartPose = path.getStartingHolonomicPose();
            instances[this.id].driveSimulation.setSimulationWorldPose(pathStartPose.get());
          } catch (Exception e) {
            // If a file is malformed or can't be loaded, skip it
            System.out.println("Failed to load path '" + selectedPathName + "': " + e.getMessage());
          }
        });

    // Schedule the selected command when another behavior is chosen
    // behaviorChooser.onChange((Command::schedule));

    // Schedule the command when teleop mode is enabled
    RobotModeTriggers.teleop().onTrue(Commands.runOnce(() -> pathChooser.get().schedule()));

    RobotModeTriggers.autonomous().onTrue(Commands.runOnce(() -> pathChooser.get().schedule()));

    // Disable the robot when the user robot is disabled
    RobotModeTriggers.disabled().onTrue(disable.get());

    SmartDashboard.putData(
        "OtherRobots/Alliance Bot " + id + " Behavior", pathChooser.getSendableChooser());
  }

  private Command joystickDrive(XboxController joystick) {
    // Obtain chassis speeds from the joystick inputs
    final Supplier<ChassisSpeeds> joystickSpeeds =
        () ->
            new ChassisSpeeds(
                -joystick.getLeftY()
                    * driveSimulation.maxLinearVelocity().in(MetersPerSecond), // Forward/Backward
                -joystick.getLeftX()
                    * driveSimulation.maxLinearVelocity().in(MetersPerSecond), // Left/Right
                -joystick.getRightX()
                    * driveSimulation.maxAngularVelocity().in(RadiansPerSecond) // Rotation
                );

    // Obtain the driver station facing for the opponent alliance
    // Used in defense practice, where two tabs of AScope show the driver stations of both alliances
    /* final Supplier<Rotation2d> opponentDriverStationFacing =
    () ->
        FieldMirroringUtils.getCurrentAllianceDriverStationFacing()
            .plus(Rotation2d.fromDegrees(180)); */

    return Commands.run(
            () -> {
              // Calculate field-centric speed from the driver station-centric speed
              final ChassisSpeeds fieldCentricSpeeds =
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      joystickSpeeds.get(),
                      driveSimulation
                          .getActualPoseInSimulationWorld()
                          .getRotation()
                          // Account for Alliance orientation (opposite of primary driver alliance)
                          .plus(
                              FieldMirroringUtils.getCurrentAllianceDriverStationFacing()
                                  .plus(Rotation2d.fromDegrees(0)))); // 180.0 for Opposing
              /*                  ChassisSpeeds.fromRobotRelativeSpeeds(
              joystickSpeeds.get(),
              FieldMirroringUtils.getCurrentAllianceDriverStationFacing()
                  .plus(Rotation2d.fromDegrees(180))); */

              // Run the field-centric speed to control the robot's movement
              driveSimulation.runChassisSpeeds(fieldCentricSpeeds, new Translation2d(), true, true);
            },
            this)
        // Before the command starts, reset the robot to its starting position on the field
        .beforeStarting(
            () ->
                driveSimulation.setSimulationWorldPose(
                    FieldMirroringUtils.toCurrentAlliancePose(ROBOTS_STARTING_POSITIONS[id])));
  }

  public static Pose2d[] getOpponentRobotPoses() {
    return getRobotPoses(
        new OpposingRobotSimulation[] {instances[0], instances[1]}); // , instances[2]});
  }

  public static Pose2d[] getAlliancePartnerRobotPoses() {
    return null; // Hack
    // return getRobotPoses(new OpposingRobotSimulation[] {instances[3], instances[4]});
  }

  private static Pose2d[] getRobotPoses(OpposingRobotSimulation[] instances) {
    return Arrays.stream(instances)
        .map(instance -> instance.driveSimulation.getActualPoseInSimulationWorld())
        .toArray(Pose2d[]::new);
  }

  /**
   * Retrieves the command that drives the robot to automatically cycle around the field. The
   * robot's movement is based on a relative path for auto-cycling.
   */
  private Command opponentRobotFollowPath(PathPlannerPath path) {
    return new FollowPathCommand(
        path, // Specify the path the opponent robot should follow
        // Provide PathPlanner with the actual robot pose in the simulation, ignoring odometry error
        driveSimulation::getActualPoseInSimulationWorld,
        // Provide PathPlanner with the actual robot speed in the simulation, ignoring encoder
        // measurement error
        driveSimulation::getActualSpeedsRobotRelative,
        // Output chassis speeds to control the robot's movement
        (speeds, feedforwards) ->
            driveSimulation.runChassisSpeeds(speeds, new Translation2d(), false, false),
        driveController, // Specify the PID controller for path following
        PP_CONFIG, // Provide the robot's configuration for accurate simulation
        // Flip path based on alliance side (Red vs. Blue)
        () -> false,
        /*            DriverStation.getAlliance()
        .orElse(DriverStation.Alliance.Red)
        .equals(DriverStation.Alliance.Blue), */
        this // OpposingRobotSimulaton is a subsystem, so the command uses it as a requirement
        );
  }

  /** Returns path names in the format PathPlannerPath.fromPathFile expects (no ".path"). */
  private static List<String> listDeployedPathPlannerPaths() {
    Path deploy = Filesystem.getDeployDirectory().toPath();

    // Try common locations
    List<Path> roots =
        List.of(deploy.resolve("pathplanner").resolve("paths"), deploy.resolve("pathplanner"));

    Set<String> results = new TreeSet<>();

    for (Path root : roots) {
      if (!Files.isDirectory(root)) continue;

      try {
        Files.walk(root)
            .filter(p -> Files.isRegularFile(p))
            .filter(p -> p.getFileName().toString().endsWith(".path"))
            .forEach(
                p -> {
                  // Make name relative to root, strip extension, use forward slashes
                  Path rel = root.relativize(p);
                  String name = rel.toString().replace('\\', '/');
                  name = name.substring(0, name.length() - ".path".length());
                  results.add(name);
                });
      } catch (IOException ignored) {
      }
    }

    return new ArrayList<>(results);
  }
}
