package frc.robot.subsystems.simulation;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import java.util.Arrays;
import java.util.function.Supplier;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SelfControlledSwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.utils.FieldMirroringUtils;

public class OpposingRobotSimulation extends SubsystemBase {
  /* If an opponent robot is not on the field, it is placed in a queening position for performance. */
  public static final Pose2d[] INIT_ROBOT_POSITIONS =
      new Pose2d[] {
        new Pose2d(13.1, 6, new Rotation2d()),
        new Pose2d(13.1, 2, new Rotation2d()),
        new Pose2d(13.1, 0, new Rotation2d()),
        new Pose2d(1.6, 6, new Rotation2d()),
        new Pose2d(1.6, 4, new Rotation2d())
      };

  /* The robots will be teleported to these positions when teleop begins. */
  public static final Pose2d[] ROBOTS_STARTING_POSITIONS =
      new Pose2d[] {
        new Pose2d(13.1, 6, Rotation2d.fromDegrees(180)),
        new Pose2d(13.1, 2, Rotation2d.fromDegrees(180)),
        new Pose2d(13.1, 0, Rotation2d.fromDegrees(180)),
        new Pose2d(1.6, 6, new Rotation2d()),
        new Pose2d(1.6, 4, new Rotation2d())
      };

  /* Store instances of AI robots in a static array. */
  public static final OpposingRobotSimulation[] instances = new OpposingRobotSimulation[2];

  private final SelfControlledSwerveDriveSimulation driveSimulation;
  private final Pose2d initPose;
  private final int id;

  /* The drivetrain configuration for the opponent robots in the maple-sim simulation. */
  private static final DriveTrainSimulationConfig DRIVETRAIN_CONFIG =
      DriveTrainSimulationConfig.Default().withRobotMass(Kilograms.of(55));

  public static void startOpponentRobotSimulations() {
    try {
      // Creates an instance of the first AI robot
      instances[0] = new OpposingRobotSimulation(0);
      // Builds the behavior chooser for the first AI robot
      instances[0].configureRobot(new XboxController(2));

      // Same of the following:
      instances[1] = new OpposingRobotSimulation(1);
      instances[1].configureRobot(new XboxController(3));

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
    SendableChooser<Command> behaviorChooser = new SendableChooser<>();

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

    // The option for manual joystick control of the robot
    behaviorChooser.setDefaultOption("Joystick Drive", joystickDrive(joystick));

    // The option to disable the robot
    behaviorChooser.addOption("Disable", disable.get());

    // Schedule the selected command when another behavior is chosen
    behaviorChooser.onChange((Command::schedule));

    // Schedule the command when teleop mode is enabled
    RobotModeTriggers.teleop()
        .onTrue(Commands.runOnce(() -> behaviorChooser.getSelected().schedule()));

    // Disable the robot when the user robot is disabled
    RobotModeTriggers.disabled().onTrue(disable.get());

    // Display the behavior chooser on the dashboard for the user to select the desired robot
    // behavior
    SmartDashboard.putData("OpposingRobots/Opponent Robot " + id + " Behavior", behaviorChooser);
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
    final Supplier<Rotation2d> opponentDriverStationFacing =
        () ->
            FieldMirroringUtils.getCurrentAllianceDriverStationFacing()
                .plus(Rotation2d.fromDegrees(180));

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
                                  .plus(Rotation2d.fromDegrees(180.0))));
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
}
