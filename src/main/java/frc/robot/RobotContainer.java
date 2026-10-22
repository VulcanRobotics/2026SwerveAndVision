// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.PassingTarget;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.PresetShoot;
import frc.robot.commands.TargetPosition;
import frc.robot.commands.IntakeCommands.EjectIntake;
import frc.robot.commands.IntakeCommands.PeriodicShakeIntake;
import frc.robot.commands.IntakeCommands.RetractIntake;
import frc.robot.commands.IntakeCommands.RunIntake;
import frc.robot.commands.IntakeCommands.ShakeIntake;
import frc.robot.commands.ShooterCommands.ShooterUpToSpeed;
import frc.robot.commands.SpindexerAndKickerCommands.BackDrive;
import frc.robot.commands.SpindexerAndKickerCommands.FeedTurret;
import frc.robot.commands.TurretCommands.ManualTurretJoystick;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.hood.HoodIOReal;
import frc.robot.subsystems.hood.HoodIOSim;
import frc.robot.subsystems.hood.HoodSubsystem;
import frc.robot.subsystems.intake.IntakeIOReal;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.kicker.KickerIO;
import frc.robot.subsystems.kicker.KickerIOReal;
import frc.robot.subsystems.kicker.KickerIOSim;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterIOReal;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.spindexer.SpindexerIO;
import frc.robot.subsystems.spindexer.SpindexerIOReal;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import frc.robot.subsystems.spindexer.SpindexerSubsystem;
import frc.robot.subsystems.turret.TurretIOReal;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.turret.TurretSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.TargetingParameters;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private SwerveDriveSimulation driveSimulation = null;

  private final Vision vision;
  private final ShooterSubsystem shooterSubsystem;
  private final IntakeSubsystem intakeSubsystem;

  private final KickerSubsystem kickerSubsystem;
  private final SpindexerSubsystem spindexerSubsystem;
  private final HoodSubsystem hoodSubsystem;
  private final TurretSubsystem turretSubsystem;

  // Controller
  private final CommandXboxController driverController = new CommandXboxController(0);
  private final CommandXboxController operatorController = new CommandXboxController(1);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight),
                (robotPose) -> {});
        kickerSubsystem = new KickerSubsystem(new KickerIOReal());
        spindexerSubsystem = new SpindexerSubsystem(new SpindexerIOReal());
        hoodSubsystem = new HoodSubsystem(new HoodIOReal());

        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVision(
                    VisionConstants.cameraNameFL, VisionConstants.robotToCameraFL),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNameBL, VisionConstants.robotToCameraBL),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNameBR, VisionConstants.robotToCameraBR),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNameFR, VisionConstants.robotToCameraFR));

        shooterSubsystem = new ShooterSubsystem(new ShooterIOReal());
        intakeSubsystem = new IntakeSubsystem(new IntakeIOReal());

        turretSubsystem = new TurretSubsystem(new TurretIOReal());
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        driveSimulation =
            new SwerveDriveSimulation(Drive.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);

        drive =
            new Drive(
                new GyroIOSim(driveSimulation.getGyroSimulation()),
                new ModuleIOSim(driveSimulation.getModules()[0]),
                new ModuleIOSim(driveSimulation.getModules()[1]),
                new ModuleIOSim(driveSimulation.getModules()[2]),
                new ModuleIOSim(driveSimulation.getModules()[3]),
                driveSimulation::setSimulationWorldPose);

        vision = // new Vision(drive::addVisionMeasurement);
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(
                    VisionConstants.cameraNameFL,
                    VisionConstants.robotToCameraFL,
                    driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.cameraNameBL,
                    VisionConstants.robotToCameraBL,
                    driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.cameraNameBR,
                    VisionConstants.robotToCameraBR,
                    driveSimulation::getSimulatedDriveTrainPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.cameraNameFR,
                    VisionConstants.robotToCameraFR,
                    driveSimulation::getSimulatedDriveTrainPose));

        kickerSubsystem = new KickerSubsystem(new KickerIOSim());
        spindexerSubsystem = new SpindexerSubsystem(new SpindexerIOSim());
        shooterSubsystem = new ShooterSubsystem(new ShooterIOSim());
        hoodSubsystem = new HoodSubsystem(new HoodIOSim());
        // hoodSubsystem = new HoodSubsystem(new HoodIOSim());
        intakeSubsystem = new IntakeSubsystem(new IntakeIOSim(driveSimulation));

        turretSubsystem = new TurretSubsystem(null);
        break;

      default:
        driveSimulation =
            new SwerveDriveSimulation(Drive.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);

        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                (robotPose) -> {});

        // (Use same number of dummy implementations as the real robot)
        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        kickerSubsystem = new KickerSubsystem(new KickerIO() {});
        spindexerSubsystem = new SpindexerSubsystem(new SpindexerIO() {});

        shooterSubsystem = new ShooterSubsystem(new ShooterIOSim());

        intakeSubsystem = new IntakeSubsystem(new IntakeIOSim(driveSimulation));
        hoodSubsystem = new HoodSubsystem(new HoodIOSim());

        turretSubsystem = new TurretSubsystem(new TurretIOSim());
        break;
    }
    NamedCommands.registerCommand("IntakeCycle", new RunIntake(intakeSubsystem).withTimeout(3.5));

    NamedCommands.registerCommand(
        "FastIntakeCycle", new RunIntake(intakeSubsystem).withTimeout(2.5));

    NamedCommands.registerCommand("IntakeUp", new RetractIntake(intakeSubsystem).withTimeout(1));

    NamedCommands.registerCommand(
        "IntakeShake", new PeriodicShakeIntake(intakeSubsystem).repeatedly());

    NamedCommands.registerCommand(
        "IntakeShakeTimeout",
        new PeriodicShakeIntake(intakeSubsystem).repeatedly().withTimeout(4.8));

    NamedCommands.registerCommand(
        "SpeedUpShooter", new ShooterUpToSpeed(kickerSubsystem, shooterSubsystem));

    NamedCommands.registerCommand(
        "StaticShoot",
        new TargetPosition(
            turretSubsystem,
            shooterSubsystem,
            kickerSubsystem,
            hoodSubsystem,
            drive,
            operatorController,
            new TargetingParameters(Constants.GetHubPosition(), Constants.shootingMap)));

    NamedCommands.registerCommand(
        "FastStaticShoot",
        new TargetPosition(
                turretSubsystem,
                shooterSubsystem,
                kickerSubsystem,
                hoodSubsystem,
                drive,
                operatorController,
                new TargetingParameters(Constants.GetHubPosition(), Constants.shootingMap))
            .withTimeout(5));

    NamedCommands.registerCommand("Index", new FeedTurret(spindexerSubsystem));
    NamedCommands.registerCommand("Index2", new FeedTurret(spindexerSubsystem).withTimeout(4));

    NamedCommands.registerCommand(
        "ShootFromLeftTrench",
        new PresetShoot(
            shooterSubsystem, kickerSubsystem, turretSubsystem, RPM.of(3000), Degrees.of(198)));

    NamedCommands.registerCommand(
        "ShootFromRightTrench",
        new PresetShoot(
            shooterSubsystem, kickerSubsystem, turretSubsystem, RPM.of(3000), Degrees.of(163)));

    NamedCommands.registerCommand(
        "RightPass",
        new TargetPosition(
                turretSubsystem,
                shooterSubsystem,
                kickerSubsystem,
                hoodSubsystem,
                drive,
                operatorController,
                new TargetingParameters(
                    Constants.GetPassingTarget(PassingTarget.Right), Constants.passingMap))
            .withTimeout(4));

    NamedCommands.registerCommand(
        "ShootFromTower",
        new PresetShoot(
            shooterSubsystem, kickerSubsystem, turretSubsystem, RPM.of(2700), Degrees.of(180)));

    NamedCommands.registerCommand("EnableVision", new InstantCommand(() -> UseVision(true)));
    NamedCommands.registerCommand("DisableVision", new InstantCommand(() -> UseVision(false)));

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    /* autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));*/

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX(),
            () -> operatorController.leftTrigger().getAsBoolean()));

    // turretSubsystem.setDefaultCommand(GetTurretDefaultCommand());

    // Switch to X pattern when X button is pressed
    // driverController.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    driverController.leftTrigger().whileTrue(new RunIntake(intakeSubsystem));
    driverController.rightTrigger().whileTrue(new ShakeIntake(intakeSubsystem));

    driverController.rightBumper().whileTrue(new EjectIntake(intakeSubsystem));
    driverController.leftBumper().whileTrue(new RetractIntake(intakeSubsystem));

    // operatorController
    //     .leftTrigger()
    //     .whileTrue(new FeedTurretAfterKicker(spindexerSubsystem, kickerSubsystem));
    operatorController.y().whileTrue(new BackDrive(spindexerSubsystem, kickerSubsystem));

    /*driverController
    .y()
    .onTrue(
        new SimShootFuel(
            shooterSubsystem,
            driveSimulation));*/
    // remove this at some point - it crashes the code when running
    // on the real robot
    /*operatorController.povUp().whileTrue(new RunHoodMotorUp(hoodSubsystem));
    operatorController.povDown().whileTrue(new RunHoodMotorDown(hoodSubsystem));*/

    // driverController
    //     .start()
    //     .onTrue(
    //         new InstantCommand(
    //             () -> {
    //               spindexerSubsystem.ApplyPID();
    //               kickerSubsystem.ApplyPID();
    //               turretSubsystem.ApplyPID();
    //               shooterSubsystem.ApplyPID();
    //               intakeSubsystem.ApplyPID();
    //               hoodSubsystem.ApplyPID();
    //             }));

    final Runnable toggleVision = () -> vision.ToggleVision();
    operatorController.back().onTrue(Commands.runOnce(toggleVision).ignoringDisable(true));

    operatorController
        .y()
        .onTrue(
            new InstantCommand(
                () ->
                    drive.setPose(
                        new Pose2d(
                            new Translation2d(
                                Inches.of(182.11 - 23.5 - 13.5 - 4), Inches.of(158.32)),
                            new Rotation2d(
                                Math.PI))))); // Used to tell robot where it is - robot must be
    // physically at this position
    
    operatorController
        .povDown()
        .whileTrue(
            new PresetShoot(
                shooterSubsystem, kickerSubsystem, turretSubsystem, RPM.of(2700), Degrees.of(180)));

    operatorController
        .rightTrigger()
        .whileTrue(
            new TargetPosition(
                turretSubsystem,
                shooterSubsystem,
                kickerSubsystem,
                hoodSubsystem,
                drive,
                operatorController,
                new TargetingParameters(Constants.GetHubPosition(), Constants.shootingMap)));

    operatorController
        .leftBumper()
        .whileTrue(
            new TargetPosition(
                turretSubsystem,
                shooterSubsystem,
                kickerSubsystem,
                hoodSubsystem,
                drive,
                operatorController,
                new TargetingParameters(
                        Constants.GetPassingTarget(PassingTarget.Left), Constants.passingMap)
                    .WithKickerDelayBypassValue(true)));

    operatorController
        .rightBumper()
        .whileTrue(
            new TargetPosition(
                turretSubsystem,
                shooterSubsystem,
                kickerSubsystem,
                hoodSubsystem,
                drive,
                operatorController,
                new TargetingParameters(
                        Constants.GetPassingTarget(PassingTarget.Right), Constants.passingMap)
                    .WithKickerDelayBypassValue(true)));

    operatorController
        .button(9)
        .onTrue(
            new InstantCommand(
                () -> {
                  Constants.shootOnTheMove = !Constants.shootOnTheMove;
                  SmartDashboard.putBoolean("ShootOnTheMoveEnabled", Constants.shootOnTheMove);
                }));
    // Simulation Only: Shoot Fuel (RebuiltFuelOnFly object)
    // controller.rightTrigger().whileTrue(ShooterCommands.ShootFuel(driveSimulation));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  public void resetSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    drive.resetOdometry(new Pose2d(3, 3, new Rotation2d()));
    SimulatedArena.getInstance().resetFieldForAuto();
  }

  public void displaySimFieldToAdvantageScope() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    Logger.recordOutput(
        "FieldSimulation/RobotPosition", driveSimulation.getSimulatedDriveTrainPose());
    Logger.recordOutput(
        "FieldSimulation/FuelOnField",
        SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel"));
  }

  private Command GetTurretDefaultCommand() {
    return new ManualTurretJoystick(turretSubsystem, () -> -operatorController.getRightX());
  }

  public void UseVision(boolean use_vision) {
    vision.UseVision(use_vision);
  }

  public double GetDistanceToHub() { // to the center

    Translation2d drivePos = drive.getPose().getTranslation();
    Rotation2d robotRotation = drive.getPose().getRotation();

    Translation2d turretPosition =
        drivePos.plus(Constants.Turret.turretOffset.rotateBy(robotRotation));

    return Constants.GetHubPosition().minus(turretPosition).getNorm();
  }

  public void SetDriverRumble(double rumble) {
    driverController.setRumble(RumbleType.kBothRumble, rumble);
  }
}
