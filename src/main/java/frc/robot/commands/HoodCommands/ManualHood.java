package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.hood.HoodSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ManualHood extends Command {

  HoodSubsystem hoodSubsystem;

  public static LoggedNetworkNumber TargetPos =
      new LoggedNetworkNumber("/Tuning/Hood/TargetPosition");

  public static double hoodTargetPos = TargetPos.getAsDouble();

  public ManualHood(HoodSubsystem hood) {

    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {

    // hoodSubsystem.SetHoodPosition(1);
  }

  @Override
  public void execute() {
    double degreeToRotations =
        (TargetPos.getAsDouble() - Constants.Hood.lowDegree)
                * ((Constants.Hood.maxRotations - Constants.Hood.lowRotations)
                    / (Constants.Hood.maxDegree - Constants.Hood.lowDegree))
            + Constants.Hood.lowRotations;
    // System.out.println(degreeToRotations);
    hoodSubsystem.SetHoodPosition(hoodTargetPos);
  }

  @Override
  public void end(boolean interrupted) {}
}
