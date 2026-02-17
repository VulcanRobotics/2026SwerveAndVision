package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.hood.HoodSubsystem;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.google.flatbuffers.Constants;

public class ManualHood extends Command {
  private final HoodSubsystem hood;

  public ManualHood(HoodSubsystem hood) {
    this.hood = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
  }

  @Override
  public void end(boolean interrupted) {
    hood.SetHoodPosition(0);
  }
}
