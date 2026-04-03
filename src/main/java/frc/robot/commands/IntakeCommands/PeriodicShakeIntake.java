package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.intake.IntakeSubsystem;

public class PeriodicShakeIntake extends SequentialCommandGroup {
  public PeriodicShakeIntake(IntakeSubsystem intake) {

    addCommands(new RetractIntake(intake).withTimeout(0.8), new RunIntake(intake).withTimeout(0.8));
  }
}
