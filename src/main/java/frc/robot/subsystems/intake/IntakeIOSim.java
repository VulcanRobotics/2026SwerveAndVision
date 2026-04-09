package frc.robot.subsystems.intake;

import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;
import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.IntakeSimulation.IntakeSide;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;

public class IntakeIOSim implements IntakeIO {
  double intakeMotorSpeed = 0.0;
  double deployMotorPostion = 0.0;
  private IntakeSimulation intakeSimulation;

  public IntakeIOSim(SwerveDriveSimulation driveSimulation) {
    intakeSimulation =
        IntakeSimulation.OverTheBumperIntake(
            "Fuel",
            driveSimulation,
            Constants.Intake.simIntakeWidth,
            Constants.Intake.simIntakeExtension,
            IntakeSide.FRONT,
            Constants.Intake.simIntakeCapacity);
  }

  @Override
  public boolean SetDeployMotorPosition(double position) {
    deployMotorPostion = position;
    return false;
  }

  @Override
  public void SetIntakeMotorVelocity(AngularVelocity velocity) {
    // intakeMotorSpeed = velocity.getValueAsDouble();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // inputs.intakeMotorSpeed = intakeMotorSpeed;
    inputs.deployMotorTargetPostion = deployMotorPostion;

    inputs.numFuel = intakeSimulation.getGamePiecesAmount();
  }
}
