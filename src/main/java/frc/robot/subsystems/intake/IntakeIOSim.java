package frc.robot.subsystems.intake;

import org.ironmaple.simulation.IntakeSimulation;

public class IntakeIOSim implements IntakeIO {
  double intakeMotorSpeed = 0.0;
  double deployMotorPostion = 0.0;
  private IntakeSimulation intakeSimulation;

  @Override
  public boolean SetDeployMotorPosition(double position) {
    deployMotorPostion = position;
    return false;
  }

  @Override
  public void SetIntakeMotorSpeed(double speed) {
    intakeMotorSpeed = speed;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.intakeMotorSpeed = intakeMotorSpeed;
    inputs.deployMotorTargetPostion = deployMotorPostion;

    inputs.numFuel = intakeSimulation.getGamePiecesAmount();
  }
}
