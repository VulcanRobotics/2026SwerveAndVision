package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;

public class ShooterIOReal implements ShooterIO {
  TalonFX shooterMotor = new TalonFX(15);
  TalonFX followerMotor = new TalonFX(16);

  Follower followerControl = new Follower(15, MotorAlignmentValue.Opposed);

  TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  AngularVelocity targetShooterMotorVelocity = RPM.of(0);

  public ShooterIOReal() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = shooterKS.get();
    slot0Configs.kV = shooterKV.get();
    slot0Configs.kA = shooterKA.get();
    slot0Configs.kP = shooterKP.get();
    slot0Configs.kI = shooterKI.get();
    slot0Configs.kD = shooterKD.get();

    motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    motorConfig.CurrentLimits.StatorCurrentLimit = Constants.globalStatorCurrentLimit;

    shooterMotor.getConfigurator().apply(motorConfig);
    followerMotor.getConfigurator().apply(motorConfig);

    shooterMotor.getSupplyCurrent();
  }

  @Override
  public boolean SetShooterVelocity(AngularVelocity velocity) {
    shooterMotor.setControl(new VelocityVoltage(velocity));
    followerMotor.setControl(followerControl);
    targetShooterMotorVelocity = velocity;

    return shooterMotor.getVelocity().getValue().minus(velocity).abs(RPM)
        <= Constants.Shooter.ShooterRPMThreshold.in(RPM);
  }

  @Override
  public void StopVelocityCommand() {
    shooterMotor.set(0);
    followerMotor.set(0);
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = shooterKS.get();
    slot0Configs.kV = shooterKV.get();
    slot0Configs.kA = shooterKA.get();
    slot0Configs.kP = shooterKP.get();
    slot0Configs.kI = shooterKI.get();
    slot0Configs.kD = shooterKD.get();

    shooterMotor.getConfigurator().apply(motorConfig);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.targetShooterMotorVelocity = targetShooterMotorVelocity;
    inputs.shooterMotorVelocity = shooterMotor.getVelocity().getValue();

    inputs.leaderMotorStatorCurrent = shooterMotor.getStatorCurrent().getValue().in(Amps);
    inputs.followerMotorStatorCurrent = followerMotor.getStatorCurrent().getValue().in(Amps);

    inputs.leaderMotorSupplyCurrent = shooterMotor.getSupplyCurrent().getValue().in(Amps);
    inputs.followerMotorSupplyCurrent = followerMotor.getSupplyCurrent().getValue().in(Amps);
  }
}
