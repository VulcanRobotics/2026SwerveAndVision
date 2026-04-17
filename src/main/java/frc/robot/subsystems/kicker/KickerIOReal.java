package frc.robot.subsystems.kicker;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;

public class KickerIOReal implements KickerIO {
  private final TalonFX motor = new TalonFX(13);

  TalonFXConfiguration kickerMotorConfig = new TalonFXConfiguration();

  AngularVelocity targetKickerMotorVelocity = RPM.of(0);

  public KickerIOReal() {
    var slot0Configs = kickerMotorConfig.Slot0;
    slot0Configs.kP = kickerKP.get();
    slot0Configs.kI = kickerKI.get();
    slot0Configs.kD = kickerKD.get();
    slot0Configs.kS = kickerKS.get();
    slot0Configs.kV = kickerKV.get();
    slot0Configs.kA = kickerKA.get();

    kickerMotorConfig.MotionMagic.MotionMagicAcceleration = 1500;
    kickerMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 600;
    kickerMotorConfig.MotionMagic.MotionMagicJerk = 300;

    kickerMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kickerMotorConfig.CurrentLimits.StatorCurrentLimit = Constants.globalStatorCurrentLimit;

    motor.getConfigurator().apply(kickerMotorConfig);
  }

  @Override
  public boolean SetKickerVelocity(AngularVelocity velocity) {

    targetKickerMotorVelocity = velocity;

    motor.setControl(new MotionMagicVelocityVoltage(velocity));

    return motor.getVelocity().getValue().minus(velocity).abs(RPM)
        <= Constants.Kicker.kickerRPMThreshold.in(RPM);
  }

  @Override
  public void StopVelocityCommand() {
    motor.set(0);
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = kickerMotorConfig.Slot0;
    slot0Configs.kP = kickerKP.get();
    slot0Configs.kI = kickerKI.get();
    slot0Configs.kD = kickerKD.get();
    slot0Configs.kS = kickerKS.get();
    slot0Configs.kV = kickerKV.get();
    slot0Configs.kA = kickerKA.get();
    motor.getConfigurator().apply(kickerMotorConfig);
  }

  @Override
  public void updateInputs(KickerIOInputs inputs) {
    inputs.kickerMotorVelocity = motor.getVelocity().getValue();
    inputs.targetKickerMotorVelocity = targetKickerMotorVelocity;

    inputs.kickerMotorStatorCurrent = motor.getStatorCurrent().getValue().in(Amps);
    inputs.kickerMotorSupplyCurrent = motor.getSupplyCurrent().getValue().in(Amps);
  }
}
