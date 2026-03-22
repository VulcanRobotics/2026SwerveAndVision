package frc.robot.subsystems.spindexer;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;

public class SpindexerIOReal implements SpindexerIO {
  private final TalonFX spindexerMotor = new TalonFX(12);
  TalonFXConfiguration spindexerMotorConfig = new TalonFXConfiguration();

  AngularVelocity targetSpindexerMotorVelocity = RPM.of(0);

  public SpindexerIOReal() {
    var slot0Configs = spindexerMotorConfig.Slot0;
    slot0Configs.kP = spindexerKP.get();
    slot0Configs.kI = spindexerKI.get();
    slot0Configs.kD = spindexerKD.get();
    slot0Configs.kS = spindexerKS.get();
    slot0Configs.kV = spindexerKV.get();
    slot0Configs.kA = spindexerKA.get();

    spindexerMotorConfig.MotionMagic.MotionMagicAcceleration = 300;
    spindexerMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 0;
    // spindexerMotorConfig.MotionMagic.MotionMagicJerk = 300;

    spindexerMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    spindexerMotorConfig.CurrentLimits.StatorCurrentLimit = Constants.globalStatorCurrentLimit;

    spindexerMotor.getConfigurator().apply(spindexerMotorConfig);
  }

  @Override
  public void SetSpindexerVelocity(AngularVelocity velocity) {
    targetSpindexerMotorVelocity = velocity;

    spindexerMotor.setControl(new VelocityVoltage(velocity));
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = spindexerMotorConfig.Slot0;
    slot0Configs.kP = spindexerKP.get();
    slot0Configs.kI = spindexerKI.get();
    slot0Configs.kD = spindexerKD.get();
    slot0Configs.kS = spindexerKS.get();
    slot0Configs.kV = spindexerKV.get();
    slot0Configs.kA = spindexerKA.get();

    spindexerMotor.getConfigurator().apply(spindexerMotorConfig);
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.spindexerMotorVelocity = spindexerMotor.getVelocity().getValue();
    inputs.targetSpindexerMotorVelocity = targetSpindexerMotorVelocity;

    inputs.spindexerMotorStatorCurrent = spindexerMotor.getStatorCurrent().getValue().in(Amps);
    inputs.spindexerMotorSupplyCurrent = spindexerMotor.getSupplyCurrent().getValue().in(Amps);
  }
}
