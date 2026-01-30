package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {
    TalonFX shooterMotor = new TalonFX(15);

    TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public ShooterSubsystem() {
        var slot0Configs = motorConfig.Slot0;
        slot0Configs.kS = 0;
        slot0Configs.kV = 0;
        slot0Configs.kA = 0;
        slot0Configs.kP = 0;
        slot0Configs.kI = 0;
        slot0Configs.kD = 0;

        shooterMotor.getConfigurator().apply(motorConfig);
    }


    public void SetShooterSpeed(double speed) {
        shooterMotor.set(speed);
    }

    public void SetShooterVelocity(double vel) {
        shooterMotor.setControl(new MotionMagicVelocityVoltage(vel / 60));
    }
} 