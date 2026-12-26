package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.RPM;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants;

/**
 * Dual-TalonFX brass flywheel running Velocity Torque-Current FOC control.
 */
public class Flywheel extends SubsystemBase {
    private final TalonFX leaderMotor = new TalonFX(FlywheelConstants.LEADER_ID);
    private final TalonFX followerMotor = new TalonFX(FlywheelConstants.FOLLOWER_ID);

    private final VelocityTorqueCurrentFOC velocityRequest = new VelocityTorqueCurrentFOC(RPM.zero());
    private AngularVelocity targetSpeed = RPM.zero();

    public Flywheel() {
        var config = new TalonFXConfiguration();
        config.Slot0
            .withKP(FlywheelConstants.P)
            .withKI(FlywheelConstants.I)
            .withKD(FlywheelConstants.D)
            .withKS(FlywheelConstants.S);
        config.CurrentLimits
            .withStatorCurrentLimit(FlywheelConstants.STATOR_LIMIT)
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimit(FlywheelConstants.SUPPLY_LIMIT);
        config.MotorOutput
            .withNeutralMode(NeutralModeValue.Coast)
            .withInverted(InvertedValue.Clockwise_Positive);
        leaderMotor.getConfigurator().apply(config);

        config.MotorOutput.withInverted(InvertedValue.CounterClockwise_Positive);
        followerMotor.getConfigurator().apply(config);
    }

    public void setTargetSpeed(AngularVelocity speed) {
        var clamped = RPM.of(
            MathUtil.clamp(
                speed.in(RPM),
                FlywheelConstants.MIN_VELOCITY.in(RPM),
                FlywheelConstants.MAX_VELOCITY.in(RPM)
            )
        );
        this.targetSpeed = clamped;
        leaderMotor.setControl(velocityRequest.withVelocity(clamped));
        followerMotor.setControl(velocityRequest.withVelocity(clamped));
    }

    public void stop() {
        this.targetSpeed = RPM.zero();
        leaderMotor.stopMotor();
        followerMotor.stopMotor();
    }

    public boolean isUpToSpeed() {
        return leaderMotor.getVelocity().getValue().isNear(targetSpeed, FlywheelConstants.TOLERANCE);
    }

    public AngularVelocity getTargetSpeed() {
        return targetSpeed;
    }

    public AngularVelocity getVelocity() {
        return leaderMotor.getVelocity().getValue();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("shooter/velocity", getVelocity().in(RPM));
        SmartDashboard.putNumber("shooter/target", targetSpeed.in(RPM));
    }
}
