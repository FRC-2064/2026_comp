package frc.robot.subsystems.collection;

import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.collection.CollectionConstants.IntakeConstants;
import frc.robot.utils.RobotConstants;

/**
 * Rack-and-pinion intake extension driven by a Motion Magic TalonFX on the CANivore bus.
 */
public class IntakeExtension extends SubsystemBase {
    private final TalonFX extendMotor = new TalonFX(
        IntakeConstants.EXTEND_ID,
        RobotConstants.CANIVORE
    );

    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0)
        .withEnableFOC(true);

    public IntakeExtension() {
        var config = new TalonFXConfiguration();
        config.Slot0
            .withKP(IntakeConstants.P)
            .withKI(IntakeConstants.I)
            .withKD(IntakeConstants.D);
        config.MotionMagic
            .withMotionMagicCruiseVelocity(IntakeConstants.MM_CRUISE_VEL)
            .withMotionMagicAcceleration(IntakeConstants.MM_ACCEL);
        config.Feedback.withSensorToMechanismRatio(IntakeConstants.RACK_GEARING);
        config.CurrentLimits
            .withSupplyCurrentLimit(IntakeConstants.SUPPLY_LIMIT)
            .withStatorCurrentLimit(IntakeConstants.STATOR_LIMIT)
            .withStatorCurrentLimitEnable(true);
        config.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        extendMotor.getConfigurator().apply(config);
        extendMotor.setPosition(IntakeConstants.STOW);
    }

    public void extend() {
        extendMotor.setControl(motionMagicRequest.withPosition(IntakeConstants.INTAKE));
        SmartDashboard.putNumber("extension/target", IntakeConstants.INTAKE.in(Rotations));
    }

    public void stow() {
        extendMotor.setControl(motionMagicRequest.withPosition(IntakeConstants.STOW));
        SmartDashboard.putNumber("extension/target", IntakeConstants.STOW.in(Rotations));
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber(
            "extension/current",
            extendMotor.getPosition().getValue().in(Rotations)
        );
    }
}
