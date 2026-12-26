package frc.robot.subsystems.collection;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.collection.CollectionConstants.IntakeRollerConstants;

/**
 * Intake roller subsystem powered by a TalonFX running open-loop FOC duty cycle.
 */
public class IntakeRollers extends SubsystemBase {
    private final TalonFX rollerMotor = new TalonFX(IntakeRollerConstants.ROLLER_ID);
    private final DutyCycleOut rollerRequest = new DutyCycleOut(0).withEnableFOC(true);

    public IntakeRollers() {
        var config = new TalonFXConfiguration();
        config.CurrentLimits
            .withSupplyCurrentLimit(IntakeRollerConstants.SUPPLY_LIMIT)
            .withStatorCurrentLimit(IntakeRollerConstants.STATOR_LIMIT)
            .withStatorCurrentLimitEnable(true);
        config.MotorOutput
            .withNeutralMode(NeutralModeValue.Coast)
            .withInverted(InvertedValue.CounterClockwise_Positive);

        rollerMotor.getConfigurator().apply(config);
    }

    public void intake() {
        rollerMotor.setControl(rollerRequest.withOutput(IntakeRollerConstants.INTAKE));
    }

    public void outtake() {
        rollerMotor.setControl(rollerRequest.withOutput(IntakeRollerConstants.OUTTAKE));
    }

    public void stop() {
        rollerMotor.setControl(rollerRequest.withOutput(0));
    }
}
