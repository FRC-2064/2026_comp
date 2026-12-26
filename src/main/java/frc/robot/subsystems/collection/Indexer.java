package frc.robot.subsystems.collection;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.collection.CollectionConstants.IndexerConstants;
import frc.robot.subsystems.collection.CollectionConstants.KickerConstants;
import frc.robot.utils.RobotConstants;

/**
 * Spindexer (TalonFX on CANivore) and dual-SparkFlex kicker feeding fuel into the shooter.
 */
public class Indexer extends SubsystemBase {
    private final TalonFX spindexerMotor = new TalonFX(
        IndexerConstants.MOTOR_ID,
        RobotConstants.CANIVORE
    );
    private final SparkFlex kickerLeader = new SparkFlex(
        KickerConstants.KICKER_LEADER_ID,
        MotorType.kBrushless
    );
    private final SparkFlex kickerFollower = new SparkFlex(
        KickerConstants.KICKER_FOLLOWER_ID,
        MotorType.kBrushless
    );

    private final DutyCycleOut spindexerRequest = new DutyCycleOut(0).withEnableFOC(true);

    public Indexer() {
        var spindexerConfig = new TalonFXConfiguration();
        spindexerConfig.CurrentLimits
            .withStatorCurrentLimit(IndexerConstants.STATOR_LIMIT)
            .withStatorCurrentLimitEnable(true);
        spindexerConfig.MotorOutput
            .withNeutralMode(NeutralModeValue.Coast)
            .withInverted(InvertedValue.Clockwise_Positive);
        spindexerMotor.getConfigurator().apply(spindexerConfig);

        var leaderConfig = new SparkFlexConfig()
            .inverted(true)
            .idleMode(IdleMode.kCoast)
            .smartCurrentLimit(KickerConstants.CURRENT_LIMIT);

        var followerConfig = new SparkFlexConfig()
            .follow(kickerLeader, false)
            .idleMode(IdleMode.kCoast)
            .smartCurrentLimit(KickerConstants.CURRENT_LIMIT);

        kickerLeader.configure(
            leaderConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
        );
        kickerFollower.configure(
            followerConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
        );
    }

    public void feed() {
        kickerLeader.set(KickerConstants.FEED);
        spindexerMotor.setControl(spindexerRequest.withOutput(IndexerConstants.FEED));
    }

    public void clear() {
        kickerLeader.set(KickerConstants.OUTTAKE);
        spindexerMotor.setControl(spindexerRequest.withOutput(0));
    }

    public void outtake() {
        kickerLeader.set(KickerConstants.OUTTAKE);
        spindexerMotor.setControl(spindexerRequest.withOutput(IndexerConstants.OUTTAKE));
    }

    public void stop() {
        kickerLeader.set(0);
        spindexerMotor.setControl(spindexerRequest.withOutput(0));
    }
}
