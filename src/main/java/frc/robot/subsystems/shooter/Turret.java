package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.ShooterConstants.TurretConstants;
import frc.robot.utils.RobotConstants;
import yams.mechanisms.config.PivotConfig;
import yams.mechanisms.positional.Pivot;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.remote.TalonFXWrapper;
import yams.units.EasyCRT;
import yams.units.EasyCRTConfig;

/**
 * Turret pivot driven by a Kraken X44 with dual-ratio (13T / 14T) CANcoders
 * resolved on startup via Chinese Remainder Theorem (EasyCRT).
 */
public class Turret extends SubsystemBase {
    private final TalonFX turretMotor = new TalonFX(TurretConstants.MOTOR_ID);
    private final CANcoder throughBoreSmall = new CANcoder(TurretConstants.ENCODER_13_ID);
    private final CANcoder throughBoreLarge = new CANcoder(TurretConstants.ENCODER_14_ID);

    private final EasyCRTConfig easyCRTConfig = new EasyCRTConfig(
        throughBoreSmall.getAbsolutePosition().asSupplier(),
        throughBoreLarge.getAbsolutePosition().asSupplier()
    )
        .withCommonDriveGear(1.0, 80, 13, 14)
        .withMechanismRange(TurretConstants.MIN_ANGLE, TurretConstants.MAX_ANGLE)
        .withAbsoluteEncoderOffsets(
            TurretConstants.ENCODER_13_OFFSET,
            TurretConstants.ENCODER_14_OFFSET
        )
        .withMatchTolerance(Rotations.of(0.06))
        .withAbsoluteEncoderInversions(true, true);

    private final EasyCRT crtSolver = new EasyCRT(easyCRTConfig);

    private final SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withClosedLoopController(
            TurretConstants.kP,
            TurretConstants.kI,
            TurretConstants.kD,
            TurretConstants.MAX_VEL,
            TurretConstants.MAX_ACCEL
        )
        .withGearing(TurretConstants.GEARING)
        .withIdleMode(MotorMode.BRAKE)
        .withStatorCurrentLimit(TurretConstants.STATOR_LIMIT)
        .withTelemetry("TurretMotor", RobotConstants.getTelemetryVerbosity());

    private final SmartMotorController motor = new TalonFXWrapper(
        turretMotor,
        TurretConstants.MOTOR_TYPE,
        motorConfig
    );

    private final PivotConfig turretConfig = new PivotConfig(motor)
        .withStartingPosition(TurretConstants.STARTING_POS)
        .withHardLimit(TurretConstants.MIN_ANGLE, TurretConstants.MAX_ANGLE)
        .withSoftLimits(TurretConstants.SOFT_MIN_ANGLE, TurretConstants.SOFT_MAX_ANGLE)
        .withTelemetry("Turret", RobotConstants.getTelemetryVerbosity())
        .withMOI(TurretConstants.LENGTH, TurretConstants.WEIGHT);

    private final Pivot turret = new Pivot(turretConfig);

    private Angle targetAngle = Degrees.zero();

    public Turret() {
        crtSolver.getAngleOptional().ifPresent(motor::setEncoderPosition);
        setDefaultCommand(turret.setAngle(() -> this.targetAngle));
    }

    public void setTargetAngle(Angle angle) {
        this.targetAngle = angle;
    }

    public Angle getTargetAngle() {
        return targetAngle;
    }

    public Angle getCurrentAngle() {
        return turret.getAngle();
    }

    public boolean atPosition() {
        return turret.isNear(targetAngle, TurretConstants.TOLERANCE).getAsBoolean();
    }

    public void zero() {
        motor.setEncoderPosition(Degrees.zero());
    }

    @Override
    public void periodic() {
        turret.updateTelemetry();
        SmartDashboard.putNumber("turret/angle", turret.getAngle().in(Degrees));
        SmartDashboard.putString("turret/status", crtSolver.getLastStatus().toString());
    }

    @Override
    public void simulationPeriodic() {
        turret.simIterate();
    }
}
