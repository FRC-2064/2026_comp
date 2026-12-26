package frc.robot.utils;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.generated.TunerConstants;
import frc.robot.utils.ShooterCalc.ShooterSolution;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

/**
 * Robot-wide constants: CANivore bus, drive speed limits, superstructure multipliers,
 * and fixed field shooting presets.
 */
public final class RobotConstants {
    private RobotConstants() {}

    public static final CANBus CANIVORE = new CANBus("Comp");

    public static TelemetryVerbosity getTelemetryVerbosity() {
        return RobotBase.isSimulation() ? TelemetryVerbosity.HIGH : TelemetryVerbosity.LOW;
    }

    public static final double MAX_SPEED = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    public static final double MAX_ROT = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    public static final class SuperstructureConstants {
        private SuperstructureConstants() {}

        public static final Time KICKER_CLEAR_TIMER = Seconds.of(0.25);

        public static final double STOW_SPEED = 1.0;
        public static final double OUTTAKE_SPEED = 1.0;
        public static final double INTAKE_SPEED = 0.75;
    }

    public static final class ShooterSolutions {
        private ShooterSolutions() {}

        public static final ShooterSolution DEPOT = new ShooterSolution(
            Degrees.of(64),
            Degrees.of(10),
            RPM.of(5250)
        );

        public static final ShooterSolution TRENCH_LEFT = new ShooterSolution(
            Degrees.of(180),
            Degrees.of(8),
            RPM.of(5500)
        );

        public static final ShooterSolution TRENCH_RIGHT = new ShooterSolution(
            Degrees.of(0),
            Degrees.of(8),
            RPM.of(5500)
        );

        public static final ShooterSolution TOWER = new ShooterSolution(
            Degrees.of(90),
            Degrees.of(8),
            RPM.of(4550)
        );

        public static final ShooterSolution HUMAN_PLAYER = new ShooterSolution(
            Degrees.of(135),
            Degrees.of(10),
            RPM.of(5250)
        );
    }
}
