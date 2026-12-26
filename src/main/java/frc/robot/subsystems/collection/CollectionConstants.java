package frc.robot.subsystems.collection;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;

/**
 * Hardware IDs, gearing, speeds, and current limits for intake and indexing mechanisms.
 */
public final class CollectionConstants {
    private CollectionConstants() {}

    public static final class IntakeRollerConstants {
        private IntakeRollerConstants() {}

        public static final int ROLLER_ID = 33;

        public static final double INTAKE = 0.65;
        public static final double OUTTAKE = -0.25;
        public static final Current STATOR_LIMIT = Amps.of(60);
        public static final Current SUPPLY_LIMIT = Amps.of(40);
    }

    public static final class IntakeConstants {
        private IntakeConstants() {}

        public static final int EXTEND_ID = 32;

        // 12:1 reduction driving a 14T @ 10DP pinion (1.4 in pitch diameter, ~4.40 in/rot)
        public static final double RACK_GEARING = 12.0;

        public static final Angle STOW = Rotations.zero();
        public static final Angle INTAKE = Rotations.of(0.93);

        // Motion Magic gains
        public static final double P = 100.0;
        public static final double I = 0.0;
        public static final double D = 0.0;

        public static final AngularVelocity MM_CRUISE_VEL = RotationsPerSecond.of(1);
        public static final AngularAcceleration MM_ACCEL = RotationsPerSecondPerSecond.of(2);

        public static final Current STATOR_LIMIT = Amps.of(50);
        public static final Current SUPPLY_LIMIT = Amps.of(40);
    }

    public static final class IndexerConstants {
        private IndexerConstants() {}

        public static final int MOTOR_ID = 44;

        public static final double FEED = 0.25;
        public static final double OUTTAKE = -0.25;
        public static final Current STATOR_LIMIT = Amps.of(35);
    }

    public static final class KickerConstants {
        private KickerConstants() {}

        public static final int KICKER_LEADER_ID = 45;
        public static final int KICKER_FOLLOWER_ID = 46;

        public static final double FEED = 0.35;
        public static final double OUTTAKE = -0.25;
        public static final int CURRENT_LIMIT = 35;
    }
}
