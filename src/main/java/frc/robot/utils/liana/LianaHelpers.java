package frc.robot.utils.liana;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * NetworkTables helpers for live shooter trim adjustments and match telemetry
 * with Team 2064's Liana operator control board.
 */
public final class LianaHelpers {
    private static final NetworkTableInstance ntInstance = NetworkTableInstance.getDefault();

    private LianaHelpers() {}

    private static NetworkTableEntry getEntry(String key) {
        return ntInstance.getEntry(key);
    }

    public static double getFlywheelAdjustment() {
        return getEntry("/Liana/Flywheel/AngularVelocity").getDouble(0.0);
    }

    public static double getHoodAngleAdjustment() {
        return getEntry("Liana/Hood/Angle").getDouble(0.0);
    }

    public static double getTurretAngleAdjustment() {
        return getEntry("Liana/Turret/Angle").getDouble(0.0);
    }

    public static void updateGameTime() {
        getEntry("/Liana/Robot/GameTime").setDouble(DriverStation.getMatchTime());
    }
}
