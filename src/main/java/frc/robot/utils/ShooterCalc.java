package frc.robot.utils;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterConstants.TurretConstants;
import frc.robot.utils.FieldConstants.Hub;
import frc.robot.utils.FieldConstants.LinesVertical;
import frc.robot.utils.FieldConstants.Tower;
import frc.robot.utils.liana.LianaHelpers;

/**
 * Computes turret angle, hood angle, and flywheel RPM from the robot's field pose,
 * interpolating empirical shot distances and applying live Liana trim adjustments.
 */
public class ShooterCalc {
    private static final double LATENCY_SECONDS = 0.06;
    private static final double ROBOT_HALF_SIZE_METERS = Inches.of(13.75).in(Meters);

    public record FullShooterParams(double rpm, double hood, double tof) {
        public static FullShooterParams interpolate(
            FullShooterParams start,
            FullShooterParams end,
            double t
        ) {
            return new FullShooterParams(
                MathUtil.interpolate(start.rpm, end.rpm, t),
                MathUtil.interpolate(start.hood, end.hood, t),
                MathUtil.interpolate(start.tof, end.tof, t)
            );
        }
    }

    public record ShooterSolution(
        Angle turretAngle,
        Angle hoodAngle,
        AngularVelocity flywheelVelocity
    ) {}

    private static final InterpolatingTreeMap<Double, FullShooterParams> SHOOTER_MAP =
        new InterpolatingTreeMap<>(
            InverseInterpolator.forDouble(),
            FullShooterParams::interpolate
        );

    static {
        // Empirical competition lookup table (distance in meters -> RPM, hood deg, time-of-flight s).
        // Time-of-flight remained 0.0 during competition (lookahead loop ready once TOF is calibrated).
        add(3.15, 4500, 8, 0.0);
        add(3.39, 5000, 8, 0.0);
        add(4.37, 5250, 10, 0.0);
    }

    private static void add(double distMeters, double rpm, double hoodDeg, double tofSeconds) {
        SHOOTER_MAP.put(distMeters, new FullShooterParams(rpm, hoodDeg, tofSeconds));
    }

    private final CommandSwerveDrivetrain drive;

    private final StructPublisher<Translation2d> targetPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("ShooterCalc/Target", Translation2d.struct)
            .publish();
    private final StructPublisher<Translation2d> targetShotPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("ShooterCalc/TargetShot", Translation2d.struct)
            .publish();
    private final StructPublisher<Translation2d> turretPosPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("ShooterCalc/TurretPos", Translation2d.struct)
            .publish();
    private final StructPublisher<Translation2d> lookaheadPosPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("ShooterCalc/LookaheadPos", Translation2d.struct)
            .publish();
    private final StructPublisher<Transform3d> turretTransformPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("shootercalc/turretLoc", Transform3d.struct)
            .publish();

    public ShooterCalc(CommandSwerveDrivetrain drive) {
        this.drive = drive;
        turretTransformPublisher.set(ShooterConstants.ROBOT_CENTER_TO_SHOOTER);
    }

    public ShooterSolution getSelectedSolution() {
        var state = drive.getState();
        Pose2d pose = state.Pose;

        var turretZeroInFieldFrame = pose.getRotation().plus(
            new Rotation2d(ShooterConstants.ROBOT_CENTER_TO_SHOOTER.getRotation().getZ())
        );

        var turretMountOffset = ShooterConstants.ROBOT_CENTER_TO_SHOOTER
            .getTranslation()
            .toTranslation2d()
            .rotateBy(pose.getRotation());

        double omega = state.Speeds.omegaRadiansPerSecond;
        double tanVelX = -omega * ShooterConstants.ROBOT_CENTER_TO_SHOOTER.getTranslation().getY();
        double tanVelY = omega * ShooterConstants.ROBOT_CENTER_TO_SHOOTER.getTranslation().getX();

        Translation2d robotRelativeTurretVel = new Translation2d(
            state.Speeds.vxMetersPerSecond + tanVelX,
            state.Speeds.vyMetersPerSecond + tanVelY
        );

        double speed = Math.hypot(
            state.Speeds.vxMetersPerSecond,
            state.Speeds.vyMetersPerSecond
        );
        Translation2d robotVel = speed > 0.05
            ? robotRelativeTurretVel.rotateBy(pose.getRotation())
            : Translation2d.kZero;

        Translation2d latencyOffset = robotVel.times(LATENCY_SECONDS);
        Translation2d turretPos = pose.getTranslation()
            .plus(turretMountOffset)
            .plus(latencyOffset);

        Translation2d target = getTarget(pose);
        Translation2d lookaheadPos = turretPos;
        double lookaheadDist = target.getDistance(turretPos);

        for (int i = 0; i < 20; i++) {
            double tof = SHOOTER_MAP.get(lookaheadDist).tof();
            lookaheadPos = turretPos.plus(robotVel.times(tof));
            lookaheadDist = target.getDistance(lookaheadPos);
        }

        Translation2d toGoal = target.minus(lookaheadPos);
        Rotation2d turretAngle = toGoal.getAngle().minus(turretZeroInFieldFrame);

        FullShooterParams params = SHOOTER_MAP.get(lookaheadDist);

        targetShotPublisher.set(toGoal);
        turretPosPublisher.set(turretPos);
        lookaheadPosPublisher.set(lookaheadPos);

        return new ShooterSolution(
            Degrees.of(
                MathUtil.clamp(
                    turretAngle.getDegrees() + LianaHelpers.getTurretAngleAdjustment(),
                    TurretConstants.MIN_ANGLE.in(Degrees),
                    TurretConstants.MAX_ANGLE.in(Degrees)
                )
            ),
            Degrees.of(params.hood() + LianaHelpers.getHoodAngleAdjustment()),
            RPM.of(params.rpm() + LianaHelpers.getFlywheelAdjustment())
        );
    }

    /**
     * Aims at the Alliance Hub when inside the alliance zone, or passes toward the Tower face
     * from the neutral zone.
     */
    private Translation2d getTarget(Pose2d pose) {
        Pose2d logicalPose = AllianceFlip.apply(pose);

        double bumperOffset =
            ROBOT_HALF_SIZE_METERS * Math.abs(logicalPose.getRotation().getCos())
                + ROBOT_HALF_SIZE_METERS * Math.abs(logicalPose.getRotation().getSin());
        double minX = logicalPose.getX() - bumperOffset;

        Translation2d targetLogical = minX < LinesVertical.allianceZone
            ? Hub.innerCenterPoint.toTranslation2d()
            : new Translation2d(Tower.frontFaceX, logicalPose.getY());

        Translation2d fieldTarget = AllianceFlip.apply(targetLogical);
        targetPublisher.set(fieldTarget);
        return fieldTarget;
    }
}
