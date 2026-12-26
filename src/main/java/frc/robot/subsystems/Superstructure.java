package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.collection.Indexer;
import frc.robot.subsystems.collection.IntakeExtension;
import frc.robot.subsystems.collection.IntakeRollers;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.Turret;
import frc.robot.utils.RobotConstants.SuperstructureConstants;
import frc.robot.utils.ShooterCalc;
import frc.robot.utils.ShooterCalc.ShooterSolution;
import frc.robot.utils.liana.LianaHelpers;

/**
 * Coordinates the intake, spindexer/kicker, turret, hood, and flywheel
 * across idle, intaking, shooting, snowblowing, and outtaking states.
 */
public class Superstructure extends SubsystemBase {
    public enum TurretMode {
        AUTO,
        MANUAL
    }

    public enum ShooterMode {
        AUTO,
        MANUAL
    }

    public enum DesiredState {
        IDLE,
        INTAKE,
        SHOOT,
        SNOWBLOW,
        OUTTAKE
    }

    public enum State {
        IDLING,
        INTAKING,
        SHOOTING_SPINUP,
        SHOOTING_FEED,
        SNOWBLOW_SPINUP,
        SNOWBLOW_FEED,
        OUTTAKING,
        CLEARING_KICKER
    }

    private final IntakeExtension extension;
    private final IntakeRollers rollers;
    private final Indexer indexer;
    private final Hood hood;
    private final Turret turret;
    private final Flywheel flywheel;
    private final ShooterCalc shooterCalc;

    private DesiredState desiredState = DesiredState.IDLE;
    private State currentState = State.IDLING;
    private TurretMode turretMode = TurretMode.AUTO;
    private ShooterMode shooterMode = ShooterMode.AUTO;

    private ShooterSolution manualSolution = new ShooterSolution(
        Degrees.zero(),
        Degrees.zero(),
        RPM.zero()
    );
    private boolean isReadyToShoot = false;
    private double speedMultiplier = 1.0;

    private final Timer kickerClearTimer = new Timer();

    public Superstructure(
        IntakeExtension extension,
        IntakeRollers rollers,
        Indexer indexer,
        Hood hood,
        Turret turret,
        Flywheel flywheel,
        ShooterCalc shooterCalc
    ) {
        this.extension = extension;
        this.rollers = rollers;
        this.indexer = indexer;
        this.hood = hood;
        this.turret = turret;
        this.flywheel = flywheel;
        this.shooterCalc = shooterCalc;
    }

    @Override
    public void periodic() {
        currentState = determineCurrentState();

        ShooterSolution calculatedSolution = shooterCalc.getSelectedSolution();
        ShooterSolution activeShooterSolution =
            shooterMode == ShooterMode.MANUAL ? manualSolution : calculatedSolution;

        updateTurret(calculatedSolution);
        updateMechanisms(activeShooterSolution);
        updateTelemetry();
    }

    private void updateTurret(ShooterSolution calculatedSolution) {
        switch (turretMode) {
            case MANUAL:
                turret.setTargetAngle(manualSolution.turretAngle());
                break;
            case AUTO:
                turret.setTargetAngle(calculatedSolution.turretAngle());
                break;
        }
    }

    private void updateMechanisms(ShooterSolution solution) {
        switch (currentState) {
            case IDLING:
                idling();
                break;
            case INTAKING:
                intake();
                break;
            case OUTTAKING:
                outtake();
                break;
            case SNOWBLOW_SPINUP:
            case SHOOTING_SPINUP:
                spinup(solution);
                break;
            case SHOOTING_FEED:
                shoot(solution);
                break;
            case SNOWBLOW_FEED:
                snowblow(solution);
                break;
            case CLEARING_KICKER:
                clearKicker();
                break;
        }
    }

    private void idling() {
        speedMultiplier = SuperstructureConstants.STOW_SPEED;
        isReadyToShoot = false;
        rollers.stop();
        indexer.stop();
        flywheel.stop();
        hood.down();
    }

    private void intake() {
        speedMultiplier = SuperstructureConstants.INTAKE_SPEED;
        extension.extend();
        rollers.intake();
        indexer.stop();
        flywheel.stop();
        hood.down();
    }

    private void outtake() {
        speedMultiplier = SuperstructureConstants.OUTTAKE_SPEED;
        extension.extend();
        rollers.outtake();
        indexer.outtake();
        flywheel.stop();
        hood.down();
    }

    private void clearKicker() {
        indexer.clear();
    }

    private void spinup(ShooterSolution solution) {
        hood.setTargetAngle(solution.hoodAngle());
        flywheel.setTargetSpeed(solution.flywheelVelocity());
        indexer.stop();

        isReadyToShoot = flywheel.isUpToSpeed() && hood.atPosition() && turret.atPosition();
    }

    private void shoot(ShooterSolution solution) {
        flywheel.setTargetSpeed(solution.flywheelVelocity());
        hood.setTargetAngle(solution.hoodAngle());
        extension.stow();
        rollers.intake();
        indexer.feed();
    }

    private void snowblow(ShooterSolution solution) {
        flywheel.setTargetSpeed(solution.flywheelVelocity());
        hood.setTargetAngle(solution.hoodAngle());
        extension.extend();
        rollers.intake();
        indexer.feed();
    }

    private State determineCurrentState() {
        switch (desiredState) {
            case INTAKE:
                return State.INTAKING;
            case OUTTAKE:
                return State.OUTTAKING;
            case SHOOT:
                return isReadyToShoot ? State.SHOOTING_FEED : State.SHOOTING_SPINUP;
            case SNOWBLOW:
                return isReadyToShoot ? State.SNOWBLOW_FEED : State.SNOWBLOW_SPINUP;
            case IDLE:
            default:
                return resolveIdleState();
        }
    }

    private State resolveIdleState() {
        if (isFeeding(currentState)) {
            kickerClearTimer.restart();
            return State.CLEARING_KICKER;
        }

        if (currentState == State.CLEARING_KICKER) {
            if (!kickerClearTimer.hasElapsed(SuperstructureConstants.KICKER_CLEAR_TIMER)) {
                return State.CLEARING_KICKER;
            }
            kickerClearTimer.stop();
            kickerClearTimer.reset();
        }

        return State.IDLING;
    }

    // Getters

    public boolean isFeeding(State state) {
        return state == State.SHOOTING_FEED || state == State.SNOWBLOW_FEED;
    }

    public boolean isFeeding() {
        return isFeeding(currentState);
    }

    public boolean isReadyToShoot() {
        return isReadyToShoot;
    }

    public DesiredState getDesiredState() {
        return desiredState;
    }

    public State getState() {
        return currentState;
    }

    public TurretMode getTurretMode() {
        return turretMode;
    }

    public ShooterMode getShooterMode() {
        return shooterMode;
    }

    public double getSpeedMultiplier() {
        return speedMultiplier;
    }

    // Setters

    public void setDesiredState(DesiredState state) {
        this.desiredState = state;
    }

    public void toggleTurretMode() {
        turretMode = turretMode == TurretMode.AUTO ? TurretMode.MANUAL : TurretMode.AUTO;
    }

    public void toggleShooterMode() {
        shooterMode = shooterMode == ShooterMode.AUTO ? ShooterMode.MANUAL : ShooterMode.AUTO;
    }

    public void setManualSolution(ShooterSolution solution) {
        this.manualSolution = solution;
        this.shooterMode = ShooterMode.MANUAL;
    }

    public void stowIntake() {
        extension.stow();
    }

    private void updateTelemetry() {
        SmartDashboard.putString("Superstructure/DesiredState", desiredState.name());
        SmartDashboard.putString("Superstructure/CurrentState", currentState.name());
        SmartDashboard.putBoolean("Superstructure/ReadyToShoot", isReadyToShoot);
        SmartDashboard.putBoolean("Superstructure/FlywheelReady", flywheel.isUpToSpeed());
        SmartDashboard.putBoolean("Superstructure/HoodReady", hood.atPosition());
        SmartDashboard.putBoolean("Superstructure/TurretReady", turret.atPosition());
        SmartDashboard.putString("Superstructure/TurretMode", turretMode.name());
        SmartDashboard.putString("Superstructure/ShooterMode", shooterMode.name());
        SmartDashboard.putNumber(
            "Superstructure/TurretManualAngle",
            manualSolution.turretAngle().in(Degrees)
        );

        LianaHelpers.updateGameTime();
    }
}
