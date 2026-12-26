package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.commands.BasicCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.collection.Indexer;
import frc.robot.subsystems.collection.IntakeExtension;
import frc.robot.subsystems.collection.IntakeRollers;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.drive.vision.Vision;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.Turret;
import frc.robot.utils.RobotConstants;
import frc.robot.utils.ShooterCalc;

/**
 * Wires together all subsystems, vision, PathPlanner named commands,
 * autonomous chooser, and driver/operator Xbox controller bindings.
 */
public class RobotContainer {
    // Controllers
    private final CommandXboxController driverXbox = new CommandXboxController(0);
    private final CommandXboxController operatorXbox = new CommandXboxController(1);

    // Subsystems
    private final Turret turret = new Turret();
    private final Hood hood = new Hood();
    private final Flywheel flywheel = new Flywheel();
    private final IntakeExtension extension = new IntakeExtension();
    private final IntakeRollers rollers = new IntakeRollers();
    private final Indexer indexer = new Indexer();
    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    // Utilities (Vision registers itself with CommandScheduler for periodic AprilTag fusion)
    private final ShooterCalc shooterCalc = new ShooterCalc(drivetrain);
    @SuppressWarnings("unused")
    private final Vision vision = new Vision(drivetrain);
    private final SendableChooser<Command> autoChooser;

    // Superstructure & commands
    private final Superstructure superstructure = new Superstructure(
        extension,
        rollers,
        indexer,
        hood,
        turret,
        flywheel,
        shooterCalc
    );
    private final BasicCommands commands = new BasicCommands(
        superstructure,
        drivetrain,
        driverXbox
    );
    private final Telemetry logger = new Telemetry(RobotConstants.MAX_SPEED);

    public RobotContainer() {
        commands.auto.registerAll();
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);
        configureBindings();
    }

    private void configureBindings() {
        // Driver inputs (port 0)
        final var driverLT = driverXbox.leftTrigger().debounce(0.25);  // Intake
        final var driverRT = driverXbox.rightTrigger().debounce(0.25); // Shoot
        final var driverLB = driverXbox.leftBumper();                  // Outtake
        final var driverA = driverXbox.a();                            // Stow intake
        final var driverX = driverXbox.x();                            // X-lock swerve

        driverLT.and(driverRT).whileTrue(commands.teleop.snowblow);
        driverLT.and(driverRT.negate()).whileTrue(commands.teleop.intake);
        driverRT.and(driverLT.negate()).whileTrue(commands.teleop.shoot);

        driverLB.whileTrue(commands.teleop.outtake);
        driverA.onTrue(commands.teleop.stowIntake);
        driverX.whileTrue(commands.teleop.lockDrive);

        // Operator manual shot presets & mode toggles (port 1)
        operatorXbox.a().onTrue(commands.teleop.tower);
        operatorXbox.b().onTrue(commands.teleop.humanPlayer);
        operatorXbox.x().onTrue(commands.teleop.depot);
        operatorXbox.y().onTrue(commands.teleop.toggleTurretMode);
        operatorXbox.leftBumper().onTrue(commands.teleop.leftTrench);
        operatorXbox.rightBumper().onTrue(commands.teleop.rightTrench);
        operatorXbox.leftTrigger().debounce(0.25).onTrue(commands.teleop.toggleShooterMode);

        // Default commands & telemetry
        superstructure.setDefaultCommand(commands.teleop.idle);
        drivetrain.setDefaultCommand(commands.teleop.fieldCentricDrive);
        RobotModeTriggers.disabled().whileTrue(commands.teleop.disabledIdle);
        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
