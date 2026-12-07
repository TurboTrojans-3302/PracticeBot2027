package first.robot.mechanisms;

import static org.wpilib.units.Units.Milliseconds;

import java.io.File;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Filesystem;
import org.wpilib.units.measure.Time;
import swervelib.commands3.SwerveParser;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class SwerveDriveMechanism implements Mechanism
{

  /** How much time each simIterate() simulates. The robot steps the simulation this often. */
  public static final Time SIMULATION_PERIOD = Milliseconds.of(1);

  private final SwerveDrive drive;

  public SwerveDriveMechanism()
  {
    var cfg = new SwerveDriveConfig()
        .withStartingPose(new Pose2d(3, 3, Rotation2d.ZERO))
        .withMechanism(this)
        // Live tuning (steps 5 and 7) needs both drive-to-pose controllers.
        .withTranslationController(new PIDController(4, 0, 0))
        .withRotationController(new PIDController(3, 0, 0))
        .withTelemetry("swerve", TelemetryVerbosity.HIGH);

    // Every drive and azimuth motor's config starts from a copy of this one, then YAGSL applies the JSON on top.
    var motorConfig = new SmartMotorControllerConfig(this).withSimulationPeriod(SIMULATION_PERIOD);
    drive = SwerveParser.createSwerveDrive(new File(Filesystem.getDeployDirectory(), "swerve/base"), cfg,
                                           motorConfig);
  }

  /** The underlying YAMS SwerveDrive, used to build a SwerveInputStream. */
  public SwerveDrive getDrive()
  {
    return drive;
  }

  /** Drive with field relative ChassisVelocities. */
  public void drive(ChassisVelocities velocity)
  {
    drive.setFieldRelativeChassisSpeeds(velocity);
  }

  /** Zero the odometry heading. Bind this to a button combo for field recovery. */
  public Command zeroOdometryHeading()
  {
    return run(coroutine -> drive.zeroOdometryHeading()).named("Zero Odometry Heading");
  }

  /** Call every loop. Commands v3 mechanisms have no periodic() hook of their own. */
  public void periodic()
  {
    drive.updateTelemetry();
  }

  /** Call every SIMULATION_PERIOD in simulation. */
  public void simIterate()
  {
    drive.simIterate();
  }
}