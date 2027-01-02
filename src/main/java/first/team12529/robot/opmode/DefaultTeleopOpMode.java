package first.team12529.robot.opmode;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import first.team12529.robot.Constants;
import first.team12529.robot.Robot;
import first.team12529.robot.commands.ScoreOnLevel;
import first.team12529.robot.generated.TunerConstants;
import first.team12529.robot.mechanisms.Elevator;
import first.team12529.robot.mechanisms.Elevator.Position;

import com.ctre.phoenix6.swerve.SwerveRequest;

import static org.wpilib.units.Units.*;

@Teleop
public class DefaultTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private CommandXboxController primaryJoystick = new CommandXboxController(Constants.Controller.kDriverControllerPort);

    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(Constants.Swerve.kMaxAngularRps).in(RadiansPerSecond); // max angular velocity
    
    private final SwerveRequest.FieldCentric driveFieldCentric = new SwerveRequest.FieldCentric()
        .withDeadband(MaxSpeed * Constants.Swerve.kDeadbandFraction)
        .withRotationalDeadband(MaxAngularRate * Constants.Swerve.kDeadbandFraction) // Add a 10% deadband
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    
    private AngularVelocity kTestVel = RotationsPerSecond.of(10);

    private ScoreOnLevel scoreOnL1;
    private ScoreOnLevel scoreOnL2;
    private ScoreOnLevel scoreOnL3;
    private ScoreOnLevel scoreOnL4;

    public DefaultTeleopOpMode(Robot robot) {
        this.robot = robot;

        robot.m_drivetrain.setDefaultCommand(robot.m_drivetrain.applyRequest(() ->
            driveFieldCentric.withVelocityX(-primaryJoystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                .withVelocityY(-primaryJoystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                .withRotationalRate(-primaryJoystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
        ));        

        scoreOnL1 = new ScoreOnLevel(
            robot, 
            Elevator.Position.L1,
            new Pose2d(new Translation2d(1, 1), new Rotation2d()), 
            () -> -primaryJoystick.getLeftY(), 
            () -> primaryJoystick.getLeftX()
        );
        
        robot.m_elevator.setDefaultCommand(robot.m_elevator.goToPosition(Position.STOW));

        primaryJoystick.a().whileTrue(scoreOnL1);
    }

    @Override
    public void periodic() {}
}