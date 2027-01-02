// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.team12529.robot;

import com.ctre.phoenix6.swerve.SwerveRequest;

import first.team12529.robot.generated.TunerConstants;
import first.team12529.robot.mechanisms.AlgaePopperArm;
import first.team12529.robot.mechanisms.AlgaePopperSpinner;
import first.team12529.robot.mechanisms.CommandSwerveDrivetrain;
import first.team12529.robot.mechanisms.Elevator;
import first.team12529.robot.mechanisms.EndEffector;
import first.team12529.robot.mechanisms.Led;
import first.team12529.robot.util.CANUtil;
import first.team12529.robot.util.FieldMap;
import first.team12529.robot.util.OperatorConsole;
import first.team12529.robot.vision.Vision;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;

import static org.wpilib.units.Units.*;

public class Robot extends OpModeRobot {
	public CANUtil kCANUtil = CANUtil.getInstance();
	public Led m_led = new Led();
	public OperatorConsole operatorConsole = OperatorConsole.getInstance();
	public FieldMap fieldMap = new FieldMap();
	
	public CommandSwerveDrivetrain m_drivetrain = TunerConstants.createDrivetrain(); //TODO: operator perspective not being applied for some reason???
	public Elevator m_elevator = new Elevator();
	public EndEffector m_endEffector = new EndEffector();
	public AlgaePopperArm m_AlgaePopperArm = new AlgaePopperArm();
	public AlgaePopperSpinner m_AlgaePopperSpinner = new AlgaePopperSpinner();
	public Vision m_vision = new Vision(m_drivetrain::addVisionMeasurement);
	
	private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
	private double MaxAngularRate = RotationsPerSecond.of(Constants.Swerve.kMaxAngularRps).in(RadiansPerSecond); // max angular velocity

	private final SwerveRequest swerveIdle = new SwerveRequest.Idle();
	private final Telemetry logger = new Telemetry(MaxSpeed);

	private Trigger t_enabled = new Trigger(() -> RobotState.isEnabled());
	private Trigger t_estopped = new Trigger(() -> RobotState.isEStopped());
	private Trigger t_dsattached = new Trigger(() -> RobotState.isDSAttached());
	// private Trigger t_rslstate = new Trigger(() -> RobotController.getRSLState()); // culled in commit 1fe4ad6ed64b1745da2ec6f2cee6a3699a4ed2b2
	private Trigger t_brownedout = new Trigger(() -> RobotController.isBrownedOut());
	
	public Robot() {
		m_led.setDefaultCommand(m_led.handleDefault());
		t_dsattached.onTrue(m_led.flasher.startFlashing(Constants.Led.StatusList.DSCONNECTED, 1, 0.75));
        t_dsattached.onFalse(m_led.flasher.startFlashing(Constants.Led.StatusList.DSDISCONNECTED, 1, 0.75));
		t_estopped.onTrue(m_led.estop());

		t_dsattached.whileFalse(
			operatorConsole.report(0)
		);
		RobotModeTriggers.disabled().and(t_estopped.negate()).whileTrue(
			operatorConsole.report(2)
		);
		t_estopped.whileTrue(
			operatorConsole.report(1)
		);
		RobotModeTriggers.autonomous().and(t_enabled).whileTrue(
			operatorConsole.report(3)
		);
		RobotModeTriggers.teleop().and(t_enabled).whileTrue(
			operatorConsole.report(4)
		);

		RobotModeTriggers.disabled().whileTrue(
			m_drivetrain.applyRequest(() -> swerveIdle)  
		);
		
		m_drivetrain.registerTelemetry(logger::telemeterize);
		fieldMap.publishReefPoses();

		// m_flywheel.addDevice("ShooterL", Constants.Hardware.kShooterLId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive, 1);
		// m_flywheel.addDevice("ShooterR", Constants.Hardware.kShooterRId, new CANBus(CANPort.CAN_S0), InvertedValue.CounterClockwise_Positive, 1);
		// m_flywheel.setGains(2, 0, 0, 0, 0);
		// m_shooter.setGains(2, 0, 0, 0, 0);

		// operatorConsole.switch1().onTrue(m_shooter.setMechanismOverridden(() -> operatorConsole.switch1().getAsBoolean()));
        // operatorConsole.switch1().onFalse(m_shooter.setMechanismOverridden(() -> operatorConsole.switch1().getAsBoolean()));

		// operatorConsole.switch2().onTrue(m_elevator.setMechanismOverridden(() -> operatorConsole.switch2().getAsBoolean()));
		// operatorConsole.switch2().onFalse(m_elevator.setMechanismOverridden(() -> operatorConsole.switch2().getAsBoolean()));

		// operatorConsole.switch3().onTrue(m_arm.setMechanismOverridden(() -> operatorConsole.switch3().getAsBoolean()));
		// operatorConsole.switch3().onFalse(m_arm.setMechanismOverridden(() -> operatorConsole.switch3().getAsBoolean()));

		// operatorConsole.switch4().onTrue(m_shooter.setMechanismOverridden(() -> operatorConsole.switch4().getAsBoolean()));
		// operatorConsole.switch4().onFalse(m_shooter.setMechanismOverridden(() -> operatorConsole.switch4().getAsBoolean()));

		// operatorConsole.switch5().onTrue(m_shooter.setMechanismOverridden(() -> operatorConsole.switch5().getAsBoolean()));
		// operatorConsole.switch5().onFalse(m_shooter.setMechanismOverridden(() -> operatorConsole.switch5().getAsBoolean()));
	}

	@Override
	public void robotPeriodic() {
		Scheduler.getDefault().run();
		kCANUtil.periodic();
		m_vision.periodic();
		
		m_elevator.periodic();
		m_AlgaePopperArm.periodic();
		m_AlgaePopperSpinner.periodic();
		m_endEffector.periodic();

		m_led.periodic();
		operatorConsole.periodic();
		org.wpilib.telemetry.Telemetry.log("/Field/RobotPose", m_drivetrain.getPose());
	}

	@Override
	public void simulationPeriodic() {
		m_vision.simulationPeriodic(m_drivetrain.getPose()); //TODO: get pose that is unaffected by vision from drivetrain (or just skip vision processing completely while in sim which is what we're doing rn)
		
		m_elevator.simulationPeriodic();
		m_AlgaePopperArm.simulationPeriodic();
		m_AlgaePopperSpinner.simulationPeriodic();
		m_endEffector.simulationPeriodic();
	}
}
