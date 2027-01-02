package first.team12529.robot.commands;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import java.util.Set;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import first.team12529.robot.Robot;
import first.team12529.robot.mechanisms.Elevator;

public class ScoreOnLevel implements Command {
    private final Robot robot;
    // private final DoubleSupplier velX;
    // private final DoubleSupplier velY;
    private final Supplier<Pose2d> target;
    private final Elevator.Position level;

    public ScoreOnLevel(Robot robot, Elevator.Position level, Supplier<Pose2d> target) {
        this.robot = robot;
        // this.velX = velX;
        // this.velY = velY;
        this.target = target;
        this.level = level;
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of(robot.m_elevator, robot.m_endEffector, robot.m_AlgaePopperArm, robot.m_AlgaePopperSpinner, robot.m_drivetrain);
    }

    @Override
    public String name() {
        return "ScoreOnLevel";
    }
    
    @Override
    public void run(Coroutine coroutine) {
        Trigger elevatorReady = robot.m_elevator.isAtSetpoint(Meters.of(0.025));
        
        Trigger inDistance = new Trigger(() -> robot.m_drivetrain.isInDeadband(target.get().getTranslation(), 0.3, 0.3));

        Trigger isAligned = new Trigger(() -> robot.m_drivetrain.isInDeadband(target.get().getRotation(), new Rotation2d(Degrees.of(5))));

        Trigger allReady = elevatorReady.and(inDistance).and(isAligned);
        
        robot.m_drivetrain.configureRotateGains(8, 0, 0);
        robot.m_drivetrain.configureTranslateGains(8, 0, 0);

        while (true) {
            coroutine.fork(
                robot.m_elevator.goToPosition(level),
                robot.m_drivetrain.trackPose2d(target),
                allReady.getAsBoolean()
                    ? robot.m_endEffector.expel()
                    : robot.m_endEffector.coast()
            );
            coroutine.yield();
        }
    }
}
