package first.team12529.robot.commands;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

import first.team12529.robot.Robot;
import first.team12529.robot.mechanisms.Elevator;

public class ScoreOnLevel implements Command {
    private final Robot robot;
    private final DoubleSupplier velX;
    private final DoubleSupplier velY;
    private final Pose2d pose;
    private final Elevator.Position level;

    public ScoreOnLevel(Robot robot, Elevator.Position level, Pose2d pose, DoubleSupplier velX, DoubleSupplier velY) {
        this.robot = robot;
        this.velX = velX;
        this.velY = velY;
        this.pose = pose;
        this.level = level;
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of(robot.m_elevator, robot.m_endEffector, robot.m_AlgaePopperArm, robot.m_AlgaePopperSpinner, robot.m_drivetrain);
    }

    @Override
    public String name() {
        return "ShootAtTarget";
    }
    
    @Override
    public void run(Coroutine coroutine) {
        Trigger elevatorReady = robot.m_elevator.isAtSetpoint(Meters.of(0.025));
        
        Trigger inDistance = new Trigger(() -> Meters.of(robot.m_drivetrain.getStateCopy().Pose.getTranslation().getDistance(new Translation2d(Meters.of(3), Meters.of(3)))).lt(Meters.of(0.2)));

        Trigger isAligned = new Trigger(() -> robot.m_drivetrain.getStateCopy().Pose.getRotation().getMeasure().isNear(pose.getRotation().getMeasure(), Degrees.of(5)));

        Trigger allReady = elevatorReady.and(inDistance).and(isAligned);

        allReady.whileTrue(robot.m_endEffector.expel());
        allReady.whileFalse(robot.m_endEffector.coast());
        
        while (true) {
            coroutine.fork(
                robot.m_elevator.goToPosition(level)//,
                //robot.m_drivetrain.pointToAngle(null, velX.getAsDouble(), velY.getAsDouble()) //TODO: method that drives&points the drivetrain to a pose, pathplanner on the fly generation??
            );
            coroutine.yield();
        }
    }
}