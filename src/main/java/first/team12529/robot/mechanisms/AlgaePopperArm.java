package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Degree;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import java.util.HashMap;
import java.util.Map;

import org.wpilib.command3.Command;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.mechanisms.templates.MechanismArmTemplate;

public class AlgaePopperArm extends MechanismArmTemplate {
    public enum Position {
        LOW, HIGH, RETRACTED
    }

    private Map<Position, Angle> positionMap = new HashMap<>();
    
    public AlgaePopperArm() {
        super("AlgaePopperArm", 4, 1, 0.04, 4, Meters.of(0.3), Degrees.of(-90), Degrees.of(10));
        addDevice("AlgaePopper", 5, new CANBus(CANPort.CAN_S1), InvertedValue.CounterClockwise_Positive);
        setGains(2, 0, 0, 0, 0, 0, 0);
        positionMap.put(Position.LOW, Degrees.of(-20));
        positionMap.put(Position.HIGH, Degrees.of(30));
        positionMap.put(Position.RETRACTED, Degrees.of(-80));
    }

    public Command extend(Position position) {
        return run(coroutine -> {
            while (true) {
                coroutine.fork(goToAngle(() -> positionMap.get(position)));
                coroutine.yield();
            }
        }).named("AlgaePopperArm.extend." + position.toString());
    }

    public Command retract() {
        return run(coroutine -> {
            while (true) {
                coroutine.fork(goToAngle(() -> positionMap.get(Position.RETRACTED)));
                coroutine.yield();
            }
        }).named("AlgaePopperArm.retract");
    }

    @Override 
    public void periodic() {
        telemetrize();
    }
}
