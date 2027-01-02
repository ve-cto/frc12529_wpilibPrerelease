package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import java.util.HashMap;
import java.util.Map;

import org.wpilib.command3.Command;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Distance;

import com.ctre.phoenix6.CANBus;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.Constants;
import first.team12529.robot.mechanisms.templates.MechanismElevatorTemplate;

public class Elevator extends MechanismElevatorTemplate {
    public enum Position {
        STOW, L1, L2, L3, L4
    }

    public static Map<Position, Distance> positionMap = new HashMap<>();

    public Elevator() {
        super("Elevator", Constants.Hardware.kElevatorEndstopId, 2, Kilograms.of(5), Inches.of(2), Meters.of(0), Inches.of(75), 8); // 1:8 gearing
        addDevice("Elevator1", Constants.Hardware.kElevatorLId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive, ChassisReference.Clockwise_Positive);
        addDevice("Elevator2", Constants.Hardware.kElevatorRId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive, ChassisReference.Clockwise_Positive);
        setGains(4.8, 0, 0.1, 0.3, 0.25, 0.12, 0.01);
        setMotionMagic(80, 160, 1600);
    
        // left, right:
        // cc, cw working
        // cc, cc working,
        // cw, cc not working
        // cw, cw not working

        positionMap.put(Position.STOW, Meters.of(0));
        positionMap.put(Position.L1, Inches.of(18));
        positionMap.put(Position.L2, Inches.of(32));
        positionMap.put(Position.L3, Inches.of(48));
        positionMap.put(Position.L4, Inches.of(72));
    }

    public Command goToPosition(Position position) {
        return run(coroutine -> {
            while (true) {
                coroutine.fork(goToHeight(positionMap.get(position)));
                coroutine.yield();
            }
        }).named("Elevator.goToPosition");
    }

    @Override
    public void periodic() {
        telemetrize();
    }
}
