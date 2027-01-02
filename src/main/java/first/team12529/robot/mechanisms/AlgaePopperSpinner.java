package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.command3.Command;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.mechanisms.templates.MechanismFlywheelTemplate;

public class AlgaePopperSpinner extends MechanismFlywheelTemplate {
    public AlgaePopperSpinner() {
        super("AlgaePopperSpinner", 1, 2, 0.02);    
        addDevice("AlgaePopperSpinner", 7, new CANBus(CANPort.CAN_S1), InvertedValue.Clockwise_Positive);
        setGains(2, 0, 0, 0, 0, 0, 0);
    }

    public final AngularVelocity popSpeed = RotationsPerSecond.of(3);
    public Command pop() {
        return run(coroutine -> {
            while (true) {
                coroutine.fork(setMechanismVelocity(() -> popSpeed));
                coroutine.yield();
            }
        }).named("AlgaePopperSpinner.pop");
    }

    @Override 
    public void periodic() {
        telemetrize();
    }
}
