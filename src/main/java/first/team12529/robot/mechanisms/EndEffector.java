package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Rotation;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;

import first.team12529.robot.mechanisms.templates.MechanismFlywheelTemplate;

public class EndEffector extends MechanismFlywheelTemplate {
    private final DigitalInput s_coralSwitch = new DigitalInput(5);

    private boolean isCoralLoaded = false;

    public EndEffector() {
        super("EndEffector", 2, 2, 0.04);
        addDevice("EELeft", 1, new CANBus(CANPort.CAN_S1), InvertedValue.CounterClockwise_Positive, ChassisReference.CounterClockwise_Positive);
        addDevice("EERight", 2, new CANBus(CANPort.CAN_S1), InvertedValue.Clockwise_Positive, ChassisReference.Clockwise_Positive);
        setGains(3, 0, 0, 0, 0, 0, 0);
    }

    public Command intake() {
        return run(coroutine -> {
            if (isCoralLoaded) return;

            while (!getCoralSwitch()) {
                coroutine.fork(
                    setMechanismVelocity(() -> RotationsPerSecond.of(2))
                );
                coroutine.yield();
            }
            while (getCoralSwitch()) {
                coroutine.fork(
                    setMechanismVelocity(() -> RotationsPerSecond.of(-1))
                );
                coroutine.yield();
            }
            coroutine.fork(setMechanismVelocity(() -> RotationsPerSecond.of(0)));
            setCoralLoaded(true);
        }).named("EndEffector.intake");
    }
    
    public Command expel() {
        return run(coroutine -> {
            while (true) {
                coroutine.fork(setMechanismVelocity(() -> RotationsPerSecond.of(4)));
                coroutine.yield();
                setCoralLoaded(false);
            }
        }).named("EndEffector.expel");
    }

    public Trigger coralSwitch() {
        return new Trigger(() -> s_coralSwitch.get());
    }
    public boolean getCoralSwitch() {
        return s_coralSwitch.get();
    }

    public void setCoralLoaded(boolean loaded) {
        isCoralLoaded = loaded;
    }

    @Override
    public void periodic() {
        telemetrize();
    }
}
