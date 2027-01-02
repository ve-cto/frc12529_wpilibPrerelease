// MIT License
//
// Copyright (c) 2026 - FRC 12529 (Lucas Fletcher)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

package first.team12529.robot.mechanisms.templates;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.util.CANUtil;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

public abstract class MechanismFlywheelTemplate extends TalonFXMechanismTemplate {
    // private final CANUtil kCANUtil = CANUtil.getInstance();
    // private final BetterAlerts bAlerts = BetterAlerts.getInstance();

    private final FlywheelSim fwsim;

    private final VelocityVoltage c_velocityVoltage = new VelocityVoltage(0).withSlot(0);
    private final CoastOut c_coastOut = new CoastOut();

    private AngularVelocity mechanismVelocitySetpoint = RotationsPerSecond.of(0);

    private LinearFilter mechanismVelocityFilter = LinearFilter.movingAverage(5);
    private AngularVelocity mechanismVelocityFilteredValue = RotationsPerSecond.of(0);

    private final double ratio;
    private final double inertia;
    private final int numMotors;

    private final TunableDouble tunablekP;
    private final TunableDouble tunablekI;
    private final TunableDouble tunablekD;
    private final TunableDouble tunablekS;
    private final TunableDouble tunablekV;
    private final TunableBoolean tunableApplyGains;
    
    protected MechanismFlywheelTemplate(String name, int numMotors, double ratio, double J) {
        super(name);
        this.numMotors = numMotors;
        this.ratio = ratio;
        this.inertia = J;
        if (RobotBase.isSimulation()) {
            DCMotor motorModel = DCMotor.getKrakenX60(numMotors);
            this.fwsim = new FlywheelSim(
                Models.angularVelocityFromPhysicalConstants(motorModel, inertia, ratio),
                motorModel
            );
        } else {
            this.fwsim = null;
        }
        tunablekP = Tunables.addDouble(name + "/kP", 0.0);
        tunablekI = Tunables.addDouble(name + "/kI", 0.0);
        tunablekD = Tunables.addDouble(name + "/kD", 0.0);
        tunablekS = Tunables.addDouble(name + "/kS", 0.0);
        tunablekV = Tunables.addDouble(name + "/kV", 0.0);
        tunableApplyGains = Tunables.addBoolean(name + "/Apply Gains", false);
    }

    /**
     * Create a new TalonFX object into this Mechanism with given information.
     * @param name Readable device name 
     * @param deviceId CAN ID of device on local bus
     * @param bus CANBus object that device is present on
     * @param invert InvertedValue of the rotational invert of the device
     * @implNote For devices used in simulation that may be mirrored, consider using the other method.
     * @return Registration ID of the device.
     */
    protected int addDevice(String name, int deviceId, CANBus bus, InvertedValue invert) {
        return addDevice(name, deviceId, bus, invert, ChassisReference.CounterClockwise_Positive);
    }

    /**
     * Create a new TalonFX object into this Mechanism with given information.
     * @param name Readable device name 
     * @param deviceId CAN ID of device on local bus
     * @param bus CANBus object that device is present on
     * @param invert InvertedValue of the rotational invert of the device
     * @param simOrientation Mounting orientation of the device for simulation, has no physical effect.
     * @return Registration ID of the device.
     */
    protected int addDevice(String name, int deviceId, CANBus bus, InvertedValue invert, ChassisReference simOrientation) {
        int id = devices.size();
        TalonFX device = new TalonFX(deviceId, bus);
        MotorOutputConfigs mconfig = new MotorOutputConfigs().withInverted(invert);
        FeedbackConfigs fconfig = new FeedbackConfigs().withSensorToMechanismRatio(ratio).withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor);

        deviceEntry entry = new deviceEntry(name, device, new TalonFXConfiguration().withMotorOutput(mconfig).withFeedback(fconfig));
        device.getConfigurator().apply(entry.config());

        devices.add(entry);
        setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekS.get(), tunablekV.get(), 0.0, 0.0);

        if (RobotBase.isSimulation()) {
            registerSimDevice(device, simOrientation);
        }
        kCANUtil.registerDevice(name, deviceId, bus, CANUtil.DeviceType.TalonFX, entry.device());
        return id;
    }

    /**
     * Command a voltage output of all motors in this mechanism.
     * @param volt Voltage output.
     */
    public void setAllVoltage(Voltage volt) {
        if (isMechanismOverridden()) return;
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device().setVoltage(volt);
            }
        }
    }

    /**
     * Command a voltage output of all motors in this mechanism.
     * @param volt Voltage output as a supplier.
     */
    public Command setAllVoltage(Supplier<Voltage> volt) {
        return run(coroutine -> {
            setAllVoltage(volt.get());
        }).named(String.format("%s.setAllVoltage", name));
    }

    /**
     * Command a throttle output of all motors in this mechanism.
     * @param throttle Throttle output in the range of -1 to 1.
     */
    public void setAllThrottle(double throttle) {
        if (isMechanismOverridden()) return;
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device().setThrottle(throttle);
            }
        }
    }

    /**
     * Command a throttle output of all motors in this mechanism.
     * @param throttle Throttle output in the range of -1 to 1 as a DoubleSupplier.
     */
    public Command setAllThrottle(DoubleSupplier throttle) {
        return run(coroutine -> {
            setAllThrottle(throttle.getAsDouble());
        }).named(String.format("%s.setAllThrottle", name));
    }

    /**
     * Command a velocity setpoint of the mechanism relative to 0, where +ve is clockwise.
     * @param velocity Velocity setpoint relative to 0.
     * @return Repeating command.
     */
    public Command setMechanismVelocity(Supplier<AngularVelocity> velocity) {
        return run(coroutine -> {
            while (true) {
                _setMechanismVelocity(velocity.get());
                // bAlerts.setAlertContents(alertMechanismVelocityId, velocity.get().toLongString());
                coroutine.yield();
            }
        }).named(String.format("%s.setMechanismVelocity", name));
    }

    /**
     * Command the mechanism to CoastOut, removing all power and restrictions to the motors.
     * @return Repeating command.
     */
    public Command coast() {
        return run(coroutine -> {
            mechanismVelocitySetpoint = RotationsPerSecond.of(0);
            while (true) {
                synchronized (devices) {
                    for (deviceEntry device : devices) {
                        device.device().setControl(c_coastOut);
                    }
                }
                coroutine.yield();
            }
        }).named(name + ".coast");
    }

    /**
     * Get the unfiltered velocity of the mechanism.
     * @return AngularVelocity of unfiltered mechanism velocity.
     */
    public AngularVelocity getUnfilteredMechanismVelocity() {
        if (!exists(0)) return RotationsPerSecond.of(0);
        AngularVelocity sum = RotationsPerSecond.of(0);
        for (deviceEntry device : devices) {
            sum = sum.plus(device.device().getVelocity().getValue());
        }
        return sum.div(numMotors);
    }

    /**
     * Get the filtered velocity of the mechanism.
     * @return AngularVelocity of the filtered mechanism velocity.
     */
    public AngularVelocity getMechanismVelocity() {
        return mechanismVelocityFilteredValue;
    }

    /**
     * Get the velocity setpoint of the mechanism.
     * @return AngularVelocity of the mechanism's setpoint.
     */
    public AngularVelocity getVelocitySetpoint() {
        return mechanismVelocitySetpoint;
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Angle tolerance in both the positive and negative direction.
     * @return Boolean object of whether the mechanism's angle is within tolerance.
     */
    public Trigger isAtSetpoint(AngularVelocity tolerance) {
        return new Trigger(() -> getMechanismVelocity().isNear(getVelocitySetpoint(), tolerance));
    }

    // private boolean _isAtSetpoint(AngularVelocity tolerance) {
    //     AngularVelocity t = RotationsPerSecond.of(0);
    //     synchronized (devices) {
    //         for (deviceEntry entry : devices) {
    //             t = t.plus(entry.device().getVelocity().getValue());
    //         }
    //     }
    //     t = t.div(numMotors);

    //     return t.isNear(getVelocitySetpoint(), tolerance);
    // }

    /**
     * Publish statistics to NetworkTables. 
     * Required to run periodically as debouncing and averaging logic is included in this loop.
     */
    public void telemetrize() {
        mechanismVelocityFilteredValue = RotationsPerSecond.of(mechanismVelocityFilter.calculate(getUnfilteredMechanismVelocity().in(RotationsPerSecond)));

        if (tunableApplyGains.getAsBoolean()) {
            tunableApplyGains.set(false);
            setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), 0.0, tunablekS.get(), tunablekV.get(), 0.0);
        }
        
        Telemetry.log(String.format("%s/mechanismVelocityFiltered", name), mechanismVelocityFilteredValue.in(RotationsPerSecond));
        Telemetry.log(String.format("%s/mechanismVelocitySetpoint", name), mechanismVelocitySetpoint.in(RotationsPerSecond));
        Telemetry.log(String.format("%s/mechanismVelocityUnfiltered", name), getUnfilteredMechanismVelocity().in(RotationsPerSecond));
        Telemetry.log(String.format("%s/atSetpoint", name), mechanismVelocityFilteredValue.isNear(mechanismVelocitySetpoint, RotationsPerSecond.of(0.5)));
        

        for (deviceEntry entry : devices) {
            Telemetry.log(name + "/Motors/" + entry.name() + "/rotorVelocity", entry.device().getVelocity().getValue().times(ratio).in(RotationsPerSecond));
            Telemetry.log(name + "/Motors/" + entry.name() + "/rotorPosition", entry.device().getPosition().getValue().times(ratio).in(Rotations));
            Telemetry.log(name + "/Motors/" + entry.name() + "/motorVoltage", entry.device().getMotorVoltage().getValue().in(Volts));
            Telemetry.log(name + "/Motors/" + entry.name() + "/motorThrottle", entry.device().getThrottle());
            Telemetry.log(name + "/Motors/" + entry.name() + "/isRunning", entry.device().getThrottle() != 0);
        }
    }

    /**
     * Command a velocity setpoint of the mechanism relative to 0, where +ive is clockwise.
     * @param vel Velocity setpoint relative to 0.
     */
    private void _setMechanismVelocity(AngularVelocity vel) {
        if (isMechanismOverridden()) return;
        mechanismVelocitySetpoint = vel;
        synchronized (devices) {
            for (deviceEntry device : devices) {
                device.device().setControl(c_velocityVoltage.withVelocity(vel));
            }
        }
    }

    public void simulationPeriodic() {
        if (!RobotBase.isSimulation() || fwsim == null) return;
        synchronized (simDevices) {
            if (simDevices.isEmpty()) return;

            double totalMotorVoltage = 0.0;
            for (simDeviceEntry simDevice : simDevices) {
                simDevice.tfxsim().setSupplyVoltage(RobotController.getBatteryVoltage());
                totalMotorVoltage += simDevice.tfxsim().getMotorVoltage();
            }

            fwsim.setInputVoltage(totalMotorVoltage / simDevices.size());
            fwsim.update(0.02);

            AngularVelocity rotorRps = RadiansPerSecond.of(fwsim.getAngularVelocity()).times(ratio);
            for (simDeviceEntry simDevice : simDevices) {
                simDevice.tfxsim().setRotorVelocity(rotorRps);
            }
        }
    }
}
