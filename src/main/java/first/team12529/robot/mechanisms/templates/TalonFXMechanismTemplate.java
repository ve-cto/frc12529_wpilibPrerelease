// MIT License
//
// Copyright (c) 2027 - FRC 12529 (Lucas Fletcher)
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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.util.Alert.Level;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.team12529.robot.util.BetterAlerts;
import first.team12529.robot.util.CANUtil;

public abstract class TalonFXMechanismTemplate implements Mechanism {
    public final CANUtil kCANUtil = CANUtil.getInstance();
    public final BetterAlerts bAlerts = BetterAlerts.getInstance();

    protected final CoastOut c_coastOut = new CoastOut();
    protected final StaticBrake c_staticBrake = new StaticBrake();

    protected final String name;

    protected final int mechanismOverriddenAlertId = bAlerts.newAlert("", Level.HIGH, "Mechanism Overrides");
    protected volatile boolean isMechanismOverridden = false;

    public TalonFXMechanismTemplate(String name) {
        this.name = name;
        bAlerts.setAlert(mechanismOverriddenAlertId, false);
    }

    protected record deviceEntry(
        String name,
        TalonFX device,
        TalonFXConfiguration config
    ) {}
    protected final List<deviceEntry> devices = Collections.synchronizedList(new ArrayList<>());
    
    protected record simDeviceEntry(
        TalonFXSimState tfxsim
    ) {}
    protected final List<simDeviceEntry> simDevices = Collections.synchronizedList(new ArrayList<>());

    protected void registerSimDevice(TalonFX device, ChassisReference orientation) {
        TalonFXSimState simState = device.getSimState();
        simState.Orientation = orientation;
        simDevices.add(new simDeviceEntry(simState));
    }

    private void _setMechanismOverridden(boolean overridden) {
        boolean wasOverridden = isMechanismOverridden;
        this.isMechanismOverridden = overridden;
        bAlerts.setAlertContents(mechanismOverriddenAlertId, overridden ? String.format("Mechanism %s of type %s is currently overridden and will not accept commands that affect motion.", name, getClass().getSimpleName()) : "");

        bAlerts.setAlert(mechanismOverriddenAlertId, overridden);
        if (overridden && !wasOverridden) {
            onMechanismOverrideActivated();
        }
    }

    /**
     * Method that runs when the Mechanism gets Overrided.
     * @implNote Override this method!
     */
    protected void onMechanismOverrideActivated() {}

    public abstract void periodic();

    public Command setMechanismOverridden(BooleanSupplier val) {
        return run(coroutine -> {
            this._setMechanismOverridden(val.getAsBoolean());
        }).named(name + ".setMechanismOverridden");
    }

    public boolean isMechanismOverridden() {
        return isMechanismOverridden;
    }

    /**
     * Apply a TalonFXConfiguration to all devices in this mechanism.
     * @param update 
     */
    public void applyConfig(Consumer<TalonFXConfiguration> update) {
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                update.accept(entry.config());
                entry.device().getConfigurator().apply(entry.config());
            }
        }
    }

    /**
     * Get whether a device of a given (local) ID exists within this Mechanism.
     * @param id ID to check
     * @return True if device exists
     */
    protected boolean exists(int id) {
        return id >= 0 && id < devices.size();
    }

    /**
     * Configure the PID+ gains of the devices in this mechanism.
     * @implNote All devices in this mechanism are configured with this method.
     * @param kP
     * @param kI
     * @param kD
     * @param kG
     * @param kS
     * @param kV
     * @param kA
     */
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG, double kA) {
        applyConfig(config -> config.Slot0 = config.Slot0
            .withKP(kP)
            .withKI(kI)
            .withKD(kD)
            .withKS(kS)
            .withKV(kV)
            .withKG(kG)
            .withKA(kA)
        );
    }
}
