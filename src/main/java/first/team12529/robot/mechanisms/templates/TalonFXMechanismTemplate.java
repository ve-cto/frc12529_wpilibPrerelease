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
    public void setGains(double kP, double kI, double kD, double kG, double kS, double kV, double kA) {
        applyConfig(config -> config.Slot0 = config.Slot0
            .withKP(kP)
            .withKI(kI)
            .withKD(kD)
            .withKG(kG)
            .withKS(kS)
            .withKV(kV)
            .withKA(kA));
    }
}
