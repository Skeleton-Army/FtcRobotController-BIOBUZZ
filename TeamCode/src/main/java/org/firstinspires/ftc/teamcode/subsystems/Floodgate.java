package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Floodgate {
    private final AnalogInput floodgate;
    private final double MAX_VOLTAGE = 3.3;
    private final double MAX_AMPS = 40;

    public Floodgate(final HardwareMap hardwareMap) {
        floodgate = hardwareMap.get(AnalogInput.class, "floodgate");
    }

    public double getCurrent(CurrentUnit unit) {
        double currentAmps = (floodgate.getVoltage() / MAX_VOLTAGE) * MAX_AMPS;
        return unit.convert(currentAmps, CurrentUnit.AMPS);
    }
}
