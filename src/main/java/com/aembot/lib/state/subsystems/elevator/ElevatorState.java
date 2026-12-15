package com.aembot.lib.state.subsystems.elevator;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

import com.aembot.lib.core.logging.AEMLogger;
import com.aembot.lib.core.logging.Loggable;
import com.aembot.lib.core.logging.log_entries.LogEntry;

public class ElevatorState implements Loggable {
    /** The current height of the elevator in meters */
    public AtomicReference<Double> elevatorHeightMeters = new AtomicReference<Double>(0.0);

    public AtomicBoolean atTarget = new AtomicBoolean(false);

    @Override
    public void updateLog(String standardPrefix, String inputPrefix) {
        AEMLogger.recordOutput(standardPrefix + "/elevatorHeightMeters", elevatorHeightMeters.get());
        AEMLogger.recordOutput(standardPrefix + "/atTarget", atTarget.get());
    }
}
