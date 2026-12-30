package org.firstinspires.ftc.teamcode.Commands;

import org.firstinspires.ftc.teamcode.Tools.Command;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;


public class Wait implements Command {
    private final long waitNanos;
    private long startNanos;
    private boolean isStarted;

    public Wait(long seconds) {
        if (seconds < 0) throw new IllegalArgumentException("Wait duration must be nonnegative");
        this.waitNanos = Math.multiplyExact(seconds, 1_000_000_000L);
    }

    @Override
    public void start() {
        startNanos = System.nanoTime();
        isStarted = true;
    }

    @Override
    public void execute() {}

    @Override
    public void end() {
        isStarted = false;
    }

    @Override
    public boolean isFinished() {
        return isStarted && System.nanoTime() - startNanos >= waitNanos;
    }

    @Override
    public SubsystemBase getRequiredSubsystem() {
        return null;
    }


}
