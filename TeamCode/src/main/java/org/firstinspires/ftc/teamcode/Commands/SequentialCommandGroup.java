
package org.firstinspires.ftc.teamcode.Commands;

import org.firstinspires.ftc.teamcode.Tools.Command;
import org.firstinspires.ftc.teamcode.Tools.CommandScheduler;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;

import java.util.ArrayList;
import java.util.Collections;

public class SequentialCommandGroup implements Command {
    private final ArrayList<Command> commands = new ArrayList<>();
    private int currentCommandIndex = 0;
    private Command currentCommand;

    public SequentialCommandGroup(CommandScheduler scheduler, Command... commands) {
        this(commands);
    }

    public SequentialCommandGroup(Command... commands) {
        Collections.addAll(this.commands, commands);
    }

    public void addCommands(Command... commands) {
        Collections.addAll(this.commands, commands);
    }

    @Override
    public void start() {
        currentCommandIndex = 0;
        currentCommand = null;
        startCurrentCommand();
    }

    private void startCurrentCommand() {
        if (currentCommandIndex < commands.size()) {
            currentCommand = commands.get(currentCommandIndex);
            currentCommand.start();
        }
    }

    @Override
    public void execute() {
        if (currentCommand == null) return;

        if (!currentCommand.isFinished()) {
            currentCommand.execute();
        }

        if (currentCommand.isFinished()) {
            Command completed = currentCommand;
            currentCommand = null;
            completed.end();
            currentCommandIndex++;
            startCurrentCommand();
        }
    }

    @Override
    public void end() {
        if (currentCommand != null) {
            Command activeCommand = currentCommand;
            currentCommand = null;
            activeCommand.end();
        }
    }

    @Override
    public boolean isFinished() {
        return currentCommand == null || currentCommandIndex >= commands.size();
    }

    public String getCurrentCommandName() {
        return currentCommand == null ? "None" : currentCommand.getClass().getSimpleName();
    }

    @Override
    public SubsystemBase getRequiredSubsystem() {
        SubsystemBase required = null;
        for (Command command : commands) {
            SubsystemBase subsystem = command.getRequiredSubsystem();
            if (subsystem == null) continue;
            if (required != null && required != subsystem) return null;
            required = subsystem;
        }
        return required;
    }


}
