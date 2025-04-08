package frc.robot.commands.Subsystem;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ElevatorState;
import frc.robot.Constants.ModeElevator;
import frc.robot.commands.Manipulator.SetMechanismState;
import frc.robot.subsystems.ElevatorSystem;

public class moveElevatorCommand extends Command
{
    private ElevatorSystem elevatorSubsystem;
    private ElevatorState elevatorState;

    public moveElevatorCommand(ElevatorSystem elevatorSubsystem)
    {
        this.elevatorSubsystem = elevatorSubsystem;
        addRequirements(elevatorSubsystem);
    }

    @Override
    public void initialize() {
        elevatorSubsystem.setPosition();
    }

    @Override
    public void execute()
    {}
  
    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
    }
  
    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
      return elevatorSubsystem.atDesiredPosition() || elevatorSubsystem.modeElevator == ModeElevator.MANUAL;
    }
}
