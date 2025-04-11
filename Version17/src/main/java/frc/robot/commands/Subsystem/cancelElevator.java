package frc.robot.commands.Subsystem;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Constants.ModeElevator;
import frc.robot.commands.Manipulator.SetMechanismState;
import frc.robot.subsystems.ElevatorSystem;

public class cancelElevator extends Command
{
    private ElevatorSystem elevatorSubsystem;
    
    public cancelElevator( ElevatorSystem elevatorSubsystem)
    {
        this.elevatorSubsystem = elevatorSubsystem;
        
        addRequirements(elevatorSubsystem);
    }
    @Override
    public void initialize(){
        elevatorSubsystem.stopElevator();
    }
   
  
    // @Override
    // public boolean isFinished()
    // {
    //     return finished;
    // }
        
}
