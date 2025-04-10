package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Constants.ModeElevator;
import frc.robot.commands.Manipulator.SetMechanismState;
import subsystems.ElevatorSystem;

public class CancelElevator extends Command
{
    private ElevatorSystem elevatorSubsystem;
    
    

    public CancelElevator( ElevatorSystem elevatorSubsystem)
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
