package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ClimberSystem;

public class Climber extends Command
{
    public ClimberSystem climberSystem;

    public Climber(ClimberSystem climberSystem)
    {
        this.climberSystem = climberSystem;
        addRequirements(climberSystem);
    }

    @Override
    public void execute()
    {
        climberSystem.climberMotor.set(Constants.ClimberState.OPENING.speed);
    }

    @Override
    public boolean isFinished()
    {
        return climberSystem.climberMotor.getEncoder().getPosition() >= 630;
    }
    
    @Override
    public void end(boolean interrupted) {  
        climberSystem.climberMotor.stopMotor();
    }
        
}
