// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.ClimberIO.ClimberIOInputs;

public class Climber extends SubsystemBase {
    /** Creates a new Climber. */
    public Climber() {
        this.io = switch (Constants.mode) {
            case REAL -> new ClimberIOReal();
            default -> throw new Error();};

        initDefaultCommand();
    }

    // heights for the climber
    public enum ClimberHeight {
        HOMEPOS(0), // height in inches
        L1(30),
        L2(48),
        L3(66);

        public final double height;

        ClimberHeight(double height) {
            this.height = height;
        }
    }
    // states for the climber
    public enum ClimberState {
        IDLE,
        AUTO_ASCENDING,
        TELEOP_ASCENDING,
        DESCENDING,
        FAILED;
    }


    private boolean engaged = false; // if the climber is hooked on

    private ClimberHeight targetHeight = ClimberHeight.HOMEPOS;
    public ClimberState currentState = ClimberState.IDLE;

    public final ClimberIO io;
    public final ClimberIOInputs inputs = new ClimberIOInputs() {};

    // changes the target heights based on the current height
    public void ascend() {
        if (inputs.height == ClimberHeight.HOMEPOS.height && RobotState.isTeleopEnabled()) {
            // when the robot is in teleop
            this.targetHeight = ClimberHeight.L1;
            this.currentState = ClimberState.TELEOP_ASCENDING;
        } else if (RobotState.isAutonomousEnabled()){
            //when the robot is in auto
            this.targetHeight = ClimberHeight.L1;
            this.currentState = ClimberState.AUTO_ASCENDING;
          } 
    }

    public void descend() {
        //checks the driver station mode the robot is in
        this.targetHeight = ClimberHeight.HOMEPOS;
        this.currentState = ClimberState.DESCENDING;
    }

    public void ClimberToggleState(Boolean hasClimbed) {
        if (hasClimbed) {
            descend();
            return;
        }
        ascend();
    }

    public void initDefaultCommand() {
        setDefaultCommand(new RunCommand(() -> {
            this.currentState = ClimberState.IDLE;
        }, this));
    }

    private boolean isEngaged() {
        return this.io.isEngaged(); //will always return true for week 1
    }

    //command that raises the arm of the climber for driving into climber zone.
    public Command prepClimber(ClimberHeight target) {
        return new InstantCommand(() -> {
            this.io.extend();
        });
    }

    public Command runClimber(Boolean hasClimbed)  {
        return new RunCommand(()  -> {
            ClimberToggleState(hasClimbed);
        }).until(() -> currentState == ClimberState.IDLE);
    }

    //command to handle setting the state and target for climbing down
    public Command reset() {
        return new RunCommand(() -> {
            this.currentState = ClimberState.FAILED;
        });
    }

    public void climberIdle(){
        currentState = ClimberState.IDLE;
    }

    @Override
    public void simulationPeriodic() {
        io.simPeriodic();
    }
    
    @Override
    public void periodic() {
        this.io.updateInputs(this.inputs);

        Logger.recordOutput("Climber/State", this.currentState); //records the current state of the robot
        Logger.recordOutput("Climber/TargetHeight", targetHeight.height); //records the target height of the climber
        Logger.recordOutput("Climber/Height", inputs.height); //records the target height of the climber

        //for the current of the climber:
        Logger.recordOutput("Climber/statorCurrent", inputs.statorCurrent);
        Logger.recordOutput("Climber/supplyCurrent", inputs.supplyCurrent);


        switch (currentState) {
            case TELEOP_ASCENDING: {
                if (inputs.height == targetHeight.height) {
                    this.engaged = isEngaged();
                } else if (this.engaged) {
                    Distance distance = Units.Inches.of(ClimberHeight.HOMEPOS.height);
                    this.io.climb(distance);
                } else if (inputs.height == 0 && this.engaged == true) {
                    currentState = ClimberState.IDLE;
                }
                break;
            }

            case AUTO_ASCENDING: {
                if (inputs.height == targetHeight.height) {
                    this.engaged = isEngaged();
                } else if (this.engaged) {
                    Distance distance = Units.Inches.of(
                                Math.abs(targetHeight.height - 5)); // the robot goes 5 inches off the ground
                    this.io.climb(distance); // set the position
                } else if (inputs.height == 0 && this.engaged == true) {
                    currentState = ClimberState.IDLE;
                }
                break;
            }

            case DESCENDING: {
                if (inputs.height != ClimberHeight.HOMEPOS.height) {
                    this.io.goHome(); // makes the climber go home
                    this.engaged = false;
                } else {
                    this.currentState = ClimberState.IDLE;
                }
                break;
            }

            case IDLE: {
                //does nothing
                break;
            }

            case FAILED: {
                if (inputs.height != ClimberHeight.HOMEPOS.height) {
                    this.io.goHome(); // makes the climber go home
                } else {
                    this.currentState = ClimberState.IDLE;
                }
                break;
            }
        }
    }

    @SuppressWarnings("WPILib.NoDiscard")
    public Command prepareClimber() {
        return new RunCommand(() -> {
            prepClimber(ClimberHeight.L1); // command that raises the arm before driving forward
        });
    }
}


