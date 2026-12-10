package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.SubsystemBase;

import frc.robot.Constants;
import frc.robot.subsystems.IndexerIO.IndexerIOInputs;

public class Indexer extends SubsystemBase {
    private IndexerIO io;
    private IndexerIOInputsAutoLogged indexerIOInputs = new IndexerIOInputsAutoLogged();

    public Indexer() {
        this.io = switch (Constants.mode) {
            case REAL -> new IndexerIOReal();
            default -> new IndexerIOReal();
        };
    }

    public Command runIndexerCommand() {
        return new RunCommand(() -> {
            io.runIndexer();
            io.runStarWheels();
        }, this)
            .finallyDo(() -> io.halt()
        );
    }

    @Override
    public void periodic() {
        this.io.updateInputs(this.indexerIOInputs);
        Logger.processInputs("Indexer", this.indexerIOInputs);
    }

    public Command runForwardCommand() {
        return new InstantCommand(() -> {
            this.io.runIndexer();
            this.io.runStarWheels();
        });
    }

    public Command runSlowerCommand() {
        return new InstantCommand(() -> {
            this.io.setSpeedIndexer(0.5);
            this.io.setSpeedStarWheels(0.5);
        }, this).andThen(stopCommand());
    }

    public Command stopCommand() {
        return new InstantCommand(() -> this.io.setSpeedIndexer(0));
    }

    public void halt() {
        this.io.halt();
    }

    @Override
    public void simulationPeriodic() {}
}
