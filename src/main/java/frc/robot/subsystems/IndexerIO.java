package frc.robot.subsystems;

import org.wpilib.units.Units;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;

import org.littletonrobotics.junction.AutoLog;

public interface IndexerIO {
    @AutoLog
    public static class IndexerIOInputs {
        public AngularVelocity angularVelocity;
        public AngularVelocity indexerAngularVelocity = Units.RotationsPerSecond.zero();
        public Current         indexerStatorCurrent = Units.Amps.zero();
        public Current         indexerSupplyCurrent = Units.Amps.zero();
        public AngularVelocity starWheelsAngularVelocity = Units.RotationsPerSecond.zero();
        public Current         starWheelsStatorCurrent = Units.Amps.zero();
        public Current         starWheelsSupplyCurrent = Units.Amps.zero();

    }

    public default void setSpeedIndexer(double angularVelocity) {}

    public default void setSpeedStarWheels(double dutyCycle) {}

    public default void updateInputs(IndexerIOInputs indexerIOInputs) {}

    public default void halt() {}

    public default void simPeriodic() {}

    public default void runIndexer() {}

    public default void runStarWheels() {}
}
