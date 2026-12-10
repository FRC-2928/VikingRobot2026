package frc.robot.oi;

import org.littletonrobotics.junction.Logger;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.system.Timer;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.Trigger;

public abstract class BaseOI {
    public static final class Haptics {
        public Haptics(final CommandGenericHID hid) {
            this.hid = hid;
            this.rumbleState = false;
        }

        private final CommandGenericHID hid;

        public RumbleType type;
        public double interval;
        public double dutyCycle;
        public double powerTrue;
        public double powerFalse;
        private boolean rumbleState;

        public void update() {
            if (RobotState.isAutonomous()) return;

            setBothRumble(
                    (Timer.getTimestamp() % this.interval / (double) this.interval) <= this.dutyCycle
                            ? this.powerTrue
                            : this.powerFalse);
        }

        public void stop() {
            setBothRumble(0);
        }

        public void toggleRumble() {
            rumbleState = !rumbleState;
            setBothRumble(rumbleState ? 1 : 0);
            Logger.recordOutput("Haptics/Rumble", rumbleState);
        }

        private void setBothRumble(double power) {
            this.hid.setRumble(RumbleType.LEFT_RUMBLE, power);
            this.hid.setRumble(RumbleType.RIGHT_RUMBLE, power);
        }
    }

    public CommandXboxController controller;
    protected final CommandGenericHID hid;

    /**
     * C-Stop, the most useful command you'll ever have Press this magical button (start/left "window" button) to stop *all running commands*.
     */
    public final Trigger cstop;

    protected BaseOI(final CommandXboxController controller) {
        this.controller = controller;
        this.hid = controller.getHID();

        this.cstop = this.controller.menu();
    }

    public CommandGenericHID getHID() {
        return this.hid;
    }
}
