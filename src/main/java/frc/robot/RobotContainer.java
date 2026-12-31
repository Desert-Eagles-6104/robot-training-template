package frc.robot;

import com.ctre.phoenix6.CANBus;
import frc.DELib26.CANBus.CANBusRegistry;
import frc.DELib26.CANBus.CANBusStatusLogger;
import frc.DELib26.subsystems.swerve.SwerveSubsystem;
import frc.DELib26.subsystems.swerve.swerveCommands.TeleopDrive;
import frc.DELib26.subsystems.swerve.swerveIO.SwerveIO;
import frc.DELib26.subsystems.swerve.swerveIO.SwerveIOHardware;
import frc.DELib26.subsystems.swerve.swerveIO.SwerveIONoop;
import frc.DELib26.subsystems.vision.VisionSubsystem;
import frc.DELib26.util.RunMode;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.RobotConstants;
import frc.robot.sim.FieldVisualization;
import frc.robot.sim.SimCoordinator;
import frc.robot.subsystems.vision.Vision2026;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.CommandGamepad;

import java.util.Optional;

public class RobotContainer {
	private static RobotContainer instance;

	public static RobotContainer getInstance() {
		if (instance == null) {
			instance = new RobotContainer();
		}
		return instance;
	}

	private final RobotConstants.LoggingMode loggingMode;

	// context
	public final RobotState2026 robotState2026;
	public final Optional<SimCoordinator> simCoordinator;
	// controllers
	// We use ps5 as default because that is what we use in the competition
	public final CommandGamepad driverController = new CommandGamepad(0);
	// subsystems
	public final SwerveSubsystem swerveSubsystem;
	public final VisionSubsystem visionSubsystem;

	// autos

	private RobotContainer() {
		final boolean isSim = RunMode.isSim();

		this.loggingMode = isSim ? RobotConstants.SIM_MODE : RobotConstants.REAL_MODE;

		this.robotState2026 = new RobotState2026();

		// Temporary fallback until MapleSim supports WPILib 2027.
		final SwerveIO swerveIO = switch (RunMode.current()) {
			case REAL -> new SwerveIOHardware(
					Constants.SwerveConstants.SWERVE_CONFIG
			);
			case SIM -> {
				// TODO: Restore SwerveIOSim when MapleSim supports WPILib 2027.
				System.err.println("MapleSim drivetrain simulation is temporarily unavailable.");
				yield new SwerveIONoop();
			}
			case REPLAY -> new SwerveIONoop();
		};

		if (isSim) {
			System.err.println("MapleSim drivetrain simulation is temporarily unavailable.");
		}

		this.swerveSubsystem = new SwerveSubsystem(
				swerveIO,
				this.driverController,
				Constants.SwerveConstants.SWERVE_CONFIG,
				robotState2026
			);

		this.visionSubsystem = new Vision2026(Constants.VisionConstants.VISION_CONFIG, this.robotState2026);

		this.simCoordinator = Optional.empty();
	}

	public void configureTeleopBindings() {
		// we dont need to care about Disconnects or controls or switching because on
		// any disconnect it will automatically disable.

		this.swerveSubsystem.setDefaultCommand(new TeleopDrive(this.swerveSubsystem));

		// pose reset
		this.driverController.start()
				.onTrue(new InstantCommand(() -> this.swerveSubsystem.resetRotationToAllianceForward()));
	}

	public final void logTelemetry() {
		if (this.loggingMode != RobotConstants.LoggingMode.NONE) {

			if (RunMode.isSim()) {
				FieldVisualization.getInstance().updateViz();
			} else {
				// CAN bus logging does not work in sim
				for (CANBus bus : CANBusRegistry.getAllCANBuses()) {
					CANBusStatusLogger.logStatus(bus);
				}
			}

		}

		if (this.loggingMode == RobotConstants.LoggingMode.EXTENDED) {
			this.swerveSubsystem.logExtendedTelemetry();
			this.visionSubsystem.logExtendedTelemetry();
		} else if (this.loggingMode == RobotConstants.LoggingMode.BASIC) {
			this.swerveSubsystem.logTelemetry();
			this.visionSubsystem.logTelemetry();
		}
	}

	public final void disableAll() {
		this.swerveSubsystem.stop();
	}

	public Command getAutonomousCommand() {
		return BindingsManager.getInstance().autoBindings.getAuto().commandFactory().get();
	}

}
