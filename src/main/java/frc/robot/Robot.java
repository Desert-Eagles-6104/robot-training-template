package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import frc.DELib26.subsystems.motorSubsystems.motorBase.mechanismSim.MechanismSim;
import frc.DELib26.subsystems.vision.visionUtil.VisionFieldPoseEstimate;
import frc.DELib26.util.LoggerUtil;
import frc.DELib26.util.MacAddressUtil;
import frc.DELib26.util.RunMode;
import frc.DELib26.util.VirtualSubsystem;
import frc.robot.constants.Constants;
import frc.robot.sim.SimBindings;
import frc.robot.subsystems.trainingFlywheel.TrainingFlywheel;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.RobotController;
import org.wpilib.vision.camera.UsbCamera;
import org.wpilib.vision.stream.CameraServer;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;

public class Robot extends LoggedRobot {
	private Command autonomousCommand;
	private TrainingFlywheel testFlywheel;
	private int simulationTicks;

	// Only call robot container after you start the logger!!!
	public Robot() {
		// Record metadata
		Logger.recordMetadata("ProjectName", BuildInfo.MAVEN_NAME);
		Logger.recordMetadata("BuildDate", BuildInfo.BUILD_DATE);
		Logger.recordMetadata("GitSHA", BuildInfo.GIT_SHA);
		Logger.recordMetadata("GitDate", BuildInfo.GIT_DATE);
		Logger.recordMetadata("GitBranch", BuildInfo.GIT_BRANCH);
		Logger.recordMetadata("Mac Address", MacAddressUtil.getMACAddress());
		Logger.recordMetadata("GitDirty", switch (BuildInfo.DIRTY) {
			case 0 -> "All changes committed";
			case 1 -> "Uncommitted changes";
			default -> "Unknown";
		});

		Path base = LoggerUtil.getDefaultLogDirectory();
		if (RunMode.isReplay()) {
			super.setUseTiming(false);
			String logPath = LogFileUtil.findReplayLog();
			Logger.setReplaySource(new WPILOGReader(logPath));
			Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
		} else {
			Path logDir = base.resolve("advantage");
			try {
				Files.createDirectories(logDir);
			} catch (Exception ignored) {
				org.wpilib.driverstation.DriverStationErrors.reportError("Could not create log directory: " + logDir, false);
			}
			if (RunMode.isSim()) {
				String filename = "akit_" + System.currentTimeMillis() + ".wpilogxz";
				Logger.addDataReceiver(
					new WPILOGWriter(logDir.resolve(filename).toString())
				);
			} else {
				Logger.addDataReceiver(new WPILOGWriter(logDir.toString()));
			}
			Logger.addDataReceiver(new NT4Publisher());
		}

		// CTRE SignalLogger to USB when present (e.g., /u/sysid)
		SignalLogger.enableAutoLogging(false);
		Path sysidDir = base.resolve("sysid");

		try {
			Files.createDirectories(sysidDir);
		} catch (Exception ignored) {
			org.wpilib.driverstation.DriverStationErrors.reportError("Could not create sysid directory: " + sysidDir.toString(), false);
		}

		SignalLogger.setPath(sysidDir.toString());
		Logger.start();
		// Create the RobotContainer AFTER starting the logger!
		RobotContainer.getInstance();
		// Notify the FMS (Field Management System) connected at robot initialization.
		// This ensures the FMS at the time of initialization is used, as it may differ
		// from the one present during robot construction.
		BindingsManager.getInstance().init();
		if (RunMode.isSim()) {
			this.testFlywheel = new TrainingFlywheel();
		}
		for (int i = 0; i < UsbCamera.enumerateUsbCameras().length; i++) {
			UsbCamera cam = CameraServer.startAutomaticCapture(i);
			try {
				cam.setFPS(Constants.RobotConstants.USB_CAMERA_FPS);
			} catch (Exception e) {
				org.wpilib.driverstation.DriverStationErrors.reportWarning(
						"Failed to initialize camera " + i + ": " + e.getMessage(),
						false
				);
			}

		}
	}


	@Override
	public void robotPeriodic() {
		// 1. we run the periodic of all subsystems
		// 2. we update the robot state with the latest swerve and pigeon inputs (this
		// is used for vision pose estimation)
		// 3. we run the periodic of all virtual subsystems (this is where vision pose
		// estimation updates happen)
		// 4. if we have a vision pose estimate, we add it as a vision measurement to
		// the swerve subsystem (this is used for pose fusion)

		CommandScheduler.getInstance().run();

		if (RunMode.isSim()) {
			MechanismSim.finishBatteryCycle();
		}
		RobotContainer.getInstance().robotState2026.setLatestFieldRelativeSpeeds(
				RobotContainer.getInstance().swerveSubsystem.getFieldSpeeds()
			);

		VirtualSubsystem.runAllPeriodic();

		RobotContainer.getInstance().robotState2026.forEachPendingMegatagEstimate(
				est -> RobotContainer.getInstance().swerveSubsystem.addVisionMeasurement(est));

		Logger.runEveryN(4, RobotContainer.getInstance()::logTelemetry);
		BindingsManager.getInstance().periodic();
	}

	@Override
	public void disabledStart() {
		CommandScheduler.getInstance().cancelAll();
		CommandScheduler.getInstance().getActiveButtonLoop().clear();
		RobotContainer.getInstance().disableAll();
	}

	@Override
	public void disabledPeriodic() {
		BindingsManager.getInstance().periodicAutos();
	}

	@Override
	public void disabledEnd() {
	}

	@Override
	public void autonomousStart() {
		// if we have a vision pos resently then dosnt reset,
		RobotContainer rc = RobotContainer.getInstance();
		rc.simCoordinator.ifPresent(coord -> coord.resetForAutoSim());

		this.autonomousCommand = rc.getAutonomousCommand();

		double now = Utils.getCurrentTimeSeconds();

		double sampleTime = now - Constants.AutonomousConstants.AUTONOMOUS_VISION_LOOKBACK_TIME_SECONDS;

		Optional<VisionFieldPoseEstimate> latestEstimate = rc.robotState2026.getLatestMegatagEstimate();

		boolean hasResentVisionPose = latestEstimate.isPresent()
				&& latestEstimate.get().getTimestampSeconds() >= sampleTime;
		if (RunMode.isSim() || !hasResentVisionPose) {
			Pose2d autoStartPose = BindingsManager.getInstance().autoBindings.getAutoStartPose()
					.orElse(rc.robotState2026.getLatestRobotPose());
			rc.swerveSubsystem.resetPose(autoStartPose);
		}

		if (this.autonomousCommand != null) {
			CommandScheduler.getInstance().schedule(this.autonomousCommand);
		}
	}

	@Override
	public void autonomousPeriodic() {
	}

	@Override
	public void autonomousEnd() {

	}

	@Override
	public void teleopStart() {
		this.simulationTicks = 0;
		CommandScheduler.getInstance().cancelAll();
		CommandScheduler.getInstance().getActiveButtonLoop().clear();
		RobotContainer.getInstance().configureTeleopBindings();
		if (RunMode.isSim()) {
			new SimBindings().bind();
		}
		if (this.autonomousCommand != null) {
			this.autonomousCommand.cancel();
		}
	}

	@Override
	public void teleopPeriodic() {
		if (RunMode.isSim() && this.testFlywheel != null) {
			this.simulationTicks++;

			double output = this.simulationTicks <= 100 ? 0.5 : 0.0;

			this.testFlywheel.setPercentOutput(output, false);

			if (this.simulationTicks % 5 == 0
					&& this.simulationTicks <= 200) {
				System.out.printf(
					"[BatteryTest] Tick=%d | Output=%.2f | Velocity=%.3f RPS | Battery=%.3f V%n",
					this.simulationTicks,
					output,
					this.testFlywheel.getVelocity(),
					RobotController.getBatteryVoltage()
				);
			}
		}
	}

	@Override
	public void teleopEnd() {
		if (RunMode.isSim() && this.testFlywheel != null) {
			this.testFlywheel.disableMotors();
		}
		CommandScheduler.getInstance().cancelAll();
		CommandScheduler.getInstance().getActiveButtonLoop().clear();
	}

	@Override
	public void utilityStart() {
		CommandScheduler.getInstance().cancelAll();
		CommandScheduler.getInstance().getActiveButtonLoop().clear();
		BindingsManager.getInstance().testModeInit();
	}

	@Override
	public void utilityPeriodic() {
		BindingsManager.getInstance().testModePeriodic();
	}

	@Override
	public void utilityEnd() {
	}

	@Override
	public void simulationStart() {
	}

	@Override
	public void simulationPeriodic() {
		RobotContainer.getInstance().simCoordinator.ifPresent(simCoordinator -> simCoordinator.simulationPeriodic());
		BindingsManager.getInstance().simBindings.ifPresent(SimBindings::periodic);
	}

}