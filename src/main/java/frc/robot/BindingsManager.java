package frc.robot;

import frc.DELib26.util.RunMode;
import frc.robot.autos.AutoBindings;
import frc.robot.sim.SimBindings;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import java.util.Optional;

public class BindingsManager {
	private static BindingsManager instance = new BindingsManager();

	public static BindingsManager getInstance() {
		return instance;
	}

	// test mode chooser
	private Selectable<TestModeBindings> chooser;
	public final Optional<SimBindings> simBindings;
	public final AutoBindings autoBindings;
	public final MatchBindings matchBindings;

	public BindingsManager() {
		if (RunMode.isSim()) {
			this.simBindings = Optional.of(new SimBindings());
		} else {
			this.simBindings = Optional.empty();
		}

		this.matchBindings = new MatchBindings();

		this.autoBindings = new AutoBindings();

		this.chooser = new Selectable<>();
		for (TestModeBindings mode : TestModeBindings.values()) {
			if (mode.isBindingsAvailable()) {
				chooser.add(mode.name(), mode);
			}
		}
		chooser.addDefault(TestModeBindings.NONE.name(), TestModeBindings.NONE);
	}

	public void configureTestMode() {
		Tunables.publish("Test Mode", chooser);
	}

	public void testModeInit() {
		RobotContainer.getInstance().driverController.assignControllerType();
		this.chooser.getSelected().getBindings().bind();
	}

	public void testModePeriodic() {
		this.chooser.getSelected().getBindings().periodic();
	}

	public void bindAutos() {
		this.autoBindings.bind();
	}

	public void periodicAutos() {
		this.autoBindings.periodic();
	}

	/**
	 * code for chusing modes and binding hard coded ones
	 */
	public void init() {
		this.configureTestMode();
		this.simBindings.ifPresent(SimBindings::bind);
		this.bindAutos();
	}

	public void periodic() {
		this.matchBindings.periodic();
	}
}