package frc.robot.sim;

import org.littletonrobotics.junction.Logger;

public class FieldVisualization {

	private static final FieldVisualization instance =
			new FieldVisualization();

	public static FieldVisualization getInstance() {
		return instance;
	}

	public FieldVisualization() {
		initializeViz();
	}

	public void initializeViz() {
		System.err.println("MapleSim field visualization is temporarily unavailable.");
	}

	public void dump() {
		System.err.println("MapleSim outpost simulation is unavailable.");
	}

	public void updateViz() {
		Logger.recordOutput("FieldSimulation/MapleSimAvailable", false);
	}

	public void resetFieldForAuto() {
		// TODO: Restore when MapleSim supports WPILib 2027.
	}
}