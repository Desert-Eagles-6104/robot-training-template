package frc.robot.sim;

import frc.robot.RobotState2026;

public class SimCoordinator {

	public SimCoordinator(RobotState2026 robotState2026) {
	}

	public void resetForAutoSim() {
		FieldVisualization.getInstance().resetFieldForAuto();
	}

	public void simulationPeriodic() {
	}
}