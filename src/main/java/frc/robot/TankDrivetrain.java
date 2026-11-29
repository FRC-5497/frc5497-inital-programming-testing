package frc.robot;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;

public class TankDrivetrain{
		private SparkMax topLeft;
		private SparkMax topRight;
		private SparkMax bottomLeft;
		private SparkMax bottomRight;

		private SparkMaxSim topLeftSim;
		private SparkMaxSim topRightSim;
		private SparkMaxSim bottomLeftSim;
		private SparkMaxSim bottomRightSim;

		public TankDrivetrain(int topLeftCanID, int topRightCanID, int bottomLeftCanID, int bottomRightCanID){
				topLeft = new SparkMax(topLeftCanID, MotorType.kBrushless);
				topRight = new SparkMax(topRightCanID, MotorType.kBrushless);
				bottomLeft = new SparkMax(bottomLeftCanID, MotorType.kBrushless);
				bottomRight = new SparkMax(bottomRightCanID, MotorType.kBrushless);
				if(RobotBase.isSimulation()){
					topLeftSim = new SparkMaxSim(topLeft, DCMotor.getNEO(1));
					topRightSim = new SparkMaxSim(topRight, DCMotor.getNEO(1));
					bottomLeftSim = new SparkMaxSim(bottomLeft, DCMotor.getNEO(1));
					bottomRightSim = new SparkMaxSim(bottomRight, DCMotor.getNEO(1));
				}
		}

		public void setLeftSpeed(double speed){
				topLeft.set(speed);
				bottomLeft.set(speed);
		}
		public void setRightSpeed(double speed){
				topRight.set(speed);
				bottomRight.set(speed);
		}

	public void simulationPeriodic() {
		if (!RobotBase.isSimulation()) {
			return;
		}

		double vbus = RoboRioSim.getVInVoltage();
		if (vbus <= 0.0) {
			vbus = 12.0;
		}

		final double dt = 0.02;
		final double neoFreeSpeedRpm = 5676.0;

		stepSparkSim(topLeftSim, neoFreeSpeedRpm, vbus, dt);
		stepSparkSim(bottomLeftSim, neoFreeSpeedRpm, vbus, dt);
		stepSparkSim(topRightSim, neoFreeSpeedRpm, vbus, dt);
		stepSparkSim(bottomRightSim, neoFreeSpeedRpm, vbus, dt);
	}

	private void stepSparkSim(SparkMaxSim sim, double freeSpeedRpm, double vbus, double dt) {
		if (sim == null) {
			return;
		}
		double motorRpm = sim.getAppliedOutput() * freeSpeedRpm;
		sim.iterate(motorRpm, vbus, dt);
	}
}