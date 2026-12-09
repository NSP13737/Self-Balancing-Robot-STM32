Please run run_balancingRobot_sim.m to simulate the robot control and dynamics, using flow based control with simulated motor and chassis dynamics based on SysID.

classBalancingRobotFlow.m -> Contains class describing dynamics of flow bawsed inverted pendulum to simulate in matlab
classBalancingRobotFlowLinear.m -> Contains similar code to above, but is used for calculating control matricies which are then used on robot's embedded hardware.
classDCMotor.m -> Contains motor dynamics including newly written functions for simulating the velocity dynamics of the motor.
classDiscreteLQRcontrol.m -> Contains LQR controller written in class.