clear
clc
clf
close all
clear classDCMotor
%% Flag: set to true/false to include/exclude the linearized simulation
runLinearSim = false;

PIL_bool = 0;
read_integrator_z_val = 0;

if PIL_bool
    %remove any persistant serial connections
    if ~isempty(instrfind('Status','open'))
        fclose(instrfind);
    end
    %Create and connect to device
    stm_device=serialport('COM3',115200,'Timeout',0.5);
    %Reset STM
    writeline(stm_device,"reset");
    %Catch any print return
    rxStr=readline(stm_device);
end



%% Define motor object and define params
balancingRobot = classBalancingRobotFlow;
balancingRobot.mc = 0.833;
balancingRobot.Jc = 0.0056385; %from swing test
balancingRobot.mw = 0.0473*2; %wheel mass
balancingRobot.Jw = 0.339; %avged between motors from free spin test
balancingRobot.l = 0.1 - (0.065/2);
balancingRobot.r = 0.065/2;
balancingRobot.g = 9.8;
balancingRobot.b_phi = 0.01;
balancingRobot.b_theta = 0.0035897;

%% Define linearized robot object and assign the same parameters (Task 1.3 f)
balancingRobotLin = classBalancingRobotFlowLinear;
balancingRobotLin.mc = balancingRobot.mc;
balancingRobotLin.Jc = balancingRobot.Jc;
balancingRobotLin.mw = balancingRobot.mw;
balancingRobotLin.Jw = balancingRobot.Jw;
balancingRobotLin.l = balancingRobot.l;
balancingRobotLin.r = balancingRobot.r;
balancingRobotLin.g = balancingRobot.g;
balancingRobotLin.b_phi = balancingRobot.b_phi;
balancingRobotLin.b_theta = balancingRobot.b_theta;

%% Create DC motor obj
motor = classDCMotor;
% motor parameters
motor.Ra = 7.39325; % avged between both motors
motor.La = 0.1;
motor.N = 30; % obvious
%motor.Td = 0.005; %value estimated by lab
motor.Td = 0.025; %value estimated from manufacuters no torque I_a and Ki val
motor.Ko = 0.010395; % 0.31185/30 avged between both motors

%motor.Ki = 0.0059; % 0.0059 avged between both motors
motor.Ki = 0.21; %This comes from manufacturer
motor.Vmax = 11.2;
motor.Vmin =-11.2;
motor.Jm = 0.0339; %avged between both motors
% Note that b left_avg is 0.09445 and b right_avg is 0.05455
motor.b = 0.0745; %avged between both motors on both sides
motor.Kp = 0.8;
motor.set_motor_time_constant();

%% Cart Pole control
controllerBalancingRobot = classDiscreteLQRcontrol;
T = 1/200;

%Regulation output
C_r = [1 0 0];
D_r = 0;

Q_int = diag([0.00001 1 1 1])
R = 0.1
N_int = zeros(4,1);
N = zeros(4,1);

y_ref = 0.0;
controllerBalancingRobot.controlInit_reference_integrator(balancingRobotLin.A(), balancingRobotLin.B(), C_r, D_r, Q_int, R, N_int, T, y_ref);

%% Solve ODE
t_sim = [0:T:10];
x0 = [180*pi/180; 3*pi/180; 0]; % [phi; theta; p_theta]
xm0 = [0;0]; %initial motor states [lambda; omega_m]
wheel_vel = 0;

if (runLinearSim)
    alpha = 0; 
else
    alpha = 5*pi/180;
end
alpha = 0;
%alpha = 5*pi/180;

%torque
%T = (balancingRobot.mc+balancingRobot.mw)*balancingRobot.g*balancingRobot.r*sin(alpha);

res.t = t_sim(1);
res.x = x0.';
res.lambda = 0; 
res.xm = xm0.';
%res.arm_current = 0;
%res.t_m = 0;
res.desired_vel = 0;
res.output_vel = 0;
%res.desired_torque = 0;
res.z_states = 0;
res.voltage = 0;

%% Iterative ODE solver

options = odeset('relTol', 1e-6);
for i = 1:length(t_sim)-1
    

    %update states of most recent solved vals
    x0 = res.x(end,:);
    
    xm0 = res.xm(end, :)';
    %legacy for torque control
    %lambda0 = res.lambda(end);
   

    %% NEW CODE FOR VELOCTY WITH PI CONTROL ALLOCATION
    %% Get control input from LQR
    if ~PIL_bool
        desired_vel = controllerBalancingRobot.control(x0.');
        z_state = controllerBalancingRobot.z;
        %% Take ideal control and put through control allocation to Voltage
        V_in = motor.flowControlAllocation(desired_vel, xm0(2), T);
    else
        %Get control action from STM32
        if ~read_integrator_z_val
            controlCommand = "getAllocatedControl ";
        else
            controlCommand = "getControlAllocationwIntegrator ";
        end
        command_str = strcat(controlCommand,num2str(x0(1))," ",num2str(x0(2)),...
            " ",num2str(x0(3)));
        writeline(stm_device, command_str);
        
        % Read return control action
        rxStr = readline(stm_device);
        %fprintf("Step %d | rxStr: %s\n", i, rxStr);
        if ~read_integrator_z_val
            % Use these lines if PIL does not include control allocation
            % desired_vel = str2double(rxStr);
            % %% Take ideal control and put through control allocation to Voltage
            % V_in = motor.flowControlAllocation(desired_vel, xm0(2), T);
            
            desired_vel = 0;
            V_in = str2double(rxStr);
        else
            separatedString = split(rxStr,',');
            desired_vel = str2double(separatedString{1});
            z_state = str2double(separatedString{2});
            %% Take ideal control and put through control allocation to Voltage
            V_in = motor.flowControlAllocation(desired_vel, xm0(2), T);

        end
        
    end
    
    %% Simulate motor dynamics and robot based on voltage input
    ode_dc_motor = @(t,xm) [motor.motor_dynamics(V_in, xm)]; 
    [t, xm_solution] = ode45(ode_dc_motor, [t_sim(i),t_sim(i+1)], xm0);

    % derive output vel from new solved flux
    output_vel = xm_solution(end,2);
    %old method based on non-simulated dynamics
    %output_vel = motor.output_vel(V_in, lambda(end));


    %ode for dynamics
    ode_robot_dynamics = @(t,x) [balancingRobot.state_derivative(x, output_vel, alpha)];
    [t, x_solution] = ode45(ode_robot_dynamics, [t_sim(i),t_sim(i+1)], x0, options);
    

    % append next time step solved states to our state storage
    res.t = [res.t; t(end)];
    res.x = [res.x; x_solution(end, :)];
    %res.lambda = [res.lambda; lambda(end)];
    res.xm = [res.xm; xm_solution(end,:)]; 
    %res.arm_current = [res.arm_current; motor.armature_current(lambda(end))];
    %res.t_m = [res.t_m; t_m];
    res.desired_vel = [res.desired_vel; desired_vel];
    res.output_vel = [res.output_vel; output_vel];
    %res.z_states = [res.z_states; z_state];
    res.voltage = [res.voltage; V_in];

end

if PIL_bool
    clear stm_device
end

solved_phi_col = res.x(:,1);
solved_theta_col = res.x(:,2);
solved_dp_phi_col = res.x(:,3);


%% First plot
fig1 = figure (1);
subplot(5,1,1)
plot(res.t, solved_phi_col)
if runLinearSim
    hold on
    plot(resLin.t, solved_phi_col_lin, '--')
    legend('\phi', '\phi (linear)')
    ylim([-3, 0])
else
    legend('\phi')
end
xlabel('Time [sec]')
grid on


subplot(5,1,2)
plot(res.t, solved_theta_col)
if runLinearSim
    hold on
    plot(resLin.t, solved_theta_col_lin, '--')
    legend('\theta', '\theta (linear)')
    ylim([0, 5])
else
    legend('\theta')
end
xlabel('Time [sec]')
grid on


subplot(5,1,3)
plot(res.t, solved_dp_phi_col)
if runLinearSim
    hold on
    plot(resLin.t, solved_dp_phi_col_lin, '--')
    legend('p_theta', 'd\phi (linear)')
    ylim([-4, 4])
else
    legend('p_theta')
end
xlabel('Time [sec]')
grid on

subplot(5,1,4)
%plot(res.t, res.t_m);
plot(res.t, res.desired_vel, res.t, res.output_vel, '--');
hold on
%plot(res.t, res.desired_torque, '--');
legend('desired velocity', 'simulated/measured wheel vel')
xlabel('Time [sec]')
grid on

subplot(5,1,5)
plot(res.t, res.voltage);
hold on
legend('Applied Motor Voltage')
xlabel('Time [sec]')
grid on

% Extract diagonal elements of Q_int (or Q, depending on which one you want displayed)
q_diag = diag(Q_int); 

% Format mK and Az assuming they are properties of controllerBalancingRobot
mK_str = sprintf('%.5g, ', controllerBalancingRobot.K);
mK_str = mK_str(1:end-2); % remove trailing comma and space

Az_str = sprintf('%.5g, ', controllerBalancingRobot.A_z);
Az_str = Az_str(1:end-2);

% Build the title string
title_str = sprintf('Kp=%.5g | Integrator=%.5f | K=[%s] | Az=[%s] | Q=diag([%d, %d, %d, %d]) | R=%.5g', ...
    motor.Kp, ...
    motor.Kp / motor.Tm, ...
    mK_str, ...
    Az_str, ...
    q_diag(1), q_diag(2), q_diag(3), q_diag(4), ...
    R);

sgtitle(title_str, 'Interpreter', 'none');

if read_integrator_z_val
    figure(2)
    plot(res.t, res.z_states)
end

% figure(3)
% plot(res.t, res.voltage)
% ylabel("Applied Voltage")

%% Motor current plot
motor_current = res.xm(:,1) / motor.La;
figure
plot(res.t, motor_current)
xlabel('Time [sec]')
ylabel('Armature Current [A]')
title('Motor Current')
grid on
