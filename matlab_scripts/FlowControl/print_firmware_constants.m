% print_firmware_constants.m
%
% Prints the constants that have to be hand-copied into the STM32 firmware,
% computed from the SAME parameter set the simulation uses. Run this after
% changing any physical parameter, and compare against:
%
%   state_estimator.c    : A_STAR, B_STAR
%   tuning_parameters.h  : TUNING_CTRL_MK_0..3
%
% The report (section 3.3 / 9.2) argues that the firmware drifted out of sync
% with the simulation because these values were only ever computed implicitly
% inside classBalancingRobotFlow.dtheta. This script makes them an explicit
% design output.

clear; clc;

%% Physical parameters (keep identical to run_balancingRobot_sim.m)
balancingRobot = classBalancingRobotFlow;
balancingRobot.mc      = 0.833;
balancingRobot.Jc      = 0.0056385;
balancingRobot.mw      = 0.0473*2;
balancingRobot.Jw      = 0.0339;
balancingRobot.l       = 0.1 - (0.065/2);
balancingRobot.r       = 0.065/2;
balancingRobot.g       = 9.81;
balancingRobot.b_phi   = 0.01;
balancingRobot.b_theta = 0.0035897;

%% A_STAR / B_STAR, evaluated at the linearisation point (theta = 0, alpha = 0)
A = balancingRobot.Jw + balancingRobot.mw*balancingRobot.r^2 ...
                      + balancingRobot.mc*balancingRobot.r^2;
B = balancingRobot.mc*balancingRobot.r*balancingRobot.l;        % cos(0) = 1
C = balancingRobot.Jc + balancingRobot.mc*balancingRobot.l^2;

A_star = 1/(A + 2*B + C);
B_star = (A + B)/(A + 2*B + C);

fprintf('--- state_estimator.c ---\n');
fprintf('#define A_STAR %.4ff\n',  A_star);
fprintf('#define B_STAR %.4ff   %% note: +B_new, see report 9.2\n', B_star);

%% Discrete LQR gains and closed-loop eigenvalues
% TODO(human): build the augmented discrete system for the flow model and
% report (a) the gain vector K that belongs in TUNING_CTRL_MK_0..3, and
% (b) the closed-loop eigenvalues that section 6.2 of the report is missing.
%
% You have classBalancingRobotFlowLinear (continuous A, B for this parameter
% set) and classDiscreteLQRcontrol.controlInit_reference_integrator, which is
% already set up for C_r = [1 0 0], T = 1/200 and the Q/R from Table 5
% iteration 3 (Q = diag([10 1 1 1]), R = 0.3).
%
% Two decisions are yours, and they are the interesting part:
%   - Which Q/R do you want the REPORT to present as final? Table 5 says
%     iteration 3 produced the flashed K; confirm that by reproducing
%     [8.8508 18.209 40.948 1.7863] here, or find out which Q/R actually does.
%   - Eigenvalues of what, exactly? The augmented closed loop (Ad - Bd*K,
%     4 states including the integrator) is what the report should quote,
%     not the 3-state plant.
%
% Print them in a form you can paste straight into the report.
