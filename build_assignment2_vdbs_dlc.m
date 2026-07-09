%% Build Vehicle Dynamics Blockset double-lane-change comparison model
% This script creates assignment2_vdbs_dlc.slx.
%
%   Vehicle Dynamics Blockset Lane Change block
%       -> DrvRef.CurvRef
%       -> delta_f = atan(L*CurvRef)
%       -> Vehicle Dynamics Blockset Bicycle Model - Velocity Input
%
% The lane-change block is configured for 35 km/h and ISO 3888-2 obstacle
% avoidance, matching the MathWorks double-lane-change reference application.

mdl = 'assignment2_vdbs_dlc';

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end

if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);
end

new_system(mdl);
open_system(mdl);

%% Parameters from Assignment 2 Part 1/2 and Assignment 1 tire defaults
assignment2_part3_params;

assignin('base', 'm', m);
assignin('base', 'Iz', Iz);
assignin('base', 'a', a);
assignin('base', 'b', b);
assignin('base', 'h', h);
assignin('base', 'Caf', Caf);
assignin('base', 'Car', Car);
assignin('base', 'mu', mu);
assignin('base', 'g', g);
assignin('base', 'u0', u0);
assignin('base', 'L', L);
assignin('base', 'Y0', Y0);

%% Add blocks
add_block('simulink/Sources/Constant', [mdl '/Longitudinal Velocity'], ...
    'Value', 'u0', 'Position', [40 145 145 175]);

add_block('vehdynlibscenario/Lane Change', [mdl '/VDBS Lane Change'], ...
    'Position', [250 95 405 205]);
set_param([mdl '/VDBS Lane Change'], ...
    'changeType', 'Obstacle avoidance (ISO 3888-2)', ...
    'velRef', '35', ...
    'velRefUnit', 'km/h', ...
    'Y_o', 'Y0', ...
    'psi_o', '0', ...
    'X_o', '0', ...
    'centerSwitch', 'on');

add_block('simulink/Sinks/Terminator', [mdl '/DrvCmd Terminator'], ...
    'Position', [455 198 485 222]);

add_block('simulink/Signal Routing/Bus Selector', [mdl '/Select CurvRef'], ...
    'Position', [455 150 575 185]);
set_param([mdl '/Select CurvRef'], ...
    'OutputSignals', 'CurvRef');

add_block('simulink/User-Defined Functions/Fcn', [mdl '/Curvature to Wheel Angle'], ...
    'Expr', 'atan(L*u)', 'Position', [625 150 755 185]);

add_block('vehdynlibeom/Bicycle Model - Velocity Input', [mdl '/VDBS Bicycle Model'], ...
    'Position', [810 115 1010 215]);
set_param([mdl '/VDBS Bicycle Model'], ...
    'm', 'm', ...
    'a', 'a', ...
    'b', 'b', ...
    'h', 'h', ...
    'Izz', 'Iz', ...
    'Cy_f', 'Caf', ...
    'Cy_r', 'Car', ...
    'mu', 'mu', ...
    'g', 'g', ...
    'X_o', '0', ...
    'Y_o', 'Y0', ...
    'xdot_o', 'u0', ...
    'ydot_o', '0', ...
    'psi_o', '0', ...
    'r_o', '0');

add_block('simulink/Sinks/Terminator', [mdl '/Info Terminator'], ...
    'Position', [1065 112 1095 138]);

% Kinematic feedback Xdot = xdot*cos(psi) - ydot*sin(psi),
% Ydot = xdot*sin(psi) + ydot*cos(psi).
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/cos psi'], ...
    'Operator', 'cos', 'Position', [1110 245 1170 275]);
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/sin psi'], ...
    'Operator', 'sin', 'Position', [1110 305 1170 335]);

add_block('simulink/Math Operations/Product', [mdl '/xdot cos psi'], ...
    'Inputs', '**', 'Position', [1220 230 1275 275]);
add_block('simulink/Math Operations/Product', [mdl '/ydot sin psi'], ...
    'Inputs', '**', 'Position', [1220 290 1275 335]);
add_block('simulink/Math Operations/Sum', [mdl '/Xdot'], ...
    'Inputs', '+-', 'Position', [1325 255 1365 315]);
add_block('simulink/Continuous/Integrator', [mdl '/X Position'], ...
    'InitialCondition', '0', 'Position', [1410 265 1460 295]);

add_block('simulink/Math Operations/Product', [mdl '/xdot sin psi'], ...
    'Inputs', '**', 'Position', [1220 380 1275 425]);
add_block('simulink/Math Operations/Product', [mdl '/ydot cos psi'], ...
    'Inputs', '**', 'Position', [1220 440 1275 485]);
add_block('simulink/Math Operations/Sum', [mdl '/Ydot'], ...
    'Inputs', '++', 'Position', [1325 405 1365 465]);
add_block('simulink/Continuous/Integrator', [mdl '/Y Position'], ...
    'InitialCondition', 'Y0', 'Position', [1410 415 1460 445]);

% Workspace logs for comparison plots.
logBlocks = {
    'curv_ref',   [610 40 705 70];
    'whl_ang_f',  [790 40 885 70];
    'vdbs_xdot', [1070 155 1165 185];
    'vdbs_ydot', [1070 195 1165 225];
    'vdbs_psi',  [1070 345 1165 375];
    'vdbs_r',    [1070 395 1165 425];
    'vdbs_X',    [1505 260 1600 290];
    'vdbs_Y',    [1505 410 1600 440];
};

for i = 1:size(logBlocks, 1)
    blockName = logBlocks{i, 1};
    add_block('simulink/Sinks/To Workspace', [mdl '/' blockName], ...
        'VariableName', blockName, ...
        'SaveFormat', 'Timeseries', ...
        'Position', logBlocks{i, 2});
end

%% Wire blocks
add_line(mdl, 'Longitudinal Velocity/1', 'VDBS Lane Change/1', 'autorouting', 'on');
add_line(mdl, 'Longitudinal Velocity/1', 'VDBS Bicycle Model/2', 'autorouting', 'on');

add_line(mdl, 'VDBS Lane Change/1', 'Select CurvRef/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Lane Change/2', 'DrvCmd Terminator/1', 'autorouting', 'on');
add_line(mdl, 'Select CurvRef/1', 'Curvature to Wheel Angle/1', 'autorouting', 'on');
add_line(mdl, 'Select CurvRef/1', 'curv_ref/1', 'autorouting', 'on');
add_line(mdl, 'Curvature to Wheel Angle/1', 'VDBS Bicycle Model/1', 'autorouting', 'on');
add_line(mdl, 'Curvature to Wheel Angle/1', 'whl_ang_f/1', 'autorouting', 'on');

add_line(mdl, 'VDBS Bicycle Model/1', 'Info Terminator/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/2', 'vdbs_xdot/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/3', 'vdbs_ydot/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/4', 'vdbs_psi/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/5', 'vdbs_r/1', 'autorouting', 'on');

add_line(mdl, 'VDBS Bicycle Model/4', 'cos psi/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/4', 'sin psi/1', 'autorouting', 'on');

add_line(mdl, 'VDBS Bicycle Model/2', 'xdot cos psi/1', 'autorouting', 'on');
add_line(mdl, 'cos psi/1', 'xdot cos psi/2', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/3', 'ydot sin psi/1', 'autorouting', 'on');
add_line(mdl, 'sin psi/1', 'ydot sin psi/2', 'autorouting', 'on');
add_line(mdl, 'xdot cos psi/1', 'Xdot/1', 'autorouting', 'on');
add_line(mdl, 'ydot sin psi/1', 'Xdot/2', 'autorouting', 'on');
add_line(mdl, 'Xdot/1', 'X Position/1', 'autorouting', 'on');
add_line(mdl, 'X Position/1', 'VDBS Lane Change/2', 'autorouting', 'on');
add_line(mdl, 'X Position/1', 'vdbs_X/1', 'autorouting', 'on');

add_line(mdl, 'VDBS Bicycle Model/2', 'xdot sin psi/1', 'autorouting', 'on');
add_line(mdl, 'sin psi/1', 'xdot sin psi/2', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/3', 'ydot cos psi/1', 'autorouting', 'on');
add_line(mdl, 'cos psi/1', 'ydot cos psi/2', 'autorouting', 'on');
add_line(mdl, 'xdot sin psi/1', 'Ydot/1', 'autorouting', 'on');
add_line(mdl, 'ydot cos psi/1', 'Ydot/2', 'autorouting', 'on');
add_line(mdl, 'Ydot/1', 'Y Position/1', 'autorouting', 'on');
add_line(mdl, 'Y Position/1', 'VDBS Lane Change/3', 'autorouting', 'on');
add_line(mdl, 'Y Position/1', 'vdbs_Y/1', 'autorouting', 'on');
add_line(mdl, 'VDBS Bicycle Model/4', 'VDBS Lane Change/4', 'autorouting', 'on');

%% Model settings and save
set_param(mdl, ...
    'StopTime', num2str(Tsim), ...
    'Solver', 'ode45', ...
    'SaveOutput', 'on', ...
    'SignalLogging', 'on', ...
    'InitFcn', 'run(''/Users/jaiden/Desktop/CarDynamics/Assignment2/assignment2_part3_params.m'')');

save_system(mdl);

fprintf('Created %s.slx with Vehicle Dynamics Blockset Lane Change CurvRef input.\\n', mdl);
fprintf('Run with: out = sim(''%s'');\\n', mdl);
