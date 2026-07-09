%% ME 780 Assignment 2 - Part 3 bicycle model comparison
% Lecture single-track state-space model compared against a Vehicle
% Dynamics Blockset Bicycle Model driven by the Vehicle Dynamics Blockset
% Lane Change block.
%
% Lecture reference:
%   ME 780 Lecture 4 / "ME 780-Lecture 41.pdf"
%   - slides 34-38: single-track model and state-space form
%   - slides 43-47: stability and understeer coefficient

clear;
clc;
close all;

set(groot, ...
    'defaultFigureColor', 'w', ...
    'defaultAxesColor', 'w', ...
    'defaultAxesXColor', 'k', ...
    'defaultAxesYColor', 'k', ...
    'defaultAxesGridColor', [0.72 0.72 0.72], ...
    'defaultTextColor', 'k', ...
    'defaultLegendTextColor', 'k', ...
    'defaultLegendColor', 'w', ...
    'defaultLegendEdgeColor', [0.2 0.2 0.2]);

%% Shared vehicle parameters
assignment2_part3_params;

p = struct( ...
    'm', m, ...
    'Iz', Iz, ...
    'a', a, ...
    'b', b, ...
    'L', L, ...
    'h', h, ...
    'tf', tf, ...
    'tr', tr, ...
    'Re', Re, ...
    'g', g, ...
    'Caf', Caf, ...
    'Car', Car);

%% Vehicle Dynamics Blockset double lane change maneuver
% The generated Simulink model uses the Vehicle Dynamics Blockset Lane
% Change block. Its DrvRef.CurvRef output is converted to a front-wheel
% angle by delta_f = atan(L*CurvRef), then fed to the VDBS Bicycle Model.
build_assignment2_vdbs_dlc;
outVDBS = sim('assignment2_vdbs_dlc');

curv_ref_ts = outVDBS.get('curv_ref');
delta_ts = outVDBS.get('whl_ang_f');
xdot_vdbs_ts = outVDBS.get('vdbs_xdot');
ydot_vdbs_ts = outVDBS.get('vdbs_ydot');
psi_vdbs_ts = outVDBS.get('vdbs_psi');
r_vdbs_ts = outVDBS.get('vdbs_r');
X_vdbs_ts = outVDBS.get('vdbs_X');
Y_vdbs_ts = outVDBS.get('vdbs_Y');

t_raw = delta_ts.Time(:);
dt = 0.01;
t = (t_raw(1):dt:t_raw(end))';

curv_ref = interp1(curv_ref_ts.Time(:), squeeze(curv_ref_ts.Data), t, 'linear', 'extrap');
delta = interp1(delta_ts.Time(:), squeeze(delta_ts.Data), t, 'linear', 'extrap');
xdot_vdbs = interp1(xdot_vdbs_ts.Time(:), squeeze(xdot_vdbs_ts.Data), t, 'linear', 'extrap');
ydot_vdbs = interp1(ydot_vdbs_ts.Time(:), squeeze(ydot_vdbs_ts.Data), t, 'linear', 'extrap');
psi_vdbs = interp1(psi_vdbs_ts.Time(:), squeeze(psi_vdbs_ts.Data), t, 'linear', 'extrap');
r_vdbs = interp1(r_vdbs_ts.Time(:), squeeze(r_vdbs_ts.Data), t, 'linear', 'extrap');
X_vdbs = interp1(X_vdbs_ts.Time(:), squeeze(X_vdbs_ts.Data), t, 'linear', 'extrap');
Y_vdbs = interp1(Y_vdbs_ts.Time(:), squeeze(Y_vdbs_ts.Data), t, 'linear', 'extrap');

ay_vdbs = gradient(ydot_vdbs, t) + xdot_vdbs .* r_vdbs;
beta_vdbs = atan2(ydot_vdbs, xdot_vdbs);

%% Lecture state-space bicycle model driven by the same steering input
[A, B, C, D, aux] = bicycleStateSpace(p, u0);
sys = ss(A, B, C, D, ...
    'StateName', {'v', 'r'}, ...
    'InputName', {'delta'}, ...
    'OutputName', {'v', 'r', 'ay', 'beta'});

fprintf('\n--- Single-track bicycle model at %.1f km/h ---\n', u0_kmh);
fprintf('States: x = [v; r], input: delta_f from VDBS Lane Change CurvRef\n');
disp('A ='); disp(A);
disp('B ='); disp(B);
fprintf('Understeer coefficient Kus = %.6g s^2/m = %.4f deg/g\n', ...
    aux.Kus, aux.Kus_deg_per_g);
fprintf('Handling type: %s\n', aux.handlingType);
if isfinite(aux.ucrit)
    fprintf('Critical speed ucrit = %.3f m/s = %.3f km/h\n', ...
        aux.ucrit, 3.6 * aux.ucrit);
else
    fprintf('Critical speed: none in the linear model (%s vehicle).\n', ...
        lower(aux.handlingType));
end

y = lsim(sys, delta, t);
v = y(:, strcmp(sys.OutputName, 'v'));
r = y(:, strcmp(sys.OutputName, 'r'));
ay = y(:, strcmp(sys.OutputName, 'ay'));
beta = y(:, strcmp(sys.OutputName, 'beta'));

psi = cumtrapz(t, r);
Xdot = u0 .* cos(psi) - v .* sin(psi);
Ydot = u0 .* sin(psi) + v .* cos(psi);
X = cumtrapz(t, Xdot);
Y = cumtrapz(t, Ydot) + Y0;

%% Save numeric outputs
if ~exist('results', 'dir')
    mkdir('results');
end

results = table(t, curv_ref, delta, ...
    v, r, ay, beta, psi, X, Y, ...
    ydot_vdbs, r_vdbs, ay_vdbs, beta_vdbs, psi_vdbs, X_vdbs, Y_vdbs, ...
    'VariableNames', {'t_s', 'curv_ref_1pm', 'delta_rad', ...
    'ana_v_mps', 'ana_r_radps', 'ana_ay_mps2', 'ana_beta_rad', ...
    'ana_psi_rad', 'ana_X_m', 'ana_Y_m', ...
    'vdbs_ydot_mps', 'vdbs_r_radps', 'vdbs_ay_mps2', ...
    'vdbs_beta_rad', 'vdbs_psi_rad', 'vdbs_X_m', 'vdbs_Y_m'});

writetable(results, fullfile('results', 'part3_bicycle_vs_vdbs_dlc_35kmh.csv'));

%% Plots for assignment comparison
fig = figure('Name', 'Bicycle model vs VDBS double lane change response', ...
    'Color', 'w', 'Position', [100 100 900 900]);
set(fig, 'Toolbar', 'none');

subplot(4, 1, 1);
plot(t, rad2deg(delta), 'LineWidth', 1.4);
grid on;
ylabel('\delta_f [deg]');
title('VDBS Lane Change CurvRef Converted to Front Wheel Angle');

subplot(4, 1, 2);
plot(t, rad2deg(r), 'LineWidth', 1.4); hold on;
plot(t, rad2deg(r_vdbs), '--', 'LineWidth', 1.2);
grid on;
ylabel('r [deg/s]');
title('Yaw Rate');
legend('Lecture state-space', 'VDBS Bicycle Model', 'Location', 'best');

subplot(4, 1, 3);
plot(t, ay, 'LineWidth', 1.4); hold on;
plot(t, ay_vdbs, '--', 'LineWidth', 1.2);
grid on;
ylabel('a_y [m/s^2]');
title('Lateral Acceleration');
legend('Lecture state-space', 'VDBS Bicycle Model', 'Location', 'best');

subplot(4, 1, 4);
plot(t, rad2deg(beta), 'LineWidth', 1.4); hold on;
plot(t, rad2deg(beta_vdbs), '--', 'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('\beta [deg]');
title('Sideslip Angle');
legend('Lecture state-space', 'VDBS Bicycle Model', 'Location', 'best');

exportgraphics(fig, fullfile('results', 'part3_bicycle_vs_vdbs_response.png'), ...
    'Resolution', 200);

fig2 = figure('Name', 'Bicycle model path comparison', 'Color', 'w');
set(fig2, 'Toolbar', 'none');
plot(X, Y, 'LineWidth', 1.5); hold on;
plot(X_vdbs, Y_vdbs, '--', 'LineWidth', 1.3);
grid on;
xlabel('X [m]');
ylabel('Y [m]');
title('Predicted Vehicle Path');
legend('Lecture state-space', 'VDBS Bicycle Model', 'Location', 'best');
xlim([0 max(X_vdbs)]);
ylim([-8 6]);

exportgraphics(fig2, fullfile('results', 'part3_bicycle_vs_vdbs_path.png'), ...
    'Resolution', 200);

%% Local functions
function [A, B, C, D, aux] = bicycleStateSpace(p, u)
    % Lecture state: x = [v; r], with lateral velocity v and yaw rate r.
    %
    % m(vdot + u*r) = Fyf + Fyr
    % Iz*rdot       = a*Fyf - b*Fyr
    % Fyf = Caf*(delta - (v + a*r)/u)
    % Fyr = Car*(-v + b*r)/u

    A11 = -(p.Caf + p.Car) / (p.m * u);
    A12 = (-p.a * p.Caf + p.b * p.Car) / (p.m * u) - u;
    A21 = (-p.a * p.Caf + p.b * p.Car) / (p.Iz * u);
    A22 = -(p.a^2 * p.Caf + p.b^2 * p.Car) / (p.Iz * u);

    B1 = p.Caf / p.m;
    B2 = p.a * p.Caf / p.Iz;

    A = [A11 A12; A21 A22];
    B = [B1; B2];

    % Outputs: v, r, ay = vdot + u*r, beta ~= v/u.
    C_v = [1 0];
    C_r = [0 1];
    C_ay = A(1, :) + [0 u];
    C_beta = [1 / u 0];
    C = [C_v; C_r; C_ay; C_beta];
    D = [0; 0; B(1); 0];

    Kus = p.m / (p.L * p.Caf * p.Car) * (p.b * p.Car - p.a * p.Caf);
    aux.Kus = Kus;
    aux.Kus_deg_per_g = Kus * p.g * 180 / pi;

    if abs(Kus) < 1e-10
        aux.handlingType = 'Neutral steer';
        aux.ucrit = Inf;
    elseif Kus > 0
        aux.handlingType = 'Understeer';
        aux.ucrit = Inf;
    else
        aux.handlingType = 'Oversteer';
        aux.ucrit = sqrt(-p.L / Kus);
    end
end
