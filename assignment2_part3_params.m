%% Assignment 2 Part 3 vehicle and maneuver parameters
% Vehicle data from the Part 1/2 Generic E-Class SUV table.
% Tire cornering stiffness values are the explicit Assignment 1 defaults.

m = 1919.2;          % vehicle mass [kg]
Iz = 2687.1;         % yaw inertia [kg*m^2]
a = 1.180;           % CG to front axle [m]
b = 1.770;           % CG to rear axle [m]
L = a + b;           % wheelbase [m]
h = 0.720;           % CG height [m]
tf = 1.575;          % front track [m]
tr = 1.575;          % rear track [m]
Re = 0.393;          % effective rolling radius [m]
g = 9.81;            % gravity [m/s^2]

Caf = 80000;         % front axle cornering stiffness [N/rad]
Car = 80000;         % rear axle cornering stiffness [N/rad]
mu = 1.0;            % nominal road friction scale factor

u0_kmh = 35;         % Assignment 2 Part 3 speed [km/h]
u0 = u0_kmh / 3.6;   % speed [m/s]
Tsim = 35;           % simulation time [s], long enough to reach ISO DLC gate

steeringRatio = 16;  % handwheel angle / front road-wheel angle
Y0 = 3.125;          % VDBS lane-change initial lateral position [m]

% Aliases expected by the copied Vehicle Dynamics Blockset Driver Commands
% subsystem from the MathWorks double-lane-change reference application.
VEH.Mass = m;
VEH.FrontAxlePositionfromCG = a;
VEH.RearAxlePositionfromCG = b;
VEH.InitialLongPosition = 0;
VEH.InitialLatPosition = Y0;
VEH.InitialYawAngle = 0;
