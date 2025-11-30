

A_r_base_mean = 0.005;
A_r_base_std  = 0.0005;

A_t_base_mean = 0.005;
A_t_base_std  = 0.0002;

meanNoise = 0.4;   % randomness strength of the mean
stdNoise  = 0.4;   % randomness strength of the std

% Number of harmonics
num_r = 5;
num_t = 2;

% === Random frequencies ===
n_r = sort(randi([1 12], 1, num_r));
n_t = sort(randi([1  8], 1, num_t));


shape_mean = @(f, base) base ./ f;       % lower mean for higher f
shape_std  = @(f, base) base ./ f;       % lower std for higher f


% Frequency-dependent BASE mean/std before adding randomness
Ar_mean_base_f = shape_mean(n_r, A_r_base_mean);
Ar_std_base_f  = shape_std(n_r, A_r_base_std);

% Add random NORMAL variation to each frequency's amplitude mean & std
Ar_mean_f = abs( Ar_mean_base_f .* (1 + meanNoise * randn(1, num_r)) );
Ar_std_f  = abs( Ar_std_base_f  .* (1 + stdNoise  * randn(1, num_r)) );

% Final radial amplitudes from N(mean_f, std_f)
A_r = abs( Ar_mean_f + Ar_std_f .* randn(1, num_r) );



At_mean_base_f = shape_mean(n_t, A_t_base_mean);
At_std_base_f  = shape_std(n_t, A_t_base_std);

At_mean_f = abs( At_mean_base_f .* (1 + meanNoise * randn(1, num_t)) );
At_std_f  = abs( At_std_base_f  .* (1 + stdNoise  * randn(1, num_t)) );

A_t = abs( At_mean_f + At_std_f .* randn(1, num_t) );


phi_r = 2*pi * 0.01 * randn(1, num_r);
phi_t = 2*pi * 0.01 * randn(1, num_t);

velNoiseParams.relAmp   = abs(0.05 + 0.02 * randn());
velNoiseParams.corrTime = max(0.001, 0.5 + 0.05 * randn());



% Ensure phase vectors at least as long as amplitude vectors
if numel(phi_r) < numel(A_r)
    phi_r(end+1:numel(A_r)) = 0;
end

if numel(phi_t) < numel(A_t)
    phi_t(end+1:numel(A_t)) = 0;
end

addpath(fileparts(pwd));

robot = KUKA_robot();
nq    = robot.nq;

q0_deg = [81.015661, 41.013066, 0.000000, -73.226981, ...
          0.000000, 65.759954, -8.984339].';
q0     = q0_deg * pi/180;

% Starting EE pose and orientation
[StartFrame, Rot] = robot.EE_pose(q0);   % StartFrame: [x;y;z], Rot: 3x3

% -------------------------------------------------------------------------
%  Time and phase
% -------------------------------------------------------------------------
radius    = 100e-3;     % 100 mm -> 0.1 m
omega0    = 0.8;        % rad/s
cycleTime = 2*pi/omega0 * 5;

dt = 0.02;                       % 20 ms resolution
t  = 0:dt:cycleTime;         % [1 x N]
N  = numel(t);

theta = omega0 * t;              % phase angle in [0, 2*pi]

% -------------------------------------------------------------------------
%  Ideal circle
% -------------------------------------------------------------------------
xCenter = StartFrame(1);
yCenter = StartFrame(2);
zConst  = StartFrame(3);

X_des = xCenter + radius * cos(theta);
Y_des = yCenter + radius * sin(theta);
Z_des = zConst  + 0 * t;

% -------------------------------------------------------------------------
%  Radial / tangential basis
% -------------------------------------------------------------------------
er_x = cos(theta);    % radial unit x
er_y = sin(theta);    % radial unit y

et_x = -sin(theta);   % tangential unit x (CCW)
et_y =  cos(theta);   % tangential unit y (CCW)

% -------------------------------------------------------------------------
%  Fourier-style deviations for wandering path (position-level)
% -------------------------------------------------------------------------

delta_r = zeros(1, N);
for i = 1:numel(A_r)
    delta_r = delta_r + A_r(i) * sin(n_r(i) * theta + phi_r(i));
end

delta_t = zeros(1, N);
for i = 1:numel(A_t)
    delta_t = delta_t + A_t(i) * sin(n_t(i) * theta + phi_t(i));
end

% -------------------------------------------------------------------------
%  Actual path: desired + deviation (wandering circle)
% -------------------------------------------------------------------------
X_act = X_des + delta_r .* er_x + delta_t .* et_x;
Y_act = Y_des + delta_r .* er_y + delta_t .* et_y;
Z_act = Z_des;   % keep Z the same


X_act_filt = zeros(1,N);
Y_act_filt = zeros(1,N);
for i = 3:N-2
    X_act_filt(i) = ( X_act(i-2)+X_act(i-1)+ X_act(i)+ X_act(i+1)+ X_act(i+2)  ) /5;  
    Y_act_filt(i) = ( Y_act(i-2)+Y_act(i-1)+ Y_act(i)+ Y_act(i+1)+ Y_act(i+2)  ) /5;  
end


for i = 1:2
    Y_act_filt(i) = Y_act(i); 
    Y_act_filt(N-i+1) = Y_act(N-i+1); 

    X_act_filt(i) = X_act(i); 
    X_act_filt(N-i+1) = X_act(N-i+1); 
end

figure
plot(X_act_filt,Y_act_filt)
hold on
plot(X_act,Y_act)
axis equal
legend(["filt","notFilt"])


