function generateWanderingCircleCSV(fileName)
% generateWanderingCircleCSV(fileName)
% Runs the KUKA wandering circle simulation, plots X vs Y,
% and (optionally) saves trajectory + velocities to a CSV file.
%
% INPUT:
%   fileName  - full path + filename for the CSV (e.g. 'C:\data\traj.csv')
%               if empty or not provided, no CSV is written.

    if nargin < 1
        fileName = "";
    end

    % -------------------------------------------------------------------------
    %  Frequency-dependent amplitude distributions
    %  - Each frequency has its own mean (random)
    %  - Each frequency has its own std (random)
    %  - Amplitude ~ Normal(mean_f, std_f)
    %  - Higher frequencies → lower values (optional shaping)
    % -------------------------------------------------------------------------

    % === Base settings ===
    A_r_base_mean = 0.003;
    A_r_base_std  = 0.0005;

    A_t_base_mean = 0.003;
    A_t_base_std  = 0.0002;

    % Std of the per-frequency mean & std distributions
    meanNoise = 0.4;   % randomness strength of the mean
    stdNoise  = 0.4;   % randomness strength of the std

    % Number of harmonics
    num_r = 5;
    num_t = 2;

    % === Random frequencies ===
    n_r = sort(randi([1 12], 1, num_r));
    n_t = sort(randi([1  8], 1, num_t));

    % -------------------------------------------------------------------------
    % EASY SHAPING FUNCTIONS (you can edit these)
    % These define how the mean and std *scale with frequency*.
    % -------------------------------------------------------------------------

    shape_mean = @(f, base) base ./ f;       % lower mean for higher f
    shape_std  = @(f, base) base ./ f;       % lower std for higher f

    % -------------------------------------------------------------------------
    %  RADIAL amplitudes
    % -------------------------------------------------------------------------

    % Frequency-dependent BASE mean/std before adding randomness
    Ar_mean_base_f = shape_mean(n_r, A_r_base_mean);
    Ar_std_base_f  = shape_std(n_r, A_r_base_std);

    % Add random NORMAL variation to each frequency's amplitude mean & std
    Ar_mean_f = abs( Ar_mean_base_f .* (1 + meanNoise * randn(1, num_r)) );
    Ar_std_f  = abs( Ar_std_base_f  .* (1 + stdNoise  * randn(1, num_r)) );

    % Final radial amplitudes from N(mean_f, std_f)
    A_r = abs( Ar_mean_f + Ar_std_f .* randn(1, num_r) );

    % -------------------------------------------------------------------------
    %  TANGENTIAL amplitudes
    % -------------------------------------------------------------------------

    At_mean_base_f = shape_mean(n_t, A_t_base_mean);
    At_std_base_f  = shape_std(n_t, A_t_base_std);

    At_mean_f = abs( At_mean_base_f .* (1 + meanNoise * randn(1, num_t)) );
    At_std_f  = abs( At_std_base_f  .* (1 + stdNoise  * randn(1, num_t)) );

    A_t = abs( At_mean_f + At_std_f .* randn(1, num_t) );

    % -------------------------------------------------------------------------
    % Phases (unchanged)
    % -------------------------------------------------------------------------
    phi_r = 2*pi * 0.01 * randn(1, num_r);
    phi_t = 2*pi * 0.01 * randn(1, num_t);

    % -------------------------------------------------------------------------
    % Velocity noise
    % -------------------------------------------------------------------------
    velNoiseParams.relAmp   = abs(0.05 + 0.03 * randn());
    velNoiseParams.corrTime = max(0.001, 0.5 + 0.05 * randn());

    % Ensure phase vectors at least as long as amplitude vectors
    if numel(phi_r) < numel(A_r)
        phi_r(end+1:numel(A_r)) = 0;
    end

    if numel(phi_t) < numel(A_t)
        phi_t(end+1:numel(A_t)) = 0;
    end

    % -------------------------------------------------------------------------
    %  Robot model and initial configuration
    % -------------------------------------------------------------------------
    
    
    persistent robot nq q0 StartFrame Rot ...
               t dt N theta ...
               xCenter yCenter zConst ...
               er_x er_y et_x et_y ...
               X_des Y_des Z_des ...
               radius

    if isempty(robot)
        % --- one-time init ---
        addpath(fileparts(pwd));

        robot = KUKA_robot();
        nq    = robot.nq;

        q0_deg = [81.015661, 41.013066, 0.000000, -73.226981, ...
                  0.000000, 65.759954, -8.984339].';
        q0     = q0_deg * pi/180;

        [StartFrame, Rot] = robot.EE_pose(q0);

        radius    = 100e-3;
        omega0    = 0.8;
        cycleTime = 2*pi/omega0 * 5;

        dt = 0.02;
        t  = 0:dt:cycleTime;
        N  = numel(t);

        theta = omega0 * t;

        xCenter = StartFrame(1);
        yCenter = StartFrame(2);
        zConst  = StartFrame(3);

        X_des = xCenter + radius * cos(theta);
        Y_des = yCenter + radius * sin(theta);
        Z_des = zConst  + 0 * t;

        er_x = cos(theta);
        er_y = sin(theta);
        et_x = -sin(theta);
        et_y = cos(theta);
    end
    
    
    


    % -------------------------------------------------------------------------
    %  Radial / tangential basis
    % -------------------------------------------------------------------------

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

    X_act = movmean(X_act,5);
    Y_act = movmean(Y_act,5);


    P_act = [X_act; Y_act; Z_act];   % 3 x N, base frame

    % -------------------------------------------------------------------------
    %  Add smooth noise to Cartesian velocities in EE frame BEFORE IK
    % -------------------------------------------------------------------------
    relAmp   = velNoiseParams.relAmp;
    corrTime = velNoiseParams.corrTime;

    % Compute Cartesian velocities (base frame)
    v = zeros(3, N);
    for k = 2:N-1
        v(:,k) = (P_act(:,k+1) - P_act(:,k-1)) / (2*dt);
    end
    v(:,1)   = v(:,2);
    v(:,end) = v(:,end-1);

    if relAmp > 0 && corrTime > 0
        % Correlation time -> smoothing window (in samples)
        winLen = round(corrTime / dt);
        winLen = max(winLen, 3);      % at least length 3
        if mod(winLen,2) == 0
            winLen = winLen + 1;      % make it odd
        end
        kernel = ones(1, winLen) / winLen;

        % Express base velocities in EE frame (Rot is fixed)
        v_ee = Rot.' * v;   % 3 x N

        % Generate smooth noise in EE frame
        v_ee_noise = zeros(size(v_ee));
        for i = 1:3
            rawNoise    = randn(1, N);
            smoothNoise = conv(rawNoise, kernel, 'same');

            % Scale relative to that EE-axis speed
            scale = relAmp * max(abs(v_ee(i,:)) + eps);
            v_ee_noise(i,:) = scale * smoothNoise;
        end

        % Map EE-frame noise back to base frame
        v_noise_base = Rot * v_ee_noise;    % 3 x N

        % Noisy base-frame velocity
        v_noisy = v + v_noise_base;

        % Integrate noisy velocities to get noisy Cartesian path
        P_noisy       = zeros(size(P_act));
        P_noisy(:,1)  = P_act(:,1);
        for k = 2:N
            P_noisy(:,k) = P_noisy(:,k-1) + v_noisy(:,k-1) * dt;
        end
    else
        % No noise requested: keep original path
        P_noisy = P_act;
        % For later CSV export, define v_noisy equal to v when no noise
    end

    % Overwrite "actual" path with noisy one for the rest of the pipeline
    X_act = P_noisy(1,:);
    Y_act = P_noisy(2,:);
    Z_act = P_noisy(3,:);

    % -------------------------------------------------------------------------
    %  Impedance reference: nearest point on ideal circle (fixed radius)
    % -------------------------------------------------------------------------
    X_ref = zeros(1,N);
    Y_ref = zeros(1,N);
    Z_ref = zConst * ones(1,N);  % circle plane at fixed Z

    for k = 1:N
        dx = X_act(k) - xCenter;
        dy = Y_act(k) - yCenter;
        len = sqrt(dx*dx + dy*dy);

        if len < 1e-6
            % Avoid division by zero: if somehow at center, place on +X
            dx = radius;
            dy = 0;
            len = radius;
        end

        scale    = radius / len;
        X_ref(k) = xCenter + dx * scale;
        Y_ref(k) = yCenter + dy * scale;
    end

    % Cartesian error e = x_ref - x_act
    errX = X_ref - X_act;
    errY = Y_ref - Y_act;
    errZ = Z_ref - Z_act;   % should be ~0

    % -------------------------------------------------------------------------
    %  Error derivative for damping term
    % -------------------------------------------------------------------------
    derrX = zeros(1,N);
    derrY = zeros(1,N);
    derrZ = zeros(1,N);

    for k = 2:N-1
        derrX(k) = (errX(k+1) - errX(k-1)) / (2*dt);
        derrY(k) = (errY(k+1) - errY(k-1)) / (2*dt);
        derrZ(k) = (errZ(k+1) - errZ(k-1)) / (2*dt);
    end

    % Boundary handling
    derrX(1)   = derrX(2);
    derrX(end) = derrX(end-1);
    derrY(1)   = derrY(2);
    derrY(end) = derrY(end-1);
    derrZ(1)   = derrZ(2);
    derrZ(end) = derrZ(end-1);

    % -------------------------------------------------------------------------
    %  IK for noisy wandering path (vectorized)
    % -------------------------------------------------------------------------
    P_des      = [X_act; Y_act; Z_act];    % 3 x N
    R_des_seq  = repmat(Rot, 1, 1, N);     % 3 x 3 x N

    [Q, ~] = robot.ik.traj_rbt_mex(P_des, R_des_seq, q0); 
    q_act      = Q.';   % 7 x N

    % -------------------------------------------------------------------------
    %  Numeric differentiation: dq, ddq (from noisy path)
    % -------------------------------------------------------------------------
    dq  = zeros(nq, N);
    ddq = zeros(nq, N);

    for k = 2:N-1
        dq(:,k)  = (q_act(:,k+1) - q_act(:,k-1)) / (2*dt);
        ddq(:,k) = (q_act(:,k+1) - 2*q_act(:,k) + q_act(:,k-1)) / (dt^2);
    end

    % Boundary handling
    dq(:,1)    = dq(:,2);
    dq(:,end)  = dq(:,end-1);
    ddq(:,1)   = ddq(:,2);
    ddq(:,end) = ddq(:,end-1);

    % For compatibility with old naming
    dq_noisy  = dq;
    ddq_noisy = ddq;

    ddq_test = zeros(7,N); %#ok<NASGU>

    q_act     = movmean(q_act,     5, 2);
    dq_noisy  = movmean(dq_noisy,  5, 2);
    ddq_noisy = movmean(ddq_noisy, 5, 2);
    
    q_act(:,1:2)       = q_act(:,1:2);
    q_act(:,end-1:end) = q_act(:,end-1:end);
    
    dq_noisy(:,1:2)       = dq_noisy(:,1:2);
    dq_noisy(:,end-1:end) = dq_noisy(:,end-1:end);
    
    ddq_noisy(:,1:2)       = ddq_noisy(:,1:2);
    ddq_noisy(:,end-1:end) = ddq_noisy(:,end-1:end);

    % -------------------------------------------------------------------------
    %  Cartesian impedance parameters
    % -------------------------------------------------------------------------
    stiffnessLinearz = 1000.0;  % N/m
    damping          = 0.7;     % Ns/m (unit-like gain)

    K_lin = 150;
    D_lin = damping;

    Fx_imp = K_lin * errX + D_lin * derrX;
    Fy_imp = K_lin * errY + D_lin * derrY;
    Fz_imp = stiffnessLinearz * errZ + D_lin * derrZ;

    F_imp = [Fx_imp; Fy_imp; Fz_imp]; % 3 x N

    % -------------------------------------------------------------------------
    %  Human guiding wrench (gravity compensated)
    % -------------------------------------------------------------------------
    tau_human    = zeros(nq, N);
    wrench_human = zeros(6,  N);   % [Fx; Fy; Fz; Mx; My; Mz]

    wrench_dyn  = zeros(6, N);
    wrench_imp  = zeros(6, N);
    tau_full    = zeros(nq, N);
    tau_move    = zeros(nq, N);    % gravity-compensated "movement" torque

    for k = 1:N
        qk   = q_act(:,k);
        dqk  = dq_noisy(:,k);     % velocities from noisy path
        ddqk = ddq_noisy(:,k);    % accelerations from noisy path

        % Dynamics (assume h(q,dq) = C*dq + g)
        M      = robot.M(qk);              % [nq x nq]
        h_full = robot.h(qk, dqk);         % [nq x 1] = C*dq + g
        g      = robot.h(qk, zeros(nq,1)); % gravity only
        C_dq   = h_full - g;               % Coriolis/centrifugal

        % Full inverse dynamics torque (for simulation)
        tau_full(:,k) = M * ddqk + h_full;       % M*ddq + C*dq + g

        % "Movement torque" (gravity compensated, no g)
        tau_move(:,k) = M * ddqk + C_dq;         % M*ddq + C*dq

        % Jacobian
        J = robot.jacobian(qk);            % [6 x nq]

        % Impedance torque: tau_imp = J' * F_imp_full(6x1)
        F_imp_6 = [F_imp(:,k); 0; 0; 0];   % [6x1]
        tau_imp = J.' * F_imp_6;

        % Human torque: whatever remains after controller torque
        tau_human(:,k) = tau_move(:,k) - tau_imp;

        % Map joint torques to wrenches
        wrench_dyn(:,k)   = (J*J.') \ (J * tau_move(:,k));       % dynamic wrench
        wrench_imp(:,k)   = F_imp_6;                             % impedance wrench
        wrench_human(:,k) = (J*J.') \ (J * tau_human(:,k));      % human wrench
    end

    % -------------------------------------------------------------------------
    %  Features for GMM: error + human force
    % -------------------------------------------------------------------------
    Fx = wrench_human(1,:);    % [1 x N]
    Fy = wrench_human(2,:);   

    % -------------------------------------------------------------------------
    %  Plot X-Y to see the circle / wandering path
    % -------------------------------------------------------------------------
%     figure;
%     plot(X_act, Y_act, 'LineWidth', 0.5);
%     hold on
%     plot(X_des,Y_des,'--');
%     axis equal;
%     grid on;
%     xlabel('X [m]');
%     ylabel('Y [m]');
%     title('Wandering Circular Path (X-Y)');

    % -------------------------------------------------------------------------
    %  CSV export (optional)
    % -------------------------------------------------------------------------

    % Filtered X/Y for export (does not change upstream logic)


if ~isempty(fileName)
    % Build the CSV data with ONLY the requested columns
    data = [t(:), ...
            X_act(:), ...
            Y_act(:), ...
            errX(:), ...
            errY(:), ...
            Fx(:), ...
            Fy(:)];

    % Header
    header = {'t','X','Y','errX','errY','Fx','Fy'};

    % Convert to table and save
    T = array2table(data, 'VariableNames', header);
    writetable(T, fileName);
end


end

