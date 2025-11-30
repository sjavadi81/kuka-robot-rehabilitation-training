function fileName = generate_gmm_data(fourierParams, velNoiseParams, fileName)
%GENERATE_GMM_DATA  Generate wandering-circle GMM data and write to CSV.
%
%   fileName = GENERATE_GMM_DATA(fourierParams, velNoiseParams)
%   fileName = GENERATE_GMM_DATA(fourierParams, velNoiseParams, fileName)
%
%   INPUT:
%     fourierParams : struct with fields
%         .A_r   : [1 x Nr] radial amplitudes
%         .n_r   : [1 x Nr] radial frequencies
%         .A_t   : [1 x Nt] tangential amplitudes
%         .n_t   : [1 x Nt] tangential frequencies
%         .phi_r : [1 x <=Nr] (optional) radial phase shifts
%         .phi_t : [1 x <=Nt] (optional) tangential phase shifts
%
%     velNoiseParams : struct with fields (for smooth EE velocity noise)
%         .relAmp     : scalar, relative noise amplitude w.r.t. max |v_EE|
%                      (e.g. 0.10 -> 10% of max EE speed, default 0.10)
%         .corrTime   : scalar [s], correlation time / smoothness of noise
%                      (default 0.5 s; larger -> smoother noise)
%         .seed       : (optional) RNG seed for reproducibility
%         .noiseBoost : (optional) extra multiplier for noise amplitude
%                      (default 1.0; e.g. 3.0 for 3x stronger noise)
%         .plotEEVel  : (optional, logical) if true, plots X/Y EE velocities
%
%     fileName     : (optional) output CSV file name. If omitted,
%                    'gmm_data_generated.csv' is used.
%
%   OUTPUT:
%     fileName : the name of the CSV file written by writetable.
%
%   NOTE:
%     This function assumes KUKA_robot(), traj_rbt_mex, etc. are on the path.

    % ---------------------------------------------------------------------
    %  Handle inputs & defaults
    % ---------------------------------------------------------------------
    if nargin < 2 || isempty(velNoiseParams)
        velNoiseParams = struct();
    end

    if nargin < 3 || isempty(fileName)
        fileName = 'gmm_data_generated.csv';
    end

    % Velocity noise defaults
    if ~isfield(velNoiseParams, 'relAmp') || isempty(velNoiseParams.relAmp)
        velNoiseParams.relAmp = 0.10;  % 10% of max |v_EE|
    end
    if ~isfield(velNoiseParams, 'corrTime') || isempty(velNoiseParams.corrTime)
        velNoiseParams.corrTime = 0.5; % 0.5 s correlation time
    end
    if ~isfield(velNoiseParams, 'seed')
        velNoiseParams.seed = [];
    end
    if ~isfield(velNoiseParams, 'noiseBoost') || isempty(velNoiseParams.noiseBoost)
        velNoiseParams.noiseBoost = 1.0;
    end
    if ~isfield(velNoiseParams, 'plotEEVel') || isempty(velNoiseParams.plotEEVel)
        velNoiseParams.plotEEVel = false;
    end

    if ~isempty(velNoiseParams.seed)
        rng(velNoiseParams.seed);
    end

    relAmp     = velNoiseParams.relAmp;
    corrTime   = velNoiseParams.corrTime;
    noiseBoost = velNoiseParams.noiseBoost;

    % ---------------------------------------------------------------------
    %  Unpack Fourier parameters
    % ---------------------------------------------------------------------
    
    A_r   = fourierParams.A_r;
    n_r   = fourierParams.n_r;
    A_t   = fourierParams.A_t;
    n_t   = fourierParams.n_t;

    if isfield(fourierParams, 'phi_r')
        phi_r = fourierParams.phi_r;
    else
        phi_r = [];
    end

    if isfield(fourierParams, 'phi_t')
        phi_t = fourierParams.phi_t;
    else
        phi_t = [];
    end

    % Ensure phase arrays match amplitude arrays in length (pad with zeros)
    if numel(phi_r) < numel(A_r)
        phi_r(end+1:numel(A_r)) = 0;
    end

    if numel(phi_t) < numel(A_t)
        phi_t(end+1:numel(A_t)) = 0;
    end

    % ---------------------------------------------------------------------
    %  Robot model and initial pose
    % ---------------------------------------------------------------------
    addpath(fileparts(pwd));   % adjust if needed

    robot = KUKA_robot();
    nq    = robot.nq;

    % Initial joint configuration (deg -> rad)
    q0_deg = [81.015661, 41.013066, 0.000000, -73.226981, ...
              0.000000, 65.759954, -8.984339].';
    q0     = q0_deg * pi/180;

    % Starting EE pose and orientation
    [StartFrame, Rot] = robot.EE_pose(q0);   % StartFrame: [x;y;z], Rot: 3x3

    % ---------------------------------------------------------------------
    %  Time and phase
    % ---------------------------------------------------------------------
    radius    = 100e-3;     % 100 mm -> 0.1 m
    omega0    = 0.8;        % rad/s
    cycleTime = 2*pi/omega0;

    dt = 0.2;                       % 200 ms resolution
    t  = 0:dt:cycleTime+0.4;        % [1 x N]
    N  = numel(t);

    theta = omega0 * t;             % phase angle in [0, 2*pi]

    % ---------------------------------------------------------------------
    %  Ideal circle
    % ---------------------------------------------------------------------
    xCenter = StartFrame(1);
    yCenter = StartFrame(2);
    zConst  = StartFrame(3);

    X_des = xCenter + radius * cos(theta);
    Y_des = yCenter + radius * sin(theta);
    Z_des = zConst  + 0 * t;

    % ---------------------------------------------------------------------
    %  Radial / tangential basis
    % ---------------------------------------------------------------------
    er_x = cos(theta);    % radial unit x
    er_y = sin(theta);    % radial unit y

    et_x = -sin(theta);   % tangential unit x (CCW)
    et_y =  cos(theta);   % tangential unit y (CCW)

    % ---------------------------------------------------------------------
    %  Fourier-style deviations for wandering path
    % ---------------------------------------------------------------------
    delta_r = zeros(1, N);
    for i = 1:numel(A_r)
        delta_r = delta_r + A_r(i) * sin(n_r(i) * theta + phi_r(i));
    end

    delta_t = zeros(1, N);
    for i = 1:numel(A_t)
        delta_t = delta_t + A_t(i) * sin(n_t(i) * theta + phi_t(i));
    end

    % ---------------------------------------------------------------------
    %  Actual path: desired + deviation (wandering circle)
    % ---------------------------------------------------------------------
    X_act = X_des + delta_r .* er_x + delta_t .* et_x;
    Y_act = Y_des + delta_r .* er_y + delta_t .* et_y;
    Z_act = Z_des;   % keep Z the same

    P_act = [X_act; Y_act; Z_act];   % 3 x N, base frame

    % ---------------------------------------------------------------------
    %  Add smooth noise to Cartesian velocities in EE frame BEFORE IK
    % ---------------------------------------------------------------------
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
            scale = noiseBoost * relAmp * max(abs(v_ee(i,:)) + eps);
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
        v_noisy = v;
        P_noisy = P_act;
    end

    % Optional: plot EE X/Y velocities before & after noise
    if velNoiseParams.plotEEVel
        figure;
        subplot(2,1,1);
        plot(t, v(1,:), 'LineWidth', 1.2); hold on;
        plot(t, v_noisy(1,:), 'LineWidth', 1.2);
        grid on;
        xlabel('Time [s]');
        ylabel('v_x [m/s]');
        title('EE Cartesian Velocity – X axis');
        legend('Original','Noisy');

        subplot(2,1,2);
        plot(t, v(2,:), 'LineWidth', 1.2); hold on;
        plot(t, v_noisy(2,:), 'LineWidth', 1.2);
        grid on;
        xlabel('Time [s]');
        ylabel('v_y [m/s]');
        title('EE Cartesian Velocity – Y axis');
        legend('Original','Noisy');
    end

    % Overwrite "actual" path with noisy one for the rest of the pipeline
    X_act = P_noisy(1,:);
    Y_act = P_noisy(2,:);
    Z_act = P_noisy(3,:);

    % ---------------------------------------------------------------------
    %  Impedance reference: nearest point on ideal circle
    % ---------------------------------------------------------------------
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

    % ---------------------------------------------------------------------
    %  Error derivative for damping term
    % ---------------------------------------------------------------------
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

    % ---------------------------------------------------------------------
    %  IK for noisy wandering path (vectorized)
    % ---------------------------------------------------------------------
    P_des      = [X_act; Y_act; Z_act];    % 3 x N
    R_des_seq  = repmat(Rot, 1, 1, N);     % 3 x 3 x N

    [Q, infos] = robot.ik.traj_rbt_mex(P_des, R_des_seq, q0); %#ok<ASGLU>
    q_act      = Q.';   % 7 x N

    % ---------------------------------------------------------------------
    %  Numeric differentiation: dq, ddq (from noisy path)
    % ---------------------------------------------------------------------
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

    % ---------------------------------------------------------------------
    %  Cartesian impedance parameters
    % ---------------------------------------------------------------------
    stiffnessLinearz = 1000.0;  % N/m
    damping          = 0.7;     % Ns/m (unit-like gain)

    K_lin = 150;
    D_lin = damping;

    Fx_imp = K_lin * errX + D_lin * derrX;
    Fy_imp = K_lin * errY + D_lin * derrY;
    Fz_imp = stiffnessLinearz * errZ + D_lin * derrZ;

    F_imp = [Fx_imp; Fy_imp; Fz_imp]; % 3 x N

    % ---------------------------------------------------------------------
    %  Human guiding wrench (gravity compensated)
    % ---------------------------------------------------------------------
    tau_human    = zeros(nq, N);
    wrench_human = zeros(6,  N);   % [Fx; Fy; Fz; Mx; My; Mz]

    wrench_dyn  = zeros(6, N);
    wrench_imp  = zeros(6, N);

    for k = 1:N
        qk   = q_act(:,k);
        dqk  = dq_noisy(:,k);     % velocities from noisy path
        ddqk = ddq_noisy(:,k);    % accelerations from noisy path

        % Dynamics (assume h(q,dq) = C*dq + g)
        M      = robot.M(qk);              % [nq x nq]
        h_full = robot.h(qk, dqk);         % [nq x 1] = C*dq + g
        g      = robot.h(qk, zeros(nq,1)); % gravity only
        C_dq   = h_full - g;               % Coriolis/centrifugal

        % "Movement torque" (gravity compensated)
        tau_move = M * ddqk + C_dq;        % [nq x 1]

        % Jacobian
        J = robot.jacobian(qk);            % [6 x nq]

        % Impedance torque: tau_imp = J' * F_imp_full(6x1)
        F_imp_6 = [F_imp(:,k); 0; 0; 0];   % [6x1]
        tau_imp = J.' * F_imp_6;

        % Human torque: whatever remains after controller torque
        tau_human(:,k) = tau_move - tau_imp;

        % Map joint torques to wrenches
        % Map joint torques to wrenches (robust to singular J)
        wrench_dyn(:,k)   = pinv(J.') * tau_move;        % dynamic wrench (min-norm F)
        wrench_imp(:,k)   = F_imp_6;                     % impedance wrench (already in task space)
        wrench_human(:,k) = pinv(J.') * tau_human(:,k);  % human wrench (min-norm F)

    end

    % ---------------------------------------------------------------------
    %  Features for GMM: error + human force
    % ---------------------------------------------------------------------
    Fx = wrench_human(1,:);   % [1 x N]
    Fy = wrench_human(2,:);

    % Build table (same structure as your original)
    T = table( t.', ...        % time
               X_act.', ...    % actual X
               Y_act.', ...    % actual Y
               errX.', ...     % error in X
               errY.', ...     % error in Y
               Fx.', ...       % force X
               Fy.', ...       % force Y
               'VariableNames', {'t','X','Y','errX','errY','Fx','Fy'} );

    % Write table to CSV with header
    writetable(T, fileName);
end
