function ModelValidation()
% MODELVALIDATION
%   Validate KUKA iiwa14 dynamic models vs real robot logs.
%
%   Uses:
%     - CSV log: SmartServo.csv
%     - Your model:    KUKA_robot()  (Pinocchio/CasADi)
%     - MATLAB model:  rigidBodyTree from iiwa14 URDF (Robotics System Toolbox)
%
%   Steps:
%     1) Load and clean data
%     2) Compute q, dq, ddq
%     3) Compute torques from both models
%     4) Apply joint-wise sign fix (joints 2 and 4)
%     5) Compare against tau_meas and tau_meas - tau_ext
%     6) Static checks at several low-speed poses

    %% 1) Build your Pinocchio / CasADi model
    robot_pin = KUKA_robot();   % your wrapper

    %% 2) Load CSV
    csv_path = "C:\Users\shayan\Desktop\Kuka iiwa14 model\csv\SmartServo.csv";
    data = readtable(csv_path, 'VariableNamingRule', 'preserve');

    % Raw timestamps
    t_ms_raw = double(data.t_ms);

    % Valid timestamps: positive and non-decreasing
    is_nonneg   = t_ms_raw > 0;
    dt_ms       = diff(t_ms_raw);
    is_monotone = [true; dt_ms >= 0];

    % Drop rows with NaNs in critical cols
    nan_cols = [ ...
        data.tau_meas_1, data.tau_meas_2, data.tau_meas_3, ...
        data.tau_meas_4, data.tau_meas_5, data.tau_meas_6, data.tau_meas_7, ...
        data.q1, data.q2, data.q3, data.q4, data.q5, data.q6, data.q7 ...
    ];
    valid_nans = all(~isnan(nan_cols), 2);

    valid = is_nonneg & is_monotone & valid_nans;
    if ~all(valid)
        warning('Some rows have invalid timestamps or NaNs. They will be removed.');
    end

    data = data(valid, :);
    t_ms = double(data.t_ms);

    % Time in seconds, starting at 0
    t = (t_ms - t_ms(1)) / 1000.0;
    N = length(t);
    fprintf('Loaded %d valid samples. Duration: %.3f s\n', N, t(end));

    %% 3) Extract joint states and torques
    % Joint positions [rad]
    q = [ data.q1, data.q2, data.q3, ...
          data.q4, data.q5, data.q6, data.q7 ];                % [N x 7]

    % Measured torques [Nm]
    tau_meas = [ data.tau_meas_1, data.tau_meas_2, data.tau_meas_3, ...
                 data.tau_meas_4, data.tau_meas_5, data.tau_meas_6, data.tau_meas_7 ];

    % External torques [Nm] (estimated by KUKA)
    tau_ext = [ data.tau_ext_1, data.tau_ext_2, data.tau_ext_3, ...
                data.tau_ext_4, data.tau_ext_5, data.tau_ext_6, data.tau_ext_7 ];

    % Internal torque estimate from KUKA
    tau_internal = tau_meas - tau_ext;

    % Diagnostic: mean |tau_ext|
    mean_abs_ext = mean(abs(tau_ext), 1, 'omitnan');
    fprintf('\nMean |tau_ext| per joint [Nm] (omit NaNs):\n');
    for j = 1:7
        fprintf('  Joint %d: %.4f Nm\n', j, mean_abs_ext(j));
    end

    %% 4) Numerical differentiation -> dq, ddq
    dq  = zeros(N, 7);
    ddq = zeros(N, 7);

    for j = 1:7
        dq(:, j)  = gradient(q(:, j),  t);   % dq/dt
        ddq(:, j) = gradient(dq(:, j), t);   % d²q/dt²
    end

    % Optional mild smoothing (commented out)
    % window = 5;
    % for j = 1:7
    %     dq(:, j)  = smoothdata(dq(:, j),  'movmean', window);
    %     ddq(:, j) = smoothdata(ddq(:, j), 'movmean', window);
    % end

    %% 5) Compute torques from your Pinocchio model
    tau_model_pin = zeros(N, 7);

    for i = 1:N
        qi   = q(i, :).';
        dqi  = dq(i, :).';
        ddqi = ddq(i, :).';

        M = robot_pin.M(qi);
        h = robot_pin.h(qi, dqi);    % gravity + Coriolis + friction (your design)

        tau_model_pin(i, :) = (M * ddqi + h).';
    end

    %% 6) Build MATLAB rigidBodyTree model (Robotics System Toolbox)
    % Adjust path to your iiwa14 URDF:
    urdf_path = "iiwa14.urdf";  % <-- CHANGE THIS if needed

    robot_rbt = [];
    try
        robot_rbt = importrobot(urdf_path);
        robot_rbt.DataFormat = 'row';
        robot_rbt.Gravity    = [0 0 -9.81];
        fprintf('\nRobotics System Toolbox model loaded from "%s".\n', urdf_path);
    catch ME
        warning('Could not import URDF "%s": %s\nSkipping RBT comparison.', urdf_path, ME.message);
    end

    tau_model_rbt = [];
    if ~isempty(robot_rbt)
        tau_model_rbt = zeros(N, 7);
        for i = 1:N
            tau_model_rbt(i, :) = inverseDynamics(robot_rbt, q(i, :), dq(i, :), ddq(i, :));
        end
    end

    %% 7) Apply joint-wise sign fix (joints 2 & 4)
    % 1 = keep sign, -1 = invert sign
    flip = [1 -1 1 -1 1 1 1];       % [J1..J7]

    tau_model_pin_flipped = tau_model_pin .* flip;
    if ~isempty(tau_model_rbt)
        tau_model_rbt_flipped = tau_model_rbt .* flip;
    end

    %% 8) Drop edge samples (derivative artifacts)
    margin = 10;
    if 2 * margin >= N
        error('Not enough samples for the chosen margin.');
    end

    idx = (margin+1):(N-margin);

    t_plot             = t(idx);
    tau_meas_plot      = tau_meas(idx, :);
    tau_ext_plot       = tau_ext(idx, :);
    tau_int_plot       = tau_internal(idx, :);
    tau_pin_plot       = tau_model_pin_flipped(idx, :);
    dq_plot            = dq(idx, :);
    q_plot             = q(idx, :);

    if ~isempty(tau_model_rbt)
        tau_rbt_plot   = tau_model_rbt_flipped(idx, :);
    end

    %% 9) RMSE for your model
    err_meas_pin = tau_meas_plot - tau_pin_plot;
    err_int_pin  = tau_int_plot  - tau_pin_plot;

    rmse_meas_pin = sqrt(mean(err_meas_pin.^2, 1));
    rmse_int_pin  = sqrt(mean(err_int_pin.^2,  1));

    fprintf('\nRMSE (your Pinocchio model, flipped) vs tau_meas [Nm]:\n');
    for j = 1:7
        fprintf('  Joint %d: %.4f Nm\n', j, rmse_meas_pin(j));
    end

    fprintf('\nRMSE (your Pinocchio model, flipped) vs tau_meas - tau_ext [Nm]:\n');
    for j = 1:7
        fprintf('  Joint %d: %.4f Nm\n', j, rmse_int_pin(j));
    end

    %% 10) RMSE for Robotics System Toolbox model (if available)
    if ~isempty(tau_model_rbt)
        err_meas_rbt = tau_meas_plot - tau_rbt_plot;
        err_int_rbt  = tau_int_plot  - tau_rbt_plot;

        rmse_meas_rbt = sqrt(mean(err_meas_rbt.^2, 1));
        rmse_int_rbt  = sqrt(mean(err_int_rbt.^2,  1));

        fprintf('\nRMSE (RBT model, flipped) vs tau_meas [Nm]:\n');
        for j = 1:7
            fprintf('  Joint %d: %.4f Nm\n', j, rmse_meas_rbt(j));
        end

        fprintf('\nRMSE (RBT model, flipped) vs tau_meas - tau_ext [Nm]:\n');
        for j = 1:7
            fprintf('  Joint %d: %.4f Nm\n', j, rmse_int_rbt(j));
        end
    end

    %% 11) Sign correlation (sanity check, your model)
    sign_corr = zeros(1, 7);
    for j = 1:7
        sign_corr(j) = sign(sum(tau_meas_plot(:, j) .* tau_pin_plot(:, j)));
    end
    fprintf('\nSign correlation your model (1 = same sign):\n');
    disp(sign_corr);

    %% 12) Plot comparison (your model)
    figure('Name','KUKA iiwa14 torque comparison (your model)','NumberTitle','off');
    for j = 1:7
        subplot(4, 2, j); hold on; grid on;
        plot(t_plot, tau_meas_plot(:, j), 'k',  'LineWidth', 1.0);
        plot(t_plot, tau_int_plot(:, j),  'b',  'LineWidth', 1.0);
        plot(t_plot, tau_pin_plot(:, j),  'r--','LineWidth', 1.2);
        xlabel('time [s]');
        ylabel(sprintf('\\tau_%d [Nm]', j));
        title(sprintf('Joint %d', j));
        legend('measured','measured - ext','model (Pin, flipped)','Location','best');
    end
    sgtitle('KUKA iiwa14: measured vs your Pinocchio model (with flips)');

    %% 13) Optional: plot Robotics Toolbox model
    if ~isempty(tau_model_rbt)
        figure('Name','KUKA iiwa14 torque comparison (RBT model)','NumberTitle','off');
        for j = 1:7
            subplot(4, 2, j); hold on; grid on;
            plot(t_plot, tau_meas_plot(:, j), 'k',  'LineWidth', 1.0);
            plot(t_plot, tau_int_plot(:, j),  'b',  'LineWidth', 1.0);
            plot(t_plot, tau_rbt_plot(:, j),  'g--','LineWidth', 1.2);
            xlabel('time [s]');
            ylabel(sprintf('\\tau_%d [Nm]', j));
            title(sprintf('Joint %d', j));
            legend('measured','measured - ext','model (RBT, flipped)','Location','best');
        end
        sgtitle('KUKA iiwa14: measured vs RBT rigidBodyTree model (with flips)');
    end

    %% 14) Static checks at multiple low-speed poses (both models)
    speed_norm = vecnorm(dq_plot, 2, 2);    % ||dq|| at plot indices

    % Try several thresholds until we get at least some "static-ish" samples
    candidate_thresholds = [0.02 0.05 0.1 0.2];  % rad/s
    static_candidates = [];
    static_thresh = NaN;
    for th = candidate_thresholds
        static_candidates = find(speed_norm < th);
        if ~isempty(static_candidates)
            static_thresh = th;
            break;
        end
    end

    if isempty(static_candidates)
        warning('No static-ish samples found even below 0.2 rad/s.');
        return;
    end

    K = min(5, numel(static_candidates));
    rng(0);
    chosen_idx = static_candidates(randperm(numel(static_candidates), K));

    fprintf('\nStatic-ish checks at %d poses (threshold %.4f rad/s):\n', K, static_thresh);

    for k = 1:K
        i_plot = chosen_idx(k);
        i_full = idx(i_plot);

        qi   = q(i_full, :).';
        dqi  = dq(i_full, :).';

        % Your model: gravity+friction at dq=0
        tau_pin_static = robot_pin.h(qi, zeros(7,1));  % 7x1
        tau_pin_static_flipped = tau_pin_static .* flip.';

        % RBT gravity-only
        if ~isempty(robot_rbt)
            tau_rbt_static = gravityTorque(robot_rbt, q(i_full, :));
            tau_rbt_static_flipped = tau_rbt_static(:) .* flip.';
        else
            tau_rbt_static_flipped = nan(7,1);
        end

        tau_meas_static = tau_meas(i_full, :).';
        tau_ext_static  = tau_ext(i_full, :).';
        tau_int_static  = tau_meas_static - tau_ext_static;

        fprintf('\nStatic-ish pose %d at t = %.3f s, ||dq|| = %.4f rad/s (full index %d):\n', ...
                k, t(i_full), norm(dqi), i_full);

        T = table((1:7).', tau_meas_static, tau_int_static, ...
                  tau_pin_static_flipped, tau_rbt_static_flipped, ...
            'VariableNames', {'Joint','tau_meas','tau_meas_minus_ext', ...
                              'tau_model_static_pin_flipped', ...
                              'tau_model_static_rbt_flipped'});
        disp(T);
    end

    fprintf('\nDone.\n');
end
