%% ========================================================================
%  Script: generate_all_datasets.m
%  Generates randomized wandering-circle datasets using generate_gmm_data()
%  with smooth EE-frame velocity noise parameters.
% ========================================================================

clc; clear; close all;

%% --- Relative folder setup ----------------------------------------------
% Save inside: <current_folder>/csv_gen/

saveDir = fullfile(pwd, "csv_gen");

if ~exist(saveDir, "dir")
    mkdir(saveDir);
end

%% --- Generate multiple randomized datasets ------------------------------

numFiles = 200;

for k = 1:numFiles
    
    % --- Random Fourier parameters (meaningful ranges) -------------------
    
    % Radial amplitudes (0.1–7 mm)
    fourierParams.A_r = 0.0001 + (0.007 - 0.0001) * rand(1,5);

    % Radial frequencies (sorted)
    fourierParams.n_r = sort(randi([1 12], 1, 5));

    % Tangential amplitudes (0.2–4 mm)
    fourierParams.A_t = 0.0002 + (0.004 - 0.0002) * rand(1,2);

    % Tangential frequencies (sorted)
    fourierParams.n_t = sort(randi([1 8], 1, 2));

    % Random phase shifts (scaled 0 → π, like before)
    fourierParams.phi_r = 2*pi * rand(1,5) * 0.5;
    fourierParams.phi_t = 2*pi * rand(1,2) * 0.5;

    % --- Random smooth EE velocity-noise parameters ----------------------
    % relAmp     : relative to max |v_EE| (we use stronger noise here)
    % corrTime   : correlation time of noise in EE frame
    % noiseBoost : extra multiplier on noise amplitude
    % seed       : per-dataset seed for reproducibility

    velNoiseParams.relAmp     = 0.30 + 0.40 * rand();   % 30–70% of max EE speed
    velNoiseParams.corrTime   = 0.05 + 0.25 * rand();   % 0.05–0.30 s (faster jitter)
    velNoiseParams.noiseBoost = 2.0 + 2.0 * rand();     % 2–4x extra boost
    velNoiseParams.seed       = k;                      % deterministic per run
    velNoiseParams.plotEEVel  = false;                  % no plots in batch mode

    % Filename with relative path
    outName = fullfile(saveDir, sprintf("gmm_run_%03d.csv", k));

    % Call generator (new API: EE velocity noise before IK)
    % generate_gmm_data(fourierParams, velNoiseParams, fileName)
    generate_gmm_data(fourierParams, velNoiseParams, outName);

end

disp("All datasets successfully generated!");
