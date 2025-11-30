% Make sure the output folder exists (relative to current folder)
clearvars ;clc;

outDir = "csvGenNew";   % this is a *relative* folder
if ~exist(outDir, "dir")
    mkdir(outDir);
end
profile on
for k = 1:1000
    % example: "mydata/circle_run_01.csv", "mydata/circle_run_02.csv", ...
    fileName = fullfile(outDir, sprintf("circle_run_%02d.csv", k));

    generateWanderingCircleCSV(fileName);
end
profile viewer