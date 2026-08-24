%% Generate standalone C++ for the Simulink slip detector/compensator core.
clearvars;
clc;

scriptDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(scriptDir);
outputDir = fullfile(projectDir, 'ros2_deployment', ...
    'measurement_robot_cpp_controller', 'src', 'generated');

if ~isfolder(outputDir)
    mkdir(outputDir);
end
addpath(scriptDir);

cfg = coder.config('lib');
cfg.TargetLang = 'C++';
cfg.GenCodeOnly = true;
cfg.GenerateReport = true;
cfg.FilePartitionMethod = 'MapMFileToCFile';

sensorPrototype = zeros(1, 23);
codegen('-config', cfg, 'slip_controller_core', '-args', ...
    {0.0, 0.0, sensorPrototype, false, 0.033, 0.150, 0.005, 0.010}, ...
    '-d', outputDir);

% MATLAB's generated rtwtypes.h includes an installation-only MATLAB
% header. Replace it so the ROS package remains standalone.
copyfile(fullfile(scriptDir, 'portable_rtwtypes.h'), ...
    fullfile(outputDir, 'rtwtypes.h'), 'f');

fprintf('Generated standalone C++ in %s\n', outputDir);
