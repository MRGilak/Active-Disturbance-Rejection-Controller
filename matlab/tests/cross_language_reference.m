function cross_language_reference(outputFolder)
%CROSS_LANGUAGE_REFERENCE Write MATLAB and Simulink results for the cross-language test.
%   CROSS_LANGUAGE_REFERENCE(outputFolder) runs the closed loops compared by
%   python/tests/test_cross_language.py and writes matlab.csv. If Simulink is
%   available it also runs the cascaded second-order model and writes
%   simulink.csv. Keep in sync with that file and with
%   cpp/adrc/tests/cross_language_runner.cpp.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'matlab'));

dt = 0.001;
time = (0:4000)' * dt;
reference = double((0:4000)' >= 2000);

% Exact zero-order-hold discretization of 1 / (s^2 + 10 s + 16)
discrete = expm([0 1 0; -16 -10 1; 0 0 0] * dt);
Ad = discrete(1:2, 1:2);
Bd = discrete(1:2, 3);

standard = adrc.ADRC(2);
standard.initialize('Tsettle', 0.5, 'kob', 10, 'b0', 1, 'dT', dt);
cascaded = adrc.ADRC(2);
cascaded.initialize('omega_c', 12, 'omega_o', [120 240], 'b0', 1, 'dT', dt, ...
    'numObservers', 2, 'estimateLayers', [2; 2]);
% Tracking differentiator, input delay and active saturation
constrained = adrc.ADRC(2);
constrained.initialize('omega_c', 8, 'omega_o', 80, 'b0', 1, 'dT', dt, ...
    'uMin', -5, 'uMax', 18, 'inputDelay', 0.005, ...
    'TD_method', 'euler', 'TD_params', {0.99});
firstOrder = adrc.ADRC(1);
firstOrder.initialize('omega_c', 4, 'omega_o', 40, 'b0', 0.125, 'dT', dt);

controllers = {standard, cascaded, constrained, firstOrder};
count = numel(controllers);
y = zeros(numel(time), count);
fest = zeros(numel(time), count);
for i = 1:count
    x = zeros(2, 1);
    for k = 1:numel(time)
        y(k, i) = x(1);
        u = controllers{i}.step(reference(k), x(1));
        fest(k, i) = controllers{i}.getEstimatedDisturbance();
        x = Ad * x + Bd * u;
    end
end
writeResults(fullfile(outputFolder, 'matlab.csv'), [time, y, fest]);

if ~isempty(ver('Simulink')) && license('test', 'Simulink')
    model = fullfile(root, 'simulink', 'cascaded adrc', 'second_order.slx');
    writeResults(fullfile(outputFolder, 'simulink.csv'), simulateModel(model, time));
end
end

function data = simulateModel(model, time)
% The continuous model holds the standard and the cascaded loop.
[~, name] = fileparts(model);
load_system(model);
cleanup = onCleanup(@() close_system(name, 0));
output = sim(name, 'StopTime', num2str(time(end)), 'Solver', 'ode4', ...
    'FixedStep', num2str(time(2) - time(1)), 'ReturnWorkspaceOutputs', 'on');
data = [time, sample(output.get('y'), time), sample(output.get('y_cascaded'), time)];
end

function values = sample(signal, time)
if isa(signal, 'timeseries')
    signal = [signal.Time(:), squeeze(signal.Data)];
end
values = interp1(signal(:, 1), signal(:, 2), time, 'previous', 'extrap');
end

function writeResults(file, data)
writelines(join(compose('%.17g', data), ','), file);
end
