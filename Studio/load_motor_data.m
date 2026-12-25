function [data, info, uniform] = load_motor_data(folder)
% Load a Robot Studio run for analysis.
%   [data, info] = load_motor_data("aq-j5-...")
%     data: table of measured samples; missing values are NaN.
%   [data, info, uniform] = load_motor_data("aq-j5-...")
%     uniform: timetable on an exact sample grid for System Identification.
%     It is LINEARLY INTERPOLATED from each signal's own measured times, and is
%     refused if the run has missing samples.
info = jsondecode(fileread(fullfile(folder, "matlab_info.json")));
data = readtable(fullfile(folder, "matlab_data.csv"));
if ~info.complete
    warning("Run is incomplete. Check info.problems before fitting.");
end
if nargout < 3
    return
end
assert(info.complete && all(data.all_valid == 1), ...
    "Uniform data needs a complete run with no missing samples.");
Ts = 1 / info.rate_hz;
t = data.time_s;
times = {t, t, t + data.current_offset_s, t + data.voltage_offset_s, t + data.pwm_offset_s};
names = ["position_counts", "velocity_rpm", "current_A", "voltage_V", "pwm_raw"];
first = max(cellfun(@min, times));
last = min(cellfun(@max, times));
grid = (first:Ts:last)';
values = zeros(numel(grid), numel(names));
for k = 1:numel(names)
    values(:, k) = interp1(times{k}, data.(names(k)), grid, "linear");
end
uniform = array2timetable(values, "RowTimes", seconds(grid), "VariableNames", cellstr(names));
end
