function [data, info, uniform] = load_motor_data(source)
% LOAD_MOTOR_DATA  Read a Robot Studio "matlab_data.csv" recording.
%
%   data = load_motor_data("C:\path\to\run folder")
%   data = load_motor_data("C:\path\to\matlab_data.csv")
%   [data, info] = load_motor_data(...)
%     info: matlab_info.json of a standstill capture; empty struct otherwise.
%   [data, info, uniform] = load_motor_data(...)
%     uniform: timetable on an exact sample grid for System Identification.
%     It is LINEARLY INTERPOLATED from each signal's own measured times, and is
%     refused if samples are missing. Signals never recorded are left out.
%
% data is a table with one row per sample. Missing values are NaN and are
% never filled in. Columns written by Robot Studio:
%   timestamp                 laptop date and clock time of the sample (datetime;
%                             NaT for standstill captures and older files)
%   time_s                    time of the position sample, from the first sample
%   position_counts           0x6064, encoder counts
%   velocity_rpm              0x606C / 10
%   current_A                 0x6078 / 2000
%   voltage_V                 0x6079 / 327   (supply voltage, not phase voltage)
%   pwm_percent               0x2613 / 327.68 (-100 .. +100)
%   command_velocity_rpm      Mode 3 velocity request
%   command_position_counts   Mode 1 or 7 position request
%   step, statusword          test step and drive statusword
%   velocity_time_s, current_time_s, voltage_time_s, pwm_time_s
%                             when each signal was actually read
%   sample_id, time_us, operating_mode, target_velocity_raw, ... feedback_valid
%                             unscaled drive values and Tiva times in microseconds,
%                             for load_estimation_data
%   gear_ratio, output_angle_deg, output_velocity_rpm, output_command_rpm
%                             the same position and speed after the gearbox
% Two columns are added here:
%   velocity_rad_s            velocity_rpm * 2*pi/60
%   applied_voltage_V         pwm_percent/100 * voltage_V
%
% position_counts, velocity_rpm, command_velocity_rpm and velocity_rad_s are at
% the MOTOR, before the gearbox (motor-end encoder, 32768 counts per turn, in the
% AVATAR datasheet). The scales are from the AVATAR manual. The sign of the
% current is not confirmed.
arguments
    source (1,1) string
end
if isfolder(source)
    source = fullfile(source, "matlab_data.csv");
end
if ~isfile(source)
    error("load_motor_data:notFound", "File not found: %s", char(source));
end
names = ["time_s","position_counts","velocity_rpm","current_A","voltage_V", ...
    "pwm_percent","command_velocity_rpm","command_position_counts","step", ...
    "statusword","velocity_time_s","current_time_s","voltage_time_s","pwm_time_s"];
opts = detectImportOptions(source, "FileType", "text", "Delimiter", ",");
if ~all(ismember(names, string(opts.VariableNames)))
    error("load_motor_data:columns", "Not a Robot Studio matlab_data.csv file: %s", char(source));
end
opts = setvartype(opts, cellstr(names), "double");
hasClock = ismember("timestamp", string(opts.VariableNames));
if hasClock
    opts = setvartype(opts, "timestamp", "char");
end
data = readtable(source, opts);
info = struct;
infoFile = fullfile(fileparts(source), "matlab_info.json");
if isfile(infoFile)
    info = jsondecode(fileread(infoFile));
    if ~info.complete
        warning("load_motor_data:incomplete", "Run is incomplete. Check info.problems before fitting.");
    end
end
if hasClock
    clock = NaT(height(data), 1, "Format", "yyyy-MM-dd HH:mm:ss.SSS");
    present = strlength(string(data.timestamp)) > 0;
    clock(present) = datetime(string(data.timestamp(present)), ...
        "InputFormat", "yyyy-MM-dd HH:mm:ss.SSS", "Format", "yyyy-MM-dd HH:mm:ss.SSS");
    data.timestamp = clock;
end
if height(data) < 2 || any(~isfinite(data.time_s)) || any(diff(data.time_s) <= 0)
    error("load_motor_data:time", "The time column must be increasing, with at least two samples.");
end
data.velocity_rad_s = data.velocity_rpm * 2*pi/60;
data.applied_voltage_V = data.pwm_percent/100 .* data.voltage_V;
fprintf("%d samples, %.2f s, about %.1f Hz. Current recorded: %s. PWM recorded: %s.\n", ...
    height(data), data.time_s(end), 1/median(diff(data.time_s)), ...
    mat2str(any(isfinite(data.current_A))), mat2str(any(isfinite(data.pwm_percent))));
if nargout > 2
    uniform = uniform_grid(data, info);
end
end

function uniform = uniform_grid(data, info)
Ts = median(diff(data.time_s));
if isfield(info, "rate_hz") && ~isempty(info.rate_hz)
    Ts = 1/info.rate_hz;
end
if isfield(info, "complete") && ~info.complete
    error("load_motor_data:gaps", "Uniform data needs a complete run.");
end
if max(diff(data.time_s)) > 1.5*Ts
    error("load_motor_data:gaps", ...
        "Uniform data needs evenly spaced samples; the largest gap is %.3f s at a %.3f s period.", ...
        max(diff(data.time_s)), Ts);
end
signals = ["position_counts","velocity_rpm","current_A","voltage_V","pwm_percent"];
clocks = ["time_s","velocity_time_s","current_time_s","voltage_time_s","pwm_time_s"];
present = arrayfun(@(n) any(isfinite(data.(n))), signals);
signals = signals(present);
clocks = clocks(present);
for k = 1:numel(signals)
    if any(~isfinite(data.(signals(k)))) || any(~isfinite(data.(clocks(k))))
        error("load_motor_data:gaps", "Uniform data needs every sample of %s.", char(signals(k)));
    end
end
first = max(arrayfun(@(n) data.(n)(1), clocks));
last = min(arrayfun(@(n) data.(n)(end), clocks));
grid = (first:Ts:last)';
values = zeros(numel(grid), numel(signals));
for k = 1:numel(signals)
    values(:, k) = interp1(data.(clocks(k)), data.(signals(k)), grid, "linear");
end
uniform = array2timetable(values, "RowTimes", seconds(grid), "VariableNames", cellstr(signals));
end
