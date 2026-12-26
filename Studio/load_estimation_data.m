function data = load_estimation_data(source, motor, repository)
% LOAD_ESTIMATION_DATA  Robot Studio recording for ParameterEstimation_Testbench.
%
%   data = load_estimation_data(source, motor, repository)
%     source       run folder or its matlab_data.csv (Mode 3 recordings only)
%     motor        "M6030G9" (joints 4-6), "M8010" (joints 1, 3) or "M8025" (joint 2)
%     repository   folder of the GPRobot_ControlTestBench repository
%
% Uses that repository's own functions: import_experiment_data,
% convert_experiment_to_si and prepare_experiment_channels. The result has
%   data.raw       the unscaled drive values
%   data.si        output-side SI units, one row per sample
%   data.channels  command, position, velocity and current with their own times
%   data.applied_voltage_V   PWM fraction times supply voltage, one per row
%
% The scales are PROVISIONAL: from the datasheet and manual (motor-end encoder,
% gear 9:1 or 101:1), not yet measured. See docs/PARAMETER_ESTIMATION.md.
arguments
    source (1,1) string
    motor (1,1) string {mustBeMember(motor, ["M6030G9","M8010","M8025"])}
    repository (1,1) string {mustBeFolder}
end
if isfolder(source)
    source = fullfile(source, "matlab_data.csv");
end
functions = fullfile(repository, "ControlIntegration", "ParameterEstimation");
if ~isfile(fullfile(functions, "import_experiment_data.m"))
    error("load_estimation_data:repository", ...
        "import_experiment_data.m was not found under %s", char(functions));
end
addpath(functions);

gear = 9;
if motor ~= "M6030G9"
    gear = 101;
end
raw = import_experiment_data(char(source));
scale = struct( ...
    "position_rad_per_count", 2*pi/(32768*gear), ...
    "position_zero_raw", raw.actual_position_raw(find(isfinite(raw.actual_position_raw), 1)), ...
    "velocity_rad_s_per_raw", 2*pi/(60*10*gear), ...
    "target_velocity_rad_s_per_raw", 2*pi/(60*gear), ...
    "current_A_per_raw", 1/2000, ...
    "status", "provisional");
scale.status = char(scale.status);
data = prepare_experiment_channels(convert_experiment_to_si(raw, scale));
data.motor = motor;
data.gear_ratio = gear;
data.applied_voltage_V = raw.pwm_output_raw/32768 .* raw.system_voltage_raw/327;

current = raw.actual_current_raw(isfinite(raw.actual_current_raw));
if isempty(current)
    warning("load_estimation_data:noCurrent", ...
        "No timestamped current in this recording. Kt, B and R cannot be fitted from it.");
elseif max(abs(raw.actual_velocity_raw)) > 50 && max(current) - min(current) <= 16
    warning("load_estimation_data:currentStuck", ...
        "The reported current stays between %d and %d raw while the motor moves. Do not fit Kt, B or R with it.", ...
        min(current), max(current));
else
    % The drive reports about 0.004 A below a cutoff, see docs/PARAMETER_ESTIMATION.md.
    moving = abs(raw.actual_velocity_raw) > 50 & isfinite(raw.actual_current_raw);
    cut = moving & abs(raw.actual_current_raw) <= 16;
    if nnz(cut) >= 5
        warning("load_estimation_data:currentCutoff", ...
            "%d of %d moving samples have a current below the drive's cutoff. Those are not measurements, and the others may read low. Do not fit Kt, B or R with this current.", ...
            nnz(cut), nnz(moving));
    end
end
end
