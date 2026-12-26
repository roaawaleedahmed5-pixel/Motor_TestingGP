function params = estimate_motor_parameters(source, options)
% ESTIMATE_MOTOR_PARAMETERS  First-pass motor parameters from one recording.
%
%   params = estimate_motor_parameters("C:\path\to\run folder")
%   params = estimate_motor_parameters(data)              % table from load_motor_data
%   params = estimate_motor_parameters(folder, Kt=1.2)    % torque constant, N*m/A
%
% Uses a recording that contains current and PWM (new firmware, Mode 3
% velocity test). Needs no toolbox. Two least-squares fits:
%
%   Electrical   V = R*i + Ke*w            V = pwm_percent/100 * voltage_V
%   Mechanical   Kt*i = J*dw/dt + B*w + Tc*sign(w)
%
% w is velocity in rad/s for the shaft the drive reports. Without Kt the
% mechanical results are given divided by Kt (in amperes), which is all the
% data can identify. Results marked "if Kt = Ke" use that assumption.
%
% Treat the numbers as a first estimate. Check the fit plots, repeat on
% several recordings, and confirm the current sign, the shaft and Kt with
% the manufacturer before using them in a model.
arguments
    source
    options.Kt (1,1) double = NaN
    options.MinSpeedRpm (1,1) double {mustBePositive} = 1
    options.Plot (1,1) logical = true
end
if istable(source)
    data = source;
else
    data = load_motor_data(source);
end
t = data.time_s;
w = data.velocity_rad_s;
i = data.current_A;
v = data.applied_voltage_V;
minW = options.MinSpeedRpm * 2*pi/60;

params = struct;
params.samples = height(data);
params.sample_rate_Hz = 1/median(diff(t));
params.duration_s = t(end) - t(1);
if ~any(isfinite(i)) || ~any(isfinite(v))
    error("estimate_motor_parameters:noCurrent", ...
        "This recording has no current or PWM. Record a moving test with firmware that reports them.");
end
if max(abs(data.velocity_rpm)) > 5 && max(i) - min(i) <= 0.008
    warning("estimate_motor_parameters:currentStuck", ...
        "The reported current stays between %.3f and %.3f A while the motor moves. Only the speed and voltage are usable; R, J, B and Tc below are meaningless.", ...
        min(i), max(i));
else
    % The drive reports about 0.004 A below a cutoff, see docs/PARAMETER_ESTIMATION.md.
    moving = abs(data.velocity_rpm) > 5 & isfinite(i);
    cut = moving & abs(i) <= 0.008;
    if nnz(cut) >= 5
        warning("estimate_motor_parameters:currentCutoff", ...
            "%d of %d moving samples have a current below the drive's cutoff. Those are not measurements, and the others may read low. R, J, B and Tc below are meaningless.", ...
            nnz(cut), nnz(moving));
    end
end

% A drive may report current as a magnitude. Give it the sign of the applied voltage.
params.current_sign_assumed = false;
if min(i, [], "omitnan") >= 0 && any(w < -minW)
    direction = sign(v);
    unknown = ~isfinite(direction) | direction == 0;
    direction(unknown) = sign(w(unknown));
    i = i .* direction;
    params.current_sign_assumed = true;
    warning("estimate_motor_parameters:currentSign", ...
        "Current is never negative; assuming it is a magnitude and using the PWM sign.");
end

% Electrical fit
rows = isfinite(i) & isfinite(v) & isfinite(w) & abs(data.pwm_percent) > 0.5;
X = [i(rows) w(rows)];
if nnz(rows) < 10 || rank(X) < 2
    error("estimate_motor_parameters:electrical", "Not enough moving samples for the electrical fit.");
end
theta = X \ v(rows);
params.R_ohm = theta(1);
params.Ke_Vs_per_rad = theta(2);
params.electrical_samples = nnz(rows);
params.electrical_rmse_V = sqrt(mean((v(rows) - X*theta).^2));
electricalRows = rows;
vModel = X*theta;

% Acceleration from central differences of the measured velocity
tv = data.velocity_time_s;
tv(~isfinite(tv)) = t(~isfinite(tv));
dw = nan(size(w));
k = (2:numel(w)-1)';
span = tv(k+1) - tv(k-1);
dw(k) = (w(k+1) - w(k-1)) ./ span;
dw(k(span <= 0 | span > 0.25)) = NaN;

% Mechanical fit
rows = isfinite(i) & isfinite(dw) & abs(w) > minW;
X = [dw(rows) w(rows) sign(w(rows))];
if nnz(rows) < 15 || rank(X) < 3
    error("estimate_motor_parameters:mechanical", ...
        "Not enough samples with acceleration in both directions for the mechanical fit.");
end
theta = X \ i(rows);
params.J_over_Kt_A_s2_per_rad = theta(1);
params.B_over_Kt_A_s_per_rad = theta(2);
params.Tc_over_Kt_A = theta(3);
params.mechanical_samples = nnz(rows);
params.mechanical_rmse_A = sqrt(mean((i(rows) - X*theta).^2));
params.max_acceleration_rad_s2 = max(abs(dw), [], "omitnan");
mechanicalRows = rows;
iModel = X*theta;

Kt = options.Kt;
label = "given Kt";
if ~isfinite(Kt)
    Kt = params.Ke_Vs_per_rad;
    label = "if Kt = Ke";
end
params.Kt_Nm_per_A = Kt;
params.Kt_source = label;
params.J_kg_m2 = theta(1) * Kt;
params.B_Nm_s_per_rad = theta(2) * Kt;
params.Tc_Nm = theta(3) * Kt;

fprintf("\nElectrical fit (%d samples, error %.3f V rms)\n", params.electrical_samples, params.electrical_rmse_V);
fprintf("  R  = %.4g ohm\n  Ke = %.4g V*s/rad\n", params.R_ohm, params.Ke_Vs_per_rad);
fprintf("Mechanical fit (%d samples, error %.4f A rms)\n", params.mechanical_samples, params.mechanical_rmse_A);
fprintf("  J/Kt  = %.4g A*s^2/rad\n  B/Kt  = %.4g A*s/rad\n  Tc/Kt = %.4g A\n", theta(1), theta(2), theta(3));
fprintf("With Kt = %.4g N*m/A (%s)\n", Kt, label);
fprintf("  J  = %.4g kg*m^2\n  B  = %.4g N*m*s/rad\n  Tc = %.4g N*m\n", ...
    params.J_kg_m2, params.B_Nm_s_per_rad, params.Tc_Nm);
if any([params.R_ohm, params.Ke_Vs_per_rad, theta'] <= 0)
    warning("estimate_motor_parameters:sign", ...
        "A fitted value is zero or negative. Check the current sign and that the test has clear acceleration.");
end

if options.Plot
    figure("Name", "Motor parameter fits");
    subplot(2,1,1);
    plot(t(electricalRows), v(electricalRows), ".", t(electricalRows), vModel, "-");
    xlabel("Time (s)"); ylabel("Applied voltage (V)"); legend("Measured", "R i + Ke w"); grid on;
    subplot(2,1,2);
    plot(t(mechanicalRows), i(mechanicalRows), ".", t(mechanicalRows), iModel, "-");
    xlabel("Time (s)"); ylabel("Current (A)"); legend("Measured", "Model"); grid on;
end
end
