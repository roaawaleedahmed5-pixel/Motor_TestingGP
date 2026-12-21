function [data, quality] = import_acquisition(folder)
% Load a Robot Studio AQ1 dataset and check its recorded receive observations.
csvFile = fullfile(folder, 'dataset.csv');
opts = detectImportOptions(csvFile);
opts = setvartype(opts, 'mcu_timestamp_us', 'uint64');
data = readtable(csvFile, opts);
quality = jsondecode(fileread(fullfile(folder, 'acquisition_quality.json')));
t = data.mcu_timestamp_us;
assert(all(t(2:end) >= t(1:end-1)), 'MCU receive timestamps go backward.');
if isfield(quality, 'rate_hz')
    fprintf('Requested %.0f Hz. Consult quality.signals for per-signal rates.\n', quality.rate_hz);
end
names = ["position","velocity","current","voltage","temperature","pwm","statusword","alarm"];
for name = names
    valid = data.(name + "_valid") == 1;
    raw = data.(name + "_raw");
    if ~isnumeric(raw)
        raw = str2double(string(raw));
    end
    assert(all(~ismissing(raw(valid))), 'A valid signal has a missing raw value.');
    assert(all(ismissing(raw(~valid))), 'An invalid signal has a decoded raw value.');
    times = t(valid);
    rate = NaN;
    if numel(times) > 1 && times(end) > times(1)
        rate = (numel(times) - 1) * 1e6 / double(times(end) - times(1));
    end
    fprintf('%s: %d valid, %d missing rows, %.3f Hz between first and last valid observation\n', ...
        name, nnz(valid), nnz(~valid), rate);
end
end
