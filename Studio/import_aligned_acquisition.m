function [samples, signals, quality] = import_aligned_acquisition(folder)
% Import complete PDO-anchored stationary AQ data without inventing samples.
% samples: grouped raw observations, each with its own receive timestamp.
% signals: independent timetables indexed by MCU time relative to capture start.
% No scaling, interpolation, or assumed simultaneous internal sensor sampling.
quality = jsondecode(fileread(fullfile(folder, 'acquisition_quality.json')));
assert(isfield(quality,'aligned') && quality.aligned, 'Not an aligned capture.');
assert(quality.hybrid_complete_data && quality.stream_integrity_verified, ...
    'Incomplete acquisition; inspect dataset.csv and diagnostics instead.');
file = fullfile(folder, 'hybrid_samples.csv');
names = ["position","velocity","current","voltage","pwm"];
opts = detectImportOptions(file);
opts = setvartype(opts, ["anchor_time_us","nominal_time_us",names+"_time_us"], 'uint64');
samples = readtable(file,opts);
assert(height(samples)==quality.hybrid_requested_slots && ...
    all(samples.all_signals_valid==1) && all(samples.group_sequence_valid==1), ...
    'Invalid or incomplete aligned groups.');
origin = uint64(quality.started_us);
assert(all(samples.anchor_time_us>=origin) && ...
    all(samples.anchor_time_us(2:end)>samples.anchor_time_us(1:end-1)), ...
    'Invalid anchor timestamps.');
signals = struct;
for name = names
    t = samples.(name+"_time_us");
    raw = samples.(name+"_raw");
    assert(all(samples.(name+"_valid")==1) && all(isfinite(raw)), ...
        'Missing or invalid raw measurement.');
    assert(all(t>=samples.anchor_time_us) && all(t(2:end)>t(1:end-1)), ...
        'Invalid per-signal timestamp.');
    signals.(name) = timetable(seconds(double(t-origin)/1e6),raw, ...
        'VariableNames',{'raw'});
end
fprintf('%d complete groups; receive skew max %.0f us.\n',height(samples), ...
    max(samples.receive_skew_us));
end
