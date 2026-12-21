function [samples, signals, quality] = import_dynamic_acquisition(runFolder)
% Import a sealed Phase 8.1 Mode 1/3 Studio experiment export.
% Raw units and independently acquired timestamps; no filling or resampling.
arguments
    runFolder (1,1) string
end
config = jsondecode(fileread(fullfile(runFolder,"configuration.json")));
manifest = jsondecode(fileread(fullfile(runFolder,"manifest.json")));
metrics = jsondecode(fileread(fullfile(runFolder,"metrics.json")));
assert(isfield(config,"native_observation_target_hz") && ...
    config.native_observation_target_hz == 20 && ismember(config.mode,[1,3]), ...
    'Not a Phase 8.1 native recording.');
assert(isfield(metrics,"dynamic_capture_quality") && ...
    isstruct(metrics.dynamic_capture_quality), 'Missing dynamic capture quality.');
quality = metrics.dynamic_capture_quality;
quality.terminal = manifest.firmware_result;
quality.queue_drops = manifest.queue_drops;
allRows = readtable(fullfile(runFolder,"telemetry.csv"),"TextType","string");
samples = allRows(allRows.source=="MODE_OBSERVE1" & allRows.mode==config.mode ...
    & allRows.node==config.node,:);
assert(~isempty(samples),'No native samples.');
assert(all(isfinite(samples.firmware_sequence)) && ...
    all(diff(samples.firmware_sequence)>0),'Duplicate or reordered acquisition sequence.');
origin = min(samples.position_time_us,[],"omitnan");
assert(isfinite(origin),'No valid position time.');
samples.elapsed_s = (samples.position_time_us-origin)/1e6;
signals = struct;
names = ["actual_position","actual_velocity","statusword","voltage_raw"];
times = ["position_time_us","velocity_time_us","status_time_us","voltage_time_us"];
for i=1:numel(names)
    v = samples.(names(i)); t = samples.(times(i));
    valid = samples.validity=="fresh" & isfinite(v) & isfinite(t);
    assert(all(diff(t(valid))>0),'Repeated or nonmonotonic signal timestamp.');
    signals.(names(i)) = timetable(seconds((t(valid)-origin)/1e6),v(valid), ...
        'VariableNames',{'raw'});
end
if ~quality.all_groups_received || quality.queue_drops.sample~=0
    warning('Incomplete dynamic capture; inspect gaps and acquisition quality before fitting.');
end
% Current/PWM are not acquired during motion in Phase 8.1. No fabricated data.
end
