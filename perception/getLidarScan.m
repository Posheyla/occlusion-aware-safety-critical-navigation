
function scan = getLidarScan(sim, lidarHandle)

    %% Find associated simulation script
    scriptHandle = sim.getScript( ...
        sim.scripttype_simulation, lidarHandle);

    if scriptHandle < 0
        error('No simulation script found for LiDAR.');
    end

    %% Read scan from Lua
    raw = sim.callScriptFunction( ...
        'getScanData', scriptHandle);

    %% Handle empty scans
    if isempty(raw)
        scan = zeros(0,7);
        return;
    end

    %% Convert cell array
    if iscell(raw)
        raw = cell2mat(raw);
    end

    raw = double(raw(:));

    %% Validate data format
    if mod(numel(raw),7) ~= 0

        error(['Invalid LiDAR format. ' ...
               'Expected 7 values per ray.']);

    end

    %% Each row represents one ray
    % [ox oy oz ex ey ez hit]

    scan = reshape(raw,7,[])';

end
