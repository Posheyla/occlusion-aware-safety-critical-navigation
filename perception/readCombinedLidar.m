
function L = readCombinedLidar(sim,H)

    %% Read both LiDAR sensors
    scan0 = getLidarScan(sim,H.lidar0);
    scan1 = getLidarScan(sim,H.lidar1);

    %% Combine scans
    scan = [scan0; scan1];

    %% Remove invalid measurements
    valid = all(isfinite(scan),2);

    scan = scan(valid,:);

    %% Store individual scans
    L.scan0 = scan0;
    L.scan1 = scan1;
    L.scan = scan;

    %% Ray origins and endpoints
    L.origins = scan(:,1:3);
    L.endpoints = scan(:,4:6);

    %% Detection flags
    L.hitMask = scan(:,7) == 1;

    %% Detected obstacle points
    L.hits3D = L.endpoints(L.hitMask,:);
    L.hits2D = L.hits3D(:,1:2);

    %% Rays without obstacle detections
    L.noHits3D = L.endpoints(~L.hitMask,:);
    L.noHits2D = L.noHits3D(:,1:2);

    %% Ray lengths
    L.ranges = vecnorm( ...
        L.endpoints-L.origins,2,2);

    %% Statistics
    L.nRays = size(scan,1);
    L.nHits = sum(L.hitMask);
    L.nNoHits = sum(~L.hitMask);

end
