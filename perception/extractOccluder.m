function O = extractOccluder(points)

    O.valid = false;

    %% Remove invalid points
    points = points(all(isfinite(points),2),:);

    if size(points,1) < 10
        return;
    end

    %% Point cloud centroid
    center = mean(points,1);

    %% Centered point cloud
    Q = points - center;

    %% Principal directions
    [~,S,V] = svd(Q,0);

    tangent = V(:,1);
    normal = V(:,2);

    %% Project points onto principal axis
    s = Q*tangent;

    %% Estimated wall endpoints
    p1 = center' + min(s)*tangent;
    p2 = center' + max(s)*tangent;

    %% Line fitting residual
    residual = Q*normal;

    rmsError = sqrt(mean(residual.^2));

    %% Output
    O.center = center';
    O.p1 = p1;
    O.p2 = p2;

    O.tangent = tangent;
    O.normal = normal;

    O.length = norm(p2-p1);
    O.rmsError = rmsError;

    O.singularValues = diag(S);
    O.nPoints = size(points,1);

    %% Provisional wall acceptance
    O.valid = O.length > 0.20 && ...
              rmsError < 0.05;

end