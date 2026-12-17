
function O = buildOcclusionRegion(pRobot,wall,P)

    O.valid = false;

    if ~wall.valid
        return;
    end

    pRobot = pRobot(:);

    %% Observed wall endpoints
    p1 = wall.p1(:);
    p2 = wall.p2(:);

    wallCenter = 0.5*(p1+p2);

    %% Wall normal pointing toward robot
    n = wall.normal(:);
    n = n/norm(n);

    if dot(n,pRobot-wallCenter) < 0
        n = -n;
    end

    %% Direction into the hidden region
    nHidden = -n;

    %% Boundary rays
    d1 = p1-pRobot;
    d2 = p2-pRobot;

    d1 = d1/norm(d1);
    d2 = d2/norm(d2);

    %% Projection onto hidden direction
    den1 = dot(nHidden,d1);
    den2 = dot(nHidden,d2);

    if min(den1,den2) <= 1e-8
        return;
    end

    %% Distance from robot to wall
    dWall = dot(nHidden,wallCenter-pRobot);

    if dWall <= 0
        return;
    end

    %% Conservative rear-plane extent
    % Includes the displacement of the LiDAR
    % sensors relative to the robot center.

    sensorOffset = 0.62;

    rearDepth = max( ...
        P.lidarRange + sensorOffset, ...
        dWall + 0.10);

    %% Intersect boundary rays with rear plane
    q1 = pRobot + (rearDepth/den1)*d1;
    q2 = pRobot + (rearDepth/den2)*d2;

    %% Construct convex polygon
    vertices = [
        p1';
        p2';
        q2';
        q1'
    ];

    idx = convhull( ...
        vertices(:,1),vertices(:,2));

    vertices = vertices(idx(1:end-1),:);

    if size(vertices,1) < 3
        return;
    end

    %% Convert to halfspaces
    [A,b0] = polygonToHalfspaces(vertices);

    %% Expansion velocities
    nFacets = size(A,1);

    vExpand = P.vObsMax*ones(nFacets,1);

    %% Identify static front facet
    [~,frontIdx] = max(A*n);

    vExpand(frontIdx) = 0;

    %% Output
    O.valid = true;

    O.vertices = vertices;

    O.A = A;
    O.b0 = b0;

    O.vExpand = vExpand;
    O.frontIdx = frontIdx;

    O.pRobot = pRobot;
    O.wall = wall;

    O.nFacets = nFacets;

    %% Additional geometry information
    O.wallDistance = dWall;
    O.rearDepth = rearDepth;
    O.frontNormal = n;

end
