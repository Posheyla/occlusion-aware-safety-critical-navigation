function O = buildBuildingOcclusion(pRobot,verticesWorld,P)

    pRobot = pRobot(:);

    %% Initialize output

    O.valid = false;
    O.A = zeros(0,2);
    O.b0 = zeros(0,1);
    O.vExpand = zeros(0,1);
    O.vAdvMax = P.vObsMax;

    O.vertices = zeros(0,2);
    O.tangents = zeros(0,2);
    O.frontIndex = [];

    %% Building geometry

    vertices = verticesWorld;

    n = size(vertices,1);

    center = mean(vertices,1).';

    %% Check whether robot is inside building

    [inside,on] = inpolygon( ...
        pRobot(1),pRobot(2), ...
        vertices(:,1),vertices(:,2));

    if inside || on
        error('Robot is inside building geometry.');
    end

    %% Distance to building

    minDistance = inf;

    for i = 1:n

        j = mod(i,n)+1;

        a = vertices(i,:).';
        b = vertices(j,:).';

        d = pointSegmentDistance(pRobot,a,b);

        minDistance = min(minDistance,d);

    end

    if minDistance > P.lidarRange
        return;
    end

    %% Angular coordinates relative to building center

    los = center-pRobot;

    los = los/norm(los);

    theta0 = atan2(los(2),los(1));

    relative = vertices-pRobot.';

    theta = atan2(relative(:,2),relative(:,1));

    delta = atan2( ...
        sin(theta-theta0), ...
        cos(theta-theta0));

    %% Tangent vertices

    [~,iMin] = min(delta);
    [~,iMax] = max(delta);

    t1 = vertices(iMin,:).';
    t2 = vertices(iMax,:).';

    d1 = t1-pRobot;
    d2 = t2-pRobot;

    d1 = d1/norm(d1);
    d2 = d2/norm(d2);

    %% Front supporting plane

    projection = relative*los;

    frontDistance = min(projection);

    if frontDistance <= 0
        return;
    end

    %% Intersection with front plane

    den1 = dot(los,d1);
    den2 = dot(los,d2);

    if den1 <= 1e-10 || den2 <= 1e-10
        return;
    end

    front1 = pRobot + ...
        (frontDistance/den1)*d1;

    front2 = pRobot + ...
        (frontDistance/den2)*d2;

    %% Far supporting plane

    % Outer approximation of the angular shadow
    % within the sensor range.

    farDistance = P.lidarRange;

    if frontDistance >= farDistance
        return;
    end

    far1 = pRobot + ...
        (farDistance/den1)*d1;

    far2 = pRobot + ...
        (farDistance/den2)*d2;

    %% Occlusion polygon

    polygon = [
        front1.';
        front2.';
        far2.';
        far1.'
    ];

    %% Convert polygon to halfspaces

    [A,b0] = polygonHalfspaces(polygon);

    %% Expansion velocities

    vExpand = P.vObsMax*ones(size(A,1),1);

    % Static front facet

    frontIndex = 1;

    vExpand(frontIndex) = 0;

    %% Store occlusion geometry

    O.valid = true;

    O.A = A;
    O.b0 = b0;
    O.vExpand = vExpand;

    O.vAdvMax = P.vObsMax;

    O.vertices = polygon;

    O.tangents = [
        t1.';
        t2.'
    ];

    O.frontIndex = frontIndex;

end


%% Polygon to normalized halfspaces

function [A,b] = polygonHalfspaces(vertices)

    n = size(vertices,1);

    A = zeros(n,2);
    b = zeros(n,1);

    center = mean(vertices,1).';

    for i = 1:n

        j = mod(i,n)+1;

        p1 = vertices(i,:).';
        p2 = vertices(j,:).';

        edge = p2-p1;

        normal = [edge(2);-edge(1)];

        normal = normal/norm(normal);

        offset = dot(normal,p1);

        % Ensure outward normal

        if dot(normal,center) > offset

            normal = -normal;
            offset = -offset;

        end

        A(i,:) = normal.';
        b(i) = offset;

    end

end


%% Point-to-segment distance

function d = pointSegmentDistance(p,a,b)

    edge = b-a;

    denominator = dot(edge,edge);

    if denominator < 1e-12

        d = norm(p-a);
        return;

    end

    alpha = dot(p-a,edge)/denominator;

    alpha = max(0,min(1,alpha));

    closest = a+alpha*edge;

    d = norm(p-closest);

end