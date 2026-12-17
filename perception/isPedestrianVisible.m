function [visible,info] = ...
    isPedestrianVisible(pRobot,pBill,verticesWorld,P)

    pRobot = pRobot(:);
    pBill = pBill(:);

    %% Distance and sensing range

    distance = norm(pBill-pRobot);

    inRange = distance <= P.lidarRange;

    %% Check line-of-sight intersection

    blocked = false;

    n = size(verticesWorld,1);

    for i = 1:n

        j = mod(i,n)+1;

        a = verticesWorld(i,:).';
        b = verticesWorld(j,:).';

        if segmentsIntersect(pRobot,pBill,a,b)

            blocked = true;
            break;

        end

    end

    %% Check whether either endpoint is inside building

    [insideRobot,onRobot] = inpolygon( ...
        pRobot(1),pRobot(2), ...
        verticesWorld(:,1),verticesWorld(:,2));

    [insideBill,onBill] = inpolygon( ...
        pBill(1),pBill(2), ...
        verticesWorld(:,1),verticesWorld(:,2));

    blocked = blocked || insideRobot || onRobot ...
                      || insideBill || onBill;

    %% Visibility decision

    visible = inRange && ~blocked;

    %% Diagnostics

    info.distance = distance;
    info.inRange = inRange;
    info.blocked = blocked;
    info.visible = visible;

end


%% Segment intersection

function intersects = segmentsIntersect(p,q,a,b)

    r = q-p;
    s = b-a;

    denominator = cross2D(r,s);

    tol = 1e-10;

    if abs(denominator) < tol

        % Parallel segments

        if abs(cross2D(a-p,r)) > tol

            intersects = false;
            return;

        end

        % Collinear segments

        rr = dot(r,r);

        if rr < tol

            intersects = false;
            return;

        end

        t0 = dot(a-p,r)/rr;
        t1 = dot(b-p,r)/rr;

        intersects = ...
            max(min(t0,t1),0) <= ...
            min(max(t0,t1),1)+tol;

        return;

    end

    t = cross2D(a-p,s)/denominator;
    u = cross2D(a-p,r)/denominator;

    intersects = ...
        t >= -tol && t <= 1+tol && ...
        u >= -tol && u <= 1+tol;

end


function c = cross2D(a,b)

    c = a(1)*b(2)-a(2)*b(1);

end