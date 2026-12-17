
function [u,info] = backupController(x,O,P,tau)

    if nargin < 4
        tau = 0;
    end

    x = x(:);

    p = x(1:2);
    v = x(3:4);

    %% Combined safety radius
    R = P.rRobot + P.rObstacle;

    %% Default: braking policy
    vRef = zeros(2,1);
    direction = zeros(2,1);
    h = [];
    active = [];

    %% Occlusion-aware escape direction
    if ~isempty(O) && O.valid

        %% Facet safety margins
        h = O.A*p ...
            - O.b0 ...
            - R ...
            - O.vExpand*tau;

        %% Strict backup policy
        active = find(h >= 0);

        if ~isempty(active)

            direction = mean(O.A(active,:),1)';

        else

            %% Select facet with largest margin
            [~,idx] = max(h);

            direction = O.A(idx,:)';

        end

        %% Normalize escape direction
        if norm(direction) > 1e-8

            direction = direction/norm(direction);

            vRef = P.vBackup*direction;

        else

            direction = zeros(2,1);

        end

    end

    %% Backup acceleration
    uRaw = -P.kpBackup*(v-vRef) ...
           -P.kdBackup*v;

    %% Componentwise acceleration saturation
    u = min(max(uRaw,-P.aComponentMax), ...
                  P.aComponentMax);
    %% Prevent further acceleration at speed limits
    for i = 1:2

        if v(i) >= P.vMax && u(i) > 0
            u(i) = 0;
        end

        if v(i) <= -P.vMax && u(i) < 0
            u(i) = 0;
        end

    end

    %% Diagnostics
    info.h = h;
    info.activeFacets = active;
    info.direction = direction;
    info.vRef = vRef;
    info.uRaw = uRaw;
    info.u = u;

end
