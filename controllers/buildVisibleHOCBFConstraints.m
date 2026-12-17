
function [A,b,info] = ...
    buildVisibleHOCBFConstraints(x,V,P)

    x = x(:);

    %% Robot state

    p = x(1:2);
    v = x(3:4);

    %% HOCBF parameters

    alpha1 = P.hocbfAlpha1;
    alpha2 = P.hocbfAlpha2;

    gamma1 = alpha1 + alpha2;
    gamma2 = alpha1 * alpha2;

    beta = P.cbfBeta;

    %% Initialize

    nObs = size(V,1);

    A = zeros(0,2);
    b = zeros(0,1);

    info.h = zeros(0,1);
    info.hDot = zeros(0,1);
    info.psi1 = zeros(0,1);

    info.relativePosition = zeros(0,2);
    info.relativeVelocity = zeros(0,2);

    info.distance = zeros(0,1);
    info.safetyRadius = zeros(0,1);

    info.nConstraints = 0;
    info.initialSafe = true;
    info.initialHOCBFSafe = true;

    %% No visible obstacles

    if isempty(V) || ~P.enableVisibleHOCBF
        return;
    end

    assert(size(V,2) == 5, ...
        'V must contain [px py radius vx vy].');

    assert(all(isfinite(V(:))), ...
        'Obstacle data must be finite.');

    assert(all(V(:,3) >= 0), ...
        'Obstacle radius must be nonnegative.');

    %% Allocate constraints

    A = zeros(nObs,2);
    b = zeros(nObs,1);

    info.h = zeros(nObs,1);
    info.hDot = zeros(nObs,1);
    info.psi1 = zeros(nObs,1);

    info.relativePosition = zeros(nObs,2);
    info.relativeVelocity = zeros(nObs,2);

    info.distance = zeros(nObs,1);
    info.safetyRadius = zeros(nObs,1);

    %% Construct HOCBF constraints

    for i = 1:nObs

        %% Obstacle state

        pObs = V(i,1:2)';
        rObs = V(i,3);
        vObs = V(i,4:5)';
        fprintf(['Bill position: [%.3f %.3f] | ' ...
         'Bill velocity: [%.3f %.3f]\n'], ...
         pObs(1), pObs(2), ...
         vObs(1), vObs(2));

        %% Relative position and velocity

        d = p-pObs;
        vRel = v-vObs;

        %% Combined safety radius

        R = P.rRobot+rObs;

        %% Barrier function

        h = d'*d-beta*R^2;

        %% First derivative

        hDot = 2*d'*vRel;

        %% Second derivative
        %
        % hDDot = 2*vRel'*vRel + 2*d'*u
        %
        % Assuming constant obstacle velocity.

        Lf = 2*(vRel'*vRel);

        Lg = 2*d';

        %% HOCBF inequality
        %
        % A*u+b >= 0

        A(i,:) = Lg;

        b(i) = Lf ...
             + gamma1*hDot ...
             + gamma2*h;

        %% First auxiliary barrier

        psi1 = hDot+alpha1*h;

        %% Diagnostics

        info.h(i) = h;
        info.hDot(i) = hDot;
        info.psi1(i) = psi1;

        info.relativePosition(i,:) = d';
        info.relativeVelocity(i,:) = vRel';

        info.distance(i) = norm(d);

        info.safetyRadius(i) = sqrt(beta)*R;

    end

    %% Initial safety conditions

    tol = 1e-8;

    info.initialSafe = ...
        all(info.h >= -tol);

    info.initialHOCBFSafe = ...
        all(info.h >= -tol) ...
        && all(info.psi1 >= -tol);

    info.nConstraints = nObs;

end
