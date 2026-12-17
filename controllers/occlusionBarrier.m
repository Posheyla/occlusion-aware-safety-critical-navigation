
function [h,gradH,dhTau,info] = ...
    occlusionBarrier(x,O,P,tau)

    x = x(:);
    p = x(1:2);

    %% Combined safety radius
    R = P.rRobot + P.rObstacle;

    %% Individual facet margins
    hi = O.A*p ...
        - O.b0 ...
        - R ...
        - O.vExpand*tau;

    M = numel(hi);

    kappa = P.kappa;

    %% Numerically stable log-sum-exp
    hMax = max(hi);

    z = exp(kappa*(hi-hMax));

    sumZ = sum(z);

    %% Normalized smooth maximum
    h = hMax + log(sumZ/M)/kappa;

    %% Softmax weights
    lambda = z/sumZ;

    %% Position gradient
    gradP = O.A'*lambda;

    %% Full state gradient
    gradH = [
        gradP;
        0;
        0
    ];

    %% Explicit backup-time derivative
    dhTau = -lambda'*O.vExpand;

    %% Diagnostics
    info.hi = hi;
    info.hMax = hMax;
    info.lambda = lambda;

    info.smoothingGap = hMax-h;

    info.maxSmoothingGap = log(M)/kappa;

end
