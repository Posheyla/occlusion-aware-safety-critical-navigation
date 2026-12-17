
function [A,b,info] = ...
    buildOCBFConstraints(x,O,P,B)

    x = x(:);

    %% Double integrator
    f = [
        x(3:4);
        zeros(2,1)
    ];

    g = [
        zeros(2,2);
        eye(2)
    ];

    %% Backup horizon
    N = numel(B.tau);

    gamma = P.gammaCBF;

    %% Allocate
    A = zeros(N+1,2);
    b = zeros(N+1,1);

    %% Backup trajectory constraints
    for k = 1:N

        gradH = B.GradH(:,k);

        Phi = B.Phi(:,:,k);

        fcl = B.Fcl(:,k);

        h = B.H(k);

        %% Explicit time residual
        % Cancellation under linear facet propagation
        timeResidual = 0;

        %% A*u + b >= 0
        A(k,:) = gradH'*Phi*g;

        b(k) = gradH'*(Phi*f-fcl) ...
             + timeResidual ...
             + gamma*h;

    end

    %% Terminal safety margin
    if isnumeric(P.rhoT)

        rhoT = P.rhoT;

    else

        rhoT = P.vMax^2/(2*P.aMax);

    end

    hTerminal = B.H(end)-rhoT;

    gradTerminal = B.GradH(:,end);

    PhiTerminal = B.Phi(:,:,end);

    %% Terminal constraint
    A(end,:) = gradTerminal'*PhiTerminal*g;

    b(end) = gradTerminal'*PhiTerminal*f ...
           + gamma*hTerminal;

    %% Diagnostics
    info.nTrajectoryConstraints = N;

    info.nTerminalConstraints = 1;

    info.nConstraints = size(A,1);

    info.rhoT = rhoT;

    info.terminalMargin = hTerminal;

    info.minTrajectoryMargin = min(B.H);

    info.sampledRecoverable = ...
        all(B.H >= 0) && hTerminal >= 0;

    %% Backup policy residual
    ub = backupController(x,O,P,0);

    ub = ub(:);

    info.backupInput = ub;

    info.backupResidual = A*ub+b;

    info.minBackupResidual = ...
        min(info.backupResidual);

end
