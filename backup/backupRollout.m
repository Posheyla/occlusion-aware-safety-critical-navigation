
function B = backupRollout(x0,O,P)

    x0 = x0(:);

    %% Backup time grid
    N = ceil(P.Tbackup/P.dtBackup);

    tau = linspace(0,P.Tbackup,N+1);

    %% Allocate memory
    X = zeros(4,N+1);
    U = zeros(2,N+1);

    H = zeros(O.nFacets,N+1);

    X(:,1) = x0;

    %% RK4 integration
    for k = 1:N

        x = X(:,k);
        t = tau(k);

        dt = tau(k+1)-tau(k);

        k1 = backupDynamics(x,O,P,t);

        k2 = backupDynamics( ...
            x+0.5*dt*k1, ...
            O,P,t+0.5*dt);

        k3 = backupDynamics( ...
            x+0.5*dt*k2, ...
            O,P,t+0.5*dt);

        k4 = backupDynamics( ...
            x+dt*k3, ...
            O,P,t+dt);

        X(:,k+1) = x + ...
            dt/6*(k1+2*k2+2*k3+k4);

    end

    %% Evaluate backup inputs and margins
    for k = 1:N+1

        [u,info] = backupController( ...
            X(:,k),O,P,tau(k));

        U(:,k) = u;
        H(:,k) = info.h;

    end

    %% Maximum facet margin
    hMax = max(H,[],1);

    %% Output
    B.tau = tau;
    B.X = X;
    B.U = U;

    B.facetMargins = H;
    B.hMax = hMax;

    B.minMargin = min(hMax);

    B.terminalState = X(:,end);
    B.terminalMargin = hMax(end);

    B.speed = vecnorm(X(3:4,:),2,1);
    B.controlNorm = vecnorm(U,2,1);

    %% Sampled geometric safety diagnostic
    B.sampledSafe = all(hMax >= 0);

end
