
function B = backupRolloutSensitivity(x0,O,P)

    x0 = x0(:);

    %% Backup time grid
    N = ceil(P.Tbackup/P.dtBackup);

    tau = linspace(0,P.Tbackup,N+1);

    %% Allocate augmented state
    Z = zeros(20,N+1);

    Phi0 = eye(4);

    Z(:,1) = [
        x0;
        Phi0(:)
    ];

    %% RK4 integration
    for k = 1:N

        z = Z(:,k);
        t = tau(k);

        dt = tau(k+1)-tau(k);

        k1 = augmentedBackupDynamics( ...
            z,O,P,t);

        k2 = augmentedBackupDynamics( ...
            z+0.5*dt*k1, ...
            O,P,t+0.5*dt);

        k3 = augmentedBackupDynamics( ...
            z+0.5*dt*k2, ...
            O,P,t+0.5*dt);

        k4 = augmentedBackupDynamics( ...
            z+dt*k3, ...
            O,P,t+dt);

        Z(:,k+1) = z + ...
            dt/6*(k1+2*k2+2*k3+k4);

    end

    %% Extract state trajectory
    X = Z(1:4,:);

    %% Allocate output
    Phi = zeros(4,4,N+1);

    U = zeros(2,N+1);

    Fcl = zeros(4,N+1);

    H = zeros(1,N+1);

    GradH = zeros(4,N+1);

    DhTau = zeros(1,N+1);

    %% Evaluate trajectory quantities
    for k = 1:N+1

        Phi(:,:,k) = reshape( ...
            Z(5:20,k),4,4);

        U(:,k) = backupController( ...
            X(:,k),O,P,tau(k));

        Fcl(:,k) = backupDynamics( ...
            X(:,k),O,P,tau(k));

        [h,g,dh] = occlusionBarrier( ...
            X(:,k),O,P,tau(k));

        H(k) = h;
        GradH(:,k) = g;
        DhTau(k) = dh;

    end

    %% Output
    B.tau = tau;
    B.X = X;
    B.U = U;

    B.Phi = Phi;
    B.Fcl = Fcl;

    B.H = H;
    B.GradH = GradH;
    B.DhTau = DhTau;

    B.minMargin = min(H);

    B.terminalState = X(:,end);
    B.terminalPhi = Phi(:,:,end);
    B.terminalMargin = H(end);

    B.sampledSafe = all(H >= 0);

end
