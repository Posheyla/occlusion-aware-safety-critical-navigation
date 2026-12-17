
function dz = augmentedBackupDynamics(z,O,P,tau)

    %% Extract state
    x = z(1:4);

    %% Extract sensitivity matrix
    Phi = reshape(z(5:20),4,4);

    %% Backup dynamics
    dx = backupDynamics(x,O,P,tau);

    %% Jacobian of backup dynamics
    J = backupJacobian(x,O,P,tau);

    %% Variational equation
    dPhi = J*Phi;

    %% Augmented dynamics
    dz = [
        dx;
        dPhi(:)
    ];

end
