function dx = backupDynamics(x,O,P,tau)

    %% Evaluate backup policy
    u = backupController(x,O,P,tau);

    %% Closed-loop dynamics
    dx = doubleIntegrator(x,u);

end