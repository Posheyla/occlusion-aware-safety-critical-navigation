
function J = backupJacobian(x,O,P,tau)

    x = x(:);

    n = numel(x);

    J = zeros(n,n);

    epsilon = 1e-5;

    %% Central finite differences
    for i = 1:n

        e = zeros(n,1);
        e(i) = epsilon;

        fp = backupDynamics( ...
            x+e,O,P,tau);

        fm = backupDynamics( ...
            x-e,O,P,tau);

        J(:,i) = (fp-fm)/(2*epsilon);

    end

end
