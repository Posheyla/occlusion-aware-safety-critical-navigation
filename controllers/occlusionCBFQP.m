

function [u,info] = occlusionCBFQP(x,uNom,O,P,V)

    %% Input preparation

    totalTimer = tic;

    x = x(:);
    uNom = uNom(:);

    if nargin < 5 || isempty(V)
        V = zeros(0,5);
    end

    %% Check active occlusion

    hasOcclusion = ~isempty(O) ...
        && isfield(O,'valid') ...
        && O.valid ...
        && isfield(O,'A') ...
        && ~isempty(O.A);

    %% Check visible obstacles

    hasVisible = ~isempty(V);

    if isfield(P,'enableVisibleHOCBF')
        hasVisible = hasVisible ...
            && P.enableVisibleHOCBF;
    end

    %% =========================================
    %  1. BACKUP ROLLOUT AND SENSITIVITY
    %  =========================================

    timerRollout = tic;

    if hasOcclusion

        B = backupRolloutSensitivity(x,O,P);

    else

        % No occlusion: backup rollout is unnecessary.
        B = [];

    end

    rolloutTime = 1000*toc(timerRollout);

    %% =========================================
    %  2. OCCLUSION CBF CONSTRAINTS
    %  =========================================

    timerConstraints = tic;

    if hasOcclusion

        [Aocc,bocc,C] = ...
            buildOCBFConstraints(x,O,P,B);

        bocc = bocc(:);

    else

        % Empty occlusion constraint set

        Aocc = zeros(0,2);
        bocc = zeros(0,1);

        % Default diagnostics

        C = struct();

        C.backupInput = nan(2,1);
        C.minBackupResidual = Inf;

        C.sampledRecoverable = true;

        C.minTrajectoryMargin = Inf;
        C.terminalMargin = Inf;

        C.nConstraints = 0;

    end

    %% =========================================
    %  3. VISIBLE HOCBF CONSTRAINTS
    %  =========================================

    if hasVisible

        [Avis,bvis] = ...
            buildVisibleHOCBFConstraints(x,V,P);

        bvis = bvis(:);

        %% Initial visible-obstacle safety

        p = x(1:2);
        v = x(3:4);

        nVisible = size(V,1);

        hVisible = zeros(nVisible,1);
        psi1Visible = zeros(nVisible,1);

        for j = 1:nVisible

            pObs = V(j,1:2)';
            rObs = V(j,3);
            vObs = V(j,4:5)';

            R = P.rRobot + rObs;

            dp = p-pObs;
            dv = v-vObs;

            hVisible(j) = dp'*dp-R^2;

            hDot = 2*dp'*dv;

            psi1Visible(j) = ...
                hDot + P.gammaCBF*hVisible(j);

        end

        visibleInitialSafe = ...
            all(hVisible >= -1e-7);

        visibleInitialHOCBFSafe = ...
            visibleInitialSafe ...
            && all(psi1Visible >= -1e-7);

    else

        Avis = zeros(0,2);
        bvis = zeros(0,1);

        hVisible = zeros(0,1);
        psi1Visible = zeros(0,1);

        visibleInitialSafe = true;
        visibleInitialHOCBFSafe = true;

    end

    %% Combine CBF constraints
    %
    % A*u+b >= 0

    A = [
        Aocc;
        Avis
    ];

    b = [
        bocc;
        bvis
    ];

    %% =========================================
    %  4. ACCELERATION AND VELOCITY LIMITS
    %  =========================================

    nSides = 16;

    theta = ((0:nSides-1)' + 0.5) ...
        *2*pi/nSides;

    D = [cos(theta),sin(theta)];

    polygonFactor = cos(pi/nSides);

    %% Acceleration polygon
    %
    % ||u|| <= aMax

    Aacc = D;

    bacc = P.aMax*polygonFactor ...
        *ones(nSides,1);

    %% Predicted velocity polygon
    %
    % vNext = v + dt*u

    v = x(3:4);

    Avel = P.dt*D;

    bvel = P.vMax*polygonFactor ...
        *ones(nSides,1)-D*v;

    %% Component bounds

    lb = -P.aMax*ones(2,1);
    ub =  P.aMax*ones(2,1);

    %% =========================================
    %  5. QUADRATIC PROGRAM
    %  =========================================
    %
    % min ||u-uNom||^2
    %
    % subject to:
    %
    % Aocc*u+bocc >= 0
    % Avis*u+bvis >= 0
    % Aacc*u <= bacc
    % Avel*u <= bvel

    Hqp = 2*eye(2);

    fqp = -2*uNom;

    %% Convert inequalities for quadprog
    %
    % Aineq*u <= bineq

    Aineq = [
        -Aocc;
        -Avis;
         Aacc;
         Avel
    ];

    bineq = [
        bocc;
        bvis;
        bacc;
        bvel
    ];

    constraintTime = ...
        1000*toc(timerConstraints);

    %% Solver options

    persistent options

    if isempty(options)

        options = optimoptions( ...
            'quadprog', ...
            'Display','off', ...
            'ConstraintTolerance',1e-8, ...
            'OptimalityTolerance',1e-8);

    end

    %% Solve QP

    timerQP = tic;

    if any(lb > ub)

        uQP = [];
        exitflag = -2;

    else

        [uQP,~,exitflag] = quadprog( ...
            Hqp,fqp, ...
            Aineq,bineq, ...
            [],[], ...
            lb,ub, ...
            [],options);

    end

    qpTime = 1000*toc(timerQP);

    %% =========================================
    %  6. FEASIBILITY VERIFICATION
    %  =========================================

    tol = 1e-7;

    feasible = exitflag > 0 ...
        && ~isempty(uQP) ...
        && all(isfinite(uQP));

    if feasible

        feasible = ...
            all(Aineq*uQP <= bineq+tol) ...
            && all(uQP >= lb-tol) ...
            && all(uQP <= ub+tol);

    end

    %% Select control output

    if feasible

        u = uQP;

        status = "QP feasible";

    else

        % Diagnostic output only.
        % Never send NaN to the robot actuators.

        u = nan(2,1);

        status = "QP infeasible";

    end

    %% =========================================
    %  7. GENERAL DIAGNOSTICS
    %  =========================================

    info = struct();

    info.status = status;
    info.feasible = feasible;
    info.exitflag = exitflag;

    info.hasOcclusion = hasOcclusion;
    info.hasVisible = hasVisible;

    info.uNom = uNom;

    info.A = A;
    info.b = b;

    info.Aocc = Aocc;
    info.bocc = bocc;

    info.Avis = Avis;
    info.bvis = bvis;

    info.Aacc = Aacc;
    info.bacc = bacc;

    info.Avel = Avel;
    info.bvel = bvel;

    info.Aineq = Aineq;
    info.bineq = bineq;

    info.lb = lb;
    info.ub = ub;

    %% =========================================
    %  8. NOMINAL CONTROL DIAGNOSTICS
    %  =========================================

    info.nominalOccResidual = ...
        Aocc*uNom+bocc;

    info.nominalVisResidual = ...
        Avis*uNom+bvis;

    info.nominalResidual = ...
        A*uNom+b;

    %% Inf indicates no constraints of that type

    info.minNominalOccResidual = ...
        min([Inf;info.nominalOccResidual]);

    info.minNominalVisResidual = ...
        min([Inf;info.nominalVisResidual]);

    info.minNominalResidual = ...
        min([Inf;info.nominalResidual]);

    %% Nominal admissibility

    info.nominalOccAdmissible = ...
        all(info.nominalOccResidual >= -tol);

    info.nominalVisAdmissible = ...
        all(info.nominalVisResidual >= -tol);

    info.nominalCBFAdmissible = ...
        info.nominalOccAdmissible ...
        && info.nominalVisAdmissible;

    info.nominalAccelerationAdmissible = ...
        all(Aacc*uNom <= bacc+tol);

    info.nominalVelocityAdmissible = ...
        all(Avel*uNom <= bvel+tol);

    info.nominalAdmissible = ...
        info.nominalCBFAdmissible ...
        && info.nominalAccelerationAdmissible ...
        && info.nominalVelocityAdmissible ...
        && all(uNom >= lb-tol) ...
        && all(uNom <= ub+tol);

    %% =========================================
    %  9. FILTERED CONTROL DIAGNOSTICS
    %  =========================================

    if feasible

        info.occResidual = Aocc*u+bocc;

        info.visResidual = Avis*u+bvis;

        info.residual = A*u+b;

        info.minOccResidual = ...
            min([Inf;info.occResidual]);

        info.minVisResidual = ...
            min([Inf;info.visResidual]);

        info.minResidual = ...
            min([Inf;info.residual]);

        info.intervention = norm(u-uNom);

        info.controlNorm = norm(u);

        info.predictedVelocity = ...
            v+P.dt*u;

        info.predictedSpeed = ...
            norm(info.predictedVelocity);

        info.accelerationAdmissible = ...
            all(Aacc*u <= bacc+tol);

        info.velocityAdmissible = ...
            all(Avel*u <= bvel+tol);

    else

        info.occResidual = nan(size(bocc));
        info.visResidual = nan(size(bvis));
        info.residual = nan(size(b));

        info.minOccResidual = NaN;
        info.minVisResidual = NaN;
        info.minResidual = NaN;

        info.intervention = NaN;
        info.controlNorm = NaN;

        info.predictedVelocity = nan(2,1);
        info.predictedSpeed = NaN;

        info.accelerationAdmissible = false;
        info.velocityAdmissible = false;

    end

    %% =========================================
    %  10. BACKUP CONTROLLER DIAGNOSTICS
    %  =========================================

    info.backupInput = C.backupInput;

    info.minBackupResidual = ...
        C.minBackupResidual;

    info.sampledRecoverable = ...
        C.sampledRecoverable;

    info.minTrajectoryMargin = ...
        C.minTrajectoryMargin;

    info.terminalMargin = ...
        C.terminalMargin;

    %% Visible obstacle diagnostics

    info.visibleInitialSafe = ...
        visibleInitialSafe;

    info.visibleInitialHOCBFSafe = ...
        visibleInitialHOCBFSafe;

    info.hVisible = hVisible;

    info.psi1Visible = psi1Visible;

    %% Constraint counts

    info.nOccConstraints = size(Aocc,1);

    info.nVisConstraints = size(Avis,1);

    info.nConstraints = size(A,1);

    info.nTotalConstraints = size(Aineq,1);

    %% =========================================
    %  11. COMPUTATIONAL PERFORMANCE
    %  =========================================

    info.rolloutTime_ms = rolloutTime;

    info.constraintTime_ms = constraintTime;

    info.qpTime_ms = qpTime;

    info.totalTime_ms = 1000*toc(totalTimer);

    %% Backup rollout data

    info.B = B;

end
