clear;
close all;
clc;

root = fileparts(mfilename('fullpath'));
addpath(genpath(root));
runTest();

function runTest()

    P = parameters();

    %% Experiment configuration
    billSpeed = 0.70;
    billDelay = 8.0;

    %% =========================================
    %  CONTROLLER SELECTION
    %  =========================================

    method = "OcclusionCBF";

    projectRoot = fileparts(mfilename('fullpath'));
    resultsDir = fullfile(projectRoot,'results','coppeliasim');
    timestamp = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
    experimentID = sprintf('%s_vBill%.2f_Tb%.2f_%s', ...
        char(replace(method," ","_")),billSpeed,P.Tbackup,timestamp);
    runDir = fullfile(resultsDir,sprintf('delay_%05.2f',billDelay),experimentID);
    if ~isfolder(runDir), mkdir(runDir); end
    figAcceleration = []; figNavigation = []; figPerformance = [];
    failure = [];
    fprintf('Results directory: %s\n',runDir);

    % Available methods:
    % "Nominal"
    % "Visible HOCBF"
    % "OcclusionCBF"

    %% Scenario configuration

    goal = [2.575; 4.800];

    buildingVertices = [
        -4.275, -4.250;
         1.525, -4.250;
         1.525,  1.550;
        -4.275,  1.550
    ];

    Tmax = 60;

    P.enableVisibleHOCBF = true;

    %% =========================================
    %  CONNECT TO COPPELIASIM
    %  =========================================

    addpath(['C:\Program Files\CoppeliaRobotics\' ...
        'CoppeliaSimEdu\programming\zmqRemoteApi\clients\matlab']);

    client = RemoteAPIClient();
    sim = client.require('sim');

    %% Object handles

    robot = sim.getObject('/Omnirob');
    bill = sim.getObject('/Bill');

    motors = [
        sim.getObject('/Omnirob/frontJoint/frontLink/FLwheel_motor');
        sim.getObject('/Omnirob/frontJoint/frontLink/FRwheel_motor');
        sim.getObject('/Omnirob/RRwheel_motor');
        sim.getObject('/Omnirob/RLwheel_motor')
    ];

    assert(abs(sim.getSimulationTimeStep()-P.dt)<1e-6, ...
        'Timestep mismatch');

    %% Empty occlusion structure

    Oempty = struct( ...
        'valid',false, ...
        'A',zeros(0,2), ...
        'b0',zeros(0,1), ...
        'vExpand',zeros(0,1), ...
        'vAdvMax',P.vObsMax);

    %% =========================================
    %  ALLOCATE LOGS
    %  =========================================

    N = ceil(Tmax/P.dt);

    X = nan(4,N+1);
    Bill = nan(4,N+1);
    Time = nan(1,N+1);

    Clearance = nan(1,N+1);
    BuildingClearance = nan(1,N+1);

    Visible = false(1,N+1);
    OcclusionActive = false(1,N);

    U = nan(2,N);
    Unom = nan(2,N);
    Vcmd = nan(2,N);
    Wheel = nan(4,N);

    Runtime = nan(1,N);
    CycleTime = nan(1,N);

    Residual = nan(1,N);
    OccResidual = nan(1,N);

    Intervention = nan(1,N);
    GoalError = nan(1,N+1);

    Saturated = false(1,N);
    VelocitySaturated = false(1,N);
    WheelSaturated = false(1,N);
    TorqueSaturated = false(1,N);
    ReferenceSaturated = false(1,N);
    Vref = nan(2,N+1);
    Veffective = nan(2,N);
    IntegralLog = nan(2,N);
    WheelTorque = nan(4,N);
    velocityIntegral = zeros(2,1);

    status = "Time limit";

    n = 0;
    m = 0;

    %% =========================================
    %  START SIMULATION
    %  =========================================

    sim.setStepping(true);

    cleanup = onCleanup(@() ...
        stopRobotSimulation(sim,motors));

    sim.startSimulation();
    TorqueLimit = zeros(4,1);
    for j = 1:4
        sim.setJointTargetForce(motors(j),P.motorMaxTorque);
        TorqueLimit(j) = abs(sim.getJointTargetForce(motors(j)));
        sim.setJointTargetVelocity(motors(j),0);
    end
    disp('Updated motor torque limits:'); disp(TorqueLimit);
    sim.step();

    [x0,yaw0] = readStateLocal(sim,robot);
    vRef = x0(3:4);
    %% Wheel velocity capability

    theta = linspace(0,2*pi,361);
    
    directions = [
        cos(theta);
        sin(theta)
    ];
    
    wheelUnit = P.Jwheel * [
        directions;
        zeros(1,numel(theta))
    ];
    
    requiredWheelSpeed = ...
        P.vMax*max(abs(wheelUnit),[],1);
    
    directionalVmax = ...
        P.wheelMaxSpeed ./ max(abs(wheelUnit),[],1);
    
    fprintf('\n===== WHEEL CAPABILITY =====\n');
    
    fprintf('Requested robot vMax: %.3f m/s\n', ...
        P.vMax);
    
    fprintf('Current wheel limit: %.3f rad/s\n', ...
        P.wheelMaxSpeed);
    
    fprintf('Required maximum wheel speed: %.3f rad/s\n', ...
        max(requiredWheelSpeed));
    
    fprintf('Worst-direction kinematic speed limit: %.3f m/s\n', ...
        min(directionalVmax));

    t0 = sim.getSimulationTime();

    prevBill = [];
    prevTime = [];

    Rsafe = P.rRobot + P.rObstacle;

    bmin = min(buildingVertices,[],1).';
    bmax = max(buildingVertices,[],1).';

    fprintf('\n====================================\n');
    fprintf('HIDDEN PEDESTRIAN COPPELIASIM TEST\n');
    fprintf('====================================\n');

    fprintf('Method: %s\n',method);

    fprintf('Initial robot position: [%.3f %.3f]\n', ...
        x0(1),x0(2));

    fprintf('Goal: [%.3f %.3f]\n',goal(1),goal(2));

    %% =========================================
    %  CLOSED-LOOP NAVIGATION
    %  =========================================

    for k = 1:N+1

        cycle = tic;

        %% Read robot state

        [x,yaw] = readStateLocal(sim,robot);

        p = x(1:2);
        v = x(3:4);

        t = sim.getSimulationTime()-t0;

        %% Read pedestrian position

        bp = asVector(sim.getObjectPosition(bill,-1));
        bp = bp(1:2);

        % Bill is moved kinematically by Lua.
        % Estimate velocity using position differences.

        if isempty(prevBill)

            bv = zeros(2,1);

        elseif t > prevTime

            bv = (bp-prevBill)/(t-prevTime);

        else

            bv = zeros(2,1);

        end

        prevBill = bp;
        prevTime = t;
        if mod(k,20)==0

            fprintf(['Bill velocity: [%.3f %.3f] | ' ...
                     'Speed: %.3f m/s\n'], ...
                     bv(1),bv(2),norm(bv));
        
        end

        %% Store measured states

        m = k;

        X(:,k) = x;
        Vref(:,k) = vRef;
        Bill(:,k) = [bp;bv];

        Time(k) = t;

        GoalError(k) = norm(goal-p);

        %% =====================================
        %  GEOMETRIC PERCEPTION
        %  =====================================

        inRange = norm(bp-p) <= P.lidarRange;

        blocked = segmentIntersectsBuildingLocal( ...
            p,bp,buildingVertices);

        Visible(k) = inRange && ~blocked;

        %% Pedestrian clearance

        Clearance(k) = norm(p-bp)-Rsafe;

        %% Building clearance

        delta = max(max(bmin-p,p-bmax),0);

        BuildingClearance(k) = ...
            norm(delta)-P.rRobot;

        %% Collision checks

        if Clearance(k)<=0

            status = "Pedestrian safety boundary violated";

            fprintf('Pedestrian collision at t=%.3f s\n',t);

            break;

        end

        if BuildingClearance(k)<=0

            status = "Building safety boundary violated";

            fprintf('Building collision at t=%.3f s\n',t);

            break;

        end

        %% Goal condition

        if norm(goal-p)<=P.goalTolerance && ...
                norm(v)<=P.velocityTolerance

            status = "Goal reached";

            break;

        end

        if k>N
            break;
        end

        %% =====================================
        %  NOMINAL CONTROLLER
        %  =====================================

        e = goal-p;

        vDes = limitNorm( ...
            P.kPosition*e,P.vNominal);
        
        uNom = limitNorm( ...
            P.kVelocity*(vDes-v),P.aMax);

        %% =====================================
        %  ONLINE SAFETY FILTER
        %  =====================================

        timer = tic;

        % Visible obstacle information

        V = zeros(0,5);

        if Visible(k)

            V = [
                bp.', P.rObstacle, bv.'
            ];

        end

        % Reset occlusion information

        O = Oempty;

        switch method

            case "Nominal"

                u = uNom;

            case "Visible HOCBF"

                [u,C] = occlusionCBFQP( ...
                    x,uNom,Oempty,P,V);

            case "OcclusionCBF"

                % Reconstruct the building occlusion
                % using the current robot position.

                O = buildBuildingOcclusion( ...
                    p,buildingVertices,P);

                OcclusionActive(k) = O.valid;

                % OcclusionCBF + visible HOCBF

                [u,C] = occlusionCBFQP( ...
                    x,uNom,O,P,V);

            otherwise

                error('Unknown controller method.');

        end

        Runtime(k) = 1000*toc(timer);

        %% Check QP feasibility

        if method ~= "Nominal"

            if ~C.feasible || any(~isfinite(u))

                status = "QP infeasible";

                fprintf('QP infeasible at t=%.3f s\n',t);

                disp(C);
                failure = C;

                break;

            end

            %% Store constraint residuals

            if isfield(C,'minVisResidual')

                Residual(k) = C.minVisResidual;

            end

            if isfield(C,'minOccResidual')

                OccResidual(k) = C.minOccResidual;

            end

        end

        %% Backup policy diagnostics

        if method == "OcclusionCBF" && O.valid
        
            [ub,backupInfo] = backupController(x,O,P,0);
        
            if mod(k,10)==0
        
                fprintf('\n===== BACKUP DIAGNOSTICS =====\n');
        
                fprintf('Time: %.2f s\n',t);
        
                fprintf('Backup direction: [%.3f %.3f]\n', ...
                    backupInfo.direction);
        
                fprintf('Backup velocity: [%.3f %.3f]\n', ...
                    backupInfo.vRef);
        
                fprintf('Backup acceleration: [%.3f %.3f]\n',ub);
        
                fprintf('Nominal acceleration: [%.3f %.3f]\n',uNom);
        
                fprintf('QP acceleration: [%.3f %.3f]\n',u);
        
                fprintf('Measured velocity: [%.3f %.3f]\n',v);
        
                fprintf('Active facets: ');
                disp(backupInfo.activeFacets.');
        
            end
        end

        %% Predicted backup trajectory

        if method == "OcclusionCBF" && O.valid
        
            if mod(k,20)==1
        
                Bdebug = backupRolloutSensitivity(x,O,P);
        
                figure(100);
                clf;
                hold on;
        
                patch(buildingVertices(:,1), ...
                      buildingVertices(:,2), ...
                      [0.7 0.7 0.7]);
        
                patch(O.vertices(:,1), ...
                      O.vertices(:,2), ...
                      [1 0.7 0.2], ...
                      'FaceAlpha',0.25);
        
                plot(Bdebug.X(1,:),Bdebug.X(2,:), ...
                    'b-o','LineWidth',2);
        
                plot(p(1),p(2),'ko','MarkerFaceColor','k');
        
                quiver(p(1),p(2), ...
                    backupInfo.vRef(1), ...
                    backupInfo.vRef(2),0,'b','LineWidth',2);
        
                quiver(p(1),p(2), ...
                    u(1),u(2),0,'r','LineWidth',2);
        
                if Visible(k)
        
                    plot(bp(1),bp(2),'mo', ...
                        'MarkerFaceColor','m');
        
                    quiver(bp(1),bp(2), ...
                        bv(1),bv(2),0,'m','LineWidth',2);
        
                end
        
                plot(goal(1),goal(2),'gp','MarkerSize',14);
        
                axis equal;
                grid on;
                xlim([-5 6]);
                ylim([-5 6]);
        
                title(sprintf('Backup rollout at t = %.2f s',t));
        
                drawnow limitrate;
        
            end
        end

        %% =====================================
        %  ACCELERATION TO VELOCITY COMMAND
        %  =====================================

        %% Integrate safe acceleration, then track velocity
        vNext = vRef + P.dt*u;
        ReferenceSaturated(k) = norm(vNext)>P.vMax+1e-8;
        vRef = limitNorm(vNext,P.vMax);
        %% Closed-loop PI velocity tracking
        velocityError = vRef-v;
        integralPrevious = velocityIntegral;
        if P.enableVelocityPI
            candidate = velocityIntegral + P.dt*velocityError;
            candidate = max(-P.integralVelocityLimit, ...
                min(P.integralVelocityLimit,candidate));
            rawCandidate = vRef + P.KpVelocityPI*velocityError ...
                + P.KiVelocityPI*candidate;
            % Conditional integration: permit unwinding at the limit.
            if norm(rawCandidate)<=P.vCommandMax || ...
                    dot(rawCandidate,velocityError)<0
                velocityIntegral = candidate;
            end
            vRaw = vRef + P.KpVelocityPI*velocityError ...
                + P.KiVelocityPI*velocityIntegral;
        else
            vRaw = vRef;
        end
        VelocitySaturated(k) = norm(vRaw)>P.vCommandMax+1e-8;
        vCmdWorld = limitNorm(vRaw,P.vCommandMax);


        %% World-to-body transformation

        R = [
            cos(yaw), -sin(yaw);
            sin(yaw),  cos(yaw)
        ];

        vCmdBody = R.'*vCmdWorld;

        %% Maintain initial orientation

        yawError = atan2( ...
            sin(yaw0-yaw), ...
            cos(yaw0-yaw));

        omegaCmd = 2*yawError;

        omegaCmd = max(-0.3,min(0.3,omegaCmd));

        %% =====================================
        %  INVERSE WHEEL KINEMATICS
        %  =====================================

        twistBody = [
            vCmdBody;
            omegaCmd
        ];

        wheelCmd = P.Jwheel*twistBody;

        maxWheel = max(abs(wheelCmd));

        WheelSaturated(k) = maxWheel>P.wheelMaxSpeed;

        if maxWheel>P.wheelMaxSpeed

            wheelCmd = wheelCmd ...
                *P.wheelMaxSpeed/maxWheel;

        end
        %% Recover effective commanded velocity

        twistEffective = pinv(P.Jwheel)*wheelCmd;
        
        vEffectiveWorld = R*twistEffective(1:2);
        
        Veffective(:,k) = vEffectiveWorld;
        for j = 1:4
            WheelTorque(j,k) = sim.getJointForce(motors(j));
        end
        TorqueSaturated(k) = any(abs(WheelTorque(:,k)) >= 0.99*TorqueLimit);
        if P.enableVelocityPI && (WheelSaturated(k) || TorqueSaturated(k))
            if dot(vCmdWorld,velocityError)>=0
                velocityIntegral = integralPrevious;
            end
        end
        IntegralLog(:,k) = velocityIntegral;
        Saturated(k) = ReferenceSaturated(k) || VelocitySaturated(k) || ...
            WheelSaturated(k) || TorqueSaturated(k);

        %% Apply wheel commands

        for j = 1:4

            sim.setJointTargetVelocity( ...
                motors(j),wheelCmd(j));

        end

        %% =====================================
        %  STORE CONTROL RESULTS
        %  =====================================

        n = k;

        U(:,k) = u;
        Unom(:,k) = uNom;

        Vcmd(:,k) = vCmdWorld;
        Wheel(:,k) = wheelCmd;

        Intervention(k) = norm(u-uNom);

        CycleTime(k) = 1000*toc(cycle);

        %% Print diagnostics

        if mod(k,20)==0

            fprintf(['t=%.2f | ' ...
                'Clearance=%.3f | ' ...
                'Visible=%d | ' ...
                'Occ=%d | ' ...
                'Intervention=%.4f | ' ...
                'Runtime=%.3f ms\n'], ...
                t, ...
                Clearance(k), ...
                Visible(k), ...
                OcclusionActive(k), ...
                Intervention(k), ...
                Runtime(k));

        end

        %% Advance simulation

        sim.step();

    end

    %% =========================================
    %  STOP SIMULATION
    %  =========================================

    clear cleanup;

    %% Trim state logs

    X = X(:,1:m);
    Vref = Vref(:,1:m);
    Bill = Bill(:,1:m);

    Time = Time(1:m);

    Clearance = Clearance(1:m);
    BuildingClearance = BuildingClearance(1:m);

    Visible = Visible(1:m);
    GoalError = GoalError(1:m);

    %% Trim control logs

    U = U(:,1:n);
    Unom = Unom(:,1:n);

    Vcmd = Vcmd(:,1:n);
    Wheel = Wheel(:,1:n);

    Runtime = Runtime(1:n);
    CycleTime = CycleTime(1:n);

    Residual = Residual(1:n);
    OccResidual = OccResidual(1:n);

    Intervention = Intervention(1:n);

    OcclusionActive = OcclusionActive(1:n);
    Saturated = Saturated(1:n);
    ReferenceSaturated = ReferenceSaturated(1:n);
    VelocitySaturated = VelocitySaturated(1:n);
    WheelSaturated = WheelSaturated(1:n);
    TorqueSaturated = TorqueSaturated(1:n);
    Veffective = Veffective(:,1:n);
    IntegralLog = IntegralLog(:,1:n);
    WheelTorque = WheelTorque(:,1:n);

    tc = Time(1:n);
    %% Acceleration tracking validation

    K = min(size(U,2), size(X,2)-1);
    
    aMeasured = zeros(2,0); aRequested = zeros(2,0); aError = zeros(2,0);
    if K>0
        dtMeasured = diff(Time(1:K+1));
        
        aMeasured = diff(X(3:4,1:K+1),1,2) ...
                    ./ dtMeasured;
        
        aRequested = U(:,1:K);
        
        aError = aMeasured - aRequested;
        
        ta = Time(1:K);
        
        figAcceleration = figure('Color','w');
        tiledlayout(3,1);
        
        nexttile;
        plot(ta,aRequested(1,:),'r--','LineWidth',1.5);
        hold on;
        plot(ta,aMeasured(1,:),'b','LineWidth',1.5);
        grid on;
        ylabel('a_x [m/s^2]');
        legend('QP requested','Measured');
        title('Acceleration tracking - World X');
        
        nexttile;
        plot(ta,aRequested(2,:),'r--','LineWidth',1.5);
        hold on;
        plot(ta,aMeasured(2,:),'b','LineWidth',1.5);
        grid on;
        ylabel('a_y [m/s^2]');
        legend('QP requested','Measured');
        title('Acceleration tracking - World Y');
        
        nexttile;
        plot(ta,vecnorm(aError,2,1),'k','LineWidth',1.5);
        grid on;
        xlabel('Time [s]');
        ylabel('Error [m/s^2]');
        title('Acceleration tracking error');
        
        fprintf('\nACCELERATION TRACKING\n');
        fprintf('RMSE X: %.6f m/s^2\n', ...
            sqrt(mean(aError(1,:).^2)));
        
        fprintf('RMSE Y: %.6f m/s^2\n', ...
            sqrt(mean(aError(2,:).^2)));
    
        fprintf('Peak acceleration error: %.6f m/s^2\n',max(vecnorm(aError)));
    else
        fprintf('No completed control steps for acceleration validation.\n');
    end
    velocityRMSE = sqrt(mean(sum((X(3:4,:)-Vref).^2,1)));
    fprintf('Velocity tracking RMSE: %.6f m/s\n',velocityRMSE);
    fprintf('Reference / PI / wheel / torque saturation steps: %d / %d / %d / %d\n', ...
        nnz(ReferenceSaturated),nnz(VelocitySaturated),nnz(WheelSaturated),nnz(TorqueSaturated));

    %% =========================================
    %  PERFORMANCE METRICS
    %  =========================================

    firstVisibleTime = NaN;
    firstInterventionTime = NaN;
    anticipationTime = NaN;

    firstVisible = find(Visible,1,'first');

    if ~isempty(firstVisible)

        firstVisibleTime = Time(firstVisible);

    end

    firstIntervention = find( ...
        Intervention>1e-4,1,'first');

    if ~isempty(firstIntervention)

        firstInterventionTime = ...
            tc(firstIntervention);

    end

    if isfinite(firstVisibleTime) && ...
            isfinite(firstInterventionTime)

        anticipationTime = ...
            firstVisibleTime-firstInterventionTime;

    end

    %% Minimum finite residuals

    validOcc = OccResidual(isfinite(OccResidual));
    validVis = Residual(isfinite(Residual));

    minOccResidual = NaN;
    minVisResidual = NaN;

    if ~isempty(validOcc)
        minOccResidual = min(validOcc);
    end

    if ~isempty(validVis)
        minVisResidual = min(validVis);
    end

    %% =========================================
    %  PRINT SUMMARY
    %  =========================================

    fprintf('\n====================================\n');
    fprintf('HIDDEN PEDESTRIAN TEST SUMMARY\n');
    fprintf('====================================\n');

    fprintf('Method: %s\n',method);
    fprintf('Status: %s\n',status);

    fprintf('Goal reached: %d\n', ...
        status=="Goal reached");

    fprintf('Simulation time: %.3f s\n', ...
        Time(end));

    fprintf('Final position error: %.6f m\n', ...
        norm(goal-X(1:2,end)));

    fprintf('Minimum pedestrian clearance: %.6f m\n', ...
        min(Clearance));

    fprintf('Minimum building clearance: %.6f m\n', ...
        min(BuildingClearance));

    fprintf('Path length: %.4f m\n', ...
        sum(vecnorm(diff(X(1:2,:),1,2),2,1)));

    fprintf('Maximum measured speed: %.4f m/s\n', ...
        max(vecnorm(X(3:4,:),2,1)));

    fprintf('First visible time: %.3f s\n', ...
        firstVisibleTime);

    fprintf('First intervention time: %.3f s\n', ...
        firstInterventionTime);

    fprintf('Anticipation time: %.3f s\n', ...
        anticipationTime);

    fprintf('Hidden pedestrian samples: %d\n', ...
        sum(~Visible));

    fprintf('Active occlusion steps: %d\n', ...
        sum(OcclusionActive));

    fprintf('Minimum OcclusionCBF residual: %.8f\n', ...
        minOccResidual);

    fprintf('Minimum visible HOCBF residual: %.8f\n', ...
        minVisResidual);

    if n>0

        fprintf('Mean intervention: %.6f m/s^2\n', ...
            mean(Intervention));

        fprintf('Maximum intervention: %.6f m/s^2\n', ...
            max(Intervention));

        fprintf('Mean/max controller runtime: %.3f / %.3f ms\n', ...
            mean(Runtime),max(Runtime));

        fprintf('Mean/max cycle runtime: %.3f / %.3f ms\n', ...
            mean(CycleTime),max(CycleTime));

        fprintf('Controller budget violations: %d\n', ...
            sum(Runtime>P.dt*1000));

        fprintf('Cycle budget violations (without sim.step): %d\n', ...
            sum(CycleTime>P.dt*1000));

        fprintf('Saturated command steps: %d\n', ...
            sum(Saturated));

    end

    %% =========================================
    %  FIGURE 1: OCCLUSION-AWARE NAVIGATION
    %  =========================================

    figNavigation = figure('Color','w');

    tiledlayout(2,3,'TileSpacing','compact');

    %% Trajectories

    nexttile;

    patch( ...
        buildingVertices(:,1), ...
        buildingVertices(:,2), ...
        [0.65 0.65 0.65], ...
        'FaceAlpha',0.6, ...
        'EdgeColor','k', ...
        'DisplayName','Building');

    hold on;

    plot(X(1,:),X(2,:), ...
        'b','LineWidth',2, ...
        'DisplayName','Robot');

    plot(Bill(1,:),Bill(2,:), ...
        'm--','LineWidth',2, ...
        'DisplayName','Bill');

    plot(x0(1),x0(2), ...
        'ko','MarkerFaceColor','k', ...
        'DisplayName','Start');

    plot(goal(1),goal(2), ...
        'gp','MarkerFaceColor','g', ...
        'MarkerSize',14, ...
        'DisplayName','Goal');

    if ~isempty(firstVisible)

        plot(X(1,firstVisible), ...
             X(2,firstVisible), ...
             'kd', ...
             'MarkerFaceColor','y', ...
             'MarkerSize',9, ...
             'DisplayName','First detection');

    end

    axis equal;
    grid on;

    xlabel('World X [m]');
    ylabel('World Y [m]');

    title('Robot and pedestrian trajectories');

    legend('Location','best');

    %% Pedestrian visibility

    nexttile;

    stairs(Time,double(Visible), ...
        'b','LineWidth',1.8);

    hold on;

    if isfinite(firstVisibleTime)

        xline(firstVisibleTime, ...
            'r--','First detection');

    end

    ylim([-0.1 1.1]);

    yticks([0 1]);
    yticklabels({'Hidden','Visible'});

    xlabel('Time [s]');

    title('Pedestrian visibility');

    grid on;

    %% Safety clearance

    nexttile;

    plot(Time,Clearance, ...
        'b','LineWidth',1.5);

    hold on;

    plot(Time,BuildingClearance, ...
        'Color',[0.8 0.4 0.1], ...
        'LineWidth',1.5);

    yline(0,'r--');

    xlabel('Time [s]');
    ylabel('Clearance [m]');

    title('Safety clearance');

    legend('Pedestrian','Building','Boundary');

    grid on;

    %% Safety intervention

    nexttile;

    plot(tc,Intervention, ...
        'b','LineWidth',1.5);

    hold on;

    if isfinite(firstVisibleTime)

        xline(firstVisibleTime, ...
            'r--','First detection');

    end

    if isfinite(firstInterventionTime)

        xline(firstInterventionTime, ...
            'g--','First intervention');

    end

    xlabel('Time [s]');
    ylabel('||u-uNom|| [m/s^2]');

    title('Safety intervention');

    grid on;

    %% OcclusionCBF residual

    nexttile;

    rOcc = OccResidual;

    rOcc(~isfinite(rOcc)) = NaN;

    plot(tc,rOcc, ...
        'b','LineWidth',1.5);

    hold on;

    yline(0,'k--');

    xlabel('Time [s]');
    ylabel('Minimum residual');

    title('OcclusionCBF constraints');

    grid on;

    %% Visible HOCBF residual

    nexttile;

    rVis = Residual;

    rVis(~isfinite(rVis)) = NaN;

    plot(tc,rVis, ...
        'Color',[0.1 0.6 0.2], ...
        'LineWidth',1.5);

    hold on;

    yline(0,'k--');

    xlabel('Time [s]');
    ylabel('Minimum residual');

    title('Visible HOCBF constraints');

    grid on;

    sgtitle("Hidden Pedestrian Emergence - "+method);

    %% =========================================
    %  FIGURE 2: ROBOT CONTROL PERFORMANCE
    %  =========================================

    figPerformance = figure('Color','w');

    tiledlayout(2,3,'TileSpacing','compact');

    %% Goal convergence

    nexttile;

    plot(Time,GoalError, ...
        'b','LineWidth',1.5);

    hold on;

    yline(P.goalTolerance,'r--');

    xlabel('Time [s]');
    ylabel('Position error [m]');

    title('Goal convergence');

    grid on;

    %% Velocity tracking

    nexttile;

    plot(Time,vecnorm(X(3:4,:),2,1), ...
        'b','LineWidth',1.5);

    hold on;

    plot(tc,vecnorm(Vcmd,2,1), ...
        'r--','LineWidth',1.5);

    plot(Time,vecnorm(Vref,2,1),'g-.','LineWidth',1.5);
    yline(P.vMax,'k--');
    yline(P.vCommandMax,'m:');

    xlabel('Time [s]');
    ylabel('Speed [m/s]');

    title('Velocity tracking');

    legend('Measured','PI command','Reference','Model limit','PI limit');

    grid on;

    %% Acceleration

    nexttile;

    plot(tc,vecnorm(U,2,1), ...
        'b','LineWidth',1.5);

    hold on;

    plot(tc,vecnorm(Unom,2,1), ...
        'r--','LineWidth',1.5);

    yline(P.aMax,'k--');

    xlabel('Time [s]');
    ylabel('Acceleration [m/s^2]');

    title('Control input');

    legend('Filtered','Nominal','Limit');

    grid on;

    %% Wheel commands

    nexttile;

    plot(tc,Wheel.','LineWidth',1.2);

    hold on;

    yline(P.wheelMaxSpeed,'k--');
    yline(-P.wheelMaxSpeed,'k--');

    xlabel('Time [s]');
    ylabel('Wheel speed [rad/s]');

    title('Wheel commands');

    legend('FL','FR','RR','RL');

    grid on;

    %% Occlusion activation

    nexttile;

    stairs(tc,double(OcclusionActive), ...
        'b','LineWidth',1.5);

    ylim([-0.1 1.1]);

    yticks([0 1]);
    yticklabels({'Inactive','Active'});

    xlabel('Time [s]');

    title('Occlusion constraint activation');

    grid on;

    %% Computational performance

    nexttile;

    plot(tc,Runtime, ...
        'b','LineWidth',1.2);

    hold on;

    plot(tc,CycleTime, ...
        'Color',[0.8 0.3 0.1], ...
        'LineWidth',1.2);

    yline(P.dt*1000,'r--');

    xlabel('Time [s]');
    ylabel('Runtime [ms]');

    title('Computational performance');

    legend('Controller','Cycle without step','Budget');

    grid on;

    sgtitle("Omnirob Control Performance - "+method);

    %% =========================================
    %  SAVE RESULTS
    %  =========================================

    filename = fullfile(runDir,'results.mat');

    save(filename, ...
        'X','Bill','Time','tc', ...
        'Clearance','BuildingClearance', ...
        'U','Unom','Vcmd','Wheel', ...
        'Runtime','CycleTime', ...
        'Residual','OccResidual', ...
        'Intervention','Saturated', ...
        'Visible','OcclusionActive', ...
        'GoalError', ...
        'firstVisibleTime', ...
        'firstInterventionTime', ...
        'anticipationTime', ...
        'minOccResidual', ...
        'minVisResidual', ...
        'buildingVertices', ...
        'goal','status','method','P', ...
        'Vref','Veffective','IntegralLog','WheelTorque','TorqueLimit', ...
        'ReferenceSaturated','VelocitySaturated','WheelSaturated','TorqueSaturated', ...
        'aMeasured','aRequested','aError','velocityRMSE','billSpeed','billDelay', ...
        'experimentID','timestamp','x0','yaw0','n','m','failure');

    %% Summary metrics
    measuredBillSpeed = vecnorm(Bill(3:4,:),2,1);
    movingBill = measuredBillSpeed > 0.05;
    actualBillStart = NaN; actualBillSpeed = NaN;
    if any(movingBill)
        actualBillStart = Time(find(movingBill,1,'first'));
        actualBillSpeed = median(measuredBillSpeed(movingBill));
    end
    maxIntervention = NaN; maxRuntime = NaN; maxCycle = NaN;
    if n > 0
        maxIntervention = max(Intervention);
        maxRuntime = max(Runtime);
        maxCycle = max(CycleTime);
    else
        velocityRMSE = NaN;
    end
    rmseAx = NaN; rmseAy = NaN; peakAccelerationError = NaN;
    if ~isempty(aError)
        rmseAx = sqrt(mean(aError(1,:).^2));
        rmseAy = sqrt(mean(aError(2,:).^2));
        peakAccelerationError = max(vecnorm(aError,2,1));
    end
    Summary = table();
    Summary.ExperimentID = string(experimentID);
    Summary.Timestamp = string(timestamp);
    Summary.Method = string(method);
    Summary.Status = string(status);
    Summary.BillDelay_s = billDelay;
    Summary.BillSpeed_mps = billSpeed;
    Summary.MeasuredBillStart_s = actualBillStart;
    Summary.MeasuredBillSpeed_mps = actualBillSpeed;
    Summary.dt_s = P.dt;
    Summary.BackupHorizon_s = P.Tbackup;
    Summary.BackupTimestep_s = P.dtBackup;
    Summary.RobotRadius_m = P.rRobot;
    Summary.ObstacleRadius_m = P.rObstacle;
    Summary.RobotMaxSpeed_mps = P.vMax;
    Summary.NominalSpeed_mps = P.vNominal;
    Summary.MaxAcceleration_mps2 = P.aMax;
    Summary.HOCBFAlpha1 = P.hocbfAlpha1;
    Summary.HOCBFAlpha2 = P.hocbfAlpha2;
    Summary.GoalReached = status=="Goal reached";
    Summary.BoundaryViolated = any(Clearance<=0) || any(BuildingClearance<=0);
    Summary.QPInfeasible = status=="QP infeasible";
    Summary.SimulationTime_s = Time(end);
    Summary.FinalError_m = norm(goal-X(1:2,end));
    Summary.MinPedestrianClearance_m = min(Clearance);
    Summary.MinBuildingClearance_m = min(BuildingClearance);
    Summary.PathLength_m = sum(vecnorm(diff(X(1:2,:),1,2),2,1));
    Summary.MaxMeasuredSpeed_mps = max(vecnorm(X(3:4,:),2,1));
    Summary.FirstVisible_s = firstVisibleTime;
    Summary.FirstIntervention_s = firstInterventionTime;
    Summary.Anticipation_s = anticipationTime;
    Summary.MeanIntervention_mps2 = mean(Intervention);
    Summary.MaxIntervention_mps2 = maxIntervention;
    Summary.IntegratedIntervention_mps = sum(Intervention)*P.dt;
    Summary.MinOccResidual = minOccResidual;
    Summary.MinVisResidual = minVisResidual;
    Summary.MeanRuntime_ms = mean(Runtime);
    Summary.MedianRuntime_ms = median(Runtime);
    Summary.MaxRuntime_ms = maxRuntime;
    Summary.MeanCycle_ms = mean(CycleTime);
    Summary.MaxCycle_ms = maxCycle;
    Summary.ControllerBudgetViolations = nnz(Runtime>P.dt*1000);
    Summary.CycleBudgetViolations = nnz(CycleTime>P.dt*1000);
    Summary.VelocityRMSE_mps = velocityRMSE;
    Summary.AccelerationRMSEX_mps2 = rmseAx;
    Summary.AccelerationRMSEY_mps2 = rmseAy;
    Summary.PeakAccelerationError_mps2 = peakAccelerationError;
    Summary.ReferenceSaturationSteps = nnz(ReferenceSaturated);
    Summary.PISaturationSteps = nnz(VelocitySaturated);
    Summary.WheelSaturationSteps = nnz(WheelSaturated);
    Summary.TorqueSaturationSteps = nnz(TorqueSaturated);
    Summary.ControlSteps = n;
    writetable(Summary,fullfile(runDir,'summary.csv'));
    save(filename,'Summary','velocityRMSE','-append');
    masterCSV = fullfile(resultsDir,'experiment_summary.csv');
    if isfile(masterCSV)
        writetable(Summary,masterCSV,'WriteMode','append','WriteVariableNames',false);
    else
        writetable(Summary,masterCSV);
    end

    %% Export figures
    figBackup = findall(groot,'Type','figure','Number',100);
    figs = {figNavigation,figPerformance,figAcceleration,figBackup};
    names = {'navigation','control_performance','acceleration_tracking','backup_rollout'};
    for j = 1:numel(figs)
        f = figs{j};
        if ~isempty(f) && isgraphics(f(1),'figure')
            savefig(f(1),fullfile(runDir,[names{j} '.fig']));
            exportgraphics(f(1),fullfile(runDir,[names{j} '.png']),'Resolution',300);
        end
    end
    fprintf('Experiment saved: %s\n',runDir);
    fprintf('Master CSV: %s\n',masterCSV);


end

%% =============================================
%  LOCAL FUNCTIONS
%  =============================================

function y = limitNorm(x,b)

    y = x;

    if norm(x)>b

        y = b*x/norm(x);

    end

end

%% Convert CoppeliaSim output to numeric vector

function y = asVector(x)

    if iscell(x)

        x = cell2mat(x);

    end

    y = double(x(:));

end

%% Read actual robot state

function [x,yaw] = readStateLocal(sim,robot)

    p = asVector( ...
        sim.getObjectPosition(robot,-1));

    o = asVector( ...
        sim.getObjectOrientation(robot,-1));

    [v,~] = sim.getObjectVelocity(robot);

    v = asVector(v);

    x = [
        p(1:2);
        v(1:2)
    ];

    yaw = o(3);

end

%% =============================================
%  LINE-OF-SIGHT INTERSECTION
%  =============================================

function blocked = segmentIntersectsBuildingLocal( ...
    p,q,vertices)

    p = p(:);
    q = q(:);

    bmin = min(vertices,[],1).';
    bmax = max(vertices,[],1).';

    d = q-p;

    tEnter = 0;
    tExit = 1;

    tol = 1e-10;

    for i = 1:2

        if abs(d(i))<tol

            if p(i)<bmin(i) || p(i)>bmax(i)

                blocked = false;

                return;

            end

        else

            t1 = (bmin(i)-p(i))/d(i);
            t2 = (bmax(i)-p(i))/d(i);

            tNear = min(t1,t2);
            tFar = max(t1,t2);

            tEnter = max(tEnter,tNear);
            tExit = min(tExit,tFar);

            if tEnter>tExit

                blocked = false;

                return;

            end

        end

    end

    blocked = tEnter<=tExit;

end

%% =============================================
%  STOP ROBOT AND SIMULATION
%  =============================================

function stopRobotSimulation(sim,motors)

    for j = 1:numel(motors)

        try

            sim.setJointTargetVelocity(motors(j),0);

        catch

        end

    end

    try

        sim.stopSimulation();
        while sim.getSimulationState() ~= sim.simulation_stopped
            pause(0.05);
        end

    catch

    end

end
