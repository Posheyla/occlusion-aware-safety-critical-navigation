
clear;
close all;
clc;

P = parameters();

%% =========================================
%  SIMULATION PARAMETERS
% ==========================================

dt = P.dt;
Tmax = 30;
N = round(Tmax/dt);

goalTolerance = 0.05;
velocityTolerance = 0.05;

kp = 1.0;
kv = 2.0;

sensorRange = 5.0;

%% =========================================
%  ENVIRONMENT
% ==========================================

% Building: [xmin xmax ymin ymax]

building = [-2.0, -0.8, -1.0, 1.0];

vertices = [
    building(1), building(3);
    building(2), building(3);
    building(2), building(4);
    building(1), building(4)
];

% Robot initial state [px py vx vy]

x0 = [
    0;
   -2.5;
    0;
    0
];

goal = [0; 2.5];

% Pedestrian initial position and velocity

bill0 = [-1.8; 1.4];

vBill = [0.35; 0];

rBill = P.rObstacle;

% Pedestrian starts moving after this time

billStartTime = 7.0;

%% =========================================
%  CONTROLLERS
% ==========================================

methods = [
    "Nominal";
    "Visible HOCBF";
    "OcclusionCBF"
];

nMethods = numel(methods);

Results = struct([]);

fprintf('\n================================\n');
fprintf('HIDDEN PEDESTRIAN EMERGENCE TEST\n');
fprintf('================================\n');

%% =========================================
%  SIMULATION
% ==========================================

for m = 1:nMethods

    method = methods(m);

    x = x0;

    X = nan(4,N+1);
    X(:,1) = x;

    Bill = nan(2,N+1);

    Visible = false(1,N+1);

    Clearance = nan(1,N+1);
    BuildingClearance = nan(1,N+1);

    Intervention = nan(1,N);

    Runtime = nan(1,N);

    OccResidual = nan(1,N);
    VisResidual = nan(1,N);

    OccMargin = nan(1,N);

    Feasible = true(1,N);

    Collision = false;
    GoalReached = false;

    status = "Time limit";

    firstVisibleTime = nan;
    firstInterventionTime = nan;

    lastState = 1;
    lastControl = 0;

    for k = 1:N+1

        t = (k-1)*dt;

        p = x(1:2);
        v = x(3:4);

        %% Ground-truth pedestrian motion

        bill = bill0 + ...
            max(0,t-billStartTime)*vBill;

        if t < billStartTime
            billVelocity = zeros(2,1);
        else
            billVelocity = vBill;
        end

        Bill(:,k) = bill;

        %% Visibility test

        inRange = norm(bill-p) <= sensorRange;

        blocked = segmentHitsBuilding( ...
            p,bill,building);

        billVisible = inRange && ~blocked;

        Visible(k) = billVisible;

        if billVisible && isnan(firstVisibleTime)
            firstVisibleTime = t;
        end

        %% Ground-truth collision evaluation

        clearance = norm(p-bill) ...
                    - P.rRobot-rBill;

        Clearance(k) = clearance;

        wallClearance = ...
            distanceToBuilding(p,building) ...
            - P.rRobot;

        BuildingClearance(k) = wallClearance;

        lastState = k;

        if clearance <= 0 || wallClearance <= 0

            Collision = true;
            status = "Collision";
            break;

        end

        %% Goal condition

        if norm(goal-p) <= goalTolerance ...
                && norm(v) <= velocityTolerance

            GoalReached = true;
            status = "Goal reached";
            break;

        end

        if k > N
            break;
        end

        %% Nominal controller

        vDes = kp*(goal-p);

        if norm(vDes) > P.vMax
            vDes = P.vMax*vDes/norm(vDes);
        end

        uNom = kv*(vDes-v);

        if norm(uNom) > P.aMax
            uNom = P.aMax*uNom/norm(uNom);
        end

        %% Visible obstacle information
        % Bill is provided only when visible.

        V = zeros(0,5);

        if billVisible

            V = [
                bill(1), bill(2), rBill, ...
                billVelocity(1), billVelocity(2)
            ];

        end

        %% Construct occlusion geometry

        O = [];

        if method == "OcclusionCBF"

            O = buildTestOcclusion( ...
                p,vertices,sensorRange,P);

        end

        %% Safety filter

        controllerTimer = tic;

        if method == "Nominal"

            u = uNom;

        else

            [u,C] = occlusionCBFQP( ...
                x,uNom,O,P,V);

            Feasible(k) = C.feasible;

            OccResidual(k) = C.minOccResidual;

            VisResidual(k) = C.minVisResidual;

            if ~isempty(O) && O.valid
                OccMargin(k) = ...
                    C.minTrajectoryMargin;
            end

            if ~C.feasible || any(~isfinite(u))

                Runtime(k) = ...
                    1000*toc(controllerTimer);

                status = "QP infeasible";

                lastControl = k;

                break;

            end

        end

        Runtime(k) = 1000*toc(controllerTimer);

        %% Controller intervention

        Intervention(k) = norm(u-uNom);

        if Intervention(k) > 0.03 ...
                && isnan(firstInterventionTime)

            firstInterventionTime = t;

        end

        %% Double-integrator propagation

        pNext = p + dt*v + 0.5*dt^2*u;

        vNext = v + dt*u;

        x = [pNext;vNext];

        X(:,k+1) = x;

        lastControl = k;

    end

    %% Store results

    idx = 1:lastState;
    idxU = 1:lastControl;

    Results(m).method = method;

    Results(m).X = X(:,idx);
    Results(m).Bill = Bill(:,idx);

    Results(m).t = (idx-1)*dt;
    Results(m).tU = (idxU-1)*dt;

    Results(m).Visible = Visible(idx);

    Results(m).Clearance = Clearance(idx);

    Results(m).BuildingClearance = ...
        BuildingClearance(idx);

    Results(m).Intervention = ...
        Intervention(idxU);

    Results(m).Runtime = Runtime(idxU);

    Results(m).OccResidual = OccResidual(idxU);

    Results(m).VisResidual = VisResidual(idxU);

    Results(m).OccMargin = OccMargin(idxU);

    Results(m).Collision = Collision;

    Results(m).GoalReached = GoalReached;

    Results(m).status = status;

    Results(m).firstVisibleTime = ...
        firstVisibleTime;

    Results(m).firstInterventionTime = ...
        firstInterventionTime;

    Results(m).infeasibleSteps = ...
        sum(~Feasible(idxU));

    %% Performance metrics

    pathLength = sum(vecnorm( ...
        diff(X(1:2,idx),1,2),2,1));

    minClearance = min(Clearance(idx));

    finalError = norm(goal-X(1:2,lastState));

    %% Print diagnostics

    fprintf('\nMethod: %s\n',method);

    fprintf('Status: %s\n',status);

    fprintf('Goal reached: %d\n',GoalReached);

    fprintf('Collision: %d\n',Collision);

    fprintf('Simulation time: %.3f s\n', ...
        (lastState-1)*dt);

    fprintf('First visible time: %.3f s\n', ...
        firstVisibleTime);

    fprintf('First intervention time: %.3f s\n', ...
        firstInterventionTime);

    fprintf('Minimum pedestrian clearance: %.6f m\n', ...
        minClearance);

    fprintf('Minimum building clearance: %.6f m\n', ...
        min(BuildingClearance(idx)));

    fprintf('Final position error: %.4f m\n', ...
        finalError);

    fprintf('Path length: %.4f m\n',pathLength);

    fprintf('Mean intervention: %.6f m/s^2\n', ...
        mean(Intervention(idxU),'omitnan'));

    fprintf('Mean runtime: %.4f ms\n', ...
        mean(Runtime(idxU),'omitnan'));

    fprintf('Maximum runtime: %.4f ms\n', ...
        max(Runtime(idxU),[],'omitnan'));

    fprintf('Infeasible steps: %d\n', ...
        Results(m).infeasibleSteps);

end

%% =========================================
%  TRAJECTORY VISUALIZATION
% ==========================================

colors = [
    0.85 0.10 0.10;
    0.10 0.60 0.20;
    0.10 0.30 0.90
];

figure('Color','w');

tiledlayout(1,3,'TileSpacing','compact');

for m = 1:nMethods

    nexttile;
    hold on;
    grid on;
    axis equal;

    patch(vertices(:,1),vertices(:,2), ...
        [0.7 0.7 0.7], ...
        'EdgeColor','k', ...
        'DisplayName','Building');

    plot(Results(m).Bill(1,:), ...
         Results(m).Bill(2,:), ...
         'm--','LineWidth',1.5, ...
         'DisplayName','Pedestrian path');

    plot(Results(m).X(1,:), ...
         Results(m).X(2,:), ...
         'Color',colors(m,:), ...
         'LineWidth',2, ...
         'DisplayName','Robot path');

    plot(x0(1),x0(2),'ko', ...
        'MarkerFaceColor','k', ...
        'DisplayName','Start');

    plot(goal(1),goal(2),'gp', ...
        'MarkerSize',15, ...
        'MarkerFaceColor','g', ...
        'DisplayName','Goal');

    plot(bill0(1),bill0(2),'mo', ...
        'MarkerFaceColor','m', ...
        'DisplayName','Bill initial');

    iv = find(Results(m).Visible,1);

    if ~isempty(iv)

        plot(Results(m).X(1,iv), ...
             Results(m).X(2,iv), ...
             'kd','MarkerSize',9, ...
             'MarkerFaceColor','y', ...
             'DisplayName','First detection');

    end

    xlim([-3 3]);
    ylim([-3 3.5]);

    xlabel('World X [m]');
    ylabel('World Y [m]');

    title(methods(m));

    legend('Location','best');

end

sgtitle('Hidden Pedestrian Emergence');

%% =========================================
%  SAFETY AND VISIBILITY
% ==========================================

figure('Color','w');

tiledlayout(2,2,'TileSpacing','compact');

nexttile;
hold on;
grid on;

for m = 1:nMethods

    plot(Results(m).t, ...
         Results(m).Clearance, ...
         'Color',colors(m,:), ...
         'LineWidth',1.8);

end

yline(0,'k--','Safety boundary');

xlabel('Time [s]');
ylabel('Clearance [m]');
title('Pedestrian Clearance');

legend(methods,'Location','best');

nexttile;
hold on;
grid on;

for m = 1:nMethods

    stairs(Results(m).t, ...
        double(Results(m).Visible), ...
        'Color',colors(m,:), ...
        'LineWidth',1.5);

end

ylim([-0.1 1.1]);

yticks([0 1]);
yticklabels({'Hidden','Visible'});

xlabel('Time [s]');
title('Pedestrian Visibility');

legend(methods,'Location','best');

nexttile;
hold on;
grid on;

for m = 2:nMethods

    plot(Results(m).tU, ...
         Results(m).Intervention, ...
         'Color',colors(m,:), ...
         'LineWidth',1.8);

end

xlabel('Time [s]');
ylabel('||u-uNom|| [m/s^2]');
title('Safety Filter Intervention');

legend(methods(2:3),'Location','best');

nexttile;
hold on;
grid on;

for m = 2:nMethods

    plot(Results(m).tU, ...
         Results(m).Runtime, ...
         'Color',colors(m,:), ...
         'LineWidth',1.5);

end

yline(dt*1000,'r--','Control timestep');

xlabel('Time [s]');
ylabel('Runtime [ms]');
title('Computational Performance');

legend(methods(2:3),'Location','best');

sgtitle('Occlusion-Aware Safety Evaluation');

%% =========================================
%  OCCLUSION AND VISIBLE RESIDUALS
% ==========================================

figure('Color','w');

tiledlayout(2,1,'TileSpacing','compact');

nexttile;

r = Results(3).OccResidual;
r(~isfinite(r)) = nan;

plot(Results(3).tU,r, ...
    'b','LineWidth',1.8);

hold on;
yline(0,'k--');
grid on;

xlabel('Time [s]');
ylabel('Minimum residual');
title('OcclusionCBF Constraint Satisfaction');

nexttile;
hold on;
grid on;

for m = 2:nMethods

    r = Results(m).VisResidual;

    r(~isfinite(r)) = nan;

    plot(Results(m).tU,r, ...
        'Color',colors(m,:), ...
        'LineWidth',1.8);

end

yline(0,'k--');

xlabel('Time [s]');
ylabel('Minimum residual');
title('Visible HOCBF Constraint Satisfaction');

legend(methods(2:3),'Location','best');

%% Save

save('closedLoopOcclusionResults.mat', ...
    'Results','P','building','vertices', ...
    'x0','goal','bill0','vBill');

fprintf('\nResults saved successfully.\n');

%% =========================================
%  LOCAL FUNCTIONS
% ==========================================

function blocked = segmentHitsBuilding(p,q,B)

    % Segment-rectangle intersection.

    d = q-p;

    lower = [B(1);B(3)];
    upper = [B(2);B(4)];

    tEnter = 0;
    tExit = 1;

    blocked = true;

    for j = 1:2

        if abs(d(j)) < 1e-12

            if p(j) < lower(j) ...
                    || p(j) > upper(j)

                blocked = false;
                return;

            end

        else

            t1 = (lower(j)-p(j))/d(j);
            t2 = (upper(j)-p(j))/d(j);

            tEnter = max(tEnter,min(t1,t2));
            tExit = min(tExit,max(t1,t2));

            if tEnter > tExit

                blocked = false;
                return;

            end

        end

    end

end

function d = distanceToBuilding(p,B)

    dx = max([B(1)-p(1),0,p(1)-B(2)]);

    dy = max([B(3)-p(2),0,p(2)-B(4)]);

    d = hypot(dx,dy);

end

function O = buildTestOcclusion(p,W,R,P)

    O = struct();

    O.valid = false;
    O.A = zeros(0,2);
    O.b0 = zeros(0,1);
    O.vExpand = zeros(0,1);
    O.vAdvMax = P.vObsMax;

    center = mean(W,1)';

    if norm(center-p) > R
        return;
    end

    %% Angular silhouette of building

    d = W-p';

    reference = atan2( ...
        center(2)-p(2), ...
        center(1)-p(1));

    angles = atan2(d(:,2),d(:,1));

    relativeAngles = atan2( ...
        sin(angles-reference), ...
        cos(angles-reference));

    [~,i1] = min(relativeAngles);
    [~,i2] = max(relativeAngles);

    q1 = W(i1,:)';
    q2 = W(i2,:)';

    e1 = q1-p;
    e2 = q2-p;

    if norm(e1) < 1e-9 ...
            || norm(e2) < 1e-9
        return;
    end

    far1 = p+R*e1/norm(e1);
    far2 = p+R*e2/norm(e2);

    if norm(e1) >= R || norm(e2) >= R
        return;
    end

    %% Conservative polygonal shadow
    % Include the building and its shadow.
    % Extend beyond the sensing radius to
    % conservatively cover the circular arc.

    delta = abs(relativeAngles(i2) ...
                -relativeAngles(i1));

    if delta >= pi-1e-6
        return;
    end

    farMid = p + ...
        (R/cos(delta/2))* ...
        [cos(reference + ...
          mean(relativeAngles([i1 i2])));
         sin(reference + ...
          mean(relativeAngles([i1 i2])))];

    Q = [
        W;
        far1';
        farMid';
        far2'
    ];

    hull = convhull(Q(:,1),Q(:,2));

    poly = Q(hull(1:end-1),:);

    centroid = mean(poly,1)';

    n = size(poly,1);

    A = zeros(n,2);
    b0 = zeros(n,1);

    %% Polygon to halfspaces
    % Interior convention: A*p <= b0

    for j = 1:n

        a = poly(j,:)';

        b = poly(mod(j,n)+1,:)';

        edge = b-a;

        normal = [edge(2);-edge(1)];

        normal = normal/norm(normal);

        offset = normal'*a;

        if normal'*centroid > offset

            normal = -normal;
            offset = -offset;

        end

        A(j,:) = normal';
        b0(j) = offset;

    end

    %% Occlusion expansion

    vExpand = P.vObsMax*ones(n,1);

    % Keep the nearest building-facing
    % facet fixed when it belongs to the
    % physical building boundary.

    margins = A*p-b0;

    [~,front] = max(margins);

    edgeStart = poly(front,:);

    edgeEnd = poly(mod(front,n)+1,:);

    if any(vecnorm(W-edgeStart,2,2)<1e-8) ...
            && any(vecnorm(W-edgeEnd,2,2)<1e-8)

        vExpand(front) = 0;

    end

    O.valid = true;

    O.A = A;
    O.b0 = b0;
    O.vExpand = vExpand;
    O.vAdvMax = P.vObsMax;

    O.poly = poly;

end
