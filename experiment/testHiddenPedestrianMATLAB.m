clear; close all; clc;
P = parameters();
P.vMax = 0.80;
P.vNominal = 0.40;
P.vBackup = 0.40;

P.aMax = 1.50;
P.vObsMax = 0.80;

P.Tbackup = 1.00;
P.dtBackup = 0.05;
P.enableVisibleHOCBF = true;
methods = ["Nominal","Visible HOCBF","OcclusionCBF"];
speeds = [0.7 0.8];
goal = [2.575;4.800];
x0 = [2.575;-1.170;0;0];
building = [-4.275 -4.250;1.525 -4.250;1.525 1.550;-4.275 1.550];
results = cell(numel(speeds),numel(methods));
summary = table();
for i = 1:numel(speeds)
    figure('Color','w','Name',sprintf('Bill %.1f m/s',speeds(i)));
    tiledlayout(2,2);
    ax1 = nexttile; hold(ax1,'on'); grid(ax1,'on'); axis(ax1,'equal');
    patch(ax1,building(:,1),building(:,2),[.7 .7 .7],'DisplayName','Building');
    plot(ax1,[0 4.825],[2 2],'k--','DisplayName','Bill path');
    plot(ax1,goal(1),goal(2),'gp','MarkerSize',12,'DisplayName','Goal');
    title(ax1,'Trajectories'); xlabel(ax1,'X [m]'); ylabel(ax1,'Y [m]');
    ax2 = nexttile; hold(ax2,'on'); grid(ax2,'on'); yline(ax2,0,'k--','HandleVisibility','off');
    title(ax2,'Pedestrian clearance'); xlabel(ax2,'Time [s]'); ylabel(ax2,'Clearance [m]');
    ax3 = nexttile; hold(ax3,'on'); grid(ax3,'on');
    title(ax3,'Safety intervention'); xlabel(ax3,'Time [s]'); ylabel(ax3,'||u-uNom|| [m/s^2]');
    ax4 = nexttile; hold(ax4,'on'); grid(ax4,'on');
    title(ax4,'Pedestrian visibility'); xlabel(ax4,'Time [s]'); ylim(ax4,[-.1 1.1]);
    for j = 1:numel(methods)
        R = runCase(P,methods(j),speeds(i),x0,goal,building);
        results{i,j} = R;
        plot(ax1,R.X(1,:),R.X(2,:),'LineWidth',1.6,'DisplayName',methods(j));
        plot(ax2,R.Time,R.Clearance,'LineWidth',1.6,'DisplayName',methods(j));
        plot(ax3,R.tc,R.Intervention,'LineWidth',1.6,'DisplayName',methods(j));
        stairs(ax4,R.Time,double(R.Visible),'LineWidth',1.6,'DisplayName',methods(j));
        summary = [summary; R.metrics]; %#ok<AGROW>
    end
    legend(ax1,'Location','best'); legend(ax2,'Location','best');
    legend(ax3,'Location','best'); legend(ax4,'Location','best');
    sgtitle(sprintf('Ideal double integrator | Bill %.1f m/s',speeds(i)));
end
disp(summary);
save('hiddenPedestrian_IdealMATLAB.mat','results','summary','P','speeds','methods','goal','building','x0');
writetable(summary,'hiddenPedestrian_IdealMATLAB_summary.csv');

function R = runCase(P,method,speed,x,goal,building)
N = ceil(60/P.dt);
X = nan(4,N+1); Bill = nan(4,N+1); Time = (0:N)*P.dt;
Clearance = nan(1,N+1); BuildingClearance = Clearance;
Visible = false(1,N+1); U = nan(2,N); Unom = U;
Intervention = nan(1,N); Runtime = Intervention;
OccResidual = Intervention; VisResidual = Intervention;
OccOnlyDelta = Intervention; OcclusionActive = false(1,N);
Oempty = struct('valid',false,'A',zeros(0,2),'b0',zeros(0,1), ...
    'vExpand',zeros(0,1),'vAdvMax',P.vObsMax);
bmin = min(building,[],1).'; bmax = max(building,[],1).';
status = "Time limit"; n = 0; failure = []; 
for k = 1:N+1
    t = Time(k); p = x(1:2); v = x(3:4);
    bx = min(4.825,max(0,speed*(t-6)));
    bp = [bx;2]; bv = [0;0];
    % Match the finite-difference pedestrian velocity used in CoppeliaSim.
    if k>1, bv = (bp-Bill(1:2,k-1))/P.dt; end
    X(:,k) = x; Bill(:,k) = [bp;bv];
    Visible(k) = norm(bp-p)<=P.lidarRange && ~blockedLOS(p,bp,bmin,bmax);
    Clearance(k) = norm(p-bp)-P.rRobot-P.rObstacle;
    BuildingClearance(k) = norm(max(max(bmin-p,p-bmax),0))-P.rRobot;
    if Clearance(k)<=0, status="Pedestrian boundary violated"; break; end
    if BuildingClearance(k)<=0, status="Building boundary violated"; break; end
    if norm(goal-p)<=P.goalTolerance && norm(v)<=P.velocityTolerance
        status="Goal reached"; break;
    end
    if k>N, break; end
    %% Nominal controller

    e = goal-p;
    
    vDes = limitNorm(P.kPosition*e,P.vNominal);
    
    uNom = limitNorm(P.kVelocity*(vDes-v),P.aMax);
    V = zeros(0,5);
    if Visible(k), V = [bp.',P.rObstacle,bv.']; end
    timer = tic;
    if method=="Nominal"
        u = uNom;
    else
        O = Oempty;
        if method=="OcclusionCBF"
            O = buildBuildingOcclusion(p,building,P);
            OcclusionActive(k) = O.valid;
        end
        [u,C] = occlusionCBFQP(x,uNom,O,P,V);
        if ~C.feasible || any(~isfinite(u))
            status="QP infeasible"; failure=C; 
            
            fprintf('\n===== INFEASIBILITY DIAGNOSTICS =====\n');

            fprintf('Time: %.3f s\n',t);
            
            disp('Robot state:');
            disp(x);
            
            disp('Nominal control:');
            disp(uNom);
            
            disp(C);
            
            A = [
                -C.Aocc;
                -C.Avis;
                C.Aacc;
                C.Avel
            ];
            
            b = [
                C.bocc;
                C.bvis;
                C.bacc;
                C.bvel
            ];
            
            groups = {
                'Occlusion CBF';
                'Visible HOCBF';
                'Acceleration limits';
                'Velocity limits'
            };
            
            rows = {
                1:size(C.Aocc,1);
            
                size(C.Aocc,1) + ...
                    (1:size(C.Avis,1));
            
                size(C.Aocc,1) + size(C.Avis,1) + ...
                    (1:size(C.Aacc,1));
            
                size(C.Aocc,1) + size(C.Avis,1) + ...
                    size(C.Aacc,1) + ...
                    (1:size(C.Avel,1))
            };
            
            opts = optimoptions('linprog','Display','none');
            
            for j = 1:4
            
                keep = true(size(b));
                keep(rows{j}) = false;
            
                [~,~,flag] = linprog( ...
                    zeros(2,1), ...
                    A(keep,:),b(keep), ...
                    [],[], ...
                    -P.aMax*ones(2,1), ...
                     P.aMax*ones(2,1),opts);
            
                fprintf('Without %s: exitflag = %d\n', ...
                    groups{j},flag);
            
            end
        break;
        end
        if isfield(C,'minOccResidual'), OccResidual(k)=C.minOccResidual; end
        if isfield(C,'minVisResidual'), VisResidual(k)=C.minVisResidual; end
    end
    Runtime(k)=1000*toc(timer);
    % Diagnostic only: solve visible-only QP at the SAME state.
    % Excluded from controller runtime and never applied to the robot.
    if method=="OcclusionCBF"
        [uVis,Cvis]=occlusionCBFQP(x,uNom,Oempty,P,V);
        if Cvis.feasible && all(isfinite(uVis)), OccOnlyDelta(k)=norm(u-uVis); end
    end
    U(:,k)=u; Unom(:,k)=uNom; Intervention(k)=norm(u-uNom); n=k;
    % Exact zero-order-hold double-integrator update. No Kacc or clipping.
    x = [p+P.dt*v+0.5*P.dt^2*u; v+P.dt*u];
end
m=k; R=struct();
R.X=X(:,1:m); R.Bill=Bill(:,1:m); R.Time=Time(1:m); R.tc=Time(1:n);
R.Clearance=Clearance(1:m); R.BuildingClearance=BuildingClearance(1:m);
R.Visible=Visible(1:m); R.U=U(:,1:n); R.Unom=Unom(:,1:n);
R.Intervention=Intervention(1:n); R.Runtime=Runtime(1:n);
R.OccResidual=OccResidual(1:n); R.VisResidual=VisResidual(1:n);
R.OccOnlyDelta=OccOnlyDelta(1:n); R.OcclusionActive=OcclusionActive(1:n);
R.status=status; R.failure=failure;
fv=firstTime(R.Time,R.Visible); fi=firstTime(R.tc,R.Intervention>1e-4);
fo=firstTime(R.tc,R.OccOnlyDelta>1e-4);
R.metrics=table(method,speed,status,R.Time(end),norm(goal-R.X(1:2,end)), ...
    min(R.Clearance),min(R.BuildingClearance),sum(vecnorm(diff(R.X(1:2,:),1,2),2,1)), ...
    max(vecnorm(R.X(3:4,:),2,1)),fv,fi,fv-fi,fo, ...
    mean(R.Intervention),mean(R.Runtime),finiteMin(R.OccResidual),finiteMin(R.VisResidual), ...
    'VariableNames',{'Method','BillSpeed','Status','Time_s','GoalError_m','MinPedClearance_m', ...
    'MinBuildingClearance_m','PathLength_m','MaxSpeed','FirstVisible_s','FirstIntervention_s', ...
    'Anticipation_s','FirstOccEffect_s','MeanIntervention','MeanRuntime_ms','MinOccResidual','MinVisResidual'});
fprintf('%s | Bill %.1f | %s | t %.2f | clearance %.4f\n',method,speed,status,R.Time(end),min(R.Clearance));
end

function y=limitNorm(x,b)
y=x; if norm(x)>b, y=b*x/norm(x); end
end
function t=firstTime(time,mask)
i=find(mask,1); t=NaN; if ~isempty(i), t=time(i); end
end
function y=finiteMin(x)
x=x(isfinite(x)); y=NaN; if ~isempty(x), y=min(x); end
end
function blocked=blockedLOS(p,q,bmin,bmax)
d=q-p; lo=0; hi=1;
for i=1:2
    if abs(d(i))<1e-10
        if p(i)<bmin(i)||p(i)>bmax(i), blocked=false; return; end
    else
        a=(bmin(i)-p(i))/d(i); b=(bmax(i)-p(i))/d(i);
        lo=max(lo,min(a,b)); hi=min(hi,max(a,b));
        if lo>hi, blocked=false; return; end
    end
end
blocked=lo<=hi;
end
