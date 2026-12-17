function generatePaperFigures()
% Offline paper figures. Place in final_project and run generatePaperFigures.
% Does not start CoppeliaSim or change any controller or recorded result.
root = fileparts(mfilename('fullpath'));
addpath(genpath(root));
resultsDir = fullfile(root,'results','coppeliasim');
out = fullfile(root,'figuras');
if ~isfolder(out), mkdir(out); end
% Select the exact experiment configuration used in the paper.
delays = 4:8; speed = .70; horizon = 1; backupStep = .05;
exampleDelay = 4; snapshotTime = 0; tolerance = 1e-7;
methods = ["Nominal","Visible HOCBF","OcclusionCBF"];
colors = [.40 .40 .40; .82 .35 .12; .10 .38 .72];
% Optional: put an actual CoppeliaSim screenshot here (not a fabricated view).
screenshot = fullfile(root,'simulation_environment.png');
if isfile(screenshot), copyfile(screenshot,fullfile(out,'00_coppeliasim_scene.png')); end
files = dir(fullfile(resultsDir,'**','results.mat'));
R = cell(3,numel(delays)); paths = strings(size(R)); dates = -inf(size(R));
for k=1:numel(files)
    path = fullfile(files(k).folder,files(k).name);
    try
        s = load(path,'method','billDelay','billSpeed','P','timestamp');
        i=find(methods==string(s.method),1); j=find(abs(delays-s.billDelay)<1e-8,1);
        if isempty(i)||isempty(j)||abs(s.billSpeed-speed)>1e-8 || ...
                abs(s.P.Tbackup-horizon)>1e-8 || abs(s.P.dtBackup-backupStep)>1e-8, continue; end
        stamp=files(k).datenum;
        if isfield(s,'timestamp')
            try, stamp=datenum(datetime(s.timestamp,'InputFormat','yyyyMMdd_HHmmss_SSS')); catch, end
        end
        if stamp>=dates(i,j), paths(i,j)=string(path); dates(i,j)=stamp; end
    catch ME, warning('Skipping %s: %s',path,ME.message); end
end
for i=1:3
    for j=1:numel(delays)
        if strlength(paths(i,j))>0, R{i,j}=load(char(paths(i,j))); end
    end
end
% Record selected files so duplicate runs can be audited.
[mi,dj]=ndgrid(1:3,1:numel(delays));
writetable(table(reshape(methods(mi),[],1),reshape(delays(dj),[],1),paths(:), ...
    'VariableNames',{'Method','Delay_s','SourceMAT'}),fullfile(out,'figure_sources.csv'));
if all(cellfun(@isempty,R(:)))
    warning('No matching results.mat. Check resultsDir, horizon, speed and backupStep.');
else
    j=find(delays==exampleDelay,1); S=R{3,j};
    if ~isempty(S)
        attempt(@() geometryFigures(S,snapshotTime,out),'Geometry and backup');
        attempt(@() runFigures(S,out),'Single-run results');
        attempt(@() adaptiveFigure(S,snapshotTime,tolerance,out),'Offline adaptive example');
    else, warning('No OcclusionCBF run at selected exampleDelay.'); end
    attempt(@() comparisonFigures(R(:,j),methods,colors,out,exampleDelay),'Comparative trajectories');
    attempt(@() summaryFigures(R,delays,methods,colors,out),'Aggregate results');
end
attempt(@() architecture(out),'Control architecture');
fprintf('\nFigures folder: %s\n',out);
fprintf('Missing inputs are reported as warnings; no synthetic experiment data are used.\n');
end

function attempt(fun,label)
try, fun(); catch ME, warning('%s skipped: %s',label,ME.message); end
end
function f=newfig(w,h)
f=figure('Color','w','Units','centimeters','Position',[2 2 w h]);
end
function finish(f,out,name)
ax=findall(f,'Type','axes');
set(ax,'FontName','Times New Roman','FontSize',10,'LineWidth',.8,'Box','on');
set(findall(f,'Type','legend'),'FontSize',9);
exportgraphics(f,fullfile(out,[name '.png']),'Resolution',300);
exportgraphics(f,fullfile(out,[name '.pdf']),'ContentType','vector');
savefig(f,fullfile(out,[name '.fig']));
fprintf('Saved %s\n',name);
end
function base(S)
hold on; patch(S.buildingVertices(:,1),S.buildingVertices(:,2),[.78 .78 .78], ...
    'EdgeColor',[.3 .3 .3],'DisplayName','Building');
axis equal; grid on; xlabel('World x [m]'); ylabel('World y [m]');
end
function circle(p,r,c,label)
a=linspace(0,2*pi,181); plot(p(1)+r*cos(a),p(2)+r*sin(a),'--','Color',c,'LineWidth',1.1,'DisplayName',label);
end
function markers(S,k)
p=S.X(1:2,k); q=S.Bill(1:2,k);
plot(p(1),p(2),'o','Color',[.1 .38 .72],'MarkerFaceColor',[.1 .38 .72],'DisplayName','Robot');
circle(p,S.P.rRobot,[.1 .38 .72],'Robot model radius');
plot(q(1),q(2),'md','MarkerFaceColor','m','DisplayName','Pedestrian (ground truth)');
plot(S.goal(1),S.goal(2),'p','Color',[.1 .5 .2],'MarkerFaceColor',[.1 .5 .2],'MarkerSize',10,'DisplayName','Goal');
end
function [k,x,O]=snapshot(S,t)
[~,k]=min(abs(S.Time-t)); x=S.X(:,k);
O=buildBuildingOcclusion(x(1:2),S.buildingVertices,S.P);
assert(O.valid,'Selected snapshot has no valid occlusion. Change snapshotTime.');
end
function Q=verticesFromHalfspaces(A,b)
Q=[];
for i=1:size(A,1)
    for j=i+1:size(A,1)
        M=A([i j],:); if abs(det(M))<1e-10, continue; end
        q=M\b([i j]); if all(A*q<=b+1e-8), Q(end+1,:)=q.'; end %#ok<AGROW>
    end
end
Q=unique(round(Q,10),'rows'); assert(size(Q,1)>=3,'Invalid expanded polygon.');
idx=convhull(Q(:,1),Q(:,2)); Q=Q(idx,:);
end
function geometryFigures(S,t,out)
[k,x,O]=snapshot(S,t); p=x(1:2); P=S.P;
f=newfig(15,12); base(S);
patch(O.vertices(:,1),O.vertices(:,2),[.96 .75 .35],'FaceAlpha',.35,'EdgeColor',[.7 .4 .1],'DisplayName','Convex occlusion approximation');
circle(p,P.lidarRange,[.25 .55 .35],'Sensing range');
for i=1:size(O.tangents,1)
    q=O.tangents(i,:); plot([p(1) q(1)],[p(2) q(2)],'k:','HandleVisibility','off');
end
plot(O.tangents(:,1),O.tangents(:,2),'ks','MarkerFaceColor','w','DisplayName','Tangent vertices');
markers(S,k); title(sprintf('Occlusion geometry at t = %.2f s',S.Time(k))); legend('Location','bestoutside');
finish(f,out,'01_occlusion_geometry');
f=newfig(15,12); base(S); taus=linspace(0,P.Tbackup,4); cc=parula(numel(taus));
for i=numel(taus):-1:1
    Q=verticesFromHalfspaces(O.A,O.b0+O.vExpand*taus(i));
    patch(Q(:,1),Q(:,2),cc(i,:),'FaceAlpha',.10,'EdgeColor',cc(i,:),'LineWidth',1.5,'DisplayName',sprintf('\\tau = %.2f s',taus(i)));
end
markers(S,k); title('Facet-propagated reachable occupancy'); legend('Location','bestoutside');
finish(f,out,'02_reachable_occupancy');
B=backupRolloutSensitivity(x,O,P); [~,I]=backupController(x,O,P,0);
f=newfig(17,10); tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
nexttile; base(S); Q=verticesFromHalfspaces(O.A,O.b0+O.vExpand*P.Tbackup);
patch(Q(:,1),Q(:,2),[.96 .75 .35],'FaceAlpha',.25,'DisplayName','Occupancy at T_b');
plot(B.X(1,:),B.X(2,:),'o-','Color',[.1 .5 .25],'MarkerSize',3,'LineWidth',1.6,'DisplayName','Backup rollout');
plot(p(1),p(2),'ko','MarkerFaceColor','k','DisplayName','Initial state');
plot(B.X(1,end),B.X(2,end),'kp','MarkerFaceColor','g','DisplayName','Terminal state');
quiver(p(1),p(2),I.vRef(1),I.vRef(2),0,'Color',[.1 .38 .72],'LineWidth',1.5,'DisplayName','Backup velocity reference');
for i=I.activeFacets(:).'
    q=mean(O.vertices([i mod(i,size(O.vertices,1))+1],:),1);
    quiver(q(1),q(2),O.A(i,1)*.5,O.A(i,2)*.5,0,'r','HandleVisibility','off');
end
% Zoom on the robot and nearby front facet, not the entire long shadow.
lim=[B.X(1:2,:) p+I.vRef]; xlim([min(lim(1,:))-1.3 max(lim(1,:))+1.3]); ylim([min(lim(2,:))-1.3 max(lim(2,:))+1.3]);
legend('Location','best'); title('Predicted backup motion');
nexttile; plot(B.tau,B.H,'o-','LineWidth',1.5,'MarkerSize',3); hold on; yline(0,'k--');
if isnumeric(P.rhoT), rho=P.rhoT; else, rho=P.vMax^2/(2*P.aMax); end
plot(B.tau(end),B.H(end)-rho,'rd','MarkerFaceColor','r'); xlabel('Backup time \tau [s]'); ylabel('Barrier margin [m]'); grid on;
legend('Smooth barrier','Zero margin','Terminal margin','Location','best'); title('Sampled recoverability margins');
finish(f,out,'03_backup_rollout');
end
function runFigures(S,out)
f=newfig(17,11); tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
nexttile; base(S); plot(S.X(1,:),S.X(2,:),'b','LineWidth',1.5,'DisplayName','Robot'); plot(S.Bill(1,:),S.Bill(2,:),'m--','DisplayName','Pedestrian'); markers(S,1); legend('Location','best'); title('Navigation');
nexttile; plot(S.Time,S.Clearance,'b'); hold on; plot(S.Time,S.BuildingClearance,'Color',[.65 .35 .1]); yline(0,'k--'); xlabel('Time [s]'); ylabel('Model clearance [m]'); legend('Pedestrian','Building','Boundary'); grid on;
nexttile; plot(S.tc,S.Intervention,'b','LineWidth',1.4); hold on; if isfinite(S.firstVisibleTime), xline(S.firstVisibleTime,'r--','First detection'); end; xlabel('Time [s]'); ylabel('||u-u_{nom}|| [m/s^2]'); grid on;
nexttile; stairs(S.Time,double(S.Visible),'LineWidth',1.4); ylim([-.1 1.1]); yticks([0 1]); yticklabels({'Hidden','Visible'}); xlabel('Time [s]'); grid on;
finish(f,out,'04_navigation_and_intervention');
f=newfig(15,9); plot(S.tc,S.Runtime,'b','DisplayName','Controller'); hold on; plot(S.tc,S.CycleTime,'Color',[.8 .35 .1],'DisplayName','Cycle excluding sim.step'); yline(S.P.dt*1000,'k--','DisplayName','Control period'); xlabel('Time [s]'); ylabel('Runtime [ms]'); grid on; legend('Location','best'); finish(f,out,'05_runtime_trace');
end
function comparisonFigures(R,methods,C,out,delay)
assert(all(~cellfun(@isempty,R)),'Need all three matching runs for comparison.');
f=newfig(15,12); base(R{3});
for i=1:3, s=R{i}; plot(s.X(1,:),s.X(2,:),'Color',C(i,:),'LineWidth',1.8,'DisplayName',char(methods(i))); plot(s.X(1,end),s.X(2,end),'x','Color',C(i,:),'HandleVisibility','off'); end
s=R{3}; plot(s.Bill(1,:),s.Bill(2,:),'m--','DisplayName','Pedestrian (OcclusionCBF run)'); plot(s.X(1,1),s.X(2,1),'ko','MarkerFaceColor','k','DisplayName','Start'); plot(s.goal(1),s.goal(2),'gp','MarkerFaceColor','g','DisplayName','Goal'); legend('Location','bestoutside'); title(sprintf('Trajectory comparison: delay %.0f s',delay)); finish(f,out,'06_comparative_trajectories');
f=newfig(15,9); hold on;
for i=1:3, s=R{i}; plot(s.Time,s.Clearance,'Color',C(i,:),'LineWidth',1.6,'DisplayName',char(methods(i))); end
yline(0,'k--','DisplayName','Safety boundary'); xlabel('Time [s]'); ylabel('Modeled pedestrian clearance [m]'); grid on; legend('Location','best'); finish(f,out,'07_clearance_comparison');
end
function summaryFigures(R,delays,methods,C,out)
M=nan(size(R)); A=M; T=M; G=M;
for i=1:size(R,1), for j=1:size(R,2)
    s=R{i,j}; if isempty(s), continue; end
    M(i,j)=min(s.Clearance); A(i,j)=s.anticipationTime; T(i,j)=mean(s.Runtime,'omitnan'); G(i,j)=double(string(s.status)=="Goal reached");
end,end
f=newfig(15,9); b=bar(delays,M.'); for i=1:3,b(i).FaceColor=C(i,:);end; hold on; yline(0,'k--'); xlabel('Pedestrian delay [s]'); ylabel('Minimum modeled clearance [m]'); legend(methods,'Location','best'); grid on; finish(f,out,'08_minimum_clearance');
f=newfig(14,8); b=bar(delays,A(2:3,:).'); b(1).FaceColor=C(2,:); b(2).FaceColor=C(3,:); hold on; yline(0,'k--'); xlabel('Pedestrian delay [s]'); ylabel('Anticipation time [s]'); legend(methods(2:3),'Location','best'); grid on; finish(f,out,'09_anticipation');
f=newfig(13,8); b=bar(mean(T,2,'omitnan'),'FaceColor','flat'); b.CData=C; xticks(1:3); xticklabels(methods); ylabel('Mean controller runtime [ms]'); grid on; title('Mean of per-run controller runtimes'); finish(f,out,'10_computational_performance');
f=newfig(13,8); b=bar(sum(G==1,2),'FaceColor','flat'); b.CData=C; xticks(1:3); xticklabels(methods); ylabel('Goal completions'); ylim([0 size(R,2)+1]); for i=1:3,text(i,sum(G(i,:)==1)+.15,sprintf('%d/%d',sum(G(i,:)==1),sum(isfinite(G(i,:)))),'HorizontalAlignment','center');end; grid on; finish(f,out,'11_goal_completion');
end
function adaptiveFigure(S,t,tol,out)
% New offline recomputation, NOT the archived eight-snapshot study.
[k,x,O]=snapshot(S,t); P=S.P; assert(k<=size(S.Unom,2),'No command at snapshot.');
uNom=S.Unom(:,k); V=zeros(0,5); if S.Visible(k), V=[S.Bill(1:2,k).' P.rObstacle S.Bill(3:4,k).']; end
[u0,C]=occlusionCBFQP(x,uNom,O,P,V); assert(C.feasible,'Original QP infeasible.');
Bc=backupRolloutSensitivity(x,O,P); [Ac,bc]=buildOCBFConstraints(x,O,P,Bc);
Pf=P; Pf.dtBackup=.001; Bf=backupRolloutSensitivity(x,O,Pf); [Af,bf]=buildOCBFConstraints(x,O,Pf,Bf);
% Include all original constraints and fine-grid terminal row. Insert worst
% violated trajectory rows only. Fine-grid check is not a continuous proof.
Ai=[C.Aineq;-Af(end,:)]; bi=[C.bineq;bf(end)]; u=u0; added=[];
opts=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
for it=1:20
    r=Af*u+bf; [worst,idx]=min(r(1:end-1));
    if worst>=-tol && r(end)>=-tol, break; end
    if worst<-tol
        if ismember(idx,added), break; end
        added(end+1)=idx; Ai=[Ai;-Af(idx,:)]; bi=[bi;bf(idx)]; %#ok<AGROW>
    end
    [candidate,~,flag]=quadprog(2*eye(2),-2*uNom,Ai,bi,[],[],C.lb,C.ub,[],opts);
    if flag<=0 || any(~isfinite(candidate)), warning('Refinement infeasible; retaining last feasible command.'); break; end
    u=candidate;
end
r0=Af*u0+bf; r1=Af*u+bf; n=numel(Bf.tau); pass=all(r1>=-tol);
f=newfig(16,10); tiledlayout(2,1,'TileSpacing','compact');
nexttile; hold on; plot(Bf.tau,r0(1:n),'b','LineWidth',1.5,'DisplayName','Original command, fine grid'); plot(Bf.tau,r1(1:n),'Color',[.1 .5 .2],'LineWidth',1.5,'DisplayName','Refined command, fine grid'); plot(Bc.tau,Ac(1:end-1,:)*u0+bc(1:end-1),'bo','MarkerSize',4,'DisplayName','Original QP nodes'); yline(0,'k--','HandleVisibility','off'); if ~isempty(added), plot(Bf.tau(added),r1(added),'rd','DisplayName','Inserted times'); end; ylabel('CBF residual'); grid on; legend('Location','best'); title(sprintf('Offline recomputation at t = %.2f s (pass = %d)',S.Time(k),pass));
nexttile; [~,idx]=min(r0(1:n)); tt=Bf.tau(idx); hold on; plot(Bf.tau,r0(1:n),'b','LineWidth',1.5); plot(Bf.tau,r1(1:n),'Color',[.1 .5 .2],'LineWidth',1.5); yline(0,'k--'); yline(-tol,'r:'); if ~isempty(added), plot(Bf.tau(added),r1(added),'rd');end; xlim([max(0,tt-P.dtBackup) min(P.Tbackup,tt+P.dtBackup)]); xlabel('Backup time \tau [s]'); ylabel('Residual (zoom)'); grid on; finish(f,out,'12_offline_intersample_recomputed');
save(fullfile(out,'offline_intersample_recomputed.mat'),'Bf','Bc','u0','u','r0','r1','added','pass','tol','k');
fprintf('Offline example: minimum residual %.6g -> %.6g; pass=%d\n',min(r0),min(r1),pass);
end
function architecture(out)
f=newfig(17,11); axis off;
boxes=[.04 .80 .25 .12; .37 .80 .25 .12; .70 .80 .25 .12; .04 .56 .25 .12; .37 .56 .25 .12; .70 .56 .25 .12; .37 .32 .25 .12; .37 .10 .25 .12];
labels={'Goal + robot state','Building + robot state','Visible pedestrian state','Nominal controller','Occlusion + backup rollout','Visible HOCBF','Safety QP','Velocity PI + Omnirob'};
for i=1:size(boxes,1), annotation(f,'textbox',boxes(i,:),'String',labels{i},'HorizontalAlignment','center','VerticalAlignment','middle','FontSize',10,'BackgroundColor',[.93 .95 .98],'EdgeColor',[.3 .4 .55],'FitBoxToText','off');end
for i=1:3, xx=boxes(i,1)+boxes(i,3)/2; annotation(f,'arrow',[xx xx],[.80 .68]); annotation(f,'arrow',[xx .495],[.56 .44]);end
annotation(f,'arrow',[.495 .495],[.32 .22]); annotation(f,'textarrow',[.37 .03],[.16 .16],'String',''); annotation(f,'line',[.03 .03],[.16 .86]); annotation(f,'arrow',[.03 .04],[.86 .86]); annotation(f,'textbox',[.04 .24 .22 .07],'String','Robot state feedback','EdgeColor','none','FontSize',9);
finish(f,out,'13_control_architecture');
end
