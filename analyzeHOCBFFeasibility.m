function analyzeHOCBFFeasibility()
% Offline analysis of recorded runs. No simulation or controller changes.
root=fileparts(mfilename('fullpath'));
results=fullfile(root,'results','coppeliasim');
out=fullfile(root,'figuras','hocbf_analysis');
if ~isfolder(out), mkdir(out); end
methods=["Nominal","Visible HOCBF","OcclusionCBF"];
delays=4:8; paths=strings(3,5); stamps=-inf(3,5);
files=dir(fullfile(results,'**','results.mat'));
for k=1:numel(files)
    path=fullfile(files(k).folder,files(k).name);
    try
        s=load(path,'method','billDelay','billSpeed','P','timestamp');
        i=find(methods==string(s.method),1); j=find(abs(delays-s.billDelay)<1e-8,1);
        if isempty(i)||isempty(j)||abs(s.billSpeed-.7)>1e-8|| ...
                abs(s.P.Tbackup-1)>1e-8||abs(s.P.dtBackup-.05)>1e-8|| ...
                abs(s.P.vObsMax-.8)>1e-8, continue; end
        stamp=files(k).datenum;
        if isfield(s,'timestamp')
            try, stamp=datenum(datetime(s.timestamp,'InputFormat','yyyyMMdd_HHmmss_SSS')); catch, end
        end
        if stamp>=stamps(i,j), stamps(i,j)=stamp; paths(i,j)=string(path); end
    catch ME, warning('Skipping %s: %s',path,ME.message); end
end
if all(strlength(paths(:))==0), error('No matching results.mat under %s',results); end
if any(strlength(paths(:))==0), warning('Some of the 15 expected runs are missing.'); end
H=table(); N=table(); traces=cell(3,5); tol=1e-8;
for i=1:3
    for j=1:5
        if strlength(paths(i,j))==0, continue; end
        try
            S=load(char(paths(i,j))); P=S.P;
            t=S.Time(:); K=numel(t);
            assert(size(S.X,1)==4 && size(S.Bill,1)==4 && ...
                size(S.X,2)==K && size(S.Bill,2)==K && numel(S.Visible)==K, ...
                'Unexpected state log dimensions.');
            visible=logical(S.Visible(:));
            h=nan(K,1); psi=h; rmax=h; inputFeasible=false(K,1);
            for k=find(visible).'
                d=S.X(1:2,k)-S.Bill(1:2,k);
                w=S.X(3:4,k)-S.Bill(3:4,k);
                h(k)=d'*d-P.cbfBeta*(P.rRobot+P.rObstacle)^2;
                hd=2*d'*w; psi(k)=hd+P.hocbfAlpha1*h(k);
                b=2*(w'*w)+(P.hocbfAlpha1+P.hocbfAlpha2)*hd+ ...
                    P.hocbfAlpha1*P.hocbfAlpha2*h(k);
                [rmax(k),inputFeasible(k)]=maxResidual(2*d',b,S.X(3:4,k),P);
            end
            T=table(t,visible,h,psi,rmax,inputFeasible, ...
                'VariableNames',{'Time_s','Visible','h_vis','psi1','MaxResidual','InputSetNonempty'});
            traces{i,j}=T;
            name=sprintf('%s_delay%d',strrep(char(methods(i)),' ','_'),delays(j));
            writetable(T,fullfile(out,[name '_trace.csv']));
            first=find(visible,1); last=K; status=string(S.status);
            tf=NaN; hf=NaN; pf=NaN; rf=NaN;
            if ~isempty(first), tf=t(first); hf=h(first); pf=psi(first); rf=rmax(first); end
            failed=status=="QP infeasible";
            failureTime=NaN; failureH=NaN; failurePsi=NaN; failureR=NaN; diagnosis="Not a QP failure";
            if failed
                failureTime=t(last); failureH=h(last); failurePsi=psi(last); failureR=rmax(last);
                if ~visible(last), diagnosis="Pedestrian not visible at failure";
                elseif ~inputFeasible(last), diagnosis="Admissible input set empty (numerical test)";
                elseif failureR < -tol, diagnosis="Visible HOCBF impossible under input limits";
                elseif i==3, diagnosis="Visible constraint alone feasible; check joint constraints";
                else, diagnosis="Visible constraint alone feasible; inspect solver/failure log"; end
            end
            H=[H; table(methods(i),delays(j),status,tf,hf,pf,rf, ...
                minFinite(psi),failureTime,failureH,failurePsi,failureR,diagnosis,paths(i,j), ...
                'VariableNames',{'Method','Delay_s','Outcome','Detection_s','h_Detection','psi1_Detection', ...
                'MaxResidual_Detection','MinVisiblePsi1','Failure_s','h_Failure','psi1_Failure', ...
                'MaxResidual_Failure','Diagnosis','SourceMAT'})]; %#ok<AGROW>
            goal=status=="Goal reached"; arrival=NaN; goalPath=NaN;
            pathLength=sum(vecnorm(diff(S.X(1:2,:),1,2),2,1));
            if goal, arrival=t(end)-t(1); goalPath=pathLength; end
            intervention=NaN;
            if isfield(S,'Intervention') && all(isfinite(S.Intervention(:)))
                intervention=P.dt*sum(S.Intervention(:));
            end
            N=[N; table(methods(i),delays(j),status,arrival,goalPath,t(end)-t(1),pathLength, ...
                intervention,minFinite(S.Clearance),paths(i,j), ...
                'VariableNames',{'Method','Delay_s','Outcome','GoalTime_s','GoalPath_m','RecordedTime_s', ...
                'RecordedPath_m','IntegratedIntervention_mps','MinClearance_m','SourceMAT'})]; %#ok<AGROW>
        catch ME, warning('Analysis failed for %s: %s',paths(i,j),ME.message); end
    end
end
if isempty(H)||isempty(N), error('No runs could be analyzed. Inspect warnings.'); end
writetable(H,fullfile(out,'hocbf_feasibility_summary.csv'));
writetable(N,fullfile(out,'navigation_cost_summary.csv'));
disp(H(H.Method~="Nominal",1:13)); disp(N(:,1:9));
% Matched successful trials only: compare costs against nominal or visible HOCBF.
C=table();
for j=delays
    a=N(N.Delay_s==j & N.Method=="OcclusionCBF",:);
    for i=1:2
        b=N(N.Delay_s==j & N.Method==methods(i),:);
        if isempty(a)||isempty(b)||~isfinite(a.GoalTime_s)||~isfinite(b.GoalTime_s), continue; end
        C=[C;table(j,methods(i),a.GoalTime_s-b.GoalTime_s,a.GoalPath_m-b.GoalPath_m, ...
            100*(a.GoalTime_s/b.GoalTime_s-1),100*(a.GoalPath_m/b.GoalPath_m-1), ...
            'VariableNames',{'Delay_s','Baseline','DeltaGoalTime_s','DeltaGoalPath_m','DeltaTime_pct','DeltaPath_pct'})]; %#ok<AGROW>
    end
end
if ~isempty(C), writetable(C,fullfile(out,'matched_success_cost.csv')); disp(C); end
% Plot only visible intervals, using recorded states (including failed QP state).
for j=1:2
    f=figure('Color','w','Units','centimeters','Position',[2 2 17 15]);
    tiledlayout(3,1,'TileSpacing','compact');
    fields={'h_vis','psi1','MaxResidual'}; labels={'h_{vis} [m^2]','\psi_1 [m^2/s]','max r_{vis} [m^2/s^2]'};
    for q=1:3
        nexttile; hold on; grid on;
        for i=2:3
            T=traces{i,j}; if isempty(T), continue; end
            colors=[.8 .35 .12;.1 .38 .72];
            plot(T.Time_s,T.(fields{q}),'LineWidth',1.5,'Color',colors(i-1,:), 'DisplayName',char(methods(i)));
            values=T.(fields{q}); k=find(T.Visible,1); if ~isempty(k), plot(T.Time_s(k),values(k),'o','Color',colors(i-1,:),'HandleVisibility','off'); end
            row=H(H.Method==methods(i)&H.Delay_s==delays(j),:);
            if ~isempty(row)&&isfinite(row.Failure_s), xline(row.Failure_s,':','Failure','HandleVisibility','off'); end
        end
        yline(0,'k--','HandleVisibility','off'); ylabel(labels{q}); xlabel('Simulation time [s]');
        if q==1, title(sprintf('Pedestrian start delay: %d s',delays(j))); legend('Location','best'); end
    end
    finish(f,out,sprintf('hocbf_diagnostics_delay%d',delays(j)));
end
f=figure('Color','w','Units','centimeters','Position',[2 2 17 9]); tiledlayout(1,2,'TileSpacing','compact');
for q=1:2
    nexttile; hold on; grid on; field='GoalTime_s'; yl='Time to goal [s]';
    if q==2, field='GoalPath_m'; yl='Path length to goal [m]'; end
    for i=1:3
        a=N(N.Method==methods(i),:); plot(a.Delay_s,a.(field),'-o','LineWidth',1.3,'DisplayName',char(methods(i)));
    end
    xlabel('Pedestrian start delay [s]'); ylabel(yl); xticks(delays); legend('Location','best');
end
finish(f,out,'navigation_cost_successful_runs');
fprintf('\nAnalysis saved to %s\n',out);
fprintf('Negative psi1 is not proof of QP infeasibility. MaxResidual tests only the visible constraint and input limits.\n');
end

function [r,ok]=maxResidual(a,b,v,P)
% Exact polygon geometry in 2D, up to floating-point tolerances.
% Same 16-sided acceleration/next-velocity polygons and box as original QP.
n=16; theta=((0:n-1)'+.5)*2*pi/n; D=[cos(theta),sin(theta)]; c=cos(pi/n);
A=[D;P.dt*D;eye(2);-eye(2)]; B=[P.aMax*c*ones(n,1);P.vMax*c*ones(n,1)-D*v;P.aMax*ones(4,1)];
r=NaN; ok=false; best=-inf;
for i=1:size(A,1)-1
    for j=i+1:size(A,1)
        M=A([i j],:); if abs(det(M))<1e-12, continue; end
        u=M\B([i j]);
        if all(A*u<=B+1e-9), ok=true; best=max(best,a*u+b); end
    end
end
if ok, r=best; end
end
function m=minFinite(x)
x=x(isfinite(x)); m=NaN; if ~isempty(x), m=min(x); end
end
function finish(f,out,name)
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',10);
savefig(f,fullfile(out,[name '.fig']));
exportgraphics(f,fullfile(out,[name '.png']),'Resolution',300);
exportgraphics(f,fullfile(out,[name '.pdf']),'ContentType','vector');
end
