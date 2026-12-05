function main
% ROBOT6DOF_SORTING - MATLAB base, no additional toolbox required.
% Run main from this folder. All lengths in m, joint angles in rad internally.
% Standard DH: [a alpha d], theta = q. Educational kinematic simulation.
D=[0 pi/2 .24; .36 0 0; .07 pi/2 0; 0 -pi/2 .34; 0 pi/2 0; 0 0 .12];
lim=pi/180*[-170 170;-120 120;-150 150;-180 180;-120 120;-180 180];
% Read the 57 Cartesian points from the external point file.
points=robot_points();
Rdown=points.Rdown;homeP=points.home;pickP=points.pick;
centers=points.centers;colors=[.93 .19 .25;.17 .48 .95;.12 .72 .43];
[qHome,ok]=ik(homeP,Rdown,pi/180*[0;45;-70;0;60;0]);
if ~ok, error('Home IK failed.'); end
q=qHome; counts=zeros(1,3); mode=1; running=false; paused=false; phase='WAIT';
prod=0; prodPos=[.46;-.71;.16]; attached=false; closed=false; item=[]; placed=gobjects(0); type=1;
plan={}; step=1; elapsed=0; simT=0; speed=1; dt=.04; seq=0; pathH=[];
logT=[]; logQ=[]; logP=[]; logErr=[]; goalP=[]; prevT=-inf; manualMotion=false;
logSim=[]; logV=[]; logA=[]; logCount=[]; logState={}; logGrip=[]; logBelt=[]; logSensor=[]; logMode=[]; logStop=[]; logAttached=[]; logProduct=[]; logPaused=[];
estop=false; clock0=tic; lastTick=0; beltOffset=0; beltMoving=false; sensorOn=false;
BG=[.055 .075 .105]; panel=[.10 .14 .19]; white=[.94 .96 .99]; muted=[.63 .73 .83];
f=figure('Name','ROBOT 6R | SORTING LAB PRO V3.2 | POINT FILE + TEACHING','Tag','Robot6RPro','NumberTitle','off','Color',BG,...
    'Units','normalized','Position',[.025 .055 .95 .88],'MenuBar','none','ToolBar','none','CloseRequestFcn',@closeApp,'WindowKeyPressFcn',@keyPress);
ax=axes('Parent',f,'Position',[.055 .075 .58 .775],'Color',[.095 .13 .18],...
    'XColor',muted,'YColor',muted,'ZColor',muted,'GridColor',[.42 .54 .66]);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); axis(ax,[-.30 .85 -.85 .68 -.06 .85]);
view(ax,[-55 26]); xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Z (m)');
set(ax,'Projection','perspective','Clipping','on','GridAlpha',.18,'FontSize',9); axis(ax,'vis3d');
label([.035 .935 .62 .042],'ROBOT 6R  /  SMART SORTING CELL',19,white,'left');
label([.035 .907 .62 .025],'6R KINEMATICS  /  LIVE TELEMETRY  /  TEACH & PLAYBACK',10,muted,'left');
% Environment: belt moves along +Y; product sits on belt z=.14.
box3(ax,[.30;-.08;-.035],[1.2;1.54;.05],[.15 .20 .26],eye(3));
for xx=-.25:.10:.85, plot3(ax,[xx xx],[-.82 .67],[-.009 -.009],'Color',[.24 .30 .36],'LineWidth',.5);end
for yy=-.82:.10:.67, plot3(ax,[-.25 .85],[yy yy],[-.009 -.009],'Color',[.24 .30 .36],'LineWidth',.5);end
% Painted safety perimeter on the cell platform.
for xx=-.20:.085:.79
    box3(ax,[xx;-.805;-.007],[.046;.012;.004],[.94 .69 .18],eye(3));
    box3(ax,[xx;.64;-.007],[.046;.012;.004],[.94 .69 .18],eye(3));
end
box3(ax,[.46;-.47;.085],[.25;.66;.085],[.23 .28 .35],eye(3));
box3(ax,[.46;-.47;.13],[.23;.64;.02],[.09 .11 .14],eye(3));
beltLines=gobjects(1,12);
for k=1:12
    yy=-.78+(k-1)*.055;
    beltLines(k)=plot3(ax,[.35 .57],[yy yy],[.141 .141],'Color',[.40 .46 .52],'LineWidth',1.2);
end
for yy=[-.775 -.165],cyl(ax,[.339;yy;.114],[.581;yy;.114],.025,[.48 .55 .62]);end
for xx=[.335 .585]
    box3(ax,[xx;-.47;.15],[.018;.66;.035],[.54 .61 .67],eye(3));
    for yy=[-.72 -.23], box3(ax,[xx;yy;.053],[.038;.04;.106],[.31 .37 .44],eye(3)); end
end
% Sensor and pick point
box3(ax,[.61;-.24;.105],[.045;.05;.21],[.34 .41 .49],eye(3));
box3(ax,[.595;-.24;.215],[.065;.055;.045],[.16 .63 .78],eye(3));
beam=plot3(ax,[.562 .46],[-.24 -.24],[.212 .16],'--','Color',[1 .25 .30],'LineWidth',1.5);
plot3(ax,pickP(1),pickP(2),.142,'+','Color',[.99 .81 .22],'MarkerSize',15,'LineWidth',2);
sensorLamp=ball3(ax,[.595;-.24;.243],.014,[.19 .25 .32]);
text(ax,.46,-.76,.19,'INFEED','Color',white,'FontWeight','bold','HorizontalAlignment','center');
for k=1:3
    c=centers(k,:)'; col=colors(k,:);
    box3(ax,[c;.06],[.205;.205;.12],col*.32,eye(3));
    box3(ax,[c;.125],[.20;.20;.01],col*.58,eye(3));
    for sg=[-1 1]
        box3(ax,[c+[sg*.10;0];.151],[.008;.208;.042],col,eye(3));
        box3(ax,[c+[0;sg*.10];.151],[.208;.008;.042],col,eye(3));
    end
    text(ax,c(1),c(2),.205,sprintf('BIN %c','A'+k-1),'Color',col,'FontWeight','bold','HorizontalAlignment','center');
end
% Industrial-looking base, tubular links and joint housings.
box3(ax,[0;0;.014],[.25;.25;.028],[.31 .37 .43],eye(3));
for xx=[-.095 .095],for yy=[-.095 .095],cyl(ax,[xx;yy;.028],[xx;yy;.039],.011,[.68 .75 .82]);end;end
cyl(ax,[0;0;.027],[0;0;.075],.112,[.29 .35 .42]);
cyl(ax,[0;0;.068],[0;0;.077],.117,[.53 .59 .64]);
cyl(ax,[0;0;.075],[0;0;.12],.083,[.92 .58 .12]);
linkR=[.052 .053 .047 .041 .034 .025]; gold=[.97 .67 .16]; dark=[.25 .30 .36];
links=gobjects(1,6); motors=gobjects(1,6); caps=gobjects(1,6); rims=gobjects(1,6); bolts=gobjects(6,4); bands=gobjects(1,6);
for k=1:6
    links(k)=cyl(ax,[0;0;0],[0;0;1],linkR(k),gold);
    motors(k)=cyl(ax,[0;0;0],[0;0;1],linkR(k)*1.18,dark);
    caps(k)=cyl(ax,[0;0;0],[0;0;1],linkR(k)*.74,[.65 .71 .76]);
    rims(k)=cyl(ax,[0;0;0],[0;0;1],linkR(k)*1.08,[.13 .17 .22]);
    bands(k)=cyl(ax,[0;0;0],[0;0;1],linkR(k),[.22 .27 .32]);
    for j=1:4,bolts(k,j)=cyl(ax,[0;0;0],[0;0;1],.0045,[.18 .22 .28]);end
end
palm=box3(ax,[0;0;0],[.086;.062;.025],dark,eye(3));
fingers=gobjects(1,2); pads=gobjects(1,2);
for k=1:2
    fingers(k)=box3(ax,[0;0;0],[.008;.023;.058],[.74 .82 .88],eye(3));
    pads(k)=box3(ax,[0;0;0],[.004;.024;.023],[.10 .13 .17],eye(3));
end
shadow=plot3(ax,nan,nan,nan,'-','Color',[.075 .09 .12],'LineWidth',9);
beaconBase=cyl(ax,[-.17;.20;0],[-.17;.20;.29],.014,[.48 .53 .59]); %#ok<NASGU>
beacon=ball3(ax,[-.17;.20;.32],.031,[.18 .65 .38]);
% RF_i is exactly T(:,:,i+1) from standard DH, not a visual offset.
% Direction vectors are columns of R_0i. Arrows are not auto-scaled.
rc=[1 .34 .37;.29 1 .49;.38 .70 1]; axesNames='XYZ';
rf=gobjects(7,3); rfAxisText=gobjects(7,3); rfText=gobjects(1,7); rfOrigin=gobjects(1,7);
rfLength=.10; rfSelected=1; rfEnabled=true;
% Teaching program: rows [J1..J6 degrees, minimum seconds, grip action 0/1/2].
teachRows=zeros(0,8);teachPlaying=false;teachFig=[];teachTable=[];teachAction=[];teachTime=[];teachSelect=[];teachInfo=[];teachButtons=gobjects(0);teachPlayUI=[];teachStatus=[];teachLibrary=[];teachLibraryGo=[];teachExport=[];

rfFig=[]; rfAx=[]; rfDetailSelect=[]; rfDetailArrows=[]; rfDetailText=[]; rfMatrix=[]; rfPosition=[];
for k=1:7
    for j=1:3
        rf(k,j)=quiver3(ax,0,0,0,0,0,0,0,'Color',rc(j,:),'LineWidth',2.6,'MaxHeadSize',.55,'AutoScale','off','HitTest','off','Tag',sprintf('RF%d_axis_%c',k-1,axesNames(j)));
        rfAxisText(k,j)=text(ax,0,0,0,sprintf('+%c%d',axesNames(j),k-1),'Color',rc(j,:),'BackgroundColor',BG,'Margin',1,'FontSize',10,'FontWeight','bold','Interpreter','none','HorizontalAlignment','center','HitTest','off','Clipping','on');
    end
    rfOrigin(k)=plot3(ax,0,0,0,'o','MarkerSize',5,'MarkerFaceColor',white,'MarkerEdgeColor',BG,'HitTest','off');
    rfText(k)=text(ax,0,0,0,sprintf('RF%d',k-1),'Color',white,'BackgroundColor',BG,'Margin',1,'FontSize',9,'FontWeight','bold','Interpreter','none','HitTest','off','Clipping','on');
end
rfText(7).String='RF6 / TCP';
% Top strip: select a frame, adjust the visual arrow length, inspect it alone.
label([.035 .867 .047 .028],'FRAME',9,muted,'left');
rfSelectUI=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.085 .865 .133 .032],...
    'String',{'ALL RF0-RF6','RF0 - Base','RF1','RF2','RF3','RF4','RF5','RF6 - TCP'},'Value',1,'BackgroundColor',panel,'ForegroundColor',white,'Callback',@selectRF,'Tag','RFSelect');
rfLengthUI=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.224 .865 .095 .032],...
    'String',{'60 mm','100 mm','150 mm','200 mm'},'Value',2,'BackgroundColor',panel,'ForegroundColor',white,'Callback',@changeRFLength,'Tag','RFLength');
rfInspectUI=button([.326 .865 .134 .032],'RF INSPECTOR',@openRFInspector,panel);set(rfInspectUI,'Tag','RFInspector');
for j=1:3,label([.47+(j-1)*.056 .867 .053 .028],sprintf('+%c',axesNames(j)),11,rc(j,:),'center');end
trace=plot3(ax,nan,nan,nan,'-','Color',[.15 .86 .94],'LineWidth',1.8);
planned=plot3(ax,nan,nan,nan,'--','Color',[1 .80 .25],'LineWidth',1.2);
tcp=plot3(ax,nan,nan,nan,'o','MarkerFaceColor',[.12 .9 .94],'MarkerEdgeColor',white,'MarkerSize',5);
% Lighting deliberately attached to the 3D axes.
light('Parent',ax,'Position',[1 -1 2],'Style','infinite'); light('Parent',ax,'Position',[-1 1 .5],'Style','infinite','Color',[.45 .55 .65]);
% Enlarged 3D workspace. Numeric telemetry and CSV logging remain active.
label([.035 .018 .61 .030],'3D WORKSPACE  |  CYAN: ACTUAL PATH  /  GOLD: REFERENCE',10,muted,'center');
% Right control panel
label([.675 .935 .30 .038],'CELL CONTROL  /  SAFETY',17,white,'left');
modeUI=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.68 .835 .285 .032],...
    'String',{'AUTO - color sorting','MANUAL - joint / TCP','TEACHING - teach / playback'},'Value',1,'BackgroundColor',panel,'ForegroundColor',white,'Callback',@changeMode,'FontSize',11);
estopUI=button([.68 .88 .183 .046],'EMERGENCY STOP  [ESC]',@emergencyStop,[.78 .075 .12]);
set(estopUI,'FontSize',11,'Tag','EStop');
safetyUI=button([.87 .88 .095 .046],'SAFETY RESET',@safetyReset,[.51 .34 .10]);
startUI=button([.68 .793 .09 .033],'START',@startRun,[.12 .46 .32]);
stopUI=button([.778 .793 .09 .033],'PAUSE',@stopRun,[.39 .29 .12]);
resetUI=button([.876 .793 .089 .033],'RESET CELL',@resetRun,panel);
set(safetyUI,'Tag','SafetyReset');set(startUI,'Tag','StartResume');set(stopUI,'Tag','Pause');set(resetUI,'Tag','ResetCell');set(modeUI,'Tag','Mode');
status=label([.68 .752 .285 .033],'READY | Press START',11,[.36 .89 .74],'left');
ct=gobjects(1,3); for k=1:3
    xx=.68+(k-1)*.097;
    ct(k)=label([xx .698 .091 .047],sprintf('%c  |  00','A'+k-1),16,colors(k,:),'center');set(ct(k),'BackgroundColor',panel);
end
label([.68 .662 .285 .028],'JOINT CONTROL (degrees)',11,white,'left');
sl=gobjects(1,6); vl=gobjects(1,6);
for k=1:6
    y=.632-(k-1)*.036;
    label([.68 y .041 .032],sprintf('J%d',k),10,muted,'left');
    sl(k)=uicontrol(f,'Style','slider','Units','normalized','Position',[.722 y+.005 .18 .023],...
        'Min',lim(k,1)*180/pi,'Max',lim(k,2)*180/pi,'Value',q(k)*180/pi,'Callback',@(s,~)jog(k,s),'Tag',sprintf('Joint%d',k));
    vl(k)=label([.905 y .06 .032],sprintf('%+.1f',q(k)*180/pi),10,white,'right');
end
label([.68 .425 .285 .026],'TCP TARGET (mm)  |  TOOL DOWN',10,white,'left');
ed=gobjects(1,3); for k=1:3
    xx=.68+(k-1)*.097; label([xx .398 .027 .025],char('X'+k-1),10,rc(k,:),'left');
    ed(k)=uicontrol(f,'Style','edit','Units','normalized','Position',[xx+.026 .394 .065 .031],...
        'String',num2str(round(homeP(k)*1000)),'BackgroundColor',panel,'ForegroundColor',white,'FontSize',10);
end
moveUI=button([.68 .352 .14 .033],'MOVE TCP',@moveTCP,panel);
homeUI=button([.826 .352 .139 .033],'HOME',@goHome,panel);
gripUI=button([.68 .312 .14 .033],'GRIP / RELEASE',@manualGrip,panel);
spawnUI=button([.826 .312 .139 .033],'ADD PRODUCT',@manualSpawn,panel);
label([.68 .275 .07 .028],'Speed',10,muted,'left');
speedUI=uicontrol(f,'Style','slider','Units','normalized','Position',[.75 .280 .15 .018],...
    'Min',.25,'Max',3,'Value',1,'Callback',@changeSpeed);
spLabel=label([.905 .275 .06 .028],'1.0x',10,white,'right');
uicontrol(f,'Style','checkbox','Units','normalized','Position',[.68 .243 .13 .028],'String','Show RF','Value',1,'Tag','RFVisible',...
    'BackgroundColor',BG,'ForegroundColor',white,'Callback',@toggleRF);
uicontrol(f,'Style','checkbox','Units','normalized','Position',[.82 .243 .15 .028],'String','Show paths','Value',1,...
    'BackgroundColor',BG,'ForegroundColor',white,'Callback',@togglePath);
button([.68 .205 .09 .03],'DH TABLE',@showDH,panel);
button([.778 .205 .09 .03],'LIVE DATA',@openLive,panel);
button([.876 .205 .089 .03],'EXPORT CSV',@exportCSV,panel);
button([.68 .168 .09 .029],'ISO VIEW',@(~,~)view(ax,[-55 26]),panel);
button([.778 .168 .09 .029],'TOP VIEW',@(~,~)view(ax,2),panel);
button([.876 .168 .089 .029],'FRONT',@(~,~)view(ax,[0 0]),panel);
readout=label([.68 .109 .285 .05],'',10,white,'left');set(readout,'BackgroundColor',panel);
ioReadout=label([.68 .055 .285 .05],'',10,muted,'left');set(ioReadout,'BackgroundColor',panel);
teachUI=button([.68 .015 .285 .035],'TEACH PENDANT / PROGRAM',@openTeaching,[.17 .36 .48]);set(teachUI,'Tag','TeachPendant');
liveFig=[];liveTable=[];liveHeader=[];dhTable=[];
render(); syncUI(); setModeUI(); clock0=tic;lastTick=0;logSample(true);
tm=timer('ExecutionMode','fixedSpacing','Period',dt,'BusyMode','drop','TimerFcn',@tick,'ErrorFcn',@timerError);
start(tm);

% --------------------- Control & simulation ---------------------
    function tick(~,~)
        if ~isgraphics(f),return;end
        nowT=toc(clock0); wallStep=max(0,nowT-lastTick);lastTick=nowT;
        % Wall-clock sampling always continues. Motion time is separate and
        % capped after a UI stall so the arm cannot jump far on recovery.
        moving=(running||manualMotion)&&~paused&&~estop;
        beltMoving=false;
        try
            if moving
                h=min(wallStep,.10)*speed;simT=simT+h;
                if manualMotion
                    advance(h);
                elseif strcmp(phase,'FEED')
                    beltMoving=true;beltOffset=mod(beltOffset+.10*h,.055);
                    prodPos(2)=min(pickP(2),prodPos(2)+.10*h);goalP=[];
                    if prodPos(2)>=pickP(2)-1e-9
                        phase='PLAN';beltMoving=false;setStatus(sprintf('DETECTED | %c','A'+type-1));
                    end
                elseif strcmp(phase,'PLAN')
                    if counts(type)>=9,fail('BIN FULL | Reset to clear');return;end
                    b=points.place(:,counts(type)+1,type);
                    ph=points.approachPick;bh=points.approachPlace(:,counts(type)+1,type);wp=[ph pickP ph bh b bh homeP];
                    [plan,okp,pathH]=makePlan(q,wp,Rdown);
                    if ~okp,fail('IK / clearance failed');return;end
                    goalP=[];set(planned,'XData',pathH(1,:),'YData',pathH(2,:),'ZData',pathH(3,:));
                    step=1;elapsed=0;phase='MOVE';setStatus('AUTO | APPROACH PICK');
                elseif strcmp(phase,'MOVE')
                    advance(h);
                end
                render();
            end
            logSample(false);drawnow limitrate nocallbacks;
        catch ME
            fail(['ERROR | ' ME.message]);warning('%s',getReport(ME,'basic'));
        end
    end
    function advance(h)
        seg=plan{step}; elapsed=min(seg.duration,elapsed+h);
        u=elapsed/seg.duration; s=10*u^3-15*u^4+6*u^5;
        q=interp1(seg.s,seg.Q',s,'pchip')';
        if seg.cart,goalP=seg.p0+(seg.p1-seg.p0)*s;else,goalP=[];end
        if elapsed<seg.duration-1e-10,return;end
        q=seg.Q(:,end);
        if teachPlaying
            applyTeachAction(teachRows(step,8));
            if step==numel(plan)
                teachPlaying=false;manualMotion=false;phase='WAIT';goalP=[];setStatus('TEACH | PROGRAM COMPLETE');setModeUI();return;
            end
            step=step+1;elapsed=0;setStatus(sprintf('TEACH | MOVE P%02d / %02d',step,numel(plan)));updateTeachUI();return;
        end
        if manualMotion
            manualMotion=false; phase='WAIT';if mode==3,setStatus('TEACH | TARGET REACHED');else,setStatus('MANUAL | TARGET REACHED');end;setModeUI();return;
        end
        switch step
            case 2
                if norm(tcpPose()-prodPos)>.002,fail('GRIP MISALIGNMENT');return;end
                closed=true; attached=true;setStatus('AUTO | PRODUCT GRIPPED');
            case 5
                attached=false;closed=false;prodPos=tcpPose();
                updateBox(item,prodPos,[.04;.04;.04],eye(3));placed(end+1)=item; item=[]; prod=0;counts(type)=counts(type)+1;syncCounts();setStatus('AUTO | PRODUCT SORTED');
        end
        if step==numel(plan)
            if all(counts>=9),running=false;phase='WAIT';setStatus('COMPLETE | 27 / 27');setModeUI();return;end
            newProduct(false); phase='FEED';setStatus('AUTO | INFEED');
        else
            step=step+1;elapsed=0;
            names={'APPROACH PICK','DESCEND','LIFT','TRANSFER','PLACE','RETRACT','RETURN HOME'};
            setStatus(['AUTO | ' names{step}]);
        end
    end
    function [P,valid,xyz]=makePlan(q0,wp,RR)
        P=cell(1,size(wp,2));valid=true;xyz=[];qq=q0;Ts=fk(qq);p0=Ts(1:3,4,7);
        for ii=1:size(wp,2)
            p1=wp(:,ii); n=max(17,ceil(norm(p1-p0)/.012)+1);ss=linspace(0,1,n);Q=zeros(6,n);Q(:,1)=qq;
            xyz=[xyz p0]; %#ok<AGROW>
            for jj=2:n
                target=p0+(p1-p0)*ss(jj);[qq,good]=ik(target,RR,qq);
                if ~good || ~clearance(qq),valid=false;return;end
                Q(:,jj)=qq;xyz(:,end+1)=target; %#ok<AGROW>
            end
            % Limit nominal TCP speed and approximate joint rates along the spline.
            uq=linspace(0,1,101); fine=interp1(ss,Q',uq,'pchip')';
            peakSlope=max(max(abs(diff(fine,1,2))))*100;
            duration=max([.55,1.875*norm(p1-p0)/.36,1.875*peakSlope/(95*pi/180)]);
            P{ii}=struct('s',ss,'Q',Q,'p0',p0,'p1',p1,'duration',duration,'cart',true);p0=p1;
        end
    end
    function tf=clearance(qq)
        % Simplified floor/height and joint-limit screening; not mesh collision detection.
        T=fk(qq); pp=squeeze(T(1:3,4,2:7));
        tf=all(qq>=lim(:,1)-1e-8 & qq<=lim(:,2)+1e-8) && all(pp(3,1:5)>.09) && pp(3,6)>=.139;
    end
    function newProduct(atPick)
        candidates=find(counts<9); if isempty(candidates),return;end
        seq=seq+1;type=candidates(randi(numel(candidates)));prod=seq; attached=false;closed=false;
        if atPick,prodPos=pickP;else,prodPos=[.46;-.71;.16];end
        if ~isempty(item)&&isgraphics(item),delete(item);end
        item=box3(ax,prodPos,[.04;.04;.04],colors(type,:),eye(3));
    end
    function startRun(~,~)
        if estop,return;end
        if paused && (running||manualMotion),paused=false;lastTick=toc(clock0);setStatus('RUN | RESUMED');setModeUI();return;end
        if mode==3,playTeach([],[]);return;end
        if mode~=1,return;end
        if running,return;end
        if all(counts>=9),setStatus('ALL BINS FULL | RESET');return;end
        if attached, setStatus('RELEASE PRODUCT OR RESET');return;end
        % Auto always starts from a known Home configuration.
        if norm(q-qHome)>.001,setStatus('MANUAL: HOME first, or RESET');return;end
        if ~isempty(item)&&isgraphics(item),delete(item);end;item=[];
        newProduct(false);running=true;paused=false;lastTick=toc(clock0);phase='FEED';setStatus('AUTO | INFEED');setModeUI();
    end
    function stopRun(~,~)
        if estop,return;end
        if running||manualMotion,paused=true;beltMoving=false;setStatus('PAUSED | Press RESUME');setModeUI();logSample(true);end
    end
    function emergencyStop(~,~)
        if estop,return;end
        estop=true;paused=true;beltMoving=false;
        % Hold joints, segment progress, workpiece and gripper. No auto resume.
        setStatus('EMERGENCY STOP | INTERLOCK LATCHED');setModeUI();logSample(true);
    end
    function safetyReset(~,~)
        if ~estop,return;end
        estop=false;paused=running||manualMotion;beltMoving=false;lastTick=toc(clock0);
        if paused,setStatus('SAFETY RESET | Press RESUME');else,setStatus('SAFETY RESET | READY');end
        setModeUI();logSample(true);
    end
    function keyPress(~,ev)
        if strcmp(ev.Key,'escape'),emergencyStop([],[]);end
    end
    function resetRun(~,~)
        if estop,return;end
        running=false;paused=false;manualMotion=false;teachPlaying=false;phase='WAIT';q=qHome;counts(:)=0;seq=0;prod=0;attached=false;closed=false;simT=0;
        if ~isempty(item)&&isgraphics(item),delete(item);end;item=[];
        delete(placed(isgraphics(placed)));placed=gobjects(0);plan={};goalP=[];pathH=[];
        logT=[];logQ=[];logP=[];logErr=[];logSim=[];logV=[];logA=[];logCount=[];logState={};logGrip=[];logBelt=[];logSensor=[];logMode=[];logStop=[];logAttached=[];logProduct=[];logPaused=[];prevT=-inf;
        clock0=tic;lastTick=0;beltOffset=0;beltMoving=false;sensorOn=false;
        for ii=1:numel(beltLines),yy=-.78+(ii-1)*.055;set(beltLines(ii),'YData',[yy yy]);end
        set(trace,'XData',nan,'YData',nan,'ZData',nan);set(planned,'XData',nan,'YData',nan,'ZData',nan);
        syncCounts();render();setStatus('RESET | READY');setModeUI();logSample(true);
    end
    function changeMode(s,~)
        if estop,set(s,'Value',mode);return;end
        if running||manualMotion,set(s,'Value',mode);setStatus('RESET or finish current cycle first');return;end
        mode=get(s,'Value');setModeUI();if mode==3,setStatus('TEACH | READY');openTeaching([],[]);elseif mode==2,setStatus('MANUAL | READY');else,setStatus('AUTO | READY');end
    end
    function setModeUI()
        en='off';if mode~=1 && ~manualMotion && ~running && ~estop,en='on';end
        set([sl ed moveUI homeUI gripUI spawnUI],'Enable',en);
        set(startUI,'Enable',onoff(~estop&&((mode==1&&~running&&~manualMotion)||(mode==3&&~running&&~manualMotion&&~isempty(teachRows))||((running||manualMotion)&&paused))));
        set(startUI,'String','START');if (running||manualMotion)&&paused,set(startUI,'String','RESUME');end
        set(stopUI,'Enable',onoff(~estop&&(running||manualMotion)&&~paused));
        set(modeUI,'Enable',onoff(~estop&&~running&&~manualMotion));
        set(resetUI,'Enable',onoff(~estop));set(speedUI,'Enable',onoff(~estop));
        set(safetyUI,'Enable',onoff(estop));
        if estop,set(estopUI,'String','E-STOP ACTIVE  /  LOCKED','BackgroundColor',[.94 .08 .12]);
        else,set(estopUI,'String','EMERGENCY STOP  [ESC]','BackgroundColor',[.78 .075 .12]);end
        updateSafety();updateTeachUI();
    end
    function v=onoff(tf),v='off';if tf,v='on';end;end
    function jog(k,s)
        if estop||mode==1||manualMotion||running,return;end
        q(k)=get(s,'Value')*pi/180;goalP=[];render();
        if mode==3,setStatus('TEACH | JOINT JOG');else,setStatus('MANUAL | JOINT JOG');end;logSample(true);
    end
    function moveTCP(~,~)
        if estop||mode==1||manualMotion||running,return;end
        p=arrayfun(@(g)str2double(get(g,'String')),ed)'/1000;
        if any(~isfinite(p)),setStatus('Invalid XYZ');return;end
        beginManual(p);
    end
    function goHome(~,~)
        if estop||mode==1||manualMotion||running,return;end
        % Joint-space move from arbitrary orientation, no Cartesian claim.
        ss=[0 1]; plan={struct('s',ss,'Q',[q qHome],'p0',tcpPose(),'p1',homeP,...
            'duration',max(1,1.875*max(abs(q-qHome))/(95*pi/180)),'cart',false)};
        step=1;elapsed=0;manualMotion=true;paused=false;lastTick=toc(clock0);setStatus('MANUAL | HOME');setModeUI();
    end
    function beginManual(p)
        % For arbitrary manual joint orientations, first solve target orientation.
        [qt,good]=ik(p,Rdown,q);
        if ~good||~clearance(qt),setStatus('Unreachable target / limits');return;end
        % Cartesian interpolation only when current orientation is already down.
        T=fk(q);
        if norm(T(1:3,1:3,7)-Rdown,'fro')<1e-3
            [plan,good,pathH]=makePlan(q,p,Rdown);
            if ~good,setStatus('Path unavailable');return;end
            set(planned,'XData',pathH(1,:),'YData',pathH(2,:),'ZData',pathH(3,:));
        else
            plan={struct('s',[0 1],'Q',[q qt],'p0',tcpPose(),'p1',p,...
                'duration',max(1,1.875*max(abs(q-qt))/(95*pi/180)),'cart',false)};
        end
        step=1;elapsed=0;manualMotion=true;paused=false;lastTick=toc(clock0);setStatus('MANUAL | MOVING');setModeUI();
    end
    function manualGrip(~,~)
        if estop||mode==1||manualMotion||running,return;end
        if closed
            closed=false;
            if attached, attached=false;prodPos=tcpPose();setStatus('MANUAL | RELEASED (no gravity)');end
        else
            closed=true; if ~isempty(item)&&isgraphics(item)&&norm(tcpPose()-prodPos)<.012,attached=true;setStatus('MANUAL | GRIPPED');else,setStatus('MANUAL | GRIP CLOSED');end
        end
        render();
    end
    function manualSpawn(~,~)
        if estop||mode==1||manualMotion||running,return;end
        if attached,setStatus('Release first');return;end
        newProduct(true);render();setStatus('MANUAL | PRODUCT AT PICK');
    end
    % Teaching is a separate mode. Program edits never command motion.
    function tf=teachEditable()
        tf=mode==3&&~estop&&~running&&~manualMotion;
    end
    function openTeaching(~,~)
        if ~isempty(teachFig)&&isgraphics(teachFig),figure(teachFig);updateTeachUI();return;end
        teachFig=figure('Name','TEACH PENDANT | Robot 6R V3.2','Tag','TeachFigure','NumberTitle','off','Color',BG,'Position',[80 85 1080 600],'MenuBar','none','ToolBar','none','WindowKeyPressFcn',@keyPress);
        tlabel([.03 .92 .53 .06],'TEACH PENDANT  /  POINT PROGRAMMING',17,white);
        tlabel([.57 .92 .40 .06],'CASE STUDY | ABB IRB 1200-5/0.9 | 0.9 / 5 kg',10,muted);
        tlabel([.03 .86 .72 .045],'Jog J1-J6, MOVE TCP or choose a library point; then RECORD POINT.',11,muted);
        teachTable=uitable(teachFig,'Units','normalized','Position',[.03 .30 .94 .48],'ColumnName',{'Point','J1 deg','J2 deg','J3 deg','J4 deg','J5 deg','J6 deg','Min s','Grip','X mm','Y mm','Z mm'},'ColumnEditable',false(1,12),'ColumnWidth',{50 67 67 67 67 67 67 59 68 75 75 75},'RowName',[],'FontSize',10,'Tag','TeachTable');
        tlabel([.03 .80 .07 .045],'Point #',10,muted);
        teachSelect=uicontrol(teachFig,'Style','edit','Units','normalized','Position',[.10 .80 .055 .045],'String','1','BackgroundColor',panel,'ForegroundColor',white,'Tag','TeachSelect');
        tlabel([.17 .80 .09 .045],'Min time (s)',10,muted);
        teachTime=uicontrol(teachFig,'Style','edit','Units','normalized','Position',[.27 .80 .065 .045],'String','1.5','BackgroundColor',panel,'ForegroundColor',white,'Tag','TeachTime');
        tlabel([.35 .80 .08 .045],'Grip action',10,muted);
        teachAction=uicontrol(teachFig,'Style','popupmenu','Units','normalized','Position',[.44 .80 .17 .045],'String',{'KEEP','CLOSE','OPEN'},'Value',1,'BackgroundColor',panel,'ForegroundColor',white,'Tag','TeachAction');
        teachLibrary=uicontrol(teachFig,'Style','popupmenu','Units','normalized','Position',[.63 .80 .19 .045],...
            'String',points.pointTable.Point,'Value',1,'BackgroundColor',panel,'ForegroundColor',white,'Tag','TeachLibrary','TooltipString','Choose one of 57 points in robot_points.m');
        teachLibraryGo=tbutton([.83 .80 .14 .045],'MOVE XYZ',@gotoLibraryPoint,panel,'TeachLibraryGo');
        teachExport=tbutton([.77 .865 .20 .043],'EXPORT POINT CSV',@exportTeachCSV,panel,'TeachCSV');
        teachButtons=gobjects(1,11);
        teachButtons(1)=tbutton([.03 .23 .145 .055],'RECORD POINT',@recordTeach,[.12 .46 .32],'TeachRecord');
        teachButtons(2)=tbutton([.185 .23 .145 .055],'REPLACE POINT',@replaceTeach,panel,'TeachReplace');
        teachButtons(3)=tbutton([.34 .23 .145 .055],'DELETE POINT',@deleteTeach,panel,'TeachDelete');
        teachButtons(4)=tbutton([.495 .23 .11 .055],'MOVE UP',@(~,~)reorderTeach(-1),panel,'TeachUp');
        teachButtons(5)=tbutton([.615 .23 .11 .055],'MOVE DOWN',@(~,~)reorderTeach(1),panel,'TeachDown');
        teachButtons(6)=tbutton([.735 .23 .235 .055],'GO TO POINT (PTP)',@gotoTeach,panel,'TeachGo');
        teachButtons(7)=tbutton([.03 .155 .145 .055],'SAVE MAT',@saveTeach,panel,'TeachSave');
        teachButtons(8)=tbutton([.185 .155 .145 .055],'LOAD MAT',@loadTeach,panel,'TeachLoad');
        teachButtons(9)=tbutton([.34 .155 .145 .055],'CLEAR POINTS',@clearTeach,panel,'TeachClear');
        teachButtons(10)=tbutton([.495 .155 .23 .055],'DEMO SORT PROGRAM',@demoTeach,[.17 .36 .48],'TeachDemo');
        teachButtons(11)=tbutton([.735 .155 .235 .055],'ADD PRODUCT AT PICK',@manualSpawn,panel,'TeachSpawn');
        teachPlayUI=tbutton([.03 .075 .23 .06],'PLAY PROGRAM',@playOrResume,[.12 .46 .32],'TeachPlay');
        teachStatus=tbutton([.27 .075 .19 .06],'PAUSE',@stopRun,[.39 .29 .12],'TeachPause');
        tbutton([.47 .075 .25 .06],'EMERGENCY STOP [ESC]',@emergencyStop,[.78 .075 .12],'TeachEStop');
        tbutton([.73 .075 .24 .06],'SAFETY RESET',@safetyReset,[.51 .34 .10],'TeachSafety');
        teachInfo=tlabel([.03 .012 .94 .05],'',10,white);updateTeachTable();updateTeachUI();
    end
    function h=tlabel(pos,str,sz,col)
        h=uicontrol(teachFig,'Style','text','Units','normalized','Position',pos,'String',str,'FontSize',sz,'ForegroundColor',col,'BackgroundColor',BG,'HorizontalAlignment','left','FontWeight','bold');
    end
    function h=tbutton(pos,str,cb,col,tag)
        h=uicontrol(teachFig,'Style','pushbutton','Units','normalized','Position',pos,'String',str,'FontSize',10,'ForegroundColor',white,'BackgroundColor',col,'FontWeight','bold','Callback',cb,'Tag',tag);
    end
    function updateTeachUI()
        if isempty(teachFig)||~isgraphics(teachFig),return;end
        can=teachEditable();set([teachButtons teachAction teachTime teachSelect teachLibrary teachLibraryGo],'Enable',onoff(can));
        set(teachExport,'Enable',onoff(can&&~isempty(teachRows)));
        set(teachPlayUI,'Enable',onoff((can&&~isempty(teachRows))||(mode==3&&~estop&&manualMotion&&paused)));
        set(teachPlayUI,'String','PLAY PROGRAM');if manualMotion&&paused,set(teachPlayUI,'String','RESUME');end
        set(teachStatus,'Enable',onoff(mode==3&&manualMotion&&~paused&&~estop));
        set(findobj(teachFig,'Tag','TeachSafety'),'Enable',onoff(estop));
        set(teachInfo,'String',sprintf('%s | %d points | current TCP: [%.1f, %.1f, %.1f] mm',get(status,'String'),size(teachRows,1),tcpPose()*1000));
    end
    function updateTeachTable()
        if isempty(teachFig)||~isgraphics(teachFig),return;end
        n=size(teachRows,1);data=cell(n,12);actions={'KEEP','CLOSE','OPEN'};
        for ii=1:n
            T=fk(teachRows(ii,1:6)'*pi/180);
            data(ii,:)=[{sprintf('P%02d',ii)},num2cell(round(teachRows(ii,1:7),3)),actions(teachRows(ii,8)+1),num2cell(round(T(1:3,4,7)'*1000,2))];
        end
        set(teachTable,'Data',data);updateTeachUI();
    end
    function i=selectedTeach()
        i=str2double(get(teachSelect,'String'));if ~isfinite(i)||i~=fix(i)||i<1||i>size(teachRows,1),i=0;setStatus('TEACH | Invalid point number');end
    end
    function gotoLibraryPoint(~,~)
        if ~teachEditable(),return;end
        i=get(teachLibrary,'Value');
        p=table2array(points.pointTable(i,2:4))'/1000;
        beginManual(p); % Move only; user chooses gripper action and records.
    end
    function exportTeachCSV(~,~)
        if ~teachEditable()||isempty(teachRows),return;end
        [name,folder]=uiputfile('taught_points.csv','Export taught points');
        if isequal(name,0)||~teachEditable(),return;end
        try
            n=size(teachRows,1);xyz=zeros(n,3);
            for ii=1:n,T=fk(teachRows(ii,1:6)'*pi/180);xyz(ii,:)=T(1:3,4,7)'*1000;end
            tbl=array2table([(1:n)' teachRows xyz],'VariableNames',...
                {'Point','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg','Min_s','Grip_code','X_mm','Y_mm','Z_mm'});
            writetable(tbl,fullfile(folder,name));setStatus('TEACH | CSV exported');
        catch ME,setStatus(['TEACH | ' ME.message]);end
    end
    function [row,ok]=currentTeachRow()
        t=str2double(get(teachTime,'String'));ok=isfinite(t)&&t>=.25&&t<=60&&clearance(q);
        row=[q'*180/pi t get(teachAction,'Value')-1];if ~ok,setStatus('TEACH | Invalid time or clearance');end
    end
    function recordTeach(~,~)
        if ~teachEditable(),return;end
        [r,ok]=currentTeachRow();if ~ok,return;end
        if size(teachRows,1)>=500,setStatus('TEACH | Maximum 500 points');return;end
        teachRows(end+1,:)=r;set(teachSelect,'String',num2str(size(teachRows,1)));setStatus('TEACH | Point recorded');updateTeachTable();setModeUI();
    end
    function replaceTeach(~,~)
        if ~teachEditable(),return;end;i=selectedTeach();if i==0,return;end
        [r,ok]=currentTeachRow();if ~ok,return;end;teachRows(i,:)=r;setStatus('TEACH | Point replaced');updateTeachTable();
    end
    function deleteTeach(~,~)
        if ~teachEditable(),return;end;i=selectedTeach();if i==0,return;end
        teachRows(i,:)=[];set(teachSelect,'String',num2str(max(1,min(i,size(teachRows,1)))));setStatus('TEACH | Point deleted');updateTeachTable();setModeUI();
    end
    function reorderTeach(d)
        if ~teachEditable(),return;end;i=selectedTeach();j=i+d;if i==0||j<1||j>size(teachRows,1),return;end
        teachRows([i j],:)=teachRows([j i],:);set(teachSelect,'String',num2str(j));updateTeachTable();
    end
    function clearTeach(~,~)
        if ~teachEditable(),return;end;teachRows=zeros(0,8);setStatus('TEACH | Program cleared');updateTeachTable();setModeUI();
    end
    function saveTeach(~,~)
        if ~teachEditable()||isempty(teachRows),return;end
        [name,folder]=uiputfile('teach_program.mat');if isequal(name,0)||~teachEditable(),return;end
        program=teachRows;DH=D;
        try,save(fullfile(folder,name),'program','DH');setStatus('TEACH | Program saved');
        catch ME,setStatus(['TEACH | ' ME.message]);end
    end
    function loadTeach(~,~)
        if ~teachEditable(),return;end;[name,folder]=uigetfile('*.mat');if isequal(name,0)||~teachEditable(),return;end
        try
            S=load(fullfile(folder,name),'program','DH');P=S.program;
            valid=isnumeric(P)&&isreal(P)&&size(P,2)==8&&size(P,1)<=500&&all(isfinite(P(:)))&&isequal(S.DH,D);
            if valid,valid=all(P(:,7)>=.25 & P(:,7)<=60)&&all(ismember(P(:,8),0:2))&&all(all(P(:,1:6)>=lim(:,1)'*180/pi-1e-8 & P(:,1:6)<=lim(:,2)'*180/pi+1e-8));end
            if ~valid,error('Invalid teaching file or DH mismatch');end
            teachRows=P;set(teachSelect,'String','1');setStatus('TEACH | Program loaded');updateTeachTable();setModeUI();
        catch ME,setStatus(['TEACH | ' ME.message]);end
    end
    function [P,ok,xyz]=teachPlan(rows)
        P=cell(1,size(rows,1));ok=false;xyz=[];q0=q;
        for ii=1:size(rows,1)
            qt=rows(ii,1:6)'*pi/180;delta=qt-q0;
            % Sample at most one degree between checked joint configurations.
            for u=linspace(0,1,max(31,ceil(max(abs(delta))*180/pi)+1))
                qq=q0+u*delta;if ~clearance(qq),return;end
                T=fk(qq);xyz(:,end+1)=T(1:3,4,7); %#ok<AGROW>
            end
            A=fk(q0);B=fk(qt);P{ii}=struct('s',[0 1],'Q',[q0 qt],'p0',A(1:3,4,7),'p1',B(1:3,4,7),'duration',max(rows(ii,7),1.875*max(abs(delta))/(95*pi/180)),'cart',false);q0=qt;
        end
        ok=~isempty(P);
    end
    function startTeachPlan(P,xyz,isProgram)
        plan=P;step=1;elapsed=0;goalP=[];manualMotion=true;teachPlaying=isProgram;paused=false;phase='TEACH_MOVE';lastTick=toc(clock0);
        set(planned,'XData',xyz(1,:),'YData',xyz(2,:),'ZData',xyz(3,:));setStatus('TEACH | MOVE P01');setModeUI();
    end
    function gotoTeach(~,~)
        if ~teachEditable(),return;end;i=selectedTeach();if i==0,return;end
        [P,ok,xyz]=teachPlan(teachRows(i,:));if ~ok,setStatus('TEACH | PTP clearance failed');return;end
        startTeachPlan(P,xyz,false); % Preview move never actuates gripper.
    end
    function playOrResume(~,~)
        if mode~=3||estop,return;end
        if manualMotion&&paused,startRun([],[]);else,playTeach([],[]);end
    end
    function playTeach(~,~)
        if ~teachEditable()||isempty(teachRows),return;end
        [P,ok,xyz]=teachPlan(teachRows);if ~ok,setStatus('TEACH | PTP clearance failed');return;end
        startTeachPlan(P,xyz,true);
    end
    function applyTeachAction(action)
        if action==1
            closed=true;
            if ~isempty(item)&&isgraphics(item)&&norm(tcpPose()-prodPos)<.012,attached=true;end
        elseif action==2
            closed=false;
            if attached
                attached=false;prodPos=tcpPose();
                % Only count a correctly placed item at its next free slot.
                if counts(type)<9
                    b=points.place(:,counts(type)+1,type);
                    if norm(prodPos-b)<.012
                        updateBox(item,b,[.04;.04;.04],eye(3));placed(end+1)=item;item=[];prod=0;counts(type)=counts(type)+1;syncCounts();
                    end
                end
            end
        end
    end
    function demoTeach(~,~)
        if ~teachEditable()||attached,return;end
        if norm(q-qHome)>.001,setStatus('TEACH | Move HOME first');return;end
        if all(counts>=9),setStatus('TEACH | All bins full');return;end
        % Program one cycle for the current product color and next available slot.
        if isempty(item)||~isgraphics(item)||norm(prodPos-pickP)>.003,newProduct(true);end
        if counts(type)>=9,newProduct(true);end
        closed=false;render();b=points.place(:,counts(type)+1,type);ph=points.approachPick;bh=points.approachPlace(:,counts(type)+1,type);
        wp=[homeP ph pickP ph bh b bh homeP];acts=[2 0 1 0 0 2 0 0];
        qq=q;rows=zeros(0,8);
        % Solve all approach/transfer points with a continuous IK branch.
        [PP,ok,~]=makePlan(qq,wp,Rdown);
        if ~ok,setStatus('TEACH | Demo: IK failed');return;end
        for ii=1:numel(PP)
            seg=PP{ii};rows(end+1,:)=[seg.Q(:,end)'*180/pi max(.55,seg.duration) acts(ii)]; %#ok<AGROW>
        end
        [~,ok,~]=teachPlan(rows);
        if ~ok
            % Fallback: use dense Cartesian IK samples as taught PTP points.
            rows=zeros(0,8);
            for ii=1:numel(PP)
                seg=PP{ii};N=size(seg.Q,2);for jj=2:N
                    a=0;if jj==N,a=acts(ii);end
                    rows(end+1,:)=[seg.Q(:,jj)'*180/pi max(.25,seg.duration/(N-1)) a]; %#ok<AGROW>
                end
            end
            if size(rows,1)>500,setStatus('TEACH | Demo too many points');return;end
            [~,ok,~]=teachPlan(rows);if ~ok,setStatus('TEACH | Demo clearance failed');return;end
        end
        teachRows=rows;set(teachSelect,'String','1');setStatus(sprintf('TEACH | Demo for BIN %c; press PLAY','A'+type-1));updateTeachTable();setModeUI();
    end
    function changeSpeed(s,~),if estop,set(s,'Value',speed);return;end;speed=get(s,'Value');set(spLabel,'String',sprintf('%.1fx',speed));end
    function toggleRF(s,~)
        rfEnabled=logical(get(s,'Value'));applyRFVisibility();
    end
    function selectRF(s,~)
        rfSelected=get(s,'Value');updateRF(fk(q));applyRFVisibility();
        if rfSelected>1&&~isempty(rfFig)&&isgraphics(rfFig)
            set(rfDetailSelect,'Value',rfSelected-1);updateRFInspector(fk(q));
        end
    end
    function changeRFLength(s,~)
        lengths=[.06 .10 .15 .20];rfLength=lengths(get(s,'Value'));updateRF(fk(q));
    end
    function applyRFVisibility()
        for ii=1:7
            visible=onoff(rfEnabled&&(rfSelected==1||rfSelected==ii+1));
            set(rf(ii,:),'Visible',visible);set(rfAxisText(ii,:),'Visible',visible);
            set(rfOrigin(ii),'Visible',visible);set(rfText(ii),'Visible',visible);
        end
    end
    function updateRF(T)
        for ii=1:7
            p0=T(1:3,4,ii);R0=T(1:3,1:3,ii);L=rfLength;
            % RF4 and RF5 have the same origin. In ALL mode their arrow
            % lengths differ for readability; directions/origins stay exact.
            if rfSelected==1&&ii==5,L=.78*L;elseif rfSelected==1&&ii==6,L=1.28*L;end
            for jj=1:3
                d=L*R0(:,jj);e=p0+1.13*d;
                set(rf(ii,jj),'XData',p0(1),'YData',p0(2),'ZData',p0(3),'UData',d(1),'VData',d(2),'WData',d(3));
                set(rfAxisText(ii,jj),'Position',e');
            end
            set(rfOrigin(ii),'XData',p0(1),'YData',p0(2),'ZData',p0(3));
            off=[.012;.012;.025];
            if rfSelected==1&&ii==5,off=[-.03;-.025;.035];elseif rfSelected==1&&ii==6,off=[.035;.025;-.025];end
            set(rfText(ii),'Position',(p0+off)');
        end
    end
    function openRFInspector(~,~)
        if ~isempty(rfFig)&&isgraphics(rfFig),figure(rfFig);return;end
        idx=7;if rfSelected>1,idx=rfSelected-1;end
        rfFig=figure('Name','RF INSPECTOR | Live DH reference frames','Tag','RFInspectorFigure','NumberTitle','off','Color',BG,'Position',[120 100 810 540],'MenuBar','none','ToolBar','none','WindowKeyPressFcn',@keyPress);
        uicontrol(rfFig,'Style','text','Units','normalized','Position',[.04 .91 .92 .065],'String','REFERENCE FRAME INSPECTOR | LIVE','BackgroundColor',BG,'ForegroundColor',white,'FontSize',16,'FontWeight','bold','HorizontalAlignment','left');
        rfDetailSelect=uicontrol(rfFig,'Style','popupmenu','Units','normalized','Position',[.05 .84 .32 .055],'String',{'RF0 - Base','RF1','RF2','RF3','RF4','RF5','RF6 - TCP'},'Value',idx,'BackgroundColor',panel,'ForegroundColor',white,'Callback',@(~,~)updateRFInspector(fk(q)),'Tag','RFDetailSelect','FontSize',11);
        rfAx=axes('Parent',rfFig,'Position',[.075 .19 .49 .61],'Color',panel,'XColor',muted,'YColor',muted,'ZColor',muted,'GridAlpha',.2);
        hold(rfAx,'on');grid(rfAx,'on');axis(rfAx,'equal');axis(rfAx,[-1.45 1.45 -1.45 1.45 -1.45 1.45]);axis(rfAx,'vis3d');view(rfAx,[-45 25]);
        xlabel(rfAx,'X0 direction');ylabel(rfAx,'Y0 direction');zlabel(rfAx,'Z0 direction');
        % Dashed gray axes: fixed base directions; colored arrows: local axes.
        for jj=1:3
            baseDir=zeros(3,1);baseDir(jj)=1;
            plot3(rfAx,[0 baseDir(1)],[0 baseDir(2)],[0 baseDir(3)],'--','Color',muted,'LineWidth',1.0);
        end
        plot3(rfAx,0,0,0,'o','MarkerFaceColor',white,'MarkerEdgeColor',BG,'MarkerSize',7);
        rfDetailArrows=gobjects(1,3);rfDetailText=gobjects(1,3);
        for jj=1:3
            rfDetailArrows(jj)=quiver3(rfAx,0,0,0,0,0,0,0,'Color',rc(jj,:),'LineWidth',4,'AutoScale','off','MaxHeadSize',.45,'Tag',sprintf('RFDetailAxis%c',axesNames(jj)));
            rfDetailText(jj)=text(rfAx,0,0,0,'','Color',rc(jj,:),'BackgroundColor',BG,'Margin',2,'FontSize',15,'FontWeight','bold','Interpreter','none','HorizontalAlignment','center');
        end
        uicontrol(rfFig,'Style','text','Units','normalized','Position',[.60 .74 .37 .075],'String','ORIGIN IN RF0 (mm)','BackgroundColor',BG,'ForegroundColor',white,'FontSize',11,'FontWeight','bold','HorizontalAlignment','left');
        rfPosition=uicontrol(rfFig,'Style','text','Units','normalized','Position',[.60 .54 .37 .20],'String','','BackgroundColor',panel,'ForegroundColor',white,'FontName','Consolas','FontSize',13,'HorizontalAlignment','left','Tag','RFOriginReadout');
        uicontrol(rfFig,'Style','text','Units','normalized','Position',[.60 .44 .37 .08],'String','R_0i | columns = local X, Y, Z','BackgroundColor',BG,'ForegroundColor',white,'FontSize',10,'HorizontalAlignment','left');
        rfMatrix=uitable(rfFig,'Units','normalized','Position',[.60 .22 .37 .21],'ColumnName',{'X_i','Y_i','Z_i'},'RowName',{'X0','Y0','Z0'},'ColumnWidth',{65 65 65},'ColumnEditable',[false false false],'FontSize',11,'Tag','RFRotationMatrix');
        for jj=1:3
            uicontrol(rfFig,'Style','text','Units','normalized','Position',[.05+(jj-1)*.16 .105 .15 .045],'String',sprintf('+%c axis',axesNames(jj)),'BackgroundColor',BG,'ForegroundColor',rc(jj,:),'FontSize',11,'FontWeight','bold');
        end
        uicontrol(rfFig,'Style','text','Units','normalized','Position',[.05 .025 .92 .06],'String','Orientation only: local origin centered at (0,0,0). Gray dashed = RF0. Unit vectors; updates while paused/E-stop.','BackgroundColor',BG,'ForegroundColor',muted,'FontSize',10,'HorizontalAlignment','left');
        uicontrol(rfFig,'Style','pushbutton','Units','normalized','Position',[.60 .105 .17 .06],'String','ISO VIEW','BackgroundColor',panel,'ForegroundColor',white,'Callback',@(~,~)view(rfAx,[-45 25]));
        uicontrol(rfFig,'Style','pushbutton','Units','normalized','Position',[.79 .105 .18 .06],'String','E-STOP [ESC]','BackgroundColor',[.78 .075 .12],'ForegroundColor',white,'Callback',@emergencyStop);
        rotate3d(rfFig,'on');updateRFInspector(fk(q));
    end
    function updateRFInspector(T)
        if isempty(rfFig)||~isgraphics(rfFig),return;end
        ii=get(rfDetailSelect,'Value');R0=T(1:3,1:3,ii);p0=T(1:3,4,ii)*1000;
        for jj=1:3
            d=R0(:,jj);set(rfDetailArrows(jj),'UData',d(1),'VData',d(2),'WData',d(3));
            set(rfDetailText(jj),'Position',(1.19*d)','String',sprintf('+%c%d',axesNames(jj),ii-1));
        end
        set(rfPosition,'String',sprintf('RF%d\nX0  %+9.2f\nY0  %+9.2f\nZ0  %+9.2f',ii-1,p0));
        set(rfMatrix,'Data',round(R0,5));
    end
    function togglePath(s,~),v='off';if get(s,'Value'),v='on';end;set([trace planned],'Visible',v);end
    function fail(msg),running=false;manualMotion=false;teachPlaying=false;paused=false;beltMoving=false;phase='WAIT';setStatus(msg);setModeUI();end
    function setStatus(msg)
        if estop,msg='EMERGENCY STOP | INTERLOCK LATCHED';end
        set(status,'String',msg);updateSafety();
    end
    function updateSafety()
        if estop,col=[1 .20 .25];lamp=[1 .04 .06];
        elseif paused,col=[1 .76 .24];lamp=col;
        elseif running||manualMotion,col=[.28 .92 .62];lamp=col;
        else,col=[.55 .79 .92];lamp=[.18 .55 .72];end
        set(status,'ForegroundColor',col);set(beacon,'FaceColor',lamp);
    end
    function syncCounts(),for ii=1:3,set(ct(ii),'String',sprintf('%c  |  %02d','A'+ii-1,counts(ii)));end;end
    function syncUI()
        for ii=1:6,set(sl(ii),'Value',max(get(sl(ii),'Min'),min(get(sl(ii),'Max'),q(ii)*180/pi)));set(vl(ii),'String',sprintf('%+.1f',q(ii)*180/pi));end
    end
    function render()
        T=fk(q); p=squeeze(T(1:3,4,:));R=T(1:3,1:3,7); tip=p(:,7);
        for ii=1:6
            a=p(:,ii);b=p(:,ii+1);z=T(1:3,3,ii);
            if ii==1,a=[0;0;.105];end
            if ii==6,b=tip-R(:,3)*.065;end
            updateProfile(links(ii),a,b,linkR(ii));
            updateCyl(bands(ii),a+.78*(b-a),a+.88*(b-a),linkR(ii)*.86);
            r=linkR(ii); c=p(:,ii);if ii==1,c=[0;0;.145];end
            updateCyl(motors(ii),c-z*r*.80,c+z*r*.80,r*1.18);
            updateCyl(caps(ii),c+z*r*.80,c+z*r*1.02,r*.74);
            updateCyl(rims(ii),c-z*r*.84,c-z*r*.64,r*1.10);
            for jj=1:4
                phi=(jj-1)*pi/2;off=r*.48*(cos(phi)*T(1:3,1,ii)+sin(phi)*T(1:3,2,ii));
                updateCyl(bolts(ii,jj),c+off+z*r*1.02,c+off+z*(r*1.02+.005),.0045);
            end
        end
        updateBox(palm,tip-R(:,3)*.061,[.086;.062;.025],R);
        gap=.031;if closed,gap=.024;end
        for ii=1:2
            sg=2*ii-3;updateBox(fingers(ii),tip+R*[sg*gap;0;-.018],[.008;.023;.058],R);
            updateBox(pads(ii),tip+R*[sg*(gap-.006);0;0],[.004;.024;.023],R);
        end
        set(shadow,'XData',p(1,:),'YData',p(2,:),'ZData',-.005+zeros(1,7));
        for ii=1:numel(beltLines)
            yy=-.78+mod((ii-1)*.055+beltOffset,.62);set(beltLines(ii),'YData',[yy yy]);
        end
        updateRF(T);
        set(tcp,'XData',tip(1),'YData',tip(2),'ZData',tip(3));
        if ~isempty(item)&&isgraphics(item)
            if attached,prodPos=tip;updateBox(item,prodPos,[.04;.04;.04],R);else,updateBox(item,prodPos,[.04;.04;.04],eye(3));end
        end
        syncUI();
    end
    function logSample(force)
        t=toc(clock0);TT=fk(q);p=TT(1:3,4,7);
        if ~isempty(logT)&&t<=logT(end)+1e-6,return;end
        angle=q*180/pi;v=zeros(6,1);a=zeros(6,1);
        if ~isempty(logT)
            delta=t-logT(end);v=(angle-logQ(:,end)*180/pi)/delta;
            a=(v-logV(:,end))/delta;
        end
        % E-stop/pause holds the simulated motion; derivatives are sampled
        % finite differences (not motor encoder or drive feedback).
        if estop||paused,v(:)=0;end
        if estop||paused,a(:)=0;end
        sensorOn=~isempty(item)&&isgraphics(item)&&~attached&&norm(prodPos-pickP)<.003;
        err=nan;if ~isempty(goalP),err=norm(goalP-p)*1000;end
        logT(end+1)=t;logSim(end+1)=simT;logQ(:,end+1)=q;logP(:,end+1)=p;
        logV(:,end+1)=v;logA(:,end+1)=a;logErr(end+1)=err;logCount(:,end+1)=counts(:);
        logState{end+1}=get(status,'String');logGrip(end+1)=closed;logBelt(end+1)=beltMoving;logSensor(end+1)=sensorOn;logMode(end+1)=mode;logStop(end+1)=estop;logAttached(end+1)=attached;logPaused(end+1)=paused;
        if isempty(item)||~isgraphics(item),logProduct(:,end+1)=nan(3,1);else,logProduct(:,end+1)=prodPos*1000;end
        set(beam,'Color',[.9 .25 .28]);set(sensorLamp,'FaceColor',[.19 .25 .32]);
        if sensorOn,set(beam,'Color',[.25 1 .45]);set(sensorLamp,'FaceColor',[.25 1 .45]);end
        setappdata(f,'RobotTelemetry',struct('wallTime',t,'motionTime',simT,'jointDeg',angle,'jointSpeedDegS',v,'jointAccelDegS2',a,...
            'tcpMM',p*1000,'rfTransforms',TT,'errorMM',err,'counts',counts,'mode',mode,'estop',estop,'paused',paused,'running',running,'manualMotion',manualMotion,...
            'teachPlaying',teachPlaying,'teachStep',step,'teachCount',size(teachRows,1),'referenceRatedLoadKg',5,'designToolKg',.8,'designPartKg',.1,'designWristLoadKg',.8+.1*double(attached),'beltMoving',beltMoving,'sensorOn',sensorOn,'gripperClosed',closed,'attached',attached,'productPosMM',prodPos*1000,'phase',phase,'status',get(status,'String')));
        if ~force&&t-prevT<.10,return;end;prevT=t;
        updateRFInspector(TT);updateTeachUI();
        kk=max(1,numel(logT)-2500):numel(logT);
        set(trace,'XData',logP(1,kk),'YData',logP(2,kk),'ZData',logP(3,kk));
        set(readout,'String',sprintf('TCP  X %+.1f  Y %+.1f  Z %+.1f mm\nClock %.1f s  |  Motion %.1f s  |  %d / 27',p*1000,t,simT,sum(counts)));
        set(ioReadout,'String',sprintf('BELT %s   SENSOR %s   GRIP %s\nE-STOP %s   |   SAMPLE %.2f Hz target 25',yn(beltMoving),yn(sensorOn),yn(closed),yn(estop),sampleRate()));
        if ~isempty(liveFig)&&isgraphics(liveFig)
            set(liveTable,'Data',num2cell([(1:6)' angle v a]));
            set(liveHeader,'String',sprintf('%s\nWall %.2f s | Motion %.2f s | XYZ [%.2f %.2f %.2f] mm | Error %.3f mm\nBelt %s | Sensor %s | Gripper %s | E-stop %s | A/B/C %d/%d/%d',get(status,'String'),t,simT,p*1000,err,yn(beltMoving),yn(sensorOn),yn(closed),yn(estop),counts));
        end
        if ~isempty(dhTable)&&isgraphics(dhTable),set(dhTable,'Data',num2cell([(1:6)' D(:,1)*1000 D(:,2)*180/pi D(:,3)*1000 angle lim*180/pi]));end
    end
    function hz=sampleRate()
        n=numel(logT);if n<2,hz=0;else,k=max(1,n-24);hz=(n-k)/max(1e-9,logT(n)-logT(k));end
    end
    function str=yn(tf),str='OFF';if tf,str='ON';end;end
    function openLive(~,~)
        if ~isempty(liveFig)&&isgraphics(liveFig),figure(liveFig);return;end
        liveFig=figure('Name','LIVE TELEMETRY | 6R','NumberTitle','off','Color',BG,'Position',[100 100 730 320],'MenuBar','none','ToolBar','none','WindowKeyPressFcn',@keyPress);
        liveHeader=uicontrol(liveFig,'Style','text','Units','normalized','Position',[.03 .70 .94 .26],'BackgroundColor',panel,'ForegroundColor',white,'HorizontalAlignment','left','FontSize',11);
        liveTable=uitable(liveFig,'Units','normalized','Position',[.03 .15 .94 .53],'ColumnName',{'Joint','Position (deg)','Speed (deg/s)','Accel (deg/s^2)'},'ColumnWidth',{65 155 155 160},'RowName',[],'FontSize',11);
        uicontrol(liveFig,'Style','pushbutton','Units','normalized','Position',[.03 .025 .94 .095],'String','EMERGENCY STOP [ESC]','BackgroundColor',[.78 .075 .12],'ForegroundColor',white,'FontWeight','bold','Callback',@emergencyStop);
        logSample(true);
    end
    function showDH(~,~)
        if ~isempty(dhTable)&&isgraphics(dhTable),figure(ancestor(dhTable,'figure'));return;end
        ff=figure('Name','Standard DH table','NumberTitle','off','Position',[200 200 630 320],'WindowKeyPressFcn',@keyPress);
        dhTable=uitable(ff,'Units','normalized','Position',[.035 .15 .93 .8],'Data',num2cell([(1:6)' D(:,1)*1000 D(:,2)*180/pi D(:,3)*1000 q*180/pi lim*180/pi]),...
            'ColumnName',{'Joint','a (mm)','alpha (deg)','d (mm)','theta (deg)','min (deg)','max (deg)'},'ColumnWidth',{55 75 85 75 85 75 75});
        uicontrol(ff,'Style','text','Units','normalized','Position',[.03 .025 .94 .09],'String','Standard DH: RotZ(theta) TransZ(d) TransX(a) RotX(alpha)');
    end
    function exportCSV(~,~)
        if numel(logT)<3,return;end
        [tt,ix]=unique(logT,'stable');Q=logQ(:,ix)'*180/pi;PP=logP(:,ix)'*1000;E=logErr(ix)';
        if numel(tt)<3,return;end
        V=logV(:,ix)';A=logA(:,ix)';
        extra=[logSim(ix)' logCount(:,ix)' logMode(ix)' logBelt(ix)' logSensor(ix)' logGrip(ix)' logStop(ix)' logPaused(ix)' logAttached(ix)' logProduct(:,ix)'];states=logState(ix)';
        [fn,folder]=uiputfile('robot_results.csv','Export motion data to CSV');
        if isequal(fn,0),return;end
        names=[{'time_s'},arrayfun(@(i)sprintf('J%d_deg',i),1:6,'UniformOutput',false),arrayfun(@(i)sprintf('J%d_deg_s',i),1:6,'UniformOutput',false),arrayfun(@(i)sprintf('J%d_deg_s2',i),1:6,'UniformOutput',false),{'X_mm','Y_mm','Z_mm','ref_error_mm'}];
        names=[names {'motion_time_s','count_A','count_B','count_C','mode_1auto_2manual_3teach','belt_on','sensor_on','gripper_closed','estop_latched','paused','product_attached','product_X_mm','product_Y_mm','product_Z_mm'}];
        tbl=array2table([tt(:) Q V A PP E extra],'VariableNames',names);tbl.state=states;writetable(tbl,fullfile(folder,fn));
    end
    function timerError(~,~),if isgraphics(f),fail('TIMER ERROR | RESET');end;end
    function closeApp(~,~),if exist('tm','var')&&isvalid(tm),stop(tm);delete(tm);end;if ~isempty(liveFig)&&isgraphics(liveFig),delete(liveFig);end;if ~isempty(dhTable)&&isgraphics(dhTable),delete(ancestor(dhTable,'figure'));end;if ~isempty(rfFig)&&isgraphics(rfFig),delete(rfFig);end;if ~isempty(teachFig)&&isgraphics(teachFig),delete(teachFig);end;delete(f);end
    function h=label(pos,str,sz,col,align)
        h=uicontrol(f,'Style','text','Units','normalized','Position',pos,'String',str,'FontSize',sz,...
            'ForegroundColor',col,'BackgroundColor',BG,'HorizontalAlignment',align,'FontWeight','bold');
    end
    function h=button(pos,str,cb,col)
        h=uicontrol(f,'Style','pushbutton','Units','normalized','Position',pos,'String',str,'FontSize',10,...
            'ForegroundColor',white,'BackgroundColor',col,'FontWeight','bold','Callback',cb);
    end
% --------------------- Mathematical model ---------------------
    function T=fk(qq)
        T=repmat(eye(4),1,1,7);
        for ii=1:6
            a=D(ii,1);al=D(ii,2);d=D(ii,3);c=cos(qq(ii));s=sin(qq(ii));ca=cos(al);sa=sin(al);
            A=[c -s*ca s*sa a*c;s c*ca -c*sa a*s;0 sa ca d;0 0 0 1];
            T(:,:,ii+1)=T(:,:,ii)*A;
        end
    end
    function p=tcpPose(),TT=fk(q);p=TT(1:3,4,7);end
    function [qq,good]=ik(p,RR,seed)
        qq=seed(:);good=false;W=diag([1 1 1 .35 .35 .35]);
        for jj=1:180
            T=fk(qq);tip=T(1:3,4,7);rot=T(1:3,1:3,7); e=[p-tip;rotLog(RR*rot')];
            if norm(e(1:3))<1e-6 && norm(e(4:6))<1e-5
                good=all(qq>=lim(:,1)-1e-8 & qq<=lim(:,2)+1e-8);return;
            end
            J=zeros(6);for ii=1:6,z=T(1:3,3,ii);J(:,ii)=[cross(z,tip-T(1:3,4,ii));z];end
            J=W*J; e=W*e; dq=J'*((J*J'+.005^2*eye(6))\e);
            qq=qq+dq*min(1,.18/max(max(abs(dq)),1e-9));
            % Preserve branch continuity; wrap only a full revolution if needed.
            qq=seed(:)+atan2(sin(qq-seed(:)),cos(qq-seed(:)));
        end
    end
end

% --------------------- Graphics utilities ---------------------
function v=rotLog(R)
c=max(-1,min(1,(trace(R)-1)/2));a=acos(c);w=[R(3,2)-R(2,3);R(1,3)-R(3,1);R(2,1)-R(1,2)];
if a<1e-7,v=w/2;elseif pi-a<1e-5
    [V,L]=eig((R+R')/2);[~,ix]=max(real(diag(L)));u=real(V(:,ix));if dot(u,w)<0,u=-u;end;v=a*u/norm(u);
else,v=a/(2*sin(a))*w;end
end
function h=box3(ax,c,sz,col,R)
faces=[4 3 2 1;6 7 8 5;2 6 5 1;3 7 6 2;4 8 7 3;1 5 8 4];
h=patch('Parent',ax,'Faces',faces,'Vertices',boxVerts(c,sz,R),'FaceColor',col,'EdgeColor',col*.65,'LineWidth',.6,'FaceLighting','flat','AmbientStrength',.48,'DiffuseStrength',.72,'SpecularStrength',.23);
end
function updateBox(h,c,sz,R),set(h,'Vertices',boxVerts(c,sz,R));end
function v=boxVerts(c,sz,R)
u=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1];v=(R*(u'.*(sz(:)/2))+c(:))';
end
function h=cyl(ax,a,b,r,col)
[x,y,z]=cylData(a,b,r);h=surf(ax,x,y,z,'FaceColor',col,'EdgeColor','none','FaceLighting','gouraud','AmbientStrength',.48,'DiffuseStrength',.7,'SpecularStrength',.25);
end
function updateCyl(h,a,b,r)
if norm(b-a)<1e-7,set(h,'Visible','off');return;end
[x,y,z]=cylData(a,b,r);set(h,'XData',x,'YData',y,'ZData',z,'Visible','on');
end
function [x,y,z]=cylData(a,b,r)
a=a(:);b=b(:);d=b-a;L=norm(d);if L<1e-9,d=[0;0;1];L=1e-9;end
w=d/norm(d);ref=[0;0;1];if abs(dot(w,ref))>.95,ref=[1;0;0];end
u=cross(ref,w);u=u/norm(u);v=cross(w,u);ang=linspace(0,2*pi,25);
rad=[0;r;r;0];zz=[0;0;L;L];
X=rad*cos(ang);Y=rad*sin(ang);Z=zz*ones(size(ang));P=a+u*X(:)'+v*Y(:)'+w*Z(:)';
x=reshape(P(1,:),size(X));y=reshape(P(2,:),size(X));z=reshape(P(3,:),size(X));
end

function h=ball3(ax,c,r,col)
[x,y,z]=sphere(16);h=surf(ax,c(1)+r*x,c(2)+r*y,c(3)+r*z,'FaceColor',col,'EdgeColor','none','FaceLighting','gouraud','AmbientStrength',.55,'SpecularStrength',.65);
end
function updateProfile(h,a,b,r)
% Shaped link casing, with tapered ends and central body.
d=b-a;L=norm(d);if L<1e-7,set(h,'Visible','off');return;end
w=d/L;ref=[0;0;1];if abs(dot(w,ref))>.95,ref=[1;0;0];end
u=cross(ref,w);u=u/norm(u);v=cross(w,u);ang=linspace(0,2*pi,33);
rad=r*[0;.66;.90;1.07;1.07;.89;.65;0];zz=L*[0;0;.12;.28;.65;.90;1;1];
X=rad*cos(ang);Y=rad*sin(ang);Z=zz*ones(size(ang));P=a+u*X(:)'+v*Y(:)'+w*Z(:)';
set(h,'XData',reshape(P(1,:),size(X)),'YData',reshape(P(2,:),size(X)),'ZData',reshape(P(3,:),size(X)),'Visible','on');
end
