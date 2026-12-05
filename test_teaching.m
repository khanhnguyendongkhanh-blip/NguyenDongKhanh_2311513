function test_teaching
% Desktop integration test. Close all previous simulations first.
assert(isempty(findall(groot,'Type','figure','Tag','Robot6RPro')));
main; f=findall(groot,'Type','figure','Tag','Robot6RPro');
assert(isscalar(f)); cleanup=onCleanup(@()close(f)); %#ok<NASGU>
pause(.3); setvalue(f,'Mode',3); g=findall(groot,'Type','figure','Tag','TeachFigure');assert(isscalar(g));
% Check library integration: move to APPROACH_PICK then return HOME.
lib=findobj(g,'Tag','TeachLibrary');assert(numel(get(lib,'String'))==57);
set(lib,'Value',3);press(g,'TeachLibraryGo');awaitIdle(f,20);
t=pollTarget(f,[460;-240;360]);assert(norm(t.tcpMM-[460;-240;360])<.01);
set(lib,'Value',1);press(g,'TeachLibraryGo');awaitIdle(f,20);
t=pollTarget(f,[430;0;430]);assert(norm(t.tcpMM-[430;0;430])<.01);
press(g,'TeachRecord');assert(size(get(findobj(g,'Tag','TeachTable'),'Data'),1)==1);
q0=getappdata(f,'RobotTelemetry');
setvalue(f,'Joint1',q0.jointDeg(1)+10);press(g,'TeachRecord');
assert(size(get(findobj(g,'Tag','TeachTable'),'Data'),1)==2);
press(g,'TeachPlay');pause(.35);press(g,'TeachEStop');pause(.1);a=getappdata(f,'RobotTelemetry');pause(.4);b=getappdata(f,'RobotTelemetry');
assert(b.estop&&b.teachPlaying&&isequal(a.jointDeg,b.jointDeg)&&a.motionTime==b.motionTime&&b.wallTime>a.wallTime);
assert(strcmp(get(findobj(g,'Tag','TeachRecord'),'Enable'),'off'));
press(g,'TeachClear');assert(size(get(findobj(g,'Tag','TeachTable'),'Data'),1)==2);
press(g,'TeachSafety');pause(.25);c=getappdata(f,'RobotTelemetry');assert(c.paused&&~c.estop&&c.motionTime==b.motionTime);
press(g,'TeachPlay');awaitIdle(f,15);d=getappdata(f,'RobotTelemetry');assert(~d.teachPlaying&&abs(d.jointDeg(1)-q0.jointDeg(1)-10)<1e-6);
press(f,'ResetCell');press(g,'TeachDemo');data=get(findobj(g,'Tag','TeachTable'),'Data');assert(size(data,1)>=8);assert(any(strcmp(data(:,9),'CLOSE'))&&any(strcmp(data(:,9),'OPEN')));
press(g,'TeachPlay');awaitIdle(f,90);d=getappdata(f,'RobotTelemetry');assert(sum(d.counts)==1&&~d.attached&&~d.teachPlaying,'Demo placement failed');
fprintf('PASS: recording, playback, E-stop latch, explicit resume, demo sort.\n');
end
function t=pollTarget(f,target)
clk=tic;while toc(clk)<2,pause(.1);t=getappdata(f,'RobotTelemetry');if ~t.manualMotion&&norm(t.tcpMM-target)<.01,return;end;end;error('Library target not reached');
end
function awaitIdle(f,timeout)
t=tic;while toc(t)<timeout,pause(.1);s=getappdata(f,'RobotTelemetry');if ~s.manualMotion,return;end;end;error('Teaching timeout');
end
function setvalue(f,tag,v),h=findobj(f,'Tag',tag);assert(isscalar(h));set(h,'Value',v);cb=get(h,'Callback');feval(cb,h,[]);end
function press(f,tag),h=findobj(f,'Tag',tag);assert(isscalar(h));cb=get(h,'Callback');feval(cb,h,[]);end
