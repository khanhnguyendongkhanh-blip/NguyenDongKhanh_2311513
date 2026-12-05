function test_estop
% Optional integration test. Run in MATLAB desktop with no other Pro window.
% Opens a fresh simulation, exercises GUI callbacks and checks telemetry.
assert(isempty(findall(groot,'Type','figure','Tag','Robot6RPro')), ...
    'Close the existing Robot6RPro window before running test_estop.');
main;
f=findall(groot,'Type','figure','Tag','Robot6RPro');
assert(isscalar(f),'Main simulation window not found.');
cleanup=onCleanup(@()closeTest(f)); %#ok<NASGU>
pause(.3);a=telemetry(f);pause(.3);b=telemetry(f);
assert(b.wallTime>a.wallTime && b.motionTime==a.motionTime,'Idle telemetry must continue without movement.');
press(f,'StartResume');pause(.6);
press(f,'EStop');a=telemetry(f);pause(.5);b=telemetry(f);
assert(a.estop && b.estop && ~b.beltMoving,'E-stop must latch and stop belt.');
assert(isequal(a.jointDeg,b.jointDeg) && isequal(a.productPosMM,b.productPosMM) && a.motionTime==b.motionTime,'Motion changed under E-stop.');
assert(b.wallTime>a.wallTime,'Telemetry must continue under E-stop.');
assert(strcmp(get(findobj(f,'Tag','StartResume'),'Enable'),'off'),'Start must be locked.');
assert(strcmp(get(findobj(f,'Tag','ResetCell'),'Enable'),'off'),'Reset cell must be locked.');
press(f,'StartResume');press(f,'ResetCell');pause(.15);c=telemetry(f);
assert(c.estop && c.motionTime==b.motionTime,'Guard failed for direct callbacks.');
press(f,'SafetyReset');pause(.3);c=telemetry(f);
assert(~c.estop && c.paused && c.motionTime==b.motionTime,'Safety reset must not restart motion.');
press(f,'StartResume');pause(.4);d=telemetry(f);
assert(d.motionTime>c.motionTime,'Explicit resume did not restart motion.');
press(f,'Pause');pause(.15);a=telemetry(f);pause(.25);b=telemetry(f);
assert(a.motionTime==b.motionTime && b.wallTime>a.wallTime,'Pause must hold motion and continue sampling.');
press(f,'ResetCell');pause(.15);
m=findobj(f,'Tag','Mode');set(m,'Value',2);cb=get(m,'Callback');feval(cb,m,[]);
press(f,'EStop');pause(.15);b=telemetry(f);assert(b.estop && b.mode==2,'Manual E-stop failed.');
sl=findobj(f,'Style','slider');assert(all(strcmp(get(sl,'Enable'),'off')),'Manual controls must be locked.');
press(f,'SafetyReset');pause(.15);b=telemetry(f);assert(~b.estop && ~b.running && ~b.manualMotion,'Idle safety reset must not start motion.');
fprintf('PASS: idle sampling, Auto feed E-stop, latch, safety reset, explicit resume, pause, manual lock.\n');
end
function t=telemetry(f),t=getappdata(f,'RobotTelemetry');assert(isstruct(t),'No live telemetry.');end
function press(f,tag),h=findobj(f,'Tag',tag);assert(isscalar(h),'Button missing.');cb=get(h,'Callback');feval(cb,h,[]);end
function closeTest(f),if isgraphics(f),close(f);end;end
