function test_no_charts
% Optional MATLAB desktop smoke test: only the 3D axes on the main window.
main;
f=findobj('Type','figure','Tag','Robot6RPro');
assert(isscalar(f),'Close other simulator windows before testing.');
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
pause(.5);
ax=findall(f,'Type','axes');
assert(numel(ax)==1,'Main window must have only one 3D axes.');
assert(ax.Position(4)>.7,'3D workspace must be enlarged.');
a=getappdata(f,'RobotTelemetry');
pause(.3);
b=getappdata(f,'RobotTelemetry');
assert(b.wallTime>a.wallTime,'Live telemetry must continue without charts.');
assert(numel(b.jointDeg)==6 && numel(b.tcpMM)==3);
disp('PASS: no chart axes, enlarged workspace, live telemetry active.');
end
