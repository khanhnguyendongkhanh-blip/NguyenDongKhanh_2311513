function test_rf
% Desktop MATLAB integration test: RF display must agree with standard DH.
assert(isempty(findall(groot,'Type','figure','Tag','Robot6RPro')),'Close existing simulation first.');
main;
f=findall(groot,'Type','figure','Tag','Robot6RPro');
assert(isscalar(f)); cleanup=onCleanup(@()close(f)); %#ok<NASGU>
pause(.3);
t=getappdata(f,'RobotTelemetry');T=t.rfTransforms;
assert(isequal(size(T),[4 4 7]));assert(norm(T(:,:,1)-eye(4),'fro')<1e-10);
assert(norm(T(1:3,4,5)-T(1:3,4,6))<1e-10,'RF4/RF5 origin mismatch.');
for i=0:6
    R=T(1:3,1:3,i+1);assert(norm(R'*R-eye(3),'fro')<1e-10);assert(abs(det(R)-1)<1e-10);
    for j=1:3
        xyz='XYZ';h=findobj(f,'Tag',sprintf('RF%d_axis_%c',i,xyz(j)));assert(isscalar(h));
        p=[h.XData;h.YData;h.ZData];d=[h.UData;h.VData;h.WData];
        assert(norm(p-T(1:3,4,i+1))<1e-10);assert(norm(d/norm(d)-R(:,j))<1e-10);
    end
end
select(f,'RFSelect',6); % RF4
h=findobj(f,'Tag','RF4_axis_X');assert(strcmp(h.Visible,'on'));
assert(strcmp(get(findobj(f,'Tag','RF5_axis_X'),'Visible'),'off'));
select(f,'RFLength',3);assert(abs(norm([h.UData h.VData h.WData])-.15)<1e-10);
select(f,'RFVisible',0);assert(strcmp(h.Visible,'off'));
select(f,'RFVisible',1);assert(strcmp(h.Visible,'on'));
press(f,'RFInspector');g=findall(groot,'Type','figure','Tag','RFInspectorFigure');assert(isscalar(g));
select(g,'RFDetailSelect',7);pause(.2);
t=getappdata(f,'RobotTelemetry');m=findobj(g,'Tag','RFRotationMatrix');assert(norm(m.Data-t.rfTransforms(1:3,1:3,7),'fro')<2e-5);
press(f,'StartResume');pause(.4);press(f,'EStop');a=getappdata(f,'RobotTelemetry');pause(.4);b=getappdata(f,'RobotTelemetry');
assert(b.estop&&b.wallTime>a.wallTime&&isequal(a.rfTransforms,b.rfTransforms),'E-stop frame hold or telemetry failed.');
assert(norm(m.Data-b.rfTransforms(1:3,1:3,7),'fro')<2e-5);
fprintf('PASS: RF origins, directions, orthonormality, display selection, scale, inspector, E-stop hold.\n');
end
function select(f,tag,v),h=findobj(f,'Tag',tag);assert(isscalar(h));set(h,'Value',v);cb=get(h,'Callback');feval(cb,h,[]);end
function press(f,tag),h=findobj(f,'Tag',tag);assert(isscalar(h));cb=get(h,'Callback');feval(cb,h,[]);end
