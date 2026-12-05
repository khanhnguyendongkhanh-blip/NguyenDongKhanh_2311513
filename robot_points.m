function P = robot_points()
% ROBOT_POINTS - External point data for V3.1 sorting and teaching simulation.
% EDIT HERE: coordinates below are in millimeters, relative to RF0.
% Returned position fields use meters to match main.m. No extra toolbox.
% Orientation is fixed: TCP +Z points down, +X parallel to base +X.

% 1. Fixed points [X; Y; Z] in mm.
Home_mm = [430; 0; 430];
Pick_mm = [460; -240; 160];
ApproachPick_mm = Pick_mm + [0; 0; 200];

% 2. Tray centers [X Y] in mm; rows A, B, C.
Centers_mm = [400 200;
              180 400;
              400 420];

% 3. Slot offsets [dX dY] in mm; rows 1 to 9 (3 x 3 tray).
Slots_mm = [-60 -60;   0 -60;  60 -60;
            -60   0;   0   0;  60   0;
            -60  60;   0  60;  60  60];
PlaceZ_mm = 150;
ApproachPlaceHeight_mm = 210;

% 4. All 27 place points and their approaches.
% Index: (:, slot number, tray number [1=A, 2=B, 3=C]).
P.home = Home_mm / 1000;
P.pick = Pick_mm / 1000;
P.approachPick = ApproachPick_mm / 1000;
P.centers = Centers_mm / 1000;
P.slots = Slots_mm / 1000;
P.Rdown = diag([1 -1 -1]);
P.place = zeros(3,9,3);
P.approachPlace = zeros(3,9,3);

% Table of 57 named TCP points in mm, for inspection/export.
names = {'HOME'; 'PICK'; 'APPROACH_PICK'};
xyz = [Home_mm Pick_mm ApproachPick_mm]';
for k = 1:3
    for n = 1:9
        b = [Centers_mm(k,:)' + Slots_mm(n,:)'; PlaceZ_mm];
        bh = b + [0;0;ApproachPlaceHeight_mm];
        P.place(:,n,k) = b / 1000;
        P.approachPlace(:,n,k) = bh / 1000;
        names(end+1:end+2,1) = {sprintf('PLACE_%c%d','A'+k-1,n); ...
                               sprintf('APPROACH_%c%d','A'+k-1,n)};
        xyz(end+1:end+2,:) = [b bh]';
    end
end
P.pointTable = table(names,xyz(:,1),xyz(:,2),xyz(:,3), ...
    'VariableNames',{'Point','X_mm','Y_mm','Z_mm'});

% In Command Window: robot_points (no output) displays all 57 points.
% To export: P=robot_points(); writetable(P.pointTable,'robot_points.csv');
if nargout == 0
    disp(P.pointTable);
end
end
