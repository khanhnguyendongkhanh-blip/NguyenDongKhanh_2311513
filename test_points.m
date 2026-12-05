function test_points
% Verify the external point file, table and CSV for the default configuration.
P=robot_points(); assert(height(P.pointTable)==57);
assert(isequal(size(P.place),[3 9 3])&&isequal(size(P.approachPlace),[3 9 3]));
assert(numel(unique(P.pointTable.Point))==57);
assert(norm(P.approachPick-P.pick-[0;0;.2])<1e-10);
for k=1:3
    for n=1:9
        b=P.place(:,n,k);bh=P.approachPlace(:,n,k);
        assert(norm(b(1:2)-P.centers(k,:)'-P.slots(n,:)')<1e-10);
        assert(norm(bh-b-[0;0;.21])<1e-10);
        i=4+2*((k-1)*9+n-1);
        assert(norm(table2array(P.pointTable(i,2:4))'-1000*b)<1e-8);
        assert(norm(table2array(P.pointTable(i+1,2:4))'-1000*bh)<1e-8);
    end
end
fprintf('PASS: 57 points and external library consistency.\n');
end
