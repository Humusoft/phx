function XYZ  = computeFieldArrows(grid, pos, charge, count, seg, segLen)
%phx.internal.computeFieldArrows Trace field-line arrow polylines from a charge configuration
% grid: 3xN array of the start points of the arrows
% pos: 3xM array of the charge positions
% charge: 1xM row of the charges
% count: number of arrows, drawn from the first count columns of grid
% seg: points per arrow (at least 3), the field-line polyline plus one
%    point of its head
% segLen: length of one segment of the polyline
% XYZ: 3 x count*seg array of the arrow points, arrow after arrow
%
% The MEX build of this function is used where it exists; this file is
% the fallback with the same results.

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

    XYZ = zeros(3, count*seg);
    si = 1;
    F = zeros(3, 1);
    
    for h = 1:count
        point = grid(:, h);
        XYZ(:, si) = point;
        for m = 1:(seg - 2)
            dp = pos - point;
            l = sqrt(sum(dp.^2));
            l = l.*l.*l;
            F = sum(dp.*charge./l, 2);
            Flen = sqrt(F(1)*F(1) + F(2)*F(2) + F(3)*F(3));
            F = segLen*F./Flen;
            point = point + F;
            si = si + 1;
            XYZ(:, si) = point;
        end
        arr = [-F(2); F(1); F(3)];
        XYZ(:, si + 1) = XYZ(:, si - 1) + 0.25*arr;
        si = si + 2;
    end

end