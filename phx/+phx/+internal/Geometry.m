classdef Geometry
%phx.internal.Geometry Geometry library of PHX

%   Copyright 1998-2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

    methods (Static)
        function [Mass, I0, Icm, cm] = meshMass(vertices, faces, rho)
        %meshMass Mass and inertia tensor of a closed triangle mesh.
        %
        %   [Mass, I0] = meshMass(vertices, faces, rho) integrates the solid
        %   bounded by the mesh at density rho; I0 is the inertia tensor about
        %   the origin of the vertex coordinates. With rho = 1, Mass is the
        %   volume.
        %
        %   [Mass, I0, Icm, cm] = meshMass(___) also returns the center of
        %   mass cm (1x3) and the inertia tensor Icm about it.

            a = vertices(faces(:, 1), :);
            b = vertices(faces(:, 2), :);
            c = vertices(faces(:, 3), :);

            % Signed volume of each tetrahedron
            sv = dot(a, cross(b, c, 2), 2) / 6;
            Mass  = abs(sum(sv)) * rho;

            % Center of mass: weighted average of the centers of the tetrahedra
            cm = sum(((a + b + c) / 4) .* sv, 1) / sum(sv);

            % Matrix quadratic moments: sum_k sv(k) * A_k' * M * A_k
            %   where A_k = [a(k, :); b(k, :); c(k, :)]  and  M = ones(3) + eye(3)
            M = ones(3) + eye(3);   % weight matrix
            S = zeros(3);
            for k = 1:size(faces, 1)
                A  = [a(k, :); b(k, :); c(k, :)];
                S  = S + sv(k) * (A' * M * A);
            end
            S = sign(sum(sv)) * S / 20;

            % Inertia tensor at the origin: I0_ij = rho*(trace(S)*delta_ij - S_ij)
            I0 = rho * (trace(S) * eye(3) - S);

            % Shift to the center of mass using Steiner's theorem
            Icm = I0 - Mass * (dot(cm, cm) * eye(3) - cm' * cm);
        end

        function [points, dV] = voxelize(vertices, faces, resolution)
        %voxelize Deterministic interior sampling of a closed triangle mesh.
        %
        %   [points, dV] = voxelize(vertices, faces, resolution) covers the
        %   axis-aligned bounding box of the mesh with a regular grid of
        %   resolution^3 cell centers and keeps the points lying inside the
        %   mesh. points is an Nx3 matrix of interior points and dV is the
        %   volume represented by each of them (total mesh volume divided
        %   by the number of interior points), so N*dV equals the exact
        %   signed-tetrahedron volume of the mesh. The grid depends only on
        %   the mesh and the resolution, so the result is fully reproducible.

            [bmin, bmax] = bounds(vertices);
            span = bmax - bmin;
            if any(span <= 0)
                points = zeros(0, 3);
                dV = 0;
                return
            end

            % Cell centers of a resolution^3 grid over the bounding box
            cellSize = span/resolution;
            x = bmin(1) + ((1:resolution) - 0.5)*cellSize(1);
            y = bmin(2) + ((1:resolution) - 0.5)*cellSize(2);
            z = bmin(3) + ((1:resolution) - 0.5)*cellSize(3);
            [gx, gy, gz] = ndgrid(x, y, z);
            grid = [gx(:) gy(:) gz(:)];

            inside = phx.internal.Geometry.pointsInMesh(grid, vertices, faces);
            points = grid(inside, :);

            volume = phx.internal.Geometry.meshMass(vertices, faces, 1);
            dV = volume/max(size(points, 1), 1);
        end

        function inside = pointsInMesh(points, vertices, faces)
        %pointsInMesh Inside test of points against a closed triangle mesh.
        %
        %   inside = pointsInMesh(points, vertices, faces) returns a logical
        %   column marking the points (Nx3) that lie inside the mesh. A ray
        %   is cast from every point in a fixed skewed direction and the
        %   crossing parity is counted (Moller-Trumbore), so non-convex
        %   meshes work too. Open meshes give undefined results.

            % Fixed non-axis-aligned direction avoids grazing axis-aligned
            % edges and keeps the test deterministic
            dir = [0.2810846 0.5389028 0.7940817];
            dir = dir/norm(dir);

            v0 = vertices(faces(:, 1), :);
            e1 = vertices(faces(:, 2), :) - v0;
            e2 = vertices(faces(:, 3), :) - v0;

            count = zeros(size(points, 1), 1);
            for k = 1:size(faces, 1)
                h = cross(dir, e2(k, :));
                det = e1(k, :)*h';
                if abs(det) < 1e-12
                    continue % ray parallel to the triangle
                end
                s = points - v0(k, :);
                u = (s*h')/det;
                q = [s(:, 2)*e1(k, 3) - s(:, 3)*e1(k, 2), ...
                     s(:, 3)*e1(k, 1) - s(:, 1)*e1(k, 3), ...
                     s(:, 1)*e1(k, 2) - s(:, 2)*e1(k, 1)];
                v = (q*dir')/det;
                t = (q*e2(k, :)')/det;
                count = count + (u >= 0 & v >= 0 & u + v <= 1 & t > 0);
            end
            inside = mod(count, 2) == 1;
        end

        function [V, N] = switchZAxis(axis, V, N)
            switch axis
                case "x"
                    V = circshift(V, [0 1]);
                    if nargin == 3
                        N = circshift(N, [0 1]);
                    end
                case "y"
                    V = circshift(V, [0 2]);
                    if nargin == 3
                        N = circshift(N, [0 2]);
                    end
            end
        end

        function [V, N, F, T] = triBox(Size)
            % Vertices
            V = repmat(([0 0 0; 1 0 0; 1 1 0; 0 1 0; 0 0 1; 1 0 1; 1 1 1; 0 1 1] - 0.5).*Size, [3, 1]);

            % Normal vectors
            N = [0 0 -1; 0 0 -1; 0 0 -1; 0 0 -1; 0 0 1; 0 0 1; 0 0 1; 0 0 1;...
                -1 0 0; 1 0 0; 1 0 0; -1 0 0; -1 0 0; 1 0 0; 1 0 0; -1 0 0;...
                0 -1 0; 0 -1 0; 0 1 0; 0 1 0; 0 -1 0; 0 -1 0; 0 1 0; 0 1 0];

            % Texture coordinates
            T = [0 0; 1 0; 1 1; 0 1; 0 1; 1 1; 1 0; 0 0;...  % bottom/top
                1 1; 0 1; 1 1; 0 1; 1 0; 0 0; 1 0; 0 0;...  % right/left
                0 1; 1 1; 0 1; 1 1; 0 0; 1 0; 0 0; 1 0];    % front/back

            % Face indices
            %    bottom         front                right               back                 left               top
            F = [1 3 4; 1 2 3;  17 21 22; 22 18 17;  10 14 11; 11 14 15;  19 23 20; 20 23 24;  12 16 9; 9 16 13;  5 8 6; 6 8 7];
        end

        function [V, N, F] = quadBox(Size)
            V = ([0 0 0; 1 0 0; 1 1 0; 0 1 0; 0 0 1; 1 0 1; 1 1 1; 0 1 1] -0.5).*Size;
            F = [6 2 1 5; 6 7 3 2; 7 8 4 3; 8 5 1 4; 1 2 3 4; 8 7 6 5];
            N = [0 -1 0; 1 0 0; 0 1 0; -1 0 0; 0 0 -1; 0 0 1];
        end

        function [V, N, F] = icosphere(Subdivision)
            % Basic geometry
            fi = (1 + sqrt(5))/2;
            V = [0 +1 +fi; 0 +1 -fi; 0 -1 +fi; 0 -1 -fi];
            V = [V; circshift(V, [0 -1]); circshift(V, [0 -2])];

            % Faces
            F = [1 9 3; 9 6 3; 6 8 3; 8 10 3; 10 1 3; ...
                 7 2 5; 5 2 11; 11 2 4; 4 2 12; 12 2 7; ...
                 1 7 5; 5 9 1; 9 5 11; 11 6 9; 6 11 4; ...
                 4 8 6; 8 4 12; 12 10 8; 10 12 7; 7 1 10];

            % Subdivision
            for j = 2:Subdivision
                N = length(F);
                F2 = zeros(4*N, 3);
                V2 = zeros(3*N, 3);
                off = length(V);
                for i = 1:N
                    f1 = F(i, :);
                    v1 = V(f1, :);
                    v2 = [v1(1, :) + v1(2, :); v1(2, :) + v1(3, :); v1(1, :) + v1(3, :)]./2;
                    id = (i*3 - 2):i*3;
                    V2(id, :) = v2;
                    k = off + i*3;
                    f12 = [f1 (k - 2):k];
                    f2 = [f12(1) f12(4) f12(6); f12(4) f12(2) f12(5); f12(6) f12(5) f12(3); f12(6) f12(4) f12(5)];
                    id = (i*4 - 3):i*4;
                    F2(id, :) = f2;
                end
                F = F2;
                V = [V; V2];
            end

            % Projection onto the unit sphere
            V = V./sqrt(sum(V.^2, 2));
            N = V;
        end

        function [V, F] = geodesicSphere(Frequency)
            % Unit sphere of the regular icosahedron with each edge cut into
            % Frequency parts and each face into Frequency^2 triangles,
            % projected on the sphere; the vertices are shared and the faces
            % counterclockwise seen from outside
            fi = (1 + sqrt(5))/2;
            C = [0 +1 +fi; 0 +1 -fi; 0 -1 +fi; 0 -1 -fi];
            C = [C; circshift(C, [0 -1]); circshift(C, [0 -2])];
            T = [1 9 3; 9 6 3; 6 8 3; 8 10 3; 10 1 3; ...
                 7 2 5; 5 2 11; 11 2 4; 4 2 12; 12 2 7; ...
                 1 7 5; 5 9 1; 9 5 11; 11 6 9; 6 11 4; ...
                 4 8 6; 8 4 12; 12 10 8; 10 12 7; 7 1 10];

            % Grid of one face, point (i, j) at A + i/n*(B - A) + j/n*(C - A),
            % and its triangles pointing up and down, wound as the face
            n = Frequency;
            [i, j] = ndgrid(0:n);
            in = i + j <= n;
            id = zeros(n + 1);
            id(in) = 1:nnz(in);
            i = i(in);
            j = j(in);
            [a, b] = ndgrid(0:n - 1);
            up = a + b <= n - 1;
            down = a + b <= n - 2;
            at = @(p, q) reshape(id(sub2ind([n + 1, n + 1], p + 1, q + 1)), [], 1);
            G = [at(a(up), b(up)) at(a(up) + 1, b(up)) at(a(up), b(up) + 1); ...
                at(a(down) + 1, b(down)) at(a(down) + 1, b(down) + 1) at(a(down), b(down) + 1)];

            % Each face of the icosahedron turned outwards and filled with
            % the grid; the vertices on its edges are merged afterwards
            m = numel(i);
            g = size(G, 1);
            V = zeros(20*m, 3);
            F = zeros(20*g, 3);
            for k = 1:20
                P = C(T(k, :), :);
                if dot(cross(P(2, :) - P(1, :), P(3, :) - P(1, :)), sum(P, 1)) < 0
                    P = P([1 3 2], :);
                end
                V((k - 1)*m + (1:m), :) = P(1, :) + i/n.*(P(2, :) - P(1, :)) + j/n.*(P(3, :) - P(1, :));
                F((k - 1)*g + (1:g), :) = (k - 1)*m + G;
            end
            [V, ~, map] = uniquetol(V, 1e-9, "ByRows", true);
            F = map(F);
            V = V./sqrt(sum(V.^2, 2));
        end

        function H = gridHexes(n)
            % Corner indices of the cells of a grid of n(1) x n(2) x n(3)
            % cells whose points are numbered with the first axis fastest;
            % the corners of a cell are numbered as the bits of their steps
            % along the three axes, plus 1
            [i, j, k] = ndgrid(1:n(1), 1:n(2), 1:n(3));
            first = sub2ind(n + 1, i(:), j(:), k(:));
            dy = n(1) + 1;
            dz = dy*(n(2) + 1);
            H = first + [0, 1, dy, 1 + dy, dz, 1 + dz, dy + dz, 1 + dy + dz];
        end

        function T = hexTetrahedra(H)
            % Six tetrahedra of each hexahedron (rows of H, corners numbered
            % as gridHexes does) around its diagonal from corner 1 to corner
            % 8, of positive volume when the axes of the numbering are
            % right-handed. Every face is cut along the diagonal from its
            % lowest to its highest corner, so neighbors numbered along the
            % same directions share their face diagonals.
            split = [1 2 4 8; 1 6 2 8; 1 4 3 8; 1 3 7 8; 1 5 6 8; 1 7 5 8];
            T = reshape(H(:, split), [], 4);
        end

        function [V, T, ends] = quadraticTetrahedra(V, T)
            % Kx10 quadratic tetrahedra of Kx4 ones: a vertex in the middle
            % of each edge, appended to V, the corners first and then the
            % edges 12 23 13 14 24 34; ends lists the corners of the edges in
            % the order of the appended vertices
            ends = sort([reshape(T(:, [1 2 1 1 2 3]), [], 1) reshape(T(:, [2 3 3 4 4 4]), [], 1)], 2);
            [ends, ~, j] = unique(ends, "rows");
            T = [T size(V, 1) + reshape(j, [], 6)];
            V = [V; (V(ends(:, 1), :) + V(ends(:, 2), :))/2];
        end

        function [T, flipped] = orientTetrahedra(V, T)
            % Tetrahedra (Kx4) turned to a positive volume; those with a
            % corner twice, or without volume (below 1e-12 of the largest),
            % dropped. flipped marks the kept ones that had to be turned.
            sorted = sort(T, 2);
            e = V(T(:, 1), :);
            volume = dot(cross(V(T(:, 2), :) - e, V(T(:, 3), :) - e, 2), V(T(:, 4), :) - e, 2);
            keep = all(diff(sorted, 1, 2) > 0, 2) & abs(volume) > 1e-12*max(abs(volume));
            T = T(keep, :);
            flipped = volume(keep) < 0;
            T(flipped, [2 3]) = T(flipped, [3 2]);
        end

        function [V, T, on, ends] = quadraticSurface(V, T, onSurface)
            % Kx10 quadratic tetrahedra of Kx4 ones (quadraticTetrahedra),
            % and the vertices in the middles of the edges on the surface,
            % for the caller to move onto a curved one: their indices (on)
            % and the corners at the ends of each such edge (rows of ends).
            % onSurface (one logical per corner) narrows them to the edges
            % with both ends marked.
            F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
            [faces, ~, k] = unique(F, "rows");
            outer = faces(accumarray(k, 1) == 1, :);
            surface = unique(sort([outer(:, [1 2]); outer(:, [2 3]); outer(:, [1 3])], 2), "rows");
            if nargin > 2
                surface = surface(all(onSurface(surface), 2), :);
            end
            corners = size(V, 1);
            [V, T, ends] = phx.internal.Geometry.quadraticTetrahedra(V, T);
            k = find(ismember(ends, surface, "rows"));
            on = corners + k;
            ends = ends(k, :);
        end

        function [C, distance] = closestOnPolyline(polyline, Q)
            % Closest points C on a polyline (Mx2; repeat its first point
            % to close it) to the points Q (Nx2), and their distances
            C = Q;
            distance = inf(size(Q, 1), 1);
            for k = 1:size(polyline, 1) - 1
                a = polyline(k, :);
                e = polyline(k + 1, :) - a;
                if ~any(e)
                    continue
                end
                along = max(0, min(1, ((Q - a)*e')/sum(e.^2)));
                c = a + along.*e;
                d = vecnorm(Q - c, 2, 2);
                closer = d < distance;
                distance(closer) = d(closer);
                C(closer, :) = c(closer, :);
            end
        end

        function [nc, m, a] = cubedDivisions(n)
            % Division of an O-grid (cubedBall, cubedHalfBall,
            % cubedCylinder) with about n cells across the diameter: nc
            % cells along the side of the core, half of them, m layers in
            % each block around it, a quarter, and a core of half side a =
            % 0.4 of the radius, which keeps the tetrahedra at its corners
            % least distorted (a smallest mean ratio of about 0.38; a core of
            % 0.5 drops it to 0.18-0.27)
            nc = max(1, round(n/2));
            m = max(1, round((n - nc)/2));
            a = 0.4;
        end

        function volume = tetrahedraVolumes(V, T)
            % Volumes of Kx4 tetrahedra, or of Kx10 quadratic ones (corners,
            % then the edges 12 23 13 14 24 34) whose edges may be curved,
            % integrated exactly by a rule of degree 3; positive whatever
            % the order of the corners
            if size(T, 2) == 4
                a = V(T(:, 1), :);
                volume = abs(dot(cross(V(T(:, 2), :) - a, V(T(:, 3), :) - a, 2), V(T(:, 4), :) - a, 2))/6;
                return
            end
            points = [1/4 1/4 1/4; 1/6 1/6 1/6; 1/2 1/6 1/6; 1/6 1/2 1/6; 1/6 1/6 1/2];
            weights = [-2/15 3/40 3/40 3/40 3/40];
            pairs = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
            dL = [-1 -1 -1; eye(3)];
            volume = zeros(size(T, 1), 1);
            for p = 1:5
                % Derivatives of the ten shape functions at the point
                L = [1 - sum(points(p, :)), points(p, :)];
                dN = zeros(10, 3);
                for c = 1:4
                    dN(c, :) = (4*L(c) - 1)*dL(c, :);
                end
                for e = 1:6
                    dN(4 + e, :) = 4*(L(pairs(e, 2))*dL(pairs(e, 1), :) + L(pairs(e, 1))*dL(pairs(e, 2), :));
                end
                J = zeros(size(T, 1), 3, 3);
                for n = 1:10
                    J = J + V(T(:, n), :).*reshape(dN(n, :), 1, 1, 3);
                end
                d = J(:, 1, 1).*(J(:, 2, 2).*J(:, 3, 3) - J(:, 2, 3).*J(:, 3, 2)) ...
                    - J(:, 1, 2).*(J(:, 2, 1).*J(:, 3, 3) - J(:, 2, 3).*J(:, 3, 1)) ...
                    + J(:, 1, 3).*(J(:, 2, 1).*J(:, 3, 2) - J(:, 2, 2).*J(:, 3, 1));
                volume = volume + weights(p)*d;
            end
            volume = abs(volume);
        end

        function [V, T] = cubedCylinder(nc, m, nz, a, radii)
            % Cylinder of unit radius and unit height along z, centered at the
            % origin, filled with tetrahedra: the disk of the equator of
            % cubedBall (a square core of half side a with nc cells along
            % each side, and four blocks of m layers of cells between its
            % sides and the circle, whose points are spaced at equal angles)
            % stacked in nz layers. The cells are split by hexTetrahedra; in
            % each block the direction along the side follows its global
            % axis, the second one z and the third points outwards, so the
            % faces of all neighboring cells match. The tetrahedra are
            % turned to a positive volume.
            %
            % With radii = [r1 r2] the radius changes linearly from r1 at
            % the bottom to r2 at the top: a truncated cone, or a sharp one
            % when a radius is 0. The end layer of a sharp cone collapses
            % into its apex, where the tetrahedra left without volume are
            % dropped; each of its cells keeps two, a pyramid.
            arguments
                nc
                m
                nz
                a
                radii (1, 2) double = [1 1]
            end
            g = linspace(-1, 1, nc + 1);
            h = linspace(-0.5, 0.5, nz + 1);
            [x, y, z] = ndgrid(g, g, h);
            P = cell(1, 5);
            H = cell(1, 5);
            P{1} = [a*x(:) a*y(:) z(:)];
            H{1} = phx.internal.Geometry.gridHexes([nc nc nz]);

            % Blocks on the sides +-x and +-y: the normal axis, then the one
            % along the side
            [u, v, w] = ndgrid(g, h, linspace(0, 1, m + 1));
            hexes = phx.internal.Geometry.gridHexes([nc nz m]);
            order = [1 2; 2 1];
            offset = size(P{1}, 1);
            b = 1;
            for k = 1:2
                for side = [-1 1]
                    inner = zeros(numel(u), 2);
                    inner(:, order(k, :)) = [repmat(side, numel(u), 1) u(:)];
                    outer = zeros(numel(u), 2);
                    outer(:, order(k, :)) = [repmat(side, numel(u), 1) tan(pi/4*u(:))];
                    outer = outer./sqrt(sum(outer.^2, 2));
                    b = b + 1;
                    P{b} = [(1 - w(:)).*a.*inner + w(:).*outer, v(:)];
                    H{b} = offset + hexes;
                    offset = offset + numel(u);
                end
            end
            V = vertcat(P{:});
            V(:, 1:2) = V(:, 1:2).*(radii(1) + (radii(2) - radii(1))*(V(:, 3) + 0.5));
            T = phx.internal.Geometry.hexTetrahedra(vertcat(H{:}));

            % Merge the points that the core and the blocks share, and the
            % end layer of a sharp cone into one point; drop the tetrahedra
            % that lost a corner by that
            [V, ~, map] = uniquetol(V, 1e-12, "ByRows", true, "DataScale", 1);
            T = phx.internal.Geometry.orientTetrahedra(V, map(T));
        end

        function [V, F] = ringSurface(profile, spacing)
            % Closed triangle mesh of the surface of revolution about z of
            % a profile of [r z] points, from the axis back to the axis, or a
            % closed loop (its last point the first) for a hollow solid,
            % counterclockwise in the (r, z) plane, so that the solid lies
            % on its left; its vertices spaced about evenly. Each segment of
            % the profile is cut into parts about spacing(1) long, each point
            % becomes a ring of vertices about spacing(end) apart (a point on
            % the axis a single vertex), and neighboring rings are joined by
            % a band of triangles, counterclockwise seen from outside.
            along = spacing(1);
            around = spacing(end);

            % The profile cut into parts; a part point too near the axis for
            % a ring of three vertices is left out, so that the vertices do
            % not crowd towards an apex
            points = profile(1, :);
            for k = 2:size(profile, 1)
                parts = max(1, round(norm(profile(k, :) - profile(k - 1, :))/along));
                t = (1:parts)'/parts;
                part = profile(k - 1, :) + t.*(profile(k, :) - profile(k - 1, :));
                inner = (1:parts)' < parts & round(2*pi*part(:, 1)/around) < 3;
                points = [points; part(~inner, :)]; %#ok<AGROW>
            end

            % Neighboring points, the last one joined to the first in a
            % closed loop, but not two points on the axis
            n = numel(points(:, 1));
            pairs = [(1:n - 1)' (2:n)'];
            if norm(points(end, :) - points(1, :)) <= 1e-12*max(abs(profile(:)))
                n = n - 1;
                points(end, :) = [];
                pairs(end, 2) = 1;
            end
            onAxis = points(:, 1) < 1e-12*max(profile(:, 1));
            pairs(all(onAxis(pairs), 2), :) = [];

            % A ring of vertices for each point, turned by half a step on
            % every other ring
            % (vertices and triangles gathered in cells and concatenated
            % once, as growing them row by row is quadratic)
            rings = cell(n, 1);
            angles = cell(n, 1);
            ringV = cell(n, 1);
            nV = 0;
            for k = 1:n
                r = points(k, 1);
                if onAxis(k)
                    a = 0;
                else
                    c = max(3, round(2*pi*r/around));
                    a = 2*pi*((0:c - 1)' + mod(k, 2)/2)/c;
                end
                rings{k} = nV + (1:numel(a))';
                angles{k} = a;
                ringV{k} = [r*cos(a) r*sin(a) repmat(points(k, 2), numel(a), 1)];
                nV = nV + numel(a);
            end
            V = vertcat(zeros(0, 3), ringV{:});

            % Bands between neighboring rings, merged by angle
            bands = cell(size(pairs, 1), 1);
            for p = 1:size(pairs, 1)
                A = rings{pairs(p, 1)};
                B = rings{pairs(p, 2)};
                if isscalar(A) || isscalar(B)
                    % A fan to a vertex on the axis
                    ring = A;
                    tip = B;
                    if isscalar(A)
                        ring = B;
                        tip = A;
                    end
                    bands{p} = [ring circshift(ring, -1) repmat(tip, numel(ring), 1)];
                    continue
                end
                a = angles{pairs(p, 1)};
                b = angles{pairs(p, 2)};
                [~, j0] = min(abs(angle(exp(1i*(b - a(1))))));
                order = mod(j0 - 1 + (0:numel(b))', numel(b)) + 1;
                bu = unwrap(b(order));
                bu = bu - 2*pi*round((bu(1) - a(1))/(2*pi));
                au = [a; a(1) + 2*pi];
                ia = [A; A(1)];
                ib = B(order);
                % Each triangle advances one of the rings by a vertex
                band = zeros(numel(au) + numel(bu) - 2, 3);
                i = 1;
                j = 1;
                for t = 1:size(band, 1)
                    if j == numel(bu) || (i < numel(au) && au(i + 1) <= bu(j + 1))
                        band(t, :) = [ia(i) ia(i + 1) ib(j)];
                        i = i + 1;
                    else
                        band(t, :) = [ia(i) ib(j + 1) ib(j)];
                        j = j + 1;
                    end
                end
                bands{p} = band;
            end
            F = vertcat(zeros(0, 3), bands{:});

            % Each triangle turned to face away from the solid: the outward
            % normal of its profile segment is the tangent turned clockwise
            segment = zeros(size(F, 1), 1);
            count = 0;
            for p = 1:size(pairs, 1)
                A = rings{pairs(p, 1)};
                B = rings{pairs(p, 2)};
                m = numel(A) + numel(B);
                if isscalar(A) || isscalar(B)
                    m = max(numel(A), numel(B));
                end
                segment(count + (1:m)) = p;
                count = count + m;
            end
            tangent = points(pairs(segment, 2), :) - points(pairs(segment, 1), :);
            C = (V(F(:, 1), :) + V(F(:, 2), :) + V(F(:, 3), :))/3;
            radial = C(:, 1:2)./max(sqrt(sum(C(:, 1:2).^2, 2)), eps);
            outward = [tangent(:, 2).*radial, -tangent(:, 1)];
            normal = cross(V(F(:, 2), :) - V(F(:, 1), :), V(F(:, 3), :) - V(F(:, 1), :), 2);
            inward = dot(normal, outward, 2) < 0;
            F(inward, [2 3]) = F(inward, [3 2]);
        end

        function [V, T] = polarTube(nr, nt, nz, bore, thickness, height)
            % Tube wall along z, centered at the origin, filled with
            % tetrahedra: a polar grid of nr cells across the wall, nt around
            % it and nz along it. The bore radius changes linearly from
            % bore(1) at the bottom to bore(2) at the top, the wall keeps its
            % thickness. The cells are split by hexTetrahedra with the
            % directions around, along and outwards, the same in every cell,
            % so neighbors share their face diagonals across the seam too. A
            % bore closed at an end (radius 0) collapses its inner edge there
            % onto the axis, where the tetrahedra left without volume are
            % dropped. The tetrahedra are turned to a positive volume.
            [i, j, k] = ndgrid(0:nt - 1, 0:nz, 0:nr);
            angle = 2*pi*i(:)/nt;
            z = height*(j(:)/nz - 0.5);
            r = bore(1) + (bore(2) - bore(1))*(z/height + 0.5) + thickness*k(:)/nr;
            V = [r.*cos(angle) r.*sin(angle) z];

            % Corners of each cell, numbered as the bits of their steps
            % around, along and outwards, plus 1; around wraps
            [i, j, k] = ndgrid(0:nt - 1, 0:nz - 1, 0:nr - 1);
            index = @(di, dj, dk) 1 + mod(i(:) + di, nt) + nt*((j(:) + dj) + (nz + 1)*(k(:) + dk));
            H = [index(0, 0, 0) index(1, 0, 0) index(0, 1, 0) index(1, 1, 0) ...
                index(0, 0, 1) index(1, 0, 1) index(0, 1, 1) index(1, 1, 1)];
            T = phx.internal.Geometry.hexTetrahedra(H);

            % A closed bore merges its points on the axis; the tetrahedra
            % that lost a corner by that are dropped
            [V, ~, map] = uniquetol(V, 1e-12, "ByRows", true, "DataScale", max([bore + thickness, height]));
            T = phx.internal.Geometry.orientTetrahedra(V, map(T));
        end

        function [V, T] = cubedHalfBall(nc, kc, m, a)
            % Upper half of the unit ball (z >= 0) filled with tetrahedra as
            % cubedBall fills a ball: a core of half side a, nc cells across
            % it and kc up to its top, and blocks of m layers of cells
            % reaching the sphere, four on its sides and one on its top. Its
            % flat face matches the end of cubedCylinder with the same nc, m
            % and a, so the two join into a capsule. The tetrahedra are
            % turned to a positive volume.
            g = linspace(-1, 1, nc + 1);
            up = linspace(0, 1, kc + 1);
            [x, y, z] = ndgrid(g, g, up);
            P = cell(1, 6);
            H = cell(1, 6);
            P{1} = a*[x(:) y(:) z(:)];
            H{1} = phx.internal.Geometry.gridHexes([nc nc kc]);
            offset = size(P{1}, 1);

            % Blocks on the sides +-x and +-y (along the side, then up) and
            % on the top (along x, then y); the third direction outwards
            b = 1;
            blocks = {[1 2 3], -1, up; [1 2 3], 1, up; [2 1 3], -1, up; [2 1 3], 1, up; [3 1 2], 1, g};
            for k = 1:size(blocks, 1)
                [order, side, second] = blocks{k, :};
                [u, v, w] = ndgrid(g, second, linspace(0, 1, m + 1));
                inner = zeros(numel(u), 3);
                inner(:, order) = [repmat(side, numel(u), 1) u(:) v(:)];
                outer = zeros(numel(u), 3);
                outer(:, order) = [repmat(side, numel(u), 1) tan(pi/4*u(:)) tan(pi/4*v(:))];
                outer = outer./sqrt(sum(outer.^2, 2));
                b = b + 1;
                P{b} = (1 - w(:)).*a.*inner + w(:).*outer;
                H{b} = offset + phx.internal.Geometry.gridHexes([nc numel(second) - 1 m]);
                offset = offset + numel(u);
            end
            V = vertcat(P{:});
            T = phx.internal.Geometry.hexTetrahedra(vertcat(H{:}));

            % The points the core and the blocks share merged
            [V, ~, map] = uniquetol(V, 1e-12, "ByRows", true, "DataScale", 1);
            T = phx.internal.Geometry.orientTetrahedra(V, map(T));
        end

        function [V, T] = cubedBall(nc, m, a)
            % Ball of unit radius filled with tetrahedra: a cube core of half
            % side a with nc cells along each edge, and six blocks of m
            % layers of cells between its faces and the sphere, whose
            % surface points form an equiangular cubed sphere. The cells are
            % split by hexTetrahedra; in each block the two directions along
            % the face follow the global axes and the third points outwards,
            % so the faces of all neighboring cells match. The tetrahedra
            % are turned to a positive volume.
            g = linspace(-1, 1, nc + 1);
            [x, y, z] = ndgrid(g, g, g);
            P = cell(1, 7);
            H = cell(1, 7);
            P{1} = a*[x(:) y(:) z(:)];
            H{1} = phx.internal.Geometry.gridHexes([nc nc nc]);

            % Blocks on the faces +-x, +-y, +-z: the normal axis, then the
            % two along the face
            [u, v, w] = ndgrid(g, g, linspace(0, 1, m + 1));
            hexes = phx.internal.Geometry.gridHexes([nc nc m]);
            order = [1 2 3; 2 1 3; 3 1 2];
            offset = size(P{1}, 1);
            b = 1;
            for k = 1:3
                for side = [-1 1]
                    inner = zeros(numel(u), 3);
                    inner(:, order(k, :)) = [repmat(side, numel(u), 1) u(:) v(:)];
                    outer = zeros(numel(u), 3);
                    outer(:, order(k, :)) = [repmat(side, numel(u), 1) tan(pi/4*u(:)) tan(pi/4*v(:))];
                    outer = outer./sqrt(sum(outer.^2, 2));
                    b = b + 1;
                    P{b} = (1 - w(:)).*a.*inner + w(:).*outer;
                    H{b} = offset + hexes;
                    offset = offset + numel(u);
                end
            end
            V = vertcat(P{:});
            T = phx.internal.Geometry.hexTetrahedra(vertcat(H{:}));

            % The points the core and the blocks share merged
            [V, ~, map] = uniquetol(V, 1e-12, "ByRows", true, "DataScale", 1);
            T = phx.internal.Geometry.orientTetrahedra(V, map(T));
        end

        function t = sectionThickness(loop)
            % Typical thickness of a polygon (Mx2 corners, counterclockwise,
            % closed implicitly): the median of the distances that rays sent
            % inwards from its boundary, perpendicular to it, travel before
            % they leave it. The rays start evenly along the boundary, so
            % each part counts by its length.
            E = circshift(loop, -1) - loop;
            L = vecnorm(E, 2, 2);
            A = loop(L > 0, :);
            E = E(L > 0, :);
            L = L(L > 0);
            samples = max(1, round(400*L/sum(L)));
            from = repelem((1:numel(L))', samples);
            along = cell2mat(arrayfun(@(n) ((1:n)' - 0.5)/n, samples, UniformOutput=false));
            p = A(from, :) + along.*E(from, :);
            d = [-E(from, 2) E(from, 1)]./L(from);     % left of the boundary is inside
            t = inf(numel(from), 1);
            for k = 1:numel(L)
                den = d(:, 1)*E(k, 2) - d(:, 2)*E(k, 1);
                q = A(k, :) - p;
                distance = (q(:, 1)*E(k, 2) - q(:, 2)*E(k, 1))./den;
                at = (q(:, 1).*d(:, 2) - q(:, 2).*d(:, 1))./den;
                hit = from ~= k & den ~= 0 & distance > 1e-9*L(from) & at >= 0 & at <= 1;
                t(hit) = min(t(hit), distance(hit));
            end
            t = median(t(isfinite(t)));
        end

        function [Q, corner] = resampledPolyline(points, h, closed)
            % Points about h apart along a polyline (Mx2): it is cut into
            % pieces of about h between its corners that turn by more than
            % 25 degrees, which are kept, as are the ends of an open one. A
            % closed polyline is closed implicitly, given and returned
            % without its first point repeated. corner flags the corners
            % kept among the points Q.
            scale = max(max(points) - min(points));
            if closed
                points = points(vecnorm(points - circshift(points, 1), 2, 2) > 1e-12*scale, :);
            else
                points = points([true; vecnorm(diff(points), 2, 2) > 1e-12*scale], :);
            end
            n = size(points, 1);
            a = points([n 1:n - 1], :) - points;
            b = points([2:n 1], :) - points;
            turn = pi - acos(max(-1, min(1, dot(a, b, 2)./(vecnorm(a, 2, 2).*vecnorm(b, 2, 2)))));
            corners = find(turn > deg2rad(25));
            if closed
                if isempty(corners)
                    corners = 1;
                end
                chains = numel(corners);
            else
                corners = unique([1; corners; n]);
                chains = numel(corners) - 1;
            end
            Q = cell(chains + ~closed, 1);
            corner = cell(size(Q));
            for c = 1:chains
                i0 = corners(c);
                i1 = corners(mod(c, numel(corners)) + 1);
                if i1 <= i0
                    i1 = i1 + n;
                end
                chain = points(mod((i0:i1) - 1, n) + 1, :);
                s = [0; cumsum(vecnorm(diff(chain), 2, 2))];
                pieces = max(1, round(s(end)/h));
                Q{c} = interp1(s, chain, s(end)*(0:pieces - 1)'/pieces);
                corner{c} = (1:pieces)' == 1;
            end
            if ~closed
                Q{end} = points(n, :);
                corner{end} = true;
            end
            Q = vertcat(Q{:});
            corner = vertcat(corner{:});
        end

        function [P, tri] = polygonTriangles(loop, h)
            % Triangles of about side h filling a polygon (Mx2 corners,
            % counterclockwise, closed implicitly): its boundary cut into
            % pieces of about h between the corners that turn by more than
            % 25 degrees, which are kept, a triangular lattice of points
            % inside away from the boundary, a constrained Delaunay
            % triangulation, and three Laplacian passes over the inner
            % points. Returns the points P (Nx2, the boundary ones first,
            % in order along it) and the triangles tri (Kx3).
            B = phx.internal.Geometry.resampledPolyline(loop, h, true);
            M = size(B, 1);
            C = [(1:M)' [2:M 1]'];

            % Triangular lattice inside, at least 0.55 h from the boundary
            lo = min(B);
            hi = max(B);
            [x, y] = meshgrid(lo(1):h:hi(1) + h, lo(2):h*sqrt(3)/2:hi(2) + h);
            x(2:2:end, :) = x(2:2:end, :) + h/2;
            I = [x(:) y(:)];
            I = I(inpolygon(I(:, 1), I(:, 2), B(:, 1), B(:, 2)), :);
            [~, distance] = phx.internal.Geometry.closestOnPolyline([B; B(1, :)], I);
            P = [B; I(distance > 0.55*h, :)];

            % Smoothing: each inner point to the mean of its neighbors,
            % unless that leaves the polygon; triangulated again after
            for pass = 1:4
                dt = delaunayTriangulation(P, C);
                tri = dt.ConnectivityList(isInterior(dt), :);
                if pass == 4 || size(P, 1) == M
                    break
                end
                edges = unique(sort([tri(:, [1 2]); tri(:, [2 3]); tri(:, [3 1])], 2), "rows");
                ends = [edges(:, 1); edges(:, 2)];
                others = [edges(:, 2); edges(:, 1)];
                count = accumarray(ends, 1, [size(P, 1) 1]);
                Q = [accumarray(ends, P(others, 1), [size(P, 1) 1]) accumarray(ends, P(others, 2), [size(P, 1) 1])]./max(count, 1);
                inner = (M + 1:size(P, 1))';
                inner = inner(count(inner) > 0 & inpolygon(Q(inner, 1), Q(inner, 2), B(:, 1), B(:, 2)));
                P(inner, :) = Q(inner, :);
            end

            % Points no triangle uses dropped
            [used, ~, k] = unique(tri);
            P = P(used, :);
            tri = reshape(k, [], 3);
        end

        function T = prismTetrahedra(prisms)
            % Three tetrahedra of each prism (rows of Kx6 vertex indices,
            % a triangle and the triangle it is swept into, corner by
            % corner), split by the diagonals from the smallest index on
            % each of its quadrilateral faces (Dompierre et al.), so that
            % neighboring prisms share their face diagonals. The prism is
            % renumbered so that its smallest index is the first corner,
            % then split by the diagonal through the smaller index on the
            % face opposite to it. The tetrahedra are not oriented.
            perm = [1 2 3 4 5 6; 2 3 1 5 6 4; 3 1 2 6 4 5; 4 6 5 1 3 2; 5 4 6 2 1 3; 6 5 4 3 2 1];
            [~, m] = min(prisms, [], 2);
            q = zeros(size(prisms));
            for j = 1:6
                q(m == j, :) = prisms(m == j, perm(j, :));
            end
            first = min(q(:, 2), q(:, 6)) < min(q(:, 3), q(:, 5));
            T = [q(first, [1 2 3 6]); q(first, [1 2 6 5]); q(first, [1 5 6 4]);
                q(~first, [1 2 3 5]); q(~first, [1 5 3 6]); q(~first, [1 5 6 4])];
        end

        function [V, T] = revolvedTetrahedra(P, tri, S)
            % Tetrahedra of a 2D triangulation of a section [r z] (points
            % P, triangles tri) revolved about z in S sectors. Each triangle
            % swept over a sector is a prism, split into three tetrahedra
            % by the diagonals from the smallest index on each of its faces
            % (Dompierre et al.), so neighbors share their face diagonals.
            % The points on the axis are one vertex for all sectors, and the
            % tetrahedra left without volume there are dropped. The
            % tetrahedra are turned to a positive volume.
            np = size(P, 1);
            onAxis = abs(P(:, 1)) <= 1e-12*max(abs(P(:)));
            nAxis = nnz(onAxis);
            off = find(~onAxis);
            id = zeros(np, S);
            id(onAxis, :) = repmat((1:nAxis)', 1, S);
            id(off, :) = nAxis + (1:numel(off))' + numel(off)*(0:S - 1);
            angle = 2*pi*(0:S - 1)/S;
            V = [zeros(nAxis, 2) P(onAxis, 2);
                reshape(P(off, 1).*cos(angle), [], 1) reshape(P(off, 1).*sin(angle), [], 1) repmat(P(off, 2), S, 1)];

            % Prisms: the triangle in one sector, then in the next
            next = [2:S 1];
            prisms = [reshape(id(tri(:, 1), :), [], 1) reshape(id(tri(:, 2), :), [], 1) reshape(id(tri(:, 3), :), [], 1) ...
                reshape(id(tri(:, 1), next), [], 1) reshape(id(tri(:, 2), next), [], 1) reshape(id(tri(:, 3), next), [], 1)];
            T = phx.internal.Geometry.prismTetrahedra(prisms);
            T = phx.internal.Geometry.orientTetrahedra(V, T);   % those on the axis dropped
        end

        function [V, T] = filledTetrahedra(S, F, divisions)
            % Kx10 quadratic tetrahedra filling a triangle mesh (vertices S,
            % faces F): a basic isosurface stuffing (after Labelle and
            % Shewchuk) on a grid that divides the bounding box of the mesh
            % into divisions (1x3) cells, half a cell beyond it, each cell
            % split into six tetrahedra (hexTetrahedra).
            %
            % A grid vertex is inside by the parity of the crossings of the
            % grid lines through it in x, y and z, the majority of the
            % three, so the winding of the faces does not matter and a hole
            % in the mesh spoils only the vertices whose lines pass through
            % it. Of each grid edge that crosses the surface, the end nearer
            % to the crossing snaps onto it. Kept are the tetrahedra whose
            % corners are all inside or on the surface, less those with all
            % corners on it whose middle is outside, and those the snapping
            % made flat or turned over. The middles of the edges on the
            % surface go to its closest point, unless that folds a
            % tetrahedron (its Jacobian not positive at a Gauss point), in
            % which case they stay halfway. Parts thinner than about a cell
            % hold no grid vertex and are left out; V and T are empty when
            % nothing is left.
            V = zeros(0, 3);
            T = zeros(0, 10);
            if isempty(S) || isempty(F)
                return
            end
            [S, ~, map] = uniquetol(S, 1e-9, "ByRows", true, "DataScale", max(max(S) - min(S)));
            F = map(F);
            F = F(F(:, 1) ~= F(:, 2) & F(:, 2) ~= F(:, 3) & F(:, 1) ~= F(:, 3), :);
            side = max(S) - min(S);
            if isempty(F) || any(side <= 0)
                return
            end

            % Grid of the cells, shifted off round coordinates so that its
            % lines miss the vertices and edges of the mesh
            h = side./divisions;
            lo = min(S) - h.*(0.5 - [0.0137 0.0291 0.0419]);
            n = divisions + 1;
            axes = arrayfun(@(d) lo(d) + h(d)*(0:n(d)), 1:3, UniformOutput=false);
            [x, y, z] = ndgrid(axes{:});
            G = [x(:) y(:) z(:)];
            T = phx.internal.Geometry.hexTetrahedra(phx.internal.Geometry.gridHexes(n));
            votes = zeros(n + 1);
            for d = 1:3
                votes = votes + gridLineParity(S, F, axes, d);
            end
            inside = votes(:) >= 2;
            cellFaces = facesPerCell(S, F, lo, h, n);

            % Each edge that crosses the surface is turned inside end first;
            % of its crossings, the one nearest that end counts, and the end
            % of the edge nearer to it snaps onto it (the nearest of several
            % crossings at a vertex wins); an edge through a hole crosses
            % nothing and is cut halfway
            E = unique(sort([T(:, [1 2]); T(:, [1 3]); T(:, [1 4]); T(:, [2 3]); T(:, [2 4]); T(:, [3 4])], 2), "rows");
            E = E(inside(E(:, 1)) ~= inside(E(:, 2)), :);
            flip = ~inside(E(:, 1));
            E(flip, :) = E(flip, [2 1]);
            A = G(E(:, 1), :);
            B = G(E(:, 2), :);
            t = nearestCrossing(A, B, cellOfPoints((A + B)/2, lo, h, n), cellFaces, S, F);
            t(isnan(t)) = 0.5;
            nearer = E(:, 1);
            nearer(t > 0.5) = E(t > 0.5, 2);
            [~, order] = sort(min(t, 1 - t).*vecnorm(B - A, 2, 2), "descend");
            X = G;
            X(nearer(order), :) = A(order, :) + t(order).*(B(order, :) - A(order, :));
            snapped = false(size(G, 1), 1);
            snapped(nearer) = true;

            T = T(all(reshape(inside(T) | snapped(T), size(T)), 2), :);
            allOn = find(all(reshape(snapped(T), size(T)), 2));
            if ~isempty(allOn)
                middle = (X(T(allOn, 1), :) + X(T(allOn, 2), :) + X(T(allOn, 3), :) + X(T(allOn, 4), :))/4;
                T(allOn(~insideByRay(middle, S, F, lo, h, n, cellFaces)), :) = [];
            end
            e = X(T(:, 1), :);
            volume = dot(cross(X(T(:, 2), :) - e, X(T(:, 3), :) - e, 2), X(T(:, 4), :) - e, 2);
            T = T(volume > 1e-3*prod(h), :);
            if isempty(T)
                T = zeros(0, 10);
                return
            end
            [used, ~, k] = unique(T);
            X = X(used, :);
            T = reshape(k, [], 4);

            % Quadratic, the middles of the edges on the surface onto it
            [V, T, on, ends] = phx.internal.Geometry.quadraticSurface(X, T);
            straight = V;
            V(on, :) = closestOnTriangleMesh(V(on, :), [cellOfPoints(X(ends(:, 1), :), lo, h, n) ...
                cellOfPoints(X(ends(:, 2), :), lo, h, n) cellOfPoints(V(on, :), lo, h, n)], cellFaces, S, F);
            for pass = 1:10
                bad = foldedQuadratic(V, T);
                m = intersect(reshape(T(bad, 5:10), [], 1), on);
                if isempty(m)
                    break
                end
                V(m, :) = straight(m, :);
            end
        end

        function [V, N, F, T] = rock(ASize, Roundness)
            % Basic geometry
            fi = (1 + sqrt(5))/2;
            V = [0 +1 +fi; 0 +1 -fi; 0 -1 +fi; 0 -1 -fi];
            V = [V; circshift(V, [0 -1]); circshift(V, [0 -2])];

            % Faces
            F = [1 9 3; 9 6 3; 6 8 3; 8 10 3; 10 1 3; ...
                 7 2 5; 5 2 11; 11 2 4; 4 2 12; 12 2 7; ...
                 1 7 5; 5 9 1; 9 5 11; 11 6 9; 6 11 4; ...
                 4 8 6; 8 4 12; 12 10 8; 10 12 7; 7 1 10];

            % Normalization and scale
            V = V./sqrt(sum(V.^2, 2));
            f = F';
            N = V(f(:), :);
            N = (N(1:3:end, :) + N(2:3:end, :) + N(3:3:end, :))/3;
            V = V.*ASize/2;

            % Deformation
            V(1:4:end) = V(1:4:end)*Roundness;

            % Texture coordinates: each face carries its own corners and
            % takes the box projection along its undeformed normal. The
            % flat faces hide the jumps at the edges; the radius bounds the
            % deformed vertices, so the coordinates stay within the image.
            V = V(f(:), :);
            F = reshape(1:numel(f), 3, [])';
            [V, F, T] = phx.internal.Geometry.boxUV(V, F, ASize, Normals = N);
        end

        function [V, F, T, idx] = boxUV(V, F, Span, Options)
        %boxUV Box-projected texture coordinates of a triangle mesh.
        %
        %   [V, F, T] = boxUV(V, F, Span) gives each face the image projected
        %   along the coordinate axis closest to its normal, unmirrored when
        %   seen from outside. The image spans a cube of side Span centered
        %   at the origin, the same on all six sides. A vertex shared by
        %   faces projected along different axes is split, so V and F come
        %   back with the duplicated vertices and T holds one row per
        %   vertex of the new V.
        %
        %   [V, F, T, idx] = boxUV(___) also returns the rows of the input V
        %   the new vertices come from, so per-vertex data such as normals
        %   follow with N(idx, :).
        %
        %   [___] = boxUV(___, Center = c) centers the cube at c (1x3).
        %
        %   [___] = boxUV(___, Normals = FN) selects the axes by the face
        %   normals FN (one row per face) instead of the geometric normals
        %   of counterclockwise faces.

            arguments
                V (:, 3) double
                F (:, 3) double
                Span (1, 1) double {mustBePositive}
                Options.Center (1, 3) double = [0 0 0]
                Options.Normals double = []
            end

            FN = Options.Normals;
            if isempty(FN)
                FN = cross(V(F(:, 2), :) - V(F(:, 1), :), V(F(:, 3), :) - V(F(:, 1), :), 2);
            end

            % Side of the box for every face: 1-3 = +x +y +z, 4-6 = -x -y -z
            [~, k] = max(abs(FN), [], 2);
            negative = FN(sub2ind(size(FN), (1:size(FN, 1))', k)) < 0;
            side = k + 3*negative;

            % One vertex per original vertex and side
            corners = reshape(F', [], 1);
            [~, first, F] = unique([corners repelem(side, 3, 1)], "rows", "stable");
            idx = corners(first);
            V = V(idx, :);
            F = reshape(F, 3, [])';
            vertexSide = side(ceil(first/3));

            T = zeros(size(V, 1), 2);
            for s = 1:6
                axis = zeros(1, 3);
                axis(mod(s - 1, 3) + 1) = 1 - 2*(s > 3);
                up = [0 0 1];
                if s == 3 || s == 6
                    up = [0 1 0];
                end
                right = cross(-axis, up);
                in = vertexSide == s;
                T(in, :) = 0.5 + (V(in, :) - Options.Center)*[right' -up']/Span;
            end
        end

        function [V, N, F, T] = revolution(ZX, Segments, beginCap, endCap)
            if beginCap
                ZX = [ZX(1, :).*[1 0]; ZX(1, :); ZX];
            end
            if endCap
                ZX = [ZX; ZX(end, :); ZX(end, :).*[1 0]];
            end

            % Construct vertices
            v = [ZX(:, 2) ZX(:, 2)*0 ZX(:, 1)];

            % Construct normals
            dv = diff(v);
            n = [dv(1, :); dv(1:end - 1, :) + dv(2:end, :); dv(end, :)];
            n = [n(:, 3) n(:, 2) -n(:, 1)];
            n = n./sqrt(sum(n.^2, 2));

            % Construct texture coordinates
            lv = cumsum(sqrt(sum(dv.^2, 2)));
            lv = [0; lv/lv(end)];
            t = [lv*0 1 - lv];

            % Construct faces for one stripe
            r = size(n, 1);
            f = [0:r - 2; 1:r - 1; r:2*r - 2]';
            f = [f; f + [r 0 1]] + 1;

            % Complete geometry
            nv = size(v, 1);
            nf = size(f, 1);
            V = zeros(nv*Segments, 3);
            V(1:nv, :) = v;
            N = zeros(nv*Segments, 3);
            N(1:nv, :) = n;
            T = zeros(nv*Segments, 2);
            T(1:nv, :) = t;
            F = zeros(nf*Segments, 3);
            i = 0;
            for alfa = [1:Segments - 1 0]*2*pi/Segments
                i = i + 1;
                s = sin(-alfa);
                c = cos(-alfa);
                M = [c s 0; -s c 0; 0 0 1];
                V(nv*i+1:nv*i+nv, :) = v*M;
                N(nv*i+1:nv*i+nv, :) = n*M;
                T(nv*i+1:nv*i+nv, :) = t + [i/Segments 0];
                F(nf*i-nf+1:nf*i, :) = f + (i - 1)*r;
            end

            % The rings advance clockwise seen from +z; run u the other way
            % so that the texture reads unmirrored from outside
            T(:, 1) = 1 - T(:, 1);

            % Remove degenerate faces. A face is degenerate only when two of
            % its vertices coincide, which is what the zero-radius rings of
            % caps, poles and closed tips produce. The tolerance is relative
            % to the profile so that it stays a test of coincidence at any
            % scale instead of culling small but valid faces.
            tol = 1e-9*max([max(ZX, [], 1) - min(ZX, [], 1), eps]);
            v1 = V(F(:, 1), :);
            v2 = V(F(:, 2), :);
            v3 = V(F(:, 3), :);
            b12 = sum(abs(v1 - v2), 2) < tol;
            b23 = sum(abs(v2 - v3), 2) < tol;
            b31 = sum(abs(v3 - v1), 2) < tol;
            b = or(or(b12, b23), b31);
            F(b, :) = [];
        end

        function [V, N, F, T] = extrusion(Spine, Scale, Profile, BeginCap, EndCap)
            V = [];
            N = [];
            F = [];
            T = [];

            if size(Spine, 1) < 2
                return
            end
            % One scale row per spine point; a single row applies to all of them
            if size(Scale, 1) ~= size(Spine, 1)
                Scale = repmat(Scale(1, :), size(Spine, 1), 1);
            end
            if size(Scale, 2) == 1
                Scale = repmat(Scale, [1 3]);
            else
                Scale = [ones(size(Scale, 1), 1) Scale(:, [1 2])];
            end

            % Prepare segment profile
            v0 = [Profile(:, 1)*0 Profile(:, 1:2)];

            % Compute segment normals. The normal at a profile point is the
            % chord between its two neighbors - a central difference, centered
            % on the point itself - rotated by -90 deg in the profile plane.
            % A closed profile repeats its first point, so at the seam the
            % neighbors are taken across it, not onto the duplicate, and the
            % two coincident points get the same normal.
            nP = size(v0, 1);
            prev = [1, 1:nP - 1];
            next = [2:nP, nP];
            if nP > 2 && norm(v0(1, :) - v0(nP, :)) <= 1e-9*max(1, norm(v0(1, :)))
                prev(1) = nP - 1;
                next(nP) = 2;
            end
            n0 = v0(next, :) - v0(prev, :);
            n0 = [n0(:, 1) n0(:, 3) -n0(:, 2)];
            n0 = n0./vecnorm(n0, 2, 2);

            % Compute segment texture coordinates
            Segments = size(Profile, 1) - 1;
            t0 = [linspace(0, 1, Segments + 1)', v0(:, 1)];

            % Face indices for first part. The winding runs so that a triangle
            % normal, (spine step) x (profile tangent), comes out parallel to
            % the vertex normals above, so that the shading and the collision
            % mesh both face out.
            f = (1:Segments)';
            f0 = [f, f + 1, f + Segments + 2; f, f + Segments + 2, f + Segments + 1];

            % Texture Y-coord through spine. It runs over the spine points
            % alone; each cap inherits the coordinates of the ring it sits on.
            % The image top lies at the last spine point, as the top of a
            % revolution lies at its last profile point, so that the
            % texture reads unmirrored from outside.
            nS = size(Spine, 1);
            tY = linspace(1, 0, nS);

            lp = Segments + 1;

            % Main part: a scaled, translated ring per spine point, and its
            % normals, in the frame of spineFrames (row-vector convention:
            % local basis -> rows of R)
            [Tg, U, W] = phx.internal.Geometry.spineFrames(Spine);
            for i = 1:nS
                R = [Tg(i, :); U(i, :); W(i, :)];
                V = vertcat(V, v0.*Scale(i, :)*R + Spine(i, :));
                N = vertcat(N, n0*R);
                T = vertcat(T, t0 + [0 tY(i)]);
                if i < nS
                    F = vertcat(F, f0);
                    f0 = f0 + lp;
                end
            end

            % Close the ends with a real triangulation of the profile outline,
            % which keeps the cap inside the solid for any outline, and without
            % zero-area triangles. Each cap gets its own copy of the ring it
            % sits on, so it carries the flat cap normal while inheriting that
            % ring's texture coordinates, and the texture runs on across the rim.
            if BeginCap || EndCap
                cf = phx.internal.Geometry.capFaces(Profile);
            end
            if BeginCap
                V = [V(1:lp, :); V];
                N = [repmat(-Tg(1, :), lp, 1); N];
                T = [T(1:lp, :); T];
                F = [cf(:, [1 3 2]); F + lp];      % faces away from the spine
            end
            if EndCap
                nV = size(V, 1);
                V = [V; V(nV - lp + 1:nV, :)];
                N = [N; repmat(Tg(nS, :), lp, 1)];
                T = [T; T(nV - lp + 1:nV, :)];
                F = [F; cf + nV];
            end
        end

        function [Tg, U, W] = spineFrames(Spine)
            % Frames of the rings of an extrusion at the points of its spine
            % (Nx3): the tangents Tg and the directions U and W in which the
            % first and the second profile coordinate run, rows of unit
            % vectors, a right-handed frame [Tg; U; W] per point.
            %
            % At interior points the tangent is the normalized average of the
            % incoming and outgoing segment directions (a miter), so the plane
            % bisects each bend instead of leaning fully onto one segment.
            % That halves the tilt of a section at a sharp corner and stops a
            % steeply tilted ring from crossing its neighbor and pinching the
            % swept tube into a blade. End points use their single adjacent
            % segment.
            %
            % Each frame is built from its tangent and a fixed world
            % up-reference (+Z, falling back to +X where the tangent runs
            % along +-Z). Anchoring the roll to a global direction - rather
            % than parallel-transporting it point to point - keeps a
            % non-circular profile from slowly rolling about the tangent along
            % a curved or helical spine, so e.g. a screw flight stays a
            % regular screw instead of a warped one.
            nS = size(Spine, 1);
            D = Spine(2:nS, :) - Spine(1:nS - 1, :);
            D = D./vecnorm(D, 2, 2);                 % unit segment directions
            Tg = [D(1, :); zeros(nS - 2, 3); D(nS - 1, :)];
            for i = 2:nS - 1
                t = D(i - 1, :) + D(i, :);
                if norm(t) < 1e-9
                    t = D(i, :);                     % ~180 deg reversal fallback
                end
                Tg(i, :) = t/norm(t);
            end
            U = zeros(nS, 3);
            W = zeros(nS, 3);
            for i = 1:nS
                p = Tg(i, :);
                ref = [0 0 1];
                if abs(p*ref') > 1 - 1e-6
                    ref = [1 0 0];                   % tangent along world +-Z
                end
                u = cross(ref, p);
                U(i, :) = u/norm(u);
                W(i, :) = cross(p, U(i, :));
            end
        end

        function F = capFaces(Profile)
            %capFaces Triangulate a closed profile outline into cap faces
            %
            %   Indices refer to the rows of Profile and the winding is
            %   counterclockwise in profile coordinates, which puts the face
            %   normal along the local sweep tangent.

            F = zeros(0, 3);
            P = Profile;
            if size(P, 1) > 1 && norm(P(1, :) - P(end, :)) <= ...
                    1e-9*max(max(P, [], 1) - min(P, [], 1))
                P(end, :) = [];                    % drop the repeated closing point
            end
            if size(P, 1) < 3
                return
            end

            % KeepCollinearPoints keeps the outline's own vertices, so the cap
            % shares them with the ring it closes instead of introducing points
            % that carry no texture coordinate of their own.
            tr = triangulation(polyshape(P, "Simplify", false, "KeepCollinearPoints", true));
            [~, loc] = ismembertol(tr.Points, P, 1e-12, "ByRows", true, "DataScale", 1);
            F = loc(tr.ConnectivityList);
        end

        function [V, N, F, T] = sphere(ASize, Segments)
            % Main geometry: Segments meridians and parallels at the same
            % angular step, so that the cells at the equator are square
            a = linspace(-90, 90, round(Segments/2) + 1)';
            z = sind(a)*0.5;
            x = cosd(a)*0.5;
            [V, N, F, T] = phx.internal.Geometry.revolution([z x], Segments, false, false);

            % Scale
            V = V.*ASize;
        end

        function [V, N, F, T] = terrain(ASize, Height)
            % Vertices
            x = linspace(0, 1, size(Height, 2));
            y = linspace(0, 1, size(Height, 1));
            [gx, gy] = meshgrid(x, y);
            V = [gx(:) - 0.5, gy(:) - 0.5, Height(:)];

            % Faces
            F = delaunay(gx, gy);
            F = F(:, [1 3 2]);

            % Normal vectors
            tr = triangulation(F, V);
            N = -tr.vertexNormal;

            % Texture coordinates
            T = [gx(:) gy(:)];

            % Scale
            V = V.*ASize;
        end
    end

end

function parity = gridLineParity(S, F, axes, d)
%gridLineParity Parity of the crossings of the grid lines along axis d before each grid vertex
    o = setdiff(1:3, d);
    n = cellfun(@numel, axes) - 1;
    lo = cellfun(@(a) a(1), axes);
    step = cellfun(@(a) a(2) - a(1), axes);
    u = [S(F(:, 1), o(1)) S(F(:, 2), o(1)) S(F(:, 3), o(1))];
    v = [S(F(:, 1), o(2)) S(F(:, 2), o(2)) S(F(:, 3), o(2))];
    w = [S(F(:, 1), d) S(F(:, 2), d) S(F(:, 3), d)];

    % Every line through the bounding box of a face, then whether it
    % crosses the face (barycentric coordinates in the projection)
    j0 = ceil((min(u, [], 2) - lo(o(1)))/step(o(1)));
    j1 = floor((max(u, [], 2) - lo(o(1)))/step(o(1)));
    k0 = ceil((min(v, [], 2) - lo(o(2)))/step(o(2)));
    k1 = floor((max(v, [], 2) - lo(o(2)))/step(o(2)));
    nj = max(0, j1 - j0 + 1);
    nk = max(0, k1 - k0 + 1);
    count = nj.*nk;
    face = repelem((1:size(F, 1))', count);
    within = (1:sum(count))' - repelem(cumsum(count) - count, count) - 1;
    j = j0(face) + mod(within, nj(face));
    k = k0(face) + floor(within./nj(face));
    pu = lo(o(1)) + step(o(1))*j;
    pv = lo(o(2)) + step(o(2))*k;
    u = u(face, :);
    v = v(face, :);
    den = (v(:, 2) - v(:, 3)).*(u(:, 1) - u(:, 3)) + (u(:, 3) - u(:, 2)).*(v(:, 1) - v(:, 3));
    l1 = ((v(:, 2) - v(:, 3)).*(pu - u(:, 3)) + (u(:, 3) - u(:, 2)).*(pv - v(:, 3)))./den;
    l2 = ((v(:, 3) - v(:, 1)).*(pu - u(:, 3)) + (u(:, 1) - u(:, 3)).*(pv - v(:, 3)))./den;
    l3 = 1 - l1 - l2;
    hit = den ~= 0 & l1 >= 0 & l2 >= 0 & l3 >= 0;
    at = sum([l1(hit) l2(hit) l3(hit)].*w(face(hit), :), 2);

    % Crossings counted before the first vertex beyond them, summed along
    % the line
    i = min(n(d) + 1, max(0, ceil((at - lo(d))/step(d)))) + 1;
    counts = accumarray([i j(hit) + 1 k(hit) + 1], 1, [n(d) + 2, n(o(1)) + 1, n(o(2)) + 1]);
    parity = mod(cumsum(counts(1:end - 1, :, :), 1), 2);
    parity = permute(parity, [find([d o] == 1) find([d o] == 2) find([d o] == 3)]);
end

function cells = facesPerCell(S, F, lo, h, n)
%facesPerCell Faces whose bounding box overlaps each cell of the grid, a cell array
    P = cat(3, S(F(:, 1), :), S(F(:, 2), :), S(F(:, 3), :));
    a = min(n, max(1, floor((min(P, [], 3) - lo)./h) + 1));
    b = min(n, max(1, floor((max(P, [], 3) - lo)./h) + 1));
    m = b - a + 1;
    count = prod(m, 2);
    face = repelem((1:size(F, 1))', count);
    within = (1:sum(count))' - repelem(cumsum(count) - count, count) - 1;
    ix = a(face, 1) + mod(within, m(face, 1));
    iy = a(face, 2) + mod(floor(within./m(face, 1)), m(face, 2));
    iz = a(face, 3) + floor(within./(m(face, 1).*m(face, 2)));
    cells = accumarray(sub2ind(n, ix, iy, iz), face, [prod(n) 1], @(f) {f});
end

function c = cellOfPoints(P, lo, h, n)
%cellOfPoints Index of the grid cell of each point, those outside clamped to the grid
    s = min(n, max(1, floor((P - lo)./h) + 1));
    c = sub2ind(n, s(:, 1), s(:, 2), s(:, 3));
end

function [item, face] = cellPairs(cellsOfItems, cellFaces)
%cellPairs All (item, face) pairs of the faces of the cells of each item (a cell per column)
    item = cell(size(cellsOfItems, 2), 1);
    face = cell(size(item));
    for c = 1:size(cellsOfItems, 2)
        lists = cellFaces(cellsOfItems(:, c));
        item{c} = repelem((1:size(cellsOfItems, 1))', cellfun(@numel, lists));
        face{c} = vertcat(lists{:}, zeros(0, 1));
    end
    both = unique([vertcat(item{:}) vertcat(face{:})], "rows");
    item = both(:, 1);
    face = both(:, 2);
end

function t = nearestCrossing(A, B, cells, cellFaces, S, F)
%nearestCrossing Parameter (0-1) of the crossing nearest to A of each segment A->B with the faces of its cell; NaN for none
    [edge, face] = cellPairs(cells, cellFaces);
    D = B(edge, :) - A(edge, :);
    v0 = S(F(face, 1), :);
    e1 = S(F(face, 2), :) - v0;
    e2 = S(F(face, 3), :) - v0;
    p = cross(D, e2, 2);
    det = dot(p, e1, 2);
    s = A(edge, :) - v0;
    u = dot(s, p, 2)./det;
    q = cross(s, e1, 2);
    v = dot(D, q, 2)./det;
    along = dot(q, e2, 2)./det;
    hit = det ~= 0 & u >= 0 & v >= 0 & u + v <= 1 & along >= 0 & along <= 1;
    t = accumarray(edge(hit), along(hit), [size(A, 1) 1], @min, NaN);
end

function inside = insideByRay(P, S, F, lo, h, n, cellFaces)
%insideByRay Parity of the crossings of a ray in +x from each point through the faces of the cells it passes
    [sx, sy, sz] = ind2sub(n, cellOfPoints(P, lo, h, n));
    inside = false(size(P, 1), 1);
    for k = 1:size(P, 1)
        ids = sub2ind(n, (sx(k):n(1))', repmat(sy(k), n(1) - sx(k) + 1, 1), repmat(sz(k), n(1) - sx(k) + 1, 1));
        f = unique(vertcat(cellFaces{ids}, zeros(0, 1)));
        if isempty(f)
            continue
        end
        v0 = S(F(f, 1), :);
        e1 = S(F(f, 2), :) - v0;
        e2 = S(F(f, 3), :) - v0;
        p = [zeros(numel(f), 1) -e2(:, 3) e2(:, 2)];        % [1 0 0] x e2
        det = dot(p, e1, 2);
        s = P(k, :) - v0;
        u = dot(s, p, 2)./det;
        q = cross(s, e1, 2);
        v = q(:, 1)./det;
        along = dot(q, e2, 2)./det;
        inside(k) = mod(nnz(det ~= 0 & u >= 0 & v >= 0 & u + v <= 1 & along > 0), 2) == 1;
    end
end

function C = closestOnTriangleMesh(P, cells, cellFaces, S, F)
%closestOnTriangleMesh Closest points of the faces of the given cells (a cell per column) to the points P
    [item, face] = cellPairs(cells, cellFaces);
    a = S(F(face, 1), :);
    b = S(F(face, 2), :);
    c = S(F(face, 3), :);
    X = P(item, :);

    % Closest point of each triangle (Ericson): inside the face, then on
    % an edge or at a corner where those regions apply
    ab = b - a;
    ac = c - a;
    d1 = dot(X - a, ab, 2); d2 = dot(X - a, ac, 2);
    d3 = dot(X - b, ab, 2); d4 = dot(X - b, ac, 2);
    d5 = dot(X - c, ab, 2); d6 = dot(X - c, ac, 2);
    va = d3.*d6 - d5.*d4;
    vb = d5.*d2 - d1.*d6;
    vc = d1.*d4 - d3.*d2;
    Q = a + (vb./(va + vb + vc)).*ab + (vc./(va + vb + vc)).*ac;
    r = vc <= 0 & d1 >= 0 & d3 <= 0;
    Q(r, :) = a(r, :) + d1(r)./(d1(r) - d3(r)).*ab(r, :);
    r = vb <= 0 & d2 >= 0 & d6 <= 0;
    Q(r, :) = a(r, :) + d2(r)./(d2(r) - d6(r)).*ac(r, :);
    r = va <= 0 & d4 - d3 >= 0 & d5 - d6 >= 0;
    Q(r, :) = b(r, :) + (d4(r) - d3(r))./((d4(r) - d3(r)) + (d5(r) - d6(r))).*(c(r, :) - b(r, :));
    r = d1 <= 0 & d2 <= 0;
    Q(r, :) = a(r, :);
    r = d3 >= 0 & d4 <= d3;
    Q(r, :) = b(r, :);
    r = d6 >= 0 & d5 <= d6;
    Q(r, :) = c(r, :);

    % The nearest per point
    d = sum((X - Q).^2, 2);
    best = accumarray(item, d, [size(P, 1) 1], @min, Inf);
    rows = find(d == best(item));
    [first, at] = unique(item(rows), "stable");
    C = P;
    C(first, :) = Q(rows(at), :);
end

function bad = foldedQuadratic(V, T)
%foldedQuadratic Flags of the Kx10 tetrahedra whose Jacobian is not positive at a Gauss point of the four-point rule
    near = 0.585410196624968;
    far = 0.138196601125011;
    ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
    dL = [-1 -1 -1; eye(3)];
    bad = false(size(T, 1), 1);
    for q = 1:4
        L = repmat(far, 1, 4);
        L(q) = near;
        dN = zeros(10, 3);
        for c = 1:4
            dN(c, :) = (4*L(c) - 1)*dL(c, :);
        end
        for e = 1:6
            dN(4 + e, :) = 4*(L(ends(e, 2))*dL(ends(e, 1), :) + L(ends(e, 1))*dL(ends(e, 2), :));
        end
        J = zeros(size(T, 1), 3, 3);
        for k = 1:10
            J = J + V(T(:, k), :).*reshape(dN(k, :), 1, 1, 3);
        end
        d = J(:, 1, 1).*(J(:, 2, 2).*J(:, 3, 3) - J(:, 2, 3).*J(:, 3, 2)) ...
            - J(:, 1, 2).*(J(:, 2, 1).*J(:, 3, 3) - J(:, 2, 3).*J(:, 3, 1)) ...
            + J(:, 1, 3).*(J(:, 2, 1).*J(:, 3, 2) - J(:, 2, 2).*J(:, 3, 1));
        bad = bad | ~(d > 0);
    end
end
