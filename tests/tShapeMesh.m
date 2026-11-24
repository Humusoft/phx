classdef tShapeMesh < PhxTestCase
%tShapeMesh Meshes that shapes generate for flexible and soft bodies.
%
%   The mesh generators are pure methods on the value-class shapes, so
%   these tests need neither the physics engine nor a graphics session.
%   They check how ElementResolution divides a shape, that the volumetric
%   mesh fills the shape exactly with matching faces between neighbouring
%   tetrahedra, and that the surface mesh closes around it facing out.
%
%   See also phx.shape.Box, phx.shape.Revolution, phx.FlexibleBody,
%   phx.SoftBody

%   Copyright 2026 HUMUSOFT s.r.o.

    methods (Test)
        function boxScalarResolutionCutsTheSmallestSide(tc)
            % N cells across the smallest side, the others as close to cubes
            % as whole numbers allow, whichever axis the smallest side is on
            tc.verifyEqual(phx.shape.Box("Size", [1.06 0.12 0.1], "ElementResolution", 2).ElementDivisions, [21 2 2]);
            tc.verifyEqual(phx.shape.Box("Size", [0.12 0.1 1.06], "ElementResolution", 2).ElementDivisions, [2 2 21]);
            tc.verifyEqual(phx.shape.Box("Size", [1 1 1], "ElementResolution", 1).ElementDivisions, [1 1 1]);
            tc.verifyEqual(phx.shape.Box("Size", [0.4 0.2 0.1]).ElementDivisions, [8 4 2], ...
                "Two cells across the smallest side by default.");
        end

        function boxVectorResolutionIsTakenAsGiven(tc)
            s = phx.shape.Box("Size", [0.4 0.2 0.1], "ElementResolution", [5 1 3]);
            tc.verifyEqual(s.ElementDivisions, [5 1 3]);
            [~, T] = s.generateVolumetricMesh;
            tc.verifySize(T, [6*5*1*3 4], "Six tetrahedra per cell.");
        end

        function boxResolutionIsValidated(tc)
            for bad = {[1 2], [1 2 3 4], 0, 1.5, [2 2 -1], NaN}
                tc.verifyError(@() phx.shape.Box("ElementResolution", bad{1}), "phx:Box:badResolution");
            end
        end

        function boxMeshFillsTheBox(tc)
            % The tetrahedra are positive, add up to the volume of the box,
            % span it exactly and use every vertex
            sz = [0.5 0.2 0.15];
            [V, T] = phx.shape.Box("Size", sz, "ElementResolution", 2).generateVolumetricMesh;
            volume = tc.volumes(V, T);
            tc.verifyGreaterThan(min(volume), 0);
            tc.verifyEqual(sum(volume), prod(sz), "RelTol", 1e-12);
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo; hi], [-sz; sz]/2, "AbsTol", 1e-15);
            tc.verifyEqual(unique(T(:))', 1:size(V, 1));
        end

        function boxMeshFacesMatch(tc)
            % Inner faces are shared by exactly two tetrahedra; the surface
            % is two triangles per face of each boundary cell
            s = phx.shape.Box("Size", [0.5 0.2 0.15], "ElementResolution", [4 3 2]);
            [~, T] = s.generateVolumetricMesh;
            F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
            [~, ~, k] = unique(F, "rows");
            uses = accumarray(k, 1);
            n = s.ElementDivisions;
            tc.verifyLessThanOrEqual(max(uses), 2);
            tc.verifyEqual(nnz(uses == 1), 4*(n(1)*n(2) + n(1)*n(3) + n(2)*n(3)));
        end

        function boxSurfaceMeshClosesAroundTheBox(tc)
            % The surface vertices of the grid alone, every edge shared by
            % two triangles, and the triangles counter-clockwise from outside:
            % the signed volume they enclose is the volume of the box
            sz = [0.5 0.2 0.15];
            s = phx.shape.Box("Size", sz, "ElementResolution", [4 3 2]);
            [V, F] = s.generateSurfaceMesh;
            n = s.ElementDivisions;
            tc.verifyEqual(size(V, 1), prod(n + 1) - prod(n - 1), "No inner vertices.");
            tc.verifyEqual(size(F, 1), 4*(n(1)*n(2) + n(1)*n(3) + n(2)*n(3)));
            tc.verifyEqual(unique(F(:))', 1:size(V, 1));
            E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
            [~, ~, k] = unique(E, "rows");
            tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
            enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
            tc.verifyEqual(enclosed, prod(sz), "RelTol", 1e-12);
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo; hi], [-sz; sz]/2, "AbsTol", 1e-15);
        end

        function sphereSurfaceMeshIsGeodesic(tc)
            % The icosahedron with its edges cut into n parts: 10n^2 + 2
            % vertices on the sphere and 20n^2 triangles, edges about
            % Diameter/ElementResolution long
            for c = [2 1; 4 2; 30 16]'
                s = phx.shape.Sphere("Diameter", 0.6, "ElementResolution", c(1));
                [V, F] = s.generateSurfaceMesh;
                n = c(2);
                tc.verifySize(V, [10*n^2 + 2 3]);
                tc.verifySize(F, [20*n^2 3]);
                tc.verifyEqual(vecnorm(V, 2, 2), repmat(0.3, size(V, 1), 1), "AbsTol", 1e-12);
                E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
                L = vecnorm(V(E(:, 1), :) - V(E(:, 2), :), 2, 2);
                tc.verifyEqual(mean(L), 0.6/c(1), "RelTol", 0.25);
            end
        end

        function sphereSurfaceMeshClosesOutwards(tc)
            [V, F] = phx.shape.Sphere("Diameter", 2, "ElementResolution", 8).generateSurfaceMesh;
            E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
            [~, ~, k] = unique(E, "rows");
            tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
            tc.verifyEqual(unique(F(:))', 1:size(V, 1));
            enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
            tc.verifyGreaterThan(enclosed, 0.95*4/3*pi, "Wound outwards, close to the sphere.");
            tc.verifyLessThan(enclosed, 4/3*pi);
        end

        function sphereVolumetricMeshFillsTheSphere(tc)
            % Quadratic tetrahedra, positive and with matching faces; the
            % corners and the middles of the edges on the surface lie on the
            % sphere, the other middles halfway along their edges
            for N = [2 5 9]
                [V, T] = phx.shape.Sphere("Diameter", 0.6, "ElementResolution", N).generateVolumetricMesh;
                tc.verifyEqual(size(T, 2), 10);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [faces, ~, k] = unique(F, "rows");
                uses = accumarray(k, 1);
                tc.verifyLessThanOrEqual(max(uses), 2);
                outer = faces(uses == 1, :);
                surface = unique(sort([outer(:, [1 2]); outer(:, [2 3]); outer(:, [1 3])], 2), "rows");
                ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
                E = sort([reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)], 2);
                middle = reshape(T(:, 5:10), [], 1);
                on = ismember(E, surface, "rows");
                tc.verifyEqual(vecnorm(V([unique(outer); middle(on)], :), 2, 2), ...
                    repmat(0.3, numel(unique(outer)) + nnz(on), 1), "AbsTol", 1e-12);
                tc.verifyEqual(V(middle(~on), :), (V(E(~on, 1), :) + V(E(~on, 2), :))/2, "AbsTol", 1e-15);
            end
        end

        function sphereCurvedMeshHasTheVolumeOfTheSphere(tc)
            % The curved tetrahedra follow the sphere, so even a coarse
            % mesh has close to its volume, unlike the straight corners
            ball = 4/3*pi*0.3^3;
            [V, T] = phx.shape.Sphere("Diameter", 0.6, "ElementResolution", 5).generateVolumetricMesh;
            curved = sum(phx.internal.Geometry.tetrahedraVolumes(V, T));
            straight = sum(phx.internal.Geometry.tetrahedraVolumes(V, T(:, 1:4)));
            tc.verifyEqual(curved, ball, "RelTol", 0.005);
            tc.verifyLessThan(straight, 0.9*ball);
        end

        function cylinderVolumetricMeshFillsTheCylinder(tc)
            % Quadratic tetrahedra, positive and with matching faces, inside
            % the cylinder; the middles of the edges on its curved side lie
            % on it, the other middles halfway along their edges, and the
            % curved tetrahedra have close to its volume
            r = 0.2;
            h = 0.5;
            [V, T] = phx.shape.Cylinder("Diameter", 2*r, "Height", h, "ElementResolution", 3).generateVolumetricMesh;
            tc.verifyEqual(size(T, 2), 10);
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
            F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
            [~, ~, k] = unique(F, "rows");
            tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2);
            rho = vecnorm(V(:, 1:2), 2, 2);
            tc.verifyLessThan(max(rho), r*(1 + 1e-12));
            tc.verifyLessThan(max(abs(V(:, 3))), h/2*(1 + 1e-12));
            ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
            E = [reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)];
            middle = reshape(T(:, 5:10), [], 1);
            side = abs(rho(E(:, 1)) - r) < 1e-12 & abs(rho(E(:, 2)) - r) < 1e-12;
            tc.verifyEqual(rho(middle(side)), repmat(r, nnz(side), 1), "AbsTol", 1e-12);
            tc.verifyEqual(V(middle(~side), :), (V(E(~side, 1), :) + V(E(~side, 2), :))/2, "AbsTol", 1e-15);
            tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), pi*r^2*h, "RelTol", 0.005);
        end

        function cylinderResolutionCutsTheThinnerSize(tc)
            % A scalar is the number of cells across the smaller of the
            % diameter and the height, the other cut into cells about as
            % long; a vector gives the cells across the diameter and along
            % the height. Counted here by the layers along the axis.
            tc.verifyEqual(tc.layers(phx.shape.Cylinder("Diameter", 0.1, "Height", 1, "ElementResolution", 2)), 20);
            tc.verifyEqual(tc.layers(phx.shape.Cylinder("Diameter", 1, "Height", 0.1, "ElementResolution", 2)), 2);
            tc.verifyEqual(tc.layers(phx.shape.Cylinder("Diameter", 0.5, "Height", 1, "ElementResolution", [4 6])), 6);
        end

        function cylinderSurfaceMeshSpreadsItsVertices(tc)
            % A closed surface facing out, its vertices on the cylinder, a
            % ring wherever a cone of equal diameters has one, and spread
            % evenly enough that their mean lies near the centroid
            s = phx.shape.Cylinder("Diameter", 0.4, "Height", 1, "ElementResolution", 4);
            [V, F] = s.generateSurfaceMesh;
            E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
            [~, ~, k] = unique(E, "rows");
            tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
            tc.verifyEqual(unique(F(:))', 1:size(V, 1));
            enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
            tc.verifyGreaterThan(enclosed, 0.9*pi*0.2^2, "Wound outwards, close to the cylinder.");
            rho = vecnorm(V(:, 1:2), 2, 2);
            tc.verifyTrue(all(abs(rho - 0.2) < 1e-12 | abs(abs(V(:, 3)) - 0.5) < 1e-12), "Every vertex on the cylinder.");
            [Vc, Fc] = phx.shape.Cone("Diameter", [0.4 0.4], "Height", 1, "ElementResolution", 4).generateSurfaceMesh;
            tc.verifyEqual({V, F}, {Vc, Fc}, "AbsTol", 1e-15, "The same rings as a cone of equal diameters.");
            tc.verifyEqual(mean(V(:, 3)), 0, "AbsTol", 1e-12);
        end

        function cylinderMeshFollowsItsAxis(tc)
            [V, T] = phx.shape.Cylinder("Diameter", 0.4, "Height", 1, "Axis", "x").generateVolumetricMesh;
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo; hi], [-0.5 -0.2 -0.2; 0.5 0.2 0.2], "AbsTol", 1e-12);
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0, "Turned, not mirrored.");
        end

        function cylinderResolutionIsValidated(tc)
            for bad = {[1 2 3], 0, 1.5, [2 0], NaN}
                tc.verifyError(@() phx.shape.Cylinder("ElementResolution", bad{1}), "phx:Cylinder:badResolution");
            end
        end

        function coneVolumetricMeshFillsTheCone(tc)
            % Truncated and sharp cones, the apex at either end: positive
            % tetrahedra with matching faces inside the cone, the middles of
            % the edges on its curved side on it, the others halfway, and
            % close to its volume; a sharp cone closes into one apex vertex
            h = 0.5;
            for d = {[0.4 0.2], [0.4 0], [0 0.4]}
                radii = d{1}/2;
                [V, T] = phx.shape.Cone("Diameter", d{1}, "Height", h, "ElementResolution", 3).generateVolumetricMesh;
                tc.verifyEqual(size(T, 2), 10);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [~, ~, k] = unique(F, "rows");
                tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2);
                rho = vecnorm(V(:, 1:2), 2, 2);
                radius = radii(1) + (radii(2) - radii(1))*(V(:, 3)/h + 0.5);
                tc.verifyLessThan(max(rho - radius), 1e-12);
                ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
                E = [reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)];
                middle = reshape(T(:, 5:10), [], 1);
                side = abs(rho(E(:, 1)) - radius(E(:, 1))) < 1e-12 & abs(rho(E(:, 2)) - radius(E(:, 2))) < 1e-12;
                tc.verifyEqual(rho(middle(side)), radius(middle(side)), "AbsTol", 1e-12);
                tc.verifyEqual(V(middle(~side), :), (V(E(~side, 1), :) + V(E(~side, 2), :))/2, "AbsTol", 1e-15);
                volume = pi*h/3*(radii(1)^2 + radii(1)*radii(2) + radii(2)^2);
                tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), volume, "RelTol", 0.005);
                if any(radii == 0)
                    tip = h/2*(2*find(radii == 0) - 3);
                    tc.verifyEqual(nnz(abs(V(:, 3) - tip) < 1e-12), 1, "One apex vertex.");
                end
            end
        end

        function coneResolutionCutsTheThinnerSize(tc)
            % As for a cylinder, across the larger diameter
            tc.verifyEqual(tc.layers(phx.shape.Cone("Diameter", [0.1 0.05], "Height", 1, "ElementResolution", 2)), 20);
            tc.verifyEqual(tc.layers(phx.shape.Cone("Diameter", [0.5 1], "Height", 1, "ElementResolution", [4 6])), 6);
            tc.verifyError(@() phx.shape.Cone("ElementResolution", [1 2 3]), "phx:Cone:badResolution");
        end

        function coneSurfaceMeshSpreadsItsVertices(tc)
            % Truncated and sharp cones, the apex at either end: a closed
            % surface facing out, its vertices on the cone, a sharp cone
            % with one apex vertex, and the vertices spread evenly enough
            % that their mean lies near the centroid of the surface
            h = 1;
            for d = {[1 0.5], [1 0], [0 1]}
                radii = d{1}/2;
                [V, F] = phx.shape.Cone("Diameter", d{1}, "Height", h, "ElementResolution", 4).generateSurfaceMesh;
                E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
                [~, ~, k] = unique(E, "rows");
                tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
                tc.verifyEqual(unique(F(:))', 1:size(V, 1));
                enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
                volume = pi*h/3*(radii(1)^2 + radii(1)*radii(2) + radii(2)^2);
                tc.verifyGreaterThan(enclosed, 0.85*volume, "Wound outwards, close to the cone.");
                tc.verifyLessThan(enclosed, volume);
                rho = vecnorm(V(:, 1:2), 2, 2);
                radius = radii(1) + (radii(2) - radii(1))*(V(:, 3)/h + 0.5);
                onSide = abs(rho - radius) < 1e-12;
                onEnd = abs(abs(V(:, 3)) - h/2) < 1e-12 & rho <= radius + 1e-12;
                tc.verifyTrue(all(onSide | onEnd), "Every vertex on the cone.");
                if any(radii == 0)
                    tip = h/2*(2*find(radii == 0) - 3);
                    tc.verifyEqual(nnz(abs(V(:, 3) - tip) < 1e-12), 1, "One apex vertex.");
                end
                A = vecnorm(cross(V(F(:, 2), :) - V(F(:, 1), :), V(F(:, 3), :) - V(F(:, 1), :), 2), 2, 2);
                centroid = sum(A.*(V(F(:, 1), 3) + V(F(:, 2), 3) + V(F(:, 3), 3))/3)/sum(A);
                tc.verifyEqual(mean(V(:, 3)), centroid, "AbsTol", 0.03*h);
            end
        end

        function coneMeshFollowsItsAxis(tc)
            [V, T] = phx.shape.Cone("Diameter", [0.4 0], "Height", 1, "Axis", "y").generateVolumetricMesh;
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo; hi], [-0.2 -0.5 -0.2; 0.2 0.5 0.2], "AbsTol", 1e-12);
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0, "Turned, not mirrored.");
        end

        function capsuleVolumetricMeshFillsTheCapsule(tc)
            % With and without a cylindrical part: positive tetrahedra with
            % matching faces (the ends join the cylinder face to face), the
            % surface corners and the middles of the surface edges on the
            % capsule, the others halfway, and close to its volume
            r = 0.2;
            for h = [0.5 0]
                s = phx.shape.Capsule("Diameter", 2*r, "Height", h, "ElementResolution", 3);
                [V, T] = s.generateVolumetricMesh;
                tc.verifyEqual(size(T, 2), 10);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [faces, ~, k] = unique(F, "rows");
                uses = accumarray(k, 1);
                tc.verifyLessThanOrEqual(max(uses), 2);
                distance = @(P) vecnorm(P - [0 0 1].*min(max(P(:, 3), -h/2), h/2), 2, 2);
                outer = faces(uses == 1, :);
                tc.verifyEqual(distance(V(unique(outer), :)), repmat(r, numel(unique(outer)), 1), "AbsTol", 1e-12);
                tc.verifyLessThan(max(distance(V)), r*(1 + 1e-12));
                surface = unique(sort([outer(:, [1 2]); outer(:, [2 3]); outer(:, [1 3])], 2), "rows");
                ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
                E = sort([reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)], 2);
                middle = reshape(T(:, 5:10), [], 1);
                on = ismember(E, surface, "rows");
                tc.verifyEqual(distance(V(middle(on), :)), repmat(r, nnz(on), 1), "AbsTol", 1e-12);
                tc.verifyEqual(V(middle(~on), :), (V(E(~on, 1), :) + V(E(~on, 2), :))/2, "AbsTol", 1e-15);
                tc.verifyEqual(1000*sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), s.computeMass, "RelTol", 0.01);
            end
        end

        function capsuleResolutionCutsTheCylindricalPart(tc)
            % A scalar is the number of cells across the diameter, the
            % cylindrical part cut into cells about as long; a vector gives
            % the cells across the diameter and along the Height. Counted by
            % the corners on the axis between the ends.
            tc.verifyEqual(tc.capsuleLayers(phx.shape.Capsule("Diameter", 0.1, "Height", 1, "ElementResolution", 2)), 20);
            tc.verifyEqual(tc.capsuleLayers(phx.shape.Capsule("Diameter", 0.5, "Height", 1, "ElementResolution", [4 6])), 6);
            tc.verifyError(@() phx.shape.Capsule("ElementResolution", [1 2 3]), "phx:Capsule:badResolution");
        end

        function capsuleSurfaceMeshSpreadsItsVertices(tc)
            % A closed surface facing out, its vertices on the capsule and
            % spread evenly enough that their mean distance from the middle
            % lies near that of the surface; along its axis too
            r = 0.25;
            for h = [1 0]
                s = phx.shape.Capsule("Diameter", 2*r, "Height", h, "ElementResolution", 8, "Axis", "y");
                [V, F] = s.generateSurfaceMesh;
                E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
                [~, ~, k] = unique(E, "rows");
                tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
                tc.verifyEqual(unique(F(:))', 1:size(V, 1));
                enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
                tc.verifyGreaterThan(enclosed, 0.9*s.computeMass/1000, "Wound outwards, close to the capsule.");
                tc.verifyLessThan(enclosed, s.computeMass/1000);
                P = V(:, [3 1 2]);   % the axis y to z
                tc.verifyEqual(vecnorm(P - [0 0 1].*min(max(P(:, 3), -h/2), h/2), 2, 2), repmat(r, size(V, 1), 1), "AbsTol", 1e-12);
                A = vecnorm(cross(V(F(:, 2), :) - V(F(:, 1), :), V(F(:, 3), :) - V(F(:, 1), :), 2), 2, 2);
                centroid = sum(A.*abs(V(F(:, 1), 2) + V(F(:, 2), 2) + V(F(:, 3), 2))/3)/sum(A);
                tc.verifyEqual(mean(abs(V(:, 2))), centroid, "AbsTol", 0.03*(h + 2*r));
            end
        end

        function tubeVolumetricMeshFillsTheWall(tc)
            % Straight, tapered and closed at one end: positive tetrahedra
            % with matching faces (across the seam too), inside the wall,
            % the middles of the edges on the outside and on the bore on
            % them, the others halfway, and close to the volume of the wall
            t = 0.05;
            h = 0.4;
            for d = {[0.3 0.3], [0.2 0.4], [0 0.3]}
                bore = d{1}/2;
                [V, T] = phx.shape.Tube("InnerDiameter", d{1}, "WallThickness", t, "Height", h, ...
                    "ElementResolution", [2 16 4]).generateVolumetricMesh;
                tc.verifyEqual(size(T, 2), 10);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [~, ~, k] = unique(F, "rows");
                tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2);
                rho = vecnorm(V(:, 1:2), 2, 2);
                inner = bore(1) + (bore(2) - bore(1))*(V(:, 3)/h + 0.5);
                tc.verifyGreaterThan(min(rho - inner), -1e-12);
                tc.verifyLessThan(max(rho - inner), t + 1e-12);
                ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
                E = [reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)];
                middle = reshape(T(:, 5:10), [], 1);
                onBore = @(i) abs(rho(i) - inner(i)) < 1e-12;
                onOutside = @(i) abs(rho(i) - inner(i) - t) < 1e-12;
                bores = onBore(E(:, 1)) & onBore(E(:, 2));
                outsides = onOutside(E(:, 1)) & onOutside(E(:, 2));
                tc.verifyTrue(all(onBore(middle(bores))) && all(onOutside(middle(outsides))));
                rest = ~bores & ~outsides;
                tc.verifyEqual(V(middle(rest), :), (V(E(rest, 1), :) + V(E(rest, 2), :))/2, "AbsTol", 1e-15);
                outer = bore + t;
                wall = pi*h/3*((outer(1)^2 + outer(1)*outer(2) + outer(2)^2) - (bore(1)^2 + bore(1)*bore(2) + bore(2)^2));
                tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), wall, "RelTol", 0.005);
            end
        end

        function tubeResolutionCutsTheWall(tc)
            % A scalar is the number of cells across the thinner of the wall
            % and the height, the wall cut around and along into cells about
            % as long; a vector gives the cells across, around and along.
            % Counted by the layers along the axis and the corners per ring.
            s = phx.shape.Tube("InnerDiameter", 0.3, "WallThickness", 0.1, "Height", 0.5, "ElementResolution", 2);
            tc.verifyEqual(tc.layers(s), 10);
            [V, T] = s.generateVolumetricMesh;
            P = V(unique(T(:, 1:4)), :);
            tc.verifyEqual(nnz(abs(P(:, 3) - 0.25) < 1e-12), 3*round(2*pi*0.2/0.05), "3 rings of 25 corners on the top.");
            [V, T] = phx.shape.Tube("InnerDiameter", 0.3, "WallThickness", 0.1, "Height", 0.5, ...
                "ElementResolution", [1 12 3]).generateVolumetricMesh;
            P = V(unique(T(:, 1:4)), :);
            tc.verifyEqual(nnz(abs(P(:, 3) - 0.25) < 1e-12), 2*12);
            tc.verifyEqual(size(T, 1), 6*1*12*3);
            [~, T] = phx.shape.Tube().generateVolumetricMesh;
            tc.verifySize(T, [6*1*24*8 10], "One cell across the wall, 24 around, 8 along by default.");
            tc.verifyError(@() phx.shape.Tube("ElementResolution", [1 2]), "phx:Tube:badResolution");
        end

        function tubeSurfaceMeshClosesAroundTheWall(tc)
            % Open, tapered and closed at one end: a closed surface facing
            % out, every vertex on the outside, the bore or an end
            t = 0.05;
            h = 0.4;
            for d = {[0.3 0.3], [0 0.3]}
                bore = d{1}/2;
                s = phx.shape.Tube("InnerDiameter", d{1}, "WallThickness", t, "Height", h, "ElementResolution", [1 24 6]);
                [V, F] = s.generateSurfaceMesh;
                E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
                [~, ~, k] = unique(E, "rows");
                tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
                tc.verifyEqual(unique(F(:))', 1:size(V, 1));
                enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
                outer = bore + t;
                wall = pi*h/3*((outer(1)^2 + outer(1)*outer(2) + outer(2)^2) - (bore(1)^2 + bore(1)*bore(2) + bore(2)^2));
                tc.verifyEqual(enclosed, wall, "RelTol", 0.05, "Wound outwards, close to the wall.");
                rho = vecnorm(V(:, 1:2), 2, 2);
                inner = bore(1) + (bore(2) - bore(1))*(V(:, 3)/h + 0.5);
                onWall = abs(rho - inner) < 1e-12 | abs(rho - inner - t) < 1e-12;
                onEnd = abs(abs(V(:, 3)) - h/2) < 1e-12 & rho >= inner - 1e-12 & rho <= inner + t + 1e-12;
                tc.verifyTrue(all(onWall | onEnd), "Every vertex on the wall.");
            end
        end

        function revolutionVolumetricMeshFillsTheSolid(tc)
            % Solid with steps, solid closed by a disc at an open end,
            % solid turning back (a cup) and a hollow loop: positive
            % tetrahedra with matching faces, every corner in the section,
            % the middles of the edges either halfway or on the profile,
            % and close to the volume of the solid
            for p = tc.revolutionProfiles
                s = phx.shape.Revolution("Profile", p.profile, "ElementResolution", p.resolution);
                [V, T] = s.generateVolumetricMesh;
                tc.verifyEqual(size(T, 2), 10);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0, p.name);
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [~, ~, k] = unique(F, "rows");
                tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2, p.name);
                tc.verifyEqual(unique(T(:))', 1:size(V, 1));
                rz = [vecnorm(V(:, 1:2), 2, 2) V(:, 3)];
                corners = unique(T(:, 1:4));
                section = p.solid(:, [2 1]);
                inside = inpolygon(rz(corners, 1), rz(corners, 2), section(:, 1), section(:, 2)) ...
                    | tc.profileDistance(section, rz(corners, :)) < 1e-12;
                tc.verifyTrue(all(inside), p.name + ": every corner in the section.");
                ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
                E = [reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)];
                middle = reshape(T(:, 5:10), [], 1);
                halfway = vecnorm(V(middle, :) - (V(E(:, 1), :) + V(E(:, 2), :))/2, 2, 2) < 1e-15;
                onProfile = tc.profileDistance(section, rz(middle, :)) < 1e-12;
                tc.verifyTrue(all(halfway | onProfile), p.name);
                tc.verifyTrue(any(~halfway), p.name + ": some middles moved onto the surface.");
                tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), p.volume, "RelTol", 0.01, p.name);
            end
        end

        function revolutionRimMiddlesLieOnTheRim(tc)
            % The middles of the edges around a ring at a corner of the
            % profile lie on that ring, not on the end face: a coarse
            % cylinder (6 sectors) keeps nearly its volume
            [V, T] = phx.shape.Revolution("Profile", [-0.5 0; -0.5 0.15; 0.5 0.15; 0.5 0], ...
                "ElementResolution", 2).generateVolumetricMesh;
            rho = vecnorm(V(:, 1:2), 2, 2);
            onRim = abs(rho - 0.15) < 1e-12 & abs(abs(V(:, 3)) - 0.5) < 1e-12;
            ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
            middles = cell(6, 1);
            for e = 1:6
                around = all(onRim(T(:, ends(e, :))), 2) & V(T(:, ends(e, 1)), 3) == V(T(:, ends(e, 2)), 3);
                middles{e} = T(around, 4 + e);
            end
            middles = vertcat(middles{:});
            tc.assertNotEmpty(middles);
            tc.verifyEqual(rho(middles), repmat(0.15, size(middles)), "AbsTol", 1e-12);
            tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), pi*0.15^2, "RelTol", 0.005);
        end

        function revolutionResolutionCutsTheSection(tc)
            % A scalar is the number of cells across the typical thickness
            % of the section, the diameter of a solid cylinder, with as
            % many sectors as make the cells about square at its radius; a
            % vector gives the sectors. Counted by the corners on the rim
            % of the top and the heights of the corners on the side.
            cylinder = [-0.5 0; -0.5 0.15; 0.5 0.15; 0.5 0];
            s = phx.shape.Revolution("Profile", cylinder);
            tc.verifyEqual(s.ElementResolution, 2, "Two cells across by default.");
            [V, T] = s.generateVolumetricMesh;
            [top, heights] = rim(V, T);
            tc.verifyEqual(top, round(2*pi*0.15/0.15), "Cells 0.15 long around the rim.");
            tc.verifyEqual(heights, round(1/0.15) + 1, "Cells 0.15 long along the side.");
            s.ElementResolution = [2 10];
            [V, T] = s.generateVolumetricMesh;
            tc.verifyEqual(rim(V, T), 10);
            [V, F] = s.generateSurfaceMesh;
            tc.verifyEqual(rim(V, F), 10, "The surface takes the same sectors.");

            function [top, heights] = rim(V, T)
                C = V(unique(T(:, 1:min(4, end))), :);
                onSide = abs(vecnorm(C(:, 1:2), 2, 2) - 0.15) < 1e-12;
                top = nnz(onSide & abs(C(:, 3) - 0.5) < 1e-12);
                heights = numel(uniquetol(C(onSide, 3), 1e-9));
            end
        end

        function revolutionResolutionIsValidated(tc)
            for bad = {[2 2], [1 2 3], 0, 1.5, [2 NaN], NaN, []}
                tc.verifyError(@() phx.shape.Revolution("ElementResolution", bad{1}), "phx:Revolution:badResolution");
            end
            empty = phx.shape.Revolution();
            tc.verifyError(@() empty.generateVolumetricMesh, "phx:Revolution:noSection");
            tc.verifyError(@() empty.generateSurfaceMesh, "phx:Revolution:noSection");
        end

        function revolutionSurfaceMeshClosesAroundTheSolid(tc)
            % A closed surface facing out, every vertex on the profile, a
            % ring at every corner of the profile off the axis, and close
            % to the volume of the solid
            for p = tc.revolutionProfiles
                s = phx.shape.Revolution("Profile", p.profile, "ElementResolution", p.resolution*2);
                [V, F] = s.generateSurfaceMesh;
                E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
                [~, ~, k] = unique(E, "rows");
                tc.verifyEqual(unique(accumarray(k, 1))', 2, p.name + ": a closed surface.");
                tc.verifyEqual(unique(F(:))', 1:size(V, 1));
                enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
                tc.verifyEqual(enclosed, p.volume, "RelTol", 0.03, p.name + ": wound outwards, close to the solid.");
                section = p.solid(:, [2 1]);
                rz = [vecnorm(V(:, 1:2), 2, 2) V(:, 3)];
                tc.verifyLessThan(max(tc.profileDistance(section, rz)), 1e-12, p.name + ": every vertex on the profile.");
                corners = section(section(:, 1) > 0, :);
                kept = arrayfun(@(i) min(vecnorm(rz - corners(i, :), 2, 2)), 1:size(corners, 1));
                tc.verifyLessThan(max(kept), 1e-12, p.name + ": the corners kept.");
            end
        end

        function revolutionMeshFollowsItsAxis(tc)
            s = phx.shape.Revolution("Profile", [-0.5 0; -0.5 0.2; 0.5 0.2; 0.5 0], "Axis", "x");
            [V, T] = s.generateVolumetricMesh;
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo; hi], [-0.5 -0.2 -0.2; 0.5 0.2 0.2], "AbsTol", 1e-12);
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0, "Turned, not mirrored.");
            [V, F] = s.generateSurfaceMesh;
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo(1) hi(1)], [-0.5 0.5], "AbsTol", 1e-12);
            enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
            tc.verifyGreaterThan(enclosed, 0, "Wound outwards.");
        end

        function sphereResolutionIsValidated(tc)
            for bad = {[1 2], 0, 1.5, NaN, []}
                tc.verifyError(@() phx.shape.Sphere("ElementResolution", bad{1}), "phx:Sphere:badResolution");
            end
        end

        function extrusionVolumetricMeshFillsTheSolid(tc)
            % Straight, tapered, bent at a corner and swept along an arc:
            % positive tetrahedra with matching faces, every vertex used,
            % and close to the volume of the solid
            square = 0.05*[-1 -1; 1 -1; 1 1; -1 1];
            a = linspace(0, pi, 30)';
            cases = {
                "bar", {"Spine", [0 0 0; 0 0 1]}, 2, 0.01
                "tapered", {"Spine", [0 0 0; 0 0 0.5], "Scale", [1 1; 0.4 0.6]}, 2, 0.005*(1 - 0.5 + 0.08)
                "L bend", {"Spine", [0 0 0; 0.5 0 0; 0.5 0.5 0]}, 2, NaN
                "arc", {"Spine", [cos(a) sin(a) zeros(30, 1)]}, [2 12], pi*1*0.01      % Pappus
                };
            for c = 1:size(cases, 1)
                s = phx.shape.Extrusion("Profile", square, cases{c, 2}{:}, "ElementResolution", cases{c, 3});
                [V, T] = s.generateVolumetricMesh;
                tc.verifyEqual(size(T, 2), 10);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0, cases{c, 1});
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [~, ~, k] = unique(F, "rows");
                tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2, cases{c, 1});
                tc.verifyEqual(unique(T(:))', 1:size(V, 1));
                volume = cases{c, 4};
                if isnan(volume)
                    volume = s.computeVolume;
                end
                tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), volume, "RelTol", 0.002, cases{c, 1});
            end
        end

        function extrusionMiddlesFollowTheSpine(tc)
            % Straight, the middles of the edges lie halfway; along an arc,
            % those on the outer side lie on its circle
            square = 0.05*[-1 -1; 1 -1; 1 1; -1 1];
            [V, T] = phx.shape.Extrusion("Spine", [0 0 0; 0 0 1], "Profile", square).generateVolumetricMesh;
            ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
            E = [reshape(T(:, ends(:, 1)), [], 1) reshape(T(:, ends(:, 2)), [], 1)];
            middle = reshape(T(:, 5:10), [], 1);
            tc.verifyEqual(V(middle, :), (V(E(:, 1), :) + V(E(:, 2), :))/2, "AbsTol", 1e-15);
            a = linspace(0, pi, 61)';
            [V, T] = phx.shape.Extrusion("Spine", [cos(a) sin(a) zeros(61, 1)], "Profile", square, ...
                "ElementResolution", [2 6]).generateVolumetricMesh;
            rho = vecnorm(V(:, 1:2), 2, 2);
            outer = abs(rho(T(:, 1:4)) - 1.05) < 1e-12;
            middles = cell(6, 1);
            for e = 1:6
                middles{e} = T(all(outer(:, ends(e, :)), 2), 4 + e);
            end
            middles = vertcat(middles{:});
            tc.assertNotEmpty(middles);
            tc.verifyLessThan(max(abs(rho(middles) - 1.05)), 1e-12, ...
                "The middles on the outer side on its circle, not on a chord.");
        end

        function extrusionResolutionCutsTheProfile(tc)
            % A scalar is the number of cells across the typical thickness
            % of the profile, with layers about as long along the spine; a
            % vector gives the layers along the whole spine, at least one
            % per straight piece between bends. Counted by the distinct
            % heights of the corners and by the corners per layer.
            square = 0.05*[-1 -1; 1 -1; 1 1; -1 1];
            s = phx.shape.Extrusion("Spine", [0 0 0; 0 0 1], "Profile", square);
            tc.verifyEqual(s.ElementResolution, 2, "Two cells across by default.");
            [V, T] = s.generateVolumetricMesh;
            C = V(unique(T(:, 1:4)), :);
            tc.verifyEqual(numel(uniquetol(C(:, 3), 1e-9)), 21, "Layers 0.05 long.");
            perLayer = nnz(abs(C(:, 3)) < 1e-12);
            tc.verifyEqual(size(C, 1), 21*perLayer);
            s.ElementResolution = [2 5];
            [V, T] = s.generateVolumetricMesh;
            tc.verifyEqual(numel(uniquetol(V(unique(T(:, 1:4)), 3), 1e-9)), 6);
            [V, T] = phx.shape.Extrusion("Spine", [0 0 0; 0.5 0 0; 0.5 0.5 0], "Profile", square, ...
                "ElementResolution", [2 4]).generateVolumetricMesh;
            tc.verifyEqual(numel(unique(T(:, 1:4))), 5*perLayer, "Two layers on each leg.");
            tc.verifyTrue(any(all(abs(V - [0.5 0 0]) < 1e-12, 2)), "A layer at the bend.");
        end

        function extrusionResolutionIsValidated(tc)
            for bad = {[1 2 3], 0, 1.5, [2 0], NaN, []}
                tc.verifyError(@() phx.shape.Extrusion("ElementResolution", bad{1}), "phx:Extrusion:badResolution");
            end
            empty = phx.shape.Extrusion();
            tc.verifyError(@() empty.generateVolumetricMesh, "phx:Extrusion:noSection");
            tc.verifyError(@() empty.generateSurfaceMesh, "phx:Extrusion:noSection");
        end

        function extrusionZeroScaleCollapses(tc)
            % A profile scaled to a line or a point at an end: the
            % tetrahedra left without volume dropped, the rest a wedge or a
            % pyramid of matching faces
            square = 0.05*[-1 -1; 1 -1; 1 1; -1 1];
            for c = {[0 1; 1 1], 0.01/2; [0 0; 1 1], 0.01/3}'
                [V, T] = phx.shape.Extrusion("Spine", [0 0 0; 0 0 1], "Profile", square, ...
                    "Scale", c{1}).generateVolumetricMesh;
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
                F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
                [~, ~, k] = unique(F, "rows");
                tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2);
                % Less only the slivers flattened at the collapsed end
                tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), c{2}, "RelTol", 1e-3);
            end
        end

        function extrusionFoldedSpineIsAnError(tc)
            % A spine that bends more sharply than the profile is wide
            a = linspace(0, pi, 30)';
            s = phx.shape.Extrusion("Spine", 0.05*[cos(a) sin(a) zeros(30, 1)], ...
                "Profile", 0.1*[-1 -1; 1 -1; 1 1; -1 1], "ElementResolution", [2 20]);
            tc.verifyError(@() s.generateVolumetricMesh, "phx:Extrusion:folded");
        end

        function extrusionSurfaceMeshClosesAroundTheSolid(tc)
            % The boundary of the volumetric mesh: closed, facing out, close
            % to the volume, its vertices about the size of the cells apart
            square = 0.05*[-1 -1; 1 -1; 1 1; -1 1];
            for spine = {[0 0 0; 0 0 1], [0 0 0; 0.5 0 0; 0.5 0.5 0]}
                s = phx.shape.Extrusion("Spine", spine{1}, "Profile", square);
                [V, F] = s.generateSurfaceMesh;
                E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
                [edges, ~, k] = unique(E, "rows");
                tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
                tc.verifyEqual(unique(F(:))', 1:size(V, 1));
                enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
                tc.verifyEqual(enclosed, s.computeVolume, "RelTol", 1e-9, "Wound outwards.");
                L = vecnorm(V(edges(:, 1), :) - V(edges(:, 2), :), 2, 2);
                tc.verifyLessThan(max(L), 0.05*sqrt(5) + 1e-9, "Cells about 0.05 long.");
            end
        end

        function extrusionMeshFollowsItsAxis(tc)
            s = phx.shape.Extrusion("Spine", [0 0 -0.5; 0 0 0.5], "Profile", 0.1*[-1 -2; 1 -2; 1 2; -1 2], "Axis", "x");
            [V, T] = s.generateVolumetricMesh;
            [lo, hi] = bounds(V, 1);
            tc.verifyEqual([lo(1) hi(1)], [-0.5 0.5], "AbsTol", 1e-12, "The spine along x.");
            tc.verifyEqual(sort(hi(2:3) - lo(2:3)), [0.2 0.4], "AbsTol", 1e-12);
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0, "Turned, not mirrored.");
        end

        function meshFillsASolidMesh(tc)
            % A triangulated sphere: positive tetrahedra with matching
            % faces, every vertex used, no corner outside, none folded by
            % its middles, and close to the volume of the triangle mesh
            s = tc.sphereMesh("ElementResolution", 8);
            [V, T] = s.generateVolumetricMesh;
            tc.verifyEqual(size(T, 2), 10);
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
            F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
            [~, ~, k] = unique(F, "rows");
            tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2);
            tc.verifyEqual(unique(T(:))', 1:size(V, 1));
            tc.verifyLessThanOrEqual(max(vecnorm(V(unique(T(:, 1:4)), :), 2, 2)), 0.5 + 1e-12, "No corner outside.");
            tc.verifyFalse(tc.folded(V, T), "No tetrahedron folded by its middles.");
            tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), s.computeVolume, "RelTol", 0.005);
        end

        function meshResolutionDividesTheBoundingBox(tc)
            % A scalar counts the cells across the longest side of the
            % bounding box, the others as close to cubes as whole numbers
            % allow; a vector gives them. A box gets six tetrahedra in each
            % cell.
            [Vb, ~, Fb] = phx.internal.Geometry.triBox([0.4 0.2 0.1]);
            s = phx.shape.Mesh("Vertices", Vb, "Faces", Fb);
            tc.verifyEqual(s.ElementResolution, 24, "24 cells across the longest side by default.");
            tc.verifyEqual(s.ElementDivisions, [24 12 6]);
            s.ElementResolution = 4;
            tc.verifyEqual(s.ElementDivisions, [4 2 1]);
            [~, T] = s.generateVolumetricMesh;
            tc.verifySize(T, [6*4*2*1 10]);
            s.ElementResolution = [5 1 3];
            tc.verifyEqual(s.ElementDivisions, [5 1 3]);
            [~, T] = s.generateVolumetricMesh;
            tc.verifySize(T, [6*5*1*3 10]);
            tc.verifyEqual(phx.shape.Mesh("Vertices", Vb, "Faces", Fb, "Scale", [1 3 1]).ElementDivisions, [16 24 4], ...
                "The divisions follow the scaled box.");
        end

        function meshResolutionIsValidated(tc)
            for bad = {[1 2], [1 2 3 4], 0, 1.5, [2 2 -1], NaN, []}
                tc.verifyError(@() phx.shape.Mesh("ElementResolution", bad{1}), "phx:Mesh:badResolution");
            end
        end

        function meshIgnoresHolesAndWinding(tc)
            % Every other face wound the other way and every fiftieth left
            % out: still a positive, conforming mesh of nearly the volume
            [Vs, Fs] = phx.internal.Geometry.geodesicSphere(6);
            Fs(1:2:end, :) = Fs(1:2:end, [1 3 2]);
            Fs = Fs(mod(1:size(Fs, 1), 50) ~= 0, :);
            [V, T] = phx.shape.Mesh("Vertices", 0.5*Vs, "Faces", Fs, "ElementResolution", 8).generateVolumetricMesh;
            tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
            F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
            [~, ~, k] = unique(F, "rows");
            tc.verifyLessThanOrEqual(max(accumarray(k, 1)), 2);
            tc.verifyEqual(sum(phx.internal.Geometry.tetrahedraVolumes(V, T)), tc.sphereMesh().computeVolume, "RelTol", 0.01);
        end

        function meshFollowsScaleAndCentering(tc)
            % The mesh fills the solid where it is drawn: centred or not,
            % scaled, and mirrored without turning a tetrahedron inside out
            [Vb, ~, Fb] = phx.internal.Geometry.triBox([0.4 0.2 0.1]);
            Vb = Vb + [1 2 3];
            for c = {true, [0 0 0], [1 1 1]; false, [1 2 3], [1 1 1]; true, [0 0 0], [-2 1 1]}'
                s = phx.shape.Mesh("Vertices", Vb, "Faces", Fb, "Centered", c{1}, "Scale", c{3});
                [V, T] = s.generateVolumetricMesh;
                [lo, hi] = bounds(V, 1);
                cell = max([0.4 0.2 0.1].*abs(c{3})./s.ElementDivisions);
                tc.verifyEqual((lo + hi)/2, c{2}.*c{3}, "AbsTol", cell/2);
                tc.verifyEqual(hi - lo, [0.4 0.2 0.1].*abs(c{3}), "AbsTol", cell);
                tc.verifyGreaterThan(min(tc.volumes(V, T)), 0);
            end
        end

        function meshThinnerThanACellIsAnError(tc)
            % A hollow box with walls far thinner than a cell leaves no
            % tetrahedra; the error says what resolution would
            [Vo, ~, Fo] = phx.internal.Geometry.triBox([1 1 1]);
            [Vi, ~, Fi] = phx.internal.Geometry.triBox([0.996 0.996 0.996]);
            s = phx.shape.Mesh("Vertices", [Vo; Vi], "Faces", [Fo; size(Vo, 1) + Fi(:, [1 3 2])]);
            tc.verifyError(@() s.generateVolumetricMesh, "phx:Mesh:tooThin");
            tc.verifyError(@() s.generateSurfaceMesh, "phx:Mesh:tooThin");
        end

        function meshSurfaceMeshClosesAroundTheSolid(tc)
            % The boundary of the volumetric mesh: closed, facing out, close
            % to the volume
            s = tc.sphereMesh("ElementResolution", 8);
            [V, F] = s.generateSurfaceMesh;
            E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);
            [~, ~, k] = unique(E, "rows");
            tc.verifyEqual(unique(accumarray(k, 1))', 2, "A closed surface.");
            tc.verifyEqual(unique(F(:))', 1:size(V, 1));
            enclosed = sum(dot(V(F(:, 1), :), cross(V(F(:, 2), :), V(F(:, 3), :), 2), 2))/6;
            tc.verifyEqual(enclosed, s.computeVolume, "RelTol", 0.03, "Wound outwards.");
        end

        function shapesWithoutAMeshSayNo(tc)
            % A shape that generates no mesh
            s = phx.shape.Rock();
            tc.verifyError(@() s.generateVolumetricMesh, "phx:Shape:noVolumetricMesh");
            tc.verifyError(@() s.generateSurfaceMesh, "phx:Shape:noSurfaceMesh");
        end
    end

    methods (Static, Access = private)
        function n = layers(shape)
            % Layers of cells along z: the distinct heights of the corners
            [V, T] = shape.generateVolumetricMesh;
            n = numel(uniquetol(V(unique(T(:, 1:4)), 3), 1e-9)) - 1;
        end

        function n = capsuleLayers(shape)
            % Layers of cells along the cylindrical part: the distinct
            % heights of the corners between the ends
            [V, T] = shape.generateVolumetricMesh;
            z = V(unique(T(:, 1:4)), 3);
            n = numel(uniquetol(z(abs(z) <= shape.Height/2 + 1e-12), 1e-9)) - 1;
        end

        function v = volumes(V, T)
            a = V(T(:, 1), :);
            v = dot(cross(V(T(:, 2), :) - a, V(T(:, 3), :) - a, 2), V(T(:, 4), :) - a, 2)/6;
        end

        function p = revolutionProfiles()
            % Profiles [axis radius] of solids of revolution, the solids
            % they bound (an open end closed by a disc), the
            % ElementResolution to mesh them with and their volumes
            shaft = [-0.5 0; -0.5 0.05; 0 0.05; 0 0.1; 0.3 0.1; 0.3 0.04; 0.5 0.04; 0.5 0];
            cup = [-0.1 0; -0.1 0.1; 0.1 0.1; 0.1 0.09; -0.09 0.09; -0.09 0];
            ring = [-0.05 0.4; -0.05 0.5; 0.05 0.5; 0.05 0.4; -0.05 0.4];
            p = struct("name", {"stepped shaft", "open cone", "cup", "ring"}, ...
                "profile", {shaft, [0 0; 1 0.3], cup, ring}, ...
                "solid", {shaft, [0 0; 1 0.3; 1 0], cup, ring}, ...
                "resolution", {2, 2, [1 24], 2}, ...
                "volume", {pi*(0.05^2*0.5 + 0.1^2*0.3 + 0.04^2*0.2), pi*0.3^2/3, ...
                    pi*(0.1^2*0.2 - 0.09^2*0.19), pi*(0.5^2 - 0.4^2)*0.1});
        end

        function d = profileDistance(profile, P)
            % Distances of the points P [r z] to the polyline profile [r z]
            d = inf(size(P, 1), 1);
            for k = 1:size(profile, 1) - 1
                a = profile(k, :);
                e = profile(k + 1, :) - a;
                t = max(0, min(1, ((P - a)*e')/sum(e.^2)));
                d = min(d, vecnorm(P - (a + t.*e), 2, 2));
            end
        end

        function s = sphereMesh(varargin)
            % A triangulated sphere of radius 0.5 as a mesh shape
            [V, F] = phx.internal.Geometry.geodesicSphere(6);
            s = phx.shape.Mesh("Vertices", 0.5*V, "Faces", F, varargin{:});
        end

        function bad = folded(V, T)
            % Whether a Kx10 tetrahedron has a Jacobian not positive at a
            % Gauss point of the four-point rule, as the engine checks
            near = 0.585410196624968;
            far = 0.138196601125011;
            ends = [1 2; 2 3; 1 3; 1 4; 2 4; 3 4];
            dL = [-1 -1 -1; eye(3)];
            bad = false;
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
                bad = bad || any(~(d > 0));
            end
        end
    end

end
