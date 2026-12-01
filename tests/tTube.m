classdef tTube < PhxTestCase
%tTube Tests for the phx.shape.Tube geometry.
%
%   The property and mass tests are pure - computeMass is a method on a value
%   class. The mesh tests need a graphics session because the triangulation is
%   read back off the drawn primitive, and the envelope tests need the engine.
%
%   See also phx.shape.Tube, tShapeMass, tRevolutionEnvelope

%   Copyright 2026 HUMUSOFT s.r.o.

    properties
        Ax      % axes of the mesh tests, made by the first one that draws
    end

    properties (TestParameter)
        % Bores at the negative and the positive end of the axis
        Bore = struct("straight", [0.8 0.8], "tapered", [0.9 0.3], "closed", [0.9 0])
    end

    % --- Properties and mass --------------------------------------------
    methods (Test)
        function outerSizeFollowsTheBoreAndTheWall(tc)
            % A single bore is a straight tube, read back as a pair at the
            % negative and the positive end of the axis
            s = phx.shape.Tube("InnerDiameter", 0.8, "WallThickness", 0.1);
            tc.verifyEqual(s.InnerDiameter, [0.8 0.8]);
            tc.verifyEqual(s.Diameter, [1 1], "RelTol", 1e-12);
            tc.verifyEqual(s.Radius, [0.5 0.5], "RelTol", 1e-12);
            tc.verifyEqual(s.InnerRadius, [0.4 0.4], "RelTol", 1e-12);
            s.InnerDiameter = [0.8 0.4];
            tc.verifyEqual(s.Diameter, [1 0.6], "RelTol", 1e-12);
        end

        function settingTheOuterSizeKeepsTheWall(tc)
            % The stored pair is the bore and the wall, so writing an outer
            % dimension has to come back out of the dependent getter intact.
            s = phx.shape.Tube("WallThickness", 0.1);
            s.Diameter = 2;
            tc.verifyEqual(s.Diameter, [2 2], "RelTol", 1e-12);
            tc.verifyEqual(s.InnerDiameter, [1.8 1.8], "RelTol", 1e-12);
            s.Radius = [3 2];
            tc.verifyEqual(s.Diameter, [6 4], "RelTol", 1e-12);
            s.InnerRadius = 1;
            tc.verifyEqual(s.InnerDiameter, [2 2], "RelTol", 1e-12);
            tc.verifyEqual(s.WallThickness, 0.1, "RelTol", 1e-12);
        end

        function boreSizeIsValidated(tc)
            % One or two nonnegative bores, an outer size at least twice the
            % wall, a positive wall; a zero bore closes that end
            tc.verifyError(@() phx.shape.Tube("InnerDiameter", [1 -1]), "phx:Tube:badSize");
            tc.verifyError(@() phx.shape.Tube("InnerDiameter", [1 1 1]), "phx:Tube:badSize");
            s = phx.shape.Tube("WallThickness", 0.1);
            tc.verifyError(@() setfield(s, "Diameter", 0.1), "phx:Tube:badSize"); %#ok<SFLD>
            tc.verifyWarningFree(@() phx.shape.Tube("InnerDiameter", [0.5 0]));
        end

        function massIsTheOuterFrustumLessTheBore(tc, Bore)
            % The mesh of a straight, tapered or end-closed tube approaches
            % the difference of two frusta (phx.shape.Cone, whose formulas
            % tShapeMass checks): its mass, its centre of mass and its
            % moments about that centre follow from the two. Enough segments
            % that the faceted mesh converges on the ideal solid.
            t = 0.1;
            h = 2;
            tube = phx.shape.Tube("InnerDiameter", Bore, "WallThickness", t, ...
                "Height", h, "Segments", 720);
            [m, I, c] = tube.computeMass;
            [mo, Io, co] = phx.shape.Cone("Diameter", Bore + 2*t, "Height", h).computeMass;
            [mi, Ii, ci] = phx.shape.Cone("Diameter", Bore, "Height", h).computeMass;
            tc.verifyEqual(m, mo - mi, "RelTol", 1e-4);
            ce = (mo*co - mi*ci)/(mo - mi);
            tc.verifyEqual(c, ce, "AbsTol", 1e-4);
            io = Io(1) + mo*(co(3) - ce(3))^2 - Ii(1) - mi*(ci(3) - ce(3))^2;
            tc.verifyEqual(I, [io io Io(3) - Ii(3)], "RelTol", 1e-4);
        end
    end

    % --- Mesh ------------------------------------------------------------
    methods (Test, TestTags = {'Graphics'})
        function meshIsClosedAndFacesOutwards(tc)
            for d = {0.9, [0.9 0.45], [0.45 0.9], [0.9 0.09], [0.9 0], [0 0.9]}
                [V, F] = tc.meshOf(phx.shape.Tube("InnerDiameter", d{1}));
                tc.verifyTrue(isWatertight(V, F), ...
                    "Tube mesh has a hole at InnerDiameter = " + mat2str(d{1}));
                tc.verifyGreaterThan(signedVolume(V, F), 0, ...
                    "Tube mesh is wound inside out at InnerDiameter = " + mat2str(d{1}));
            end
        end

        function boreEndsFollowTheAxis(tc)
            % The first bore is at the negative end of the axis
            [V, ~] = tc.meshOf(phx.shape.Tube("InnerDiameter", [0.9 0.45], "Height", 1));
            tc.verifyEqual(endRadius(V, -1), 0.5, "AbsTol", 1e-6);
            tc.verifyEqual(endRadius(V, +1), 0.225 + 0.05, "AbsTol", 1e-6);

            [V, ~] = tc.meshOf(phx.shape.Tube("InnerDiameter", [0.45 0.9], "Height", 1));
            tc.verifyEqual(endRadius(V, +1), 0.5, "AbsTol", 1e-6);
        end

        function closedBoreLeavesJustTheWallAtTheTip(tc)
            % A zero bore pinches the end shut, so the tip is a disc as wide
            % as the wall is thick - not a degenerate point.
            s = phx.shape.Tube("InnerDiameter", [0.9 0], "WallThickness", 0.08);
            [V, ~] = tc.meshOf(s);
            tc.verifyEqual(endRadius(V, +1), 0.08, "AbsTol", 1e-6);
        end
    end

    % --- Collision envelopes ---------------------------------------------
    methods (Test, TestTags = {'Engine'})
        function everyEnvelopeBuildsABody(tc)
            tc.requireEngine;
            for env = ["concave" "convex" "cylinder"]
                b = phx.Body([], "Type", "static", ...
                    "Shape", phx.shape.Tube("Envelope", env));
                sim = phx.Simulation(b);
                tc.addTeardown(@() PhxTestCase.deleteIfValid(sim));
                tc.verifyWarningFree(@() sim.step(0.05, 5, -1), env);
                delete(sim);
                delete(b);
            end
        end

        function concaveBoreStaysOpen(tc)
            % The defining property of the shape: a body narrower than the
            % throat falls through, a wider one is caught by the taper.
            tc.requireEngine;
            zEnd = @(r) tc.dropBall(r);
            tc.verifyGreaterThan(zEnd(0.15), -0.5);  % caught, throat is 0.045
            tc.verifyLessThan(zEnd(0.02), -1);       % through and still falling
        end
    end

    methods (Access = private)
        function [V, F] = meshOf(tc, shape)
            % The primitive keeps its vertices in single precision, so
            % readings off it are only good to about 1e-6.
            % Triangulation of a shape, read back off the drawn primitive.
            if isempty(tc.Ax)
                tc.Ax = tc.prepareAxes;
            end
            cla(tc.Ax);
            shape.drawTo(tc.Ax);
            p = findobj(tc.Ax, "Type", "patch");
            tc.assertNotEmpty(p, "The shape drew no patch to read back.");
            V = p(1).Vertices;
            F = p(1).Faces;
        end

        function z = dropBall(tc, radius)
            ax = tc.prepareAxes;
            phx.Body(ax, "Type", "static", "Shape", ...
                phx.shape.Tube("InnerDiameter", [0.09 0.9], "Envelope", "concave", "Segments", 48));
            ball = phx.Body(ax, "Position", [0 0 0.8], ...
                "Shape", phx.shape.Sphere("Diameter", radius*2));
            sim = phx.Simulation(ax);
            sim.step(2, 1000, -1);
            z = ball.Position(3);
            delete(sim);
        end
    end

end

function r = endRadius(V, side)
% Largest radius about the z axis among the vertices at one end of the tube
k = V(:, 3)*side > 0.4*max(abs(V(:, 3)));
r = max(sqrt(sum(V(k, 1:2).^2, 2)));
end

function v = signedVolume(V, F)
a = V(F(:, 1), :); b = V(F(:, 2), :); c = V(F(:, 3), :);
v = sum(dot(a, cross(b, c, 2), 2))/6;
end

function ok = isWatertight(V, F)
% Every edge of a closed surface is shared by exactly two triangles
[~, ~, ic] = unique(round(V, 9), "rows");
G = ic(F);
E = sort([G(:, [1 2]); G(:, [2 3]); G(:, [3 1])], 2);
E(E(:, 1) == E(:, 2), :) = [];
[~, ~, ie] = unique(E, "rows");
ok = all(accumarray(ie, 1) == 2);
end
