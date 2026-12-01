classdef tFieldForces < PhxTestCase
%tFieldForces Pairwise forces of phx.Monopole and phx.Dipole.
%
%   phx.Monopole and phx.Dipole compute their per-step forces in
%   phx.internal.computeMonopoleForces and phx.internal.computeDipoleForces
%   (MEX builds, with .m fallbacks). The kernel tests check them against
%   hand-computed values and against an independent sum over all ordered
%   pairs of charges of either sign; the kernels visit each pair once and
%   use Newton's third law, which the pair sum would expose if they broke it.
%   The .m fallbacks, which a MEX build shadows, give the MEX results. The
%   kernel tests need no engine and no graphics.
%
%   The object tests check what the classes add: the charges and dipole
%   axes expanded from one value, the potential Energy, and, in one engine
%   step, the forces reaching the bodies - a dipole's at its poles, set out
%   along Axis in the body frame, so that they turn the body too.
%
%   See also phx.Monopole, phx.Dipole

%   Copyright 2026 HUMUSOFT s.r.o.

    methods (Test)
        function likeChargesRepelByCoulomb(tc)
            % F1 = Attractivity*q1*q2*(p2 - p1)/r^3; the default
            % Attractivity of -1 pushes like charges apart
            F = phx.internal.computeMonopoleForces([0 2; 0 0; 0 0], [3; 5], -1);
            tc.verifyEqual(F, [-15/4 15/4; 0 0; 0 0], "AbsTol", 1e-14);
        end

        function monopoleForceFallsWithDistanceSquared(tc)
            pos = [0 1; 0 1; 0 1]/sqrt(3);
            F1 = phx.internal.computeMonopoleForces(pos, [1; 1], -1);
            F2 = phx.internal.computeMonopoleForces(2*pos, [1; 1], -1);
            tc.verifyEqual(vecnorm(F1(:, 1)), 1, "RelTol", 1e-14);
            tc.verifyEqual(F2, F1/4, "RelTol", 1e-14);
        end

        function monopoleScalesWithAttractivity(tc)
            [pos, q] = tc.randomConfiguration(6);
            F1 = phx.internal.computeMonopoleForces(pos, q, 1);
            F2 = phx.internal.computeMonopoleForces(pos, q, -2.5);
            tc.verifyEqual(F2, -2.5*F1, "RelTol", 1e-14);
        end

        function monopoleMatchesPairSum(tc)
            [pos, q] = tc.randomConfiguration(40);
            F = phx.internal.computeMonopoleForces(pos, q, -1);
            Fref = tFieldForces.pairSum(pos, q, 1:40, -1);
            tc.verifyEqual(F, Fref, "AbsTol", 1e-12*max(abs(Fref), [], "all"));
        end

        function monopoleSingleAndEmptyGroup(tc)
            tc.verifyEqual(phx.internal.computeMonopoleForces([1; 2; 3], 4, -1), zeros(3, 1));
            tc.verifySize(phx.internal.computeMonopoleForces(zeros(3, 0), zeros(0, 1), -1), [3 0]);
        end

        function ownPolesDoNotInteract(tc)
            % A lone dipole feels nothing: its two poles belong to one body
            F = phx.internal.computeDipoleForces([1 -1; 0 0; 0 0], 2, -1);
            tc.verifyEqual(F, zeros(3, 2));
        end

        function twoCollinearDipoles(tc)
            % Poles on the x axis: body 1 has +1 at 0 and -1 at -1, body 2
            % has +1 at 3 and -1 at 2 (columns: +poles first, then -poles)
            pos = [0 3 -1 2; 0 0 0 0; 0 0 0 0];
            F = phx.internal.computeDipoleForces(pos, [1; 1], -1);
            % e.g. the +pole of body 1: pushed by +3 (-3/27), pulled by -2 (2/8)
            Fx = [-3/27 + 2/8, ...                 % + of body 1
                  3/27 - 1/16, ...                 % + of body 2
                  4/64 - 3/27, ...                 % - of body 1
                  -2/8 + 3/27];                    % - of body 2
            tc.verifyEqual(F, [Fx; zeros(2, 4)], "AbsTol", 1e-14);
        end

        function dipoleMatchesPairSum(tc)
            n = 20;
            [pos, q] = tc.randomConfiguration(2*n);
            q = q(1:n);
            F = phx.internal.computeDipoleForces(pos, q, -1);
            Fref = tFieldForces.pairSum(pos, [q; -q], [1:n 1:n], -1);
            tc.verifyEqual(F, Fref, "AbsTol", 1e-12*max(abs(Fref), [], "all"));
        end

        function fallbacksMatchTheMEX(tc)
            % The .m fallbacks run only where a platform has no MEX build;
            % here they are run beside the MEX on the same input
            n = 20;
            [pos, q] = tc.randomConfiguration(2*n);
            monopole = tc.kernelFallback("computeMonopoleForces");
            dipole = tc.kernelFallback("computeDipoleForces");
            F = phx.internal.computeMonopoleForces(pos, q, -1.5);
            tc.verifyEqual(monopole(pos, q, -1.5), F, "AbsTol", 1e-12*max(abs(F), [], "all"));
            F = phx.internal.computeDipoleForces(pos, q(1:n), -1.5);
            tc.verifyEqual(dipole(pos, q(1:n), -1.5), F, "AbsTol", 1e-12*max(abs(F), [], "all"));
        end

        function chargesAndAxesExpandFromOneValue(tc)
            % A scalar Charge (or none: 1) is every body's, a single Axis
            % row too; a count that fits no body is refused and leaves
            % nothing attached
            b = [tc.spawnBody([0 0 0]) tc.spawnBody([1 0 0]) tc.spawnBody([2 0 0])];
            tc.verifyEqual(phx.Monopole(b).Charge, [1; 1; 1]);
            tc.verifyEqual(phx.Monopole(b, "Charge", 2).Charge, [2; 2; 2]);
            d = phx.Dipole(b, "Axis", [0 0 0.1]);
            tc.verifyEqual(d.Axis, repmat([0 0 0.1], 3, 1));
            n = numel(b(1).Children);
            tc.verifyError(@() phx.Monopole(b, "Charge", [1 2]), "phx:Monopole:chargeSize");
            tc.verifyError(@() phx.Dipole(b, "Charge", [1 2]), "phx:Dipole:chargeSize");
            tc.verifyError(@() phx.Dipole(b, "Axis", [1 0 0; 0 1 0]), "phx:Dipole:axisSize");
            tc.verifyNumElements(b(1).Children, n, "A failed construction must leave nothing behind.");
        end

        function energyIsThePairPotential(tc)
            % -Attractivity*sum(q1*q2/r) over the pairs of bodies, and of
            % poles of different bodies for dipoles: like charges pushed
            % apart store a positive energy
            b = [tc.spawnBody([0 0 0]) tc.spawnBody([2 0 0])];
            tc.verifyEqual(phx.Monopole(b, "Charge", [3; 5]).Energy, 15/2, "RelTol", 1e-12);
            % Collinear dipoles of twoCollinearDipoles: + at 0 and 3, - at -1 and 2
            b = [tc.spawnBody([-0.5 0 0]) tc.spawnBody([2.5 0 0])];
            d = phx.Dipole(b, "Axis", [0.5 0 0]);
            expected = 1/3 - 1/2 - 1/4 + 1/3;   % ++, +-, -+, -- across the bodies
            tc.verifyEqual(d.Energy, expected, "RelTol", 1e-12);
        end
    end

    methods (Test, TestTags = {'Engine'})
        function monopolesPushBothBodies(tc)
            % Like charges 3 and 5, 2 m apart: 15/4 N on each, apart
            tc.requireEngine;
            b = [tc.spawnBody([0 0 0], "Mass", 1) tc.spawnBody([2 0 0], "Mass", 1)];
            tc.addTeardown(@() delete(b));
            phx.Monopole(b, "Charge", [3; 5]);
            [F, ~] = tc.loadsOfOneStep(b);
            tc.verifyEqual(F, [-15/4 0 0; 15/4 0 0], "AbsTol", 1e-4);
        end

        function dipoleForcesActAtThePoles(tc)
            % A body turned a quarter about z, its Axis along its x and so
            % along world y, and a second one off along x: each takes the
            % sum of the forces on its poles and their moments about its
            % centre, the poles set out along Axis turned with the body
            tc.requireEngine;
            b = [tc.spawnBody([0 0 0], "Mass", 1, "Inertia", [1 1 1], "EulerAngles", [0 0 pi/2]), ...
                tc.spawnBody([1 0.2 0], "Mass", 1, "Inertia", [1 1 1])];
            tc.addTeardown(@() delete(b));
            q = [5; 4];
            phx.Dipole(b, "Charge", q, "Axis", [0.2 0 0; 0 0.1 0]);
            d = [0 0.2 0; 0 0.1 0];           % the pole offsets in world axes
            centres = [0 0 0; 1 0.2 0];
            Fp = phx.internal.computeDipoleForces([centres + d; centres - d]', q, -1);
            Fe = Fp(:, 1:2)' + Fp(:, 3:4)';
            Te = cross(d, Fp(:, 1:2)', 2) + cross(-d, Fp(:, 3:4)', 2);
            [F, T] = tc.loadsOfOneStep(b);
            tol = 1e-4*max(abs([Fe Te]), [], "all");
            tc.verifyEqual(F, Fe, "AbsTol", tol, "Forces");
            tc.verifyEqual(T, Te, "AbsTol", tol, "Torques");
            tc.assertGreaterThan(max(abs(Te), [], "all"), 0.1, "Premise: the poles turn the bodies.");
        end
    end

    methods (Access = private)
        function [F, T] = loadsOfOneStep(tc, bodies)
            % The force (rows per body) and the torque that turned the
            % bodies of unit mass and inertia in one step of 1 ms without
            % gravity, read off their velocities (float in the engine, so
            % good to about 1e-5 of the load)
            dt = 0.001;
            sim = phx.Simulation(bodies, "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));
            sim.step(dt, 1, -1);
            F = vertcat(bodies.LinearVelocity)/dt;
            T = vertcat(bodies.AngularVelocity)/dt;
        end

        function [pos, q] = randomConfiguration(tc, n)
            % Reproducible scatter with no two points closer than 0.1
            s = RandStream("twister", "Seed", n);
            pos = zeros(3, 0);
            while size(pos, 2) < n
                p = 4*rand(s, 3, 1) - 2;
                if isempty(pos) || min(vecnorm(pos - p)) > 0.1
                    pos(:, end + 1) = p; %#ok<AGROW> small test set
                end
            end
            q = 2*rand(s, n, 1) - 1;
            tc.assertSize(pos, [3 n]);
        end
    end

    methods (Static, Access = private)
        function F = pairSum(pos, q, body, k)
            % Reference: every point against every point of another body
            n = size(pos, 2);
            F = zeros(3, n);
            for i = 1:n
                for j = 1:n
                    if body(i) ~= body(j)
                        d = pos(:, j) - pos(:, i);
                        F(:, i) = F(:, i) + k*q(i)*q(j)*d/norm(d)^3;
                    end
                end
            end
        end
    end

end
