classdef Resistance < phx.base.Object
%phx.Resistance Environmental drag on bodies
%
%   Resistance object allows you to apply a resistance force to one or more
%   bodies, depending on the movement of each body relative to the environment.
%
%   phx.Resistance(bodies) creates a Resistance object and assigns it to all given
%   bodies. All assigned bodies share the same environmental parameters.
%
%   phx.Resistance(___, name, value, ...) creates a Resistance object and sets
%   property values according to the given name-value pairs.
%
%   See also phx.Buoyancy, phx.Thruster, phx.Spring

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private)
        ehs
        hL
        XYZData
    end

    properties
        % Drag force factors (N, N*s/m, N*s^2/m^2, ...)
        % On each world axis
        % F = -sign(v)*(f(1) + f(2)*|v| + f(3)*v^2 + ...), v the velocity
        % component relative to the environment.
        VelocityFactors (1, :) double = [0]
        
        % Linear velocity of the environment (m/s); the environment moves at
        % point p with EnvironmentLinearVelocity +
        % cross(EnvironmentAngularVelocity, p - EnvironmentOrigin)
        EnvironmentLinearVelocity (1, 3) double = [0 0 0]

        % Angular velocity of the environment (rad/s) about EnvironmentOrigin
        EnvironmentAngularVelocity (1, 3) double = [0 0 0]

        % Point about which the environment rotates (m, world frame)
        EnvironmentOrigin (1, 3) double = [0 0 0]

        % Drawn force vector length per unit force (m/N)
        ForceVectorSize (1, 1) double = 0.001
    end

    % Former names, kept for a transition period; they warn and will be
    % removed in a future release
    properties (Dependent, Hidden)
        EnvironmentVelocity
        EnvironmentTwist
    end

    methods
        function obj = Resistance(Parents, Options)
            arguments
                Parents (1, :) {mustBeNonempty, mustBeA(Parents, "phx.Body")}
                Options.?phx.Resistance
            end

            % Set default values
            obj.SimulationOrder = "before";
            obj.RedrawOrder = "after";
            obj.ParentAxes = Parents(1).ParentAxes;

            % Process input arguments; a failure leaves no half-built object
            % attached to the parents
            try
                obj.Parents = addChild(Parents, obj);
                phx.internal.applyArguments(Options, obj);
            catch err
                obj.abandon(Parents);
                rethrow(err);
            end

            % Create graphics objects
            obj.hL = matlab.graphics.primitive.world.LineStrip('Parent', obj.Graphics, 'LineWidth', 0.5, 'ColorBinding', 'object', 'ColorData', uint8([obj.Color*255 255]'), 'Layer', phx.internal.choose({'middle', 'front'}, obj.Overlay + 1));
        end

        function value = get.EnvironmentVelocity(obj)
            warnRenamed("EnvironmentVelocity", "EnvironmentLinearVelocity");
            value = obj.EnvironmentLinearVelocity;
        end

        function set.EnvironmentVelocity(obj, value)
            warnRenamed("EnvironmentVelocity", "EnvironmentLinearVelocity");
            obj.EnvironmentLinearVelocity = value;
        end

        function value = get.EnvironmentTwist(obj)
            warnRenamed("EnvironmentTwist", "EnvironmentAngularVelocity");
            value = obj.EnvironmentAngularVelocity;
        end

        function set.EnvironmentTwist(obj, value)
            warnRenamed("EnvironmentTwist", "EnvironmentAngularVelocity");
            obj.EnvironmentAngularVelocity = value;
        end
    end

    methods (Access = protected)
        function valid = initObject(obj, world)
            % Prepare constant data
            P = obj.Parents;
            n = numel(P);
            obj.ehs = zeros(1, n, 'uint64');
            for a = 1:n
                obj.ehs(a) = P{a}.ObjectHandle;
            end

            valid = true;
        end

        function destroyObject(obj)
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                P = obj.Parents;
                n = numel(P);
                % Scalar indexing into a local copy of Matrix avoids the
                % temporary of Matrix(13:15), see phx.Monopole.bodyPositions
                pos = zeros(3, n);
                for a = 1:n
                    m = P{a}.Matrix;
                    pos(1, a) = m(13);
                    pos(2, a) = m(14);
                    pos(3, a) = m(15);
                end

                if any(obj.VelocityFactors)
                    v = zeros(3, n);
                    ve = obj.EnvironmentLinearVelocity;
                    we = obj.EnvironmentAngularVelocity;
                    oe = obj.EnvironmentOrigin;
                    for a = 1:n
                        pp = P{a}.Position;
                        pv = P{a}.LinearVelocity;
                        v(:, a) = (pv - ve - cross(we, pp - oe))';
                    end
                    pow = permute(0:numel(obj.VelocityFactors)-1, [3 1 2]);
                    fk = permute(obj.VelocityFactors, [3 1 2]);
                    F = -sum(abs(v).^pow.*fk, 3).*sign(v);
                    phxEngine('apply', world, obj.ehs, 'centralforce', F, false);
                else
                    F = zeros(3, n);
                end

                % Interleave the start and end points of the drawn force
                % vectors
                obj.XYZData = reshape([pos; pos + F*obj.ForceVectorSize], size(pos, 1), []);
            end
        end

        function updateView(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};
                obj.hL.VertexData = single(obj.XYZData);
            end
        end
    end

end

function warnRenamed(oldName, newName)
%warnRenamed Warns that a former property name of Resistance is used.
    msg = "Resistance." + oldName + " was renamed to " + newName + ...
        "; the name " + oldName + " will be removed in a future release.";
    if oldName == "EnvironmentTwist"
        msg = msg + " The environment now rotates by the right-hand rule, " + ...
            "opposite to PHX 1.x: negate a value written for PHX 1.x.";
    end
    warning("phx:Resistance:renamedProperty", "%s", msg);
end
