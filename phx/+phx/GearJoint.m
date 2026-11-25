classdef GearJoint < phx.base.Joint
%phx.GearJoint Gear joint (coupled rotation of two bodies)
%
%   Gear joint couples the rotations of two bodies about their joint axes
%   with a defined ratio of their angular velocities. It constrains this one
%   relation only, so each body is normally held by a joint of its own as
%   well (for example a phx.RevoluteJoint). The rotation axis is the Z axis
%   of the joint coordinate systems of both connected bodies.
%
%   phx.GearJoint(bodyA, bodyB) creates a joint between two bodies A and B
%   with the rotation axes aligned to axis Z of the local coordinate system
%   of each body.
%   Custom direction vectors of rotation axes can be set using the AxisA
%   and AxisB properties. Ratio and the axes are read when the simulation
%   starts; later changes have no effect.
%
%   phx.GearJoint(___, name, value, ...) creates a joint and sets property
%   values according to the given name-value pairs.
%
%   See also phx.RevoluteJoint

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters
%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private)
        hL
        hM
    end

    properties
        % Gear ratio, Ratio = teeth of B / teeth of A
        % The joint holds wA + Ratio*wB = 0 for the angular velocities
        % about the two joint axes, so 1 turns the bodies in opposite
        % senses, like meshing gears.
        Ratio (1, 1) double = 1
    end

    methods
        function obj = GearJoint(ParentA, ParentB, Options)
            arguments
                ParentA (1, 1) {mustBeA(ParentA, "phx.Body")}
                ParentB (1, 1) {mustBeA(ParentB, "phx.Body")}
                Options.?phx.GearJoint
            end

            % Set default values
            obj.SimulationOrder = "none";
            obj.RedrawOrder = "after";
            obj.ParentAxes = ParentA.ParentAxes;

            % Process input arguments; a failure leaves no half-built object
            % attached to the parents
            try
                obj.Parents = addChild([ParentA ParentB], obj);
                phx.internal.applyArguments(Options, obj);
            catch err
                obj.abandon([ParentA ParentB]);
                rethrow(err);
            end

            % Create graphics objects
            clr = uint8([obj.Color*255 255]');
            obj.hL = matlab.graphics.primitive.world.LineStrip('Parent', obj.Graphics, 'LineWidth', 1.0, 'ColorBinding', 'object', 'ColorData', clr, 'Layer', phx.internal.choose({'middle', 'front'}, obj.Overlay + 1));
            obj.hM = matlab.graphics.primitive.world.Marker('Parent', obj.Graphics, 'EdgeColorData', clr, 'Style', 'circle', 'Size', 10, 'Layer', phx.internal.choose({'middle', 'front'}, obj.Overlay + 1));
            phx.GearJoint.updateView({obj});
        end
    end

    methods (Access = protected)
        function valid = initObject(obj, world)
            valid = obj.checkObject;
            if valid && isempty(obj.ObjectHandle)
                % The engine takes the constraint parameters only as it creates
                % the constraint, so the constraint is built once and then kept
                % across pipeline rebuilds. Properties changed after that do not
                % reach it.
                obj.WorldHandle = world;
                obj.ObjectHandle = phxEngine('add', world, 'gear', [obj.Parents{1}.ObjectHandle obj.Parents{2}.ObjectHandle], ...
                    obj.TransformA, obj.TransformB, obj.MutualCollisions, obj.Ratio);
            end
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
        end

        function updateView(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                pa = phx.internal.transformPoint(obj.Parents{1}.Matrix, obj.PointA);
                pb = phx.internal.transformPoint(obj.Parents{2}.Matrix, obj.PointB);
                vd = single([pa' pb']);

                obj.hL.VertexData = vd;
                obj.hM.VertexData = vd;
            end
        end
    end

end