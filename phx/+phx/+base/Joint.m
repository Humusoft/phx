classdef Joint < phx.base.Object
%phx.base.Joint Superclass for custom kinematic joints
%
%   Abstract superclass for kinematic constraints connecting two bodies
%   (A and B). Concrete joints (see below) derive from it and define the
%   actual constraint; this class provides what all of them share:
%
%   - the joint coordinate systems TransformA and TransformB, given in the
%     local space of the respective body, together with the PointA, PointB,
%     AxisA, AxisB, EulerAnglesA, EulerAnglesB, AxisAngleA and AxisAngleB
%     helpers that read and write parts of them;
%   - the joint coordinates Angle and Distance;
%   - the reaction force and torque feedback ForceA, TorqueA, ForceB and
%     TorqueB;
%   - the MutualCollisions switch.
%
%   A joint whose constraint has a single distinguished axis (one it rotates
%   about or slides along) should take it as the Z axis of the joint coordinate
%   systems.
%
%   A joint keeps both joint coordinate systems in coincidence, except for the
%   degrees of freedom it leaves free (e.g. the rotation of a revolute joint).
%   If there is a mismatch of coordinate systems in the initial pose (except
%   the free direction), the solver simply pulls the bodies together over the
%   following steps.
%
%   See also phx.RevoluteJoint, phx.PrismaticJoint, phx.CylindricalJoint,
%   phx.SphericalJoint, phx.FixedJoint, phx.GearJoint, phx.GenericJoint,
%   phx.BushingJoint

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

    properties
        % Enable mutual collisions of connected bodies
        MutualCollisions (1, 1) logical = false

        % Joint coordinate system in the local space of body A (4x4)
        TransformA (4, 4) double = eye(4)

        % Joint coordinate system in the local space of body B (4x4)
        TransformB (4, 4) double = eye(4)
    end

    properties (Dependent)
        % Position of the connecting point in the local space of body A
        PointA (1, 3) double

        % Position of the connecting point in the local space of body B
        PointB (1, 3) double

        % Normalized direction of the joint axis in the local space of body A
        % Setting it turns TransformA so that its Z axis points this way;
        % the X and Y axes of the two joint frames are not aligned by it.
        AxisA (1, 3) double

        % Normalized direction of the joint axis in the local space of body B
        % Setting it turns TransformB so that its Z axis points this way;
        % the X and Y axes of the two joint frames are not aligned by it.
        AxisB (1, 3) double

        % Orientation of the joint coordinate system on body A (Euler
        % angles in z->y->x order)
        EulerAnglesA (1, 3) double

        % Orientation of the joint coordinate system on body B (Euler
        % angles in z->y->x order)
        EulerAnglesB (1, 3) double

        % Orientation of the joint coordinate system on body A (axis and
        % angle)
        AxisAngleA (1, 4) double

        % Orientation of the joint coordinate system on body B (axis and
        % angle)
        AxisAngleB (1, 4) double
    end

    % Read-only joint state
    properties (Dependent, SetAccess = private)
        % Angle of the second joint coordinate system about the joint axis
        % The part of the relative rotation that turns about the axis, measured
        % from the first coordinate system, positive by the right-hand rule and
        % wrapped to [-pi, pi].
        Angle (1, 1) double

        % Distance of the second joint coordinate system along the joint axis
        % The part of the relative offset that lies along the axis, measured
        % from the first coordinate system and positive on its positive side.
        Distance (1, 1) double

        % Force the joint exerted on body A in the last step (N, world frame)
        ForceA (1, 3) double

        % Torque the joint exerted on body A in the last step (N*m, world frame)
        % About the centre of mass of body A.
        TorqueA (1, 3) double

        % Force the joint exerted on body B in the last step (N, world frame)
        ForceB (1, 3) double

        % Torque the joint exerted on body B in the last step (N*m, world frame)
        % About the centre of mass of body B.
        TorqueB (1, 3) double
    end

    methods
        function set.PointA(obj, value)
            obj.TransformA(13:15) = value;
        end

        function value = get.PointA(obj)
            m = obj.TransformA;
            value = [m(13) m(14) m(15)];
        end

        function set.PointB(obj, value)
            obj.TransformB(13:15) = value;
        end

        function value = get.PointB(obj)
            m = obj.TransformB;
            value = [m(13) m(14) m(15)];
        end

        function set.AxisA(obj, value)
            if ~any(value)
                error("phx:Joint:invalidAxis", "AxisA must be a nonzero direction vector.");
            end
            obj.TransformA(1:3, 1:3) = phx.internal.Math.alignZ(obj.TransformA(1:3, 1:3), value);
        end

        function value = get.AxisA(obj)
            m = obj.TransformA;
            value = [m(9) m(10) m(11)];
        end

        function set.AxisB(obj, value)
            if ~any(value)
                error("phx:Joint:invalidAxis", "AxisB must be a nonzero direction vector.");
            end
            obj.TransformB(1:3, 1:3) = phx.internal.Math.alignZ(obj.TransformB(1:3, 1:3), value);
        end

        function value = get.AxisB(obj)
            m = obj.TransformB;
            value = [m(9) m(10) m(11)];
        end

        function set.EulerAnglesA(obj, value)
            obj.TransformA(1:3, 1:3) = phx.internal.Math.rot321(value);
        end

        function value = get.EulerAnglesA(obj)
            value = phx.internal.Math.decomp321(obj.TransformA); % reads only the rotation part
        end

        function set.EulerAnglesB(obj, value)
            obj.TransformB(1:3, 1:3) = phx.internal.Math.rot321(value);
        end

        function value = get.EulerAnglesB(obj)
            value = phx.internal.Math.decomp321(obj.TransformB); % reads only the rotation part
        end

        function value = get.AxisAngleA(obj)
            value = phx.internal.Math.decompAA(obj.TransformA); % reads only the rotation part
        end

        function set.AxisAngleA(obj, value)
            obj.TransformA(1:3, 1:3) = phx.internal.Math.rotAA(value(1:3), value(4));
        end

        function value = get.AxisAngleB(obj)
            value = phx.internal.Math.decompAA(obj.TransformB); % reads only the rotation part
        end

        function set.AxisAngleB(obj, value)
            obj.TransformB(1:3, 1:3) = phx.internal.Math.rotAA(value(1:3), value(4));
        end

        function value = get.Angle(obj)
            p = obj.Parents;
            if numel(p) == 2
                Ma = p{1}.Matrix*obj.TransformA;
                Mb = p{2}.Matrix*obj.TransformB;
                xb = Mb(1:3)'; % X axis of frame B
                value = atan2(Ma(5:7)*xb, Ma(1:3)*xb);
            else
                value = NaN;
            end
        end

        function value = get.Distance(obj)
            p = obj.Parents;
            if numel(p) == 2
                Ma = p{1}.Matrix*obj.TransformA;
                Mb = p{2}.Matrix*obj.TransformB;
                value = (Mb(13:15) - Ma(13:15))*Ma(9:11)';
            else
                value = NaN;
            end
        end

        function value = get.ForceA(obj)
            if ~isempty(obj.ObjectHandle)
                F = phxEngine('get', obj.WorldHandle, obj.ObjectHandle, 'feedback');
                value = F(:, 1)';
            else
                value = [NaN NaN NaN];
            end
        end

        function value = get.TorqueA(obj)
            if ~isempty(obj.ObjectHandle)
                F = phxEngine('get', obj.WorldHandle, obj.ObjectHandle, 'feedback');
                value = F(:, 2)';
            else
                value = [NaN NaN NaN];
            end
        end

        function value = get.ForceB(obj)
            if ~isempty(obj.ObjectHandle)
                F = phxEngine('get', obj.WorldHandle, obj.ObjectHandle, 'feedback');
                value = F(:, 3)';
            else
                value = [NaN NaN NaN];
            end
        end

        function value = get.TorqueB(obj)
            if ~isempty(obj.ObjectHandle)
                F = phxEngine('get', obj.WorldHandle, obj.ObjectHandle, 'feedback');
                value = F(:, 4)';
            else
                value = [NaN NaN NaN];
            end
        end        
    end

    methods (Access = protected)
        function valid = checkObject(obj)
            % A joint constrains exactly two bodies, so it can only run while
            % both of them are still there.
            valid = numel(obj.Parents) == 2 && all(cellfun(@isvalid, obj.Parents));
        end

        function destroyObject(obj)
            % Every joint is a single engine constraint, so they all tear it
            % down the same way. Concrete joints only build it in initObject.
            if ~isempty(obj.ObjectHandle)
                phxEngine('remove', obj.WorldHandle, obj.ObjectHandle);
                obj.ObjectHandle = [];
            end
        end

    end

end
