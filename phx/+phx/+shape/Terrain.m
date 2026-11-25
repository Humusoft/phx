classdef Terrain < phx.base.Shape
%phx.shape.Terrain Terrain height field
%
%   Visual appearance is a surface generated from the Height matrix sampled
%   over a rectangle of the given Size, optionally textured. The columns of
%   Height run along x and its rows along y, Height(1, 1) at the lowest x
%   and y. A texture is laid out the same way, image row 1 along the lowest
%   y, so an image of the same grid (or the Height matrix itself set as
%   Texture) lines up with the heights.
%
%   The rectangle is centred on the body origin, and height 0 of the
%   Height data lies at the origin.
%
%   The collision shape is a height field built in the engine from the same
%   data. A terrain is typically used as a static body.
%
%   phx.shape.Terrain() creates a shape with default parameters.
%
%   phx.shape.Terrain(Name, Value, ...) creates a shape and sets property
%   values according to the given name-value pairs.
%
%   See also phx.Body, phx.shape.Box

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> interface methods keep their full argument lists

    properties
        % Extent of the terrain rectangle along x and y
        Size (1, 2) double = [10 10]

        % Height matrix of the terrain rectangle, at least 2-by-2 samples
        Height (:, :) double {mustBeFinite, mustBeHeightGrid} = zeros(10)
    end

    methods
        function obj = Terrain(Options)
            arguments
                Options.?phx.shape.Terrain
            end

            % Process input arguments
            obj = phx.internal.applyArguments(Options, obj);
            if isnan(obj.Color(1))
                obj.Color = phx.base.Shape.newColor;
            end
        end

        function drawTo(obj, target)
            [V, N, F, T] = phx.internal.Geometry.terrain([obj.Size 1], obj.Height);

            primitive = obj.drawMesh(target, V, N, F, T, obj.getTexture);
            setappdata(primitive, "phxShape", obj);
        end

        function [volume, inertia, center] = computeVolume(~)
            % A height field encloses no volume, and a terrain is meant to
            % be static, where mass and inertia play no part: fixed
            % placeholders for the unusual dynamic case (at the default
            % density 1000 kg and 100 kg*m^2)
            volume = 1;
            inertia = [0.1 0.1 0.1];
            center = [0 0 0];
        end
    end

    methods (Access = {?phx.base.Shape, ?phx.base.Object})
        function eh = createBody(obj, body, primitive)
            % The engine takes the samples x by y; n samples span n - 1
            % intervals across the full Size, as the drawn surface does
            h = obj.Height';
            spacing = obj.Size./(size(h) - 1);
            eh = phxEngine('add', body.WorldHandle, 'terrain', body.TypeID, h, spacing, body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
        end
    end

end

function mustBeHeightGrid(h)
%mustBeHeightGrid Validates Height: at least two samples along each side
% The engine spaces the samples Size/(n - 1) apart, so it needs at least
% two of them along each side
    if size(h, 1) < 2 || size(h, 2) < 2
        error("phx:Terrain:heightSize", ...
            "Height must have at least 2-by-2 samples; it is %d-by-%d.", size(h, 1), size(h, 2));
    end
end
