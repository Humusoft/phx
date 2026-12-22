classdef Logger < phx.base.Object
%phx.Logger Data logger recording object properties over time
%
%   Logger records the values of any property of any PHX object over the
%   simulation.
%
%   It is also possible to record the value of one property of multiple objects,
%   multiple properties of one object and even multiple properties of multiple
%   objects, but then every object must have all of these properties.
%
%   All recorded data can be read directly from the Data property, or by individual
%   channels using the getChannel method. The list of channels can be obtained
%   using the dispChannels method.
%
%   phx.Logger(parents, "Parameters", ["PropName1", "PropName2"])
%   creates a logger that records the properties PropName1 and PropName2
%   of every object in parents (an array or a cell array).
%
%   phx.Logger(___, name, value, ...) creates a logger and sets property
%   values according to the given name-value pairs.
%
%   See also phx.Measure, phx.Trace, phx.Script

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters
%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private, Transient)
        % Recorded rows [time values], preallocated ahead; only the first
        % Count rows are valid
        AllData = []
        Count = 0
        ChannSizes = []
        NextTime = 0
        Getters
    end

    properties (Dependent, SetAccess = private)
        % Time axis of recorded channels. Each sample is taken at the
        % simulation step nearest to a multiple of 1/Frequency, so the
        % samples are unevenly spaced when the recording period is not a
        % multiple of the simulation step. Time is the start of that step; the values are the
        % state after it.
        Time

        % Values of all channels, one column per channel element
        % (getChannel returns a single channel)
        Data
    end

    properties
        % List of object properties that should be logged during the simulation
        Parameters (1, :) string

        % Desired recording frequency (the resulting frequency may be limited
        % by the simulation step)
        Frequency (1, 1) double = 10
    end

    methods
        function obj = Logger(Parents, Options)
            arguments
                Parents (1, :) {mustBeNonempty} % can be a cell array of different objects (inherited from phx.base.Object)
                Options.?phx.Logger
            end

            % Set default values            
            obj.SimulationOrder = "after";
            obj.RedrawOrder = "none";
            obj.ParentAxes = [];

            % Process input arguments; a failure leaves no half-built object
            % attached to the parents
            try
                obj.Parents = addChild(Parents, obj, "phx.base.Object");
                phx.internal.applyArguments(Options, obj);
            catch err
                obj.abandon(Parents);
                rethrow(err);
            end
        end

        function set.Parameters(obj, parameters)
            obj.ChannSizes = zeros(1, numel(obj.Parents)*numel(parameters));
            k = 1;
            for i = 1:numel(obj.Parents)
                for j = 1:numel(parameters)
                    obj.ChannSizes(k) = numel(obj.Parents{i}.(parameters(j)));
                    k = k + 1;
                end
            end
            obj.Parameters = parameters;
        end

        function time = get.Time(obj)
            % Before the first sample the buffer has no columns yet
            if obj.Count == 0
                time = zeros(0, 1);
                return
            end
            time = obj.AllData(1:obj.Count, 1);
        end

        function data = get.Data(obj)
            if obj.Count == 0
                data = zeros(0, sum(obj.ChannSizes));
                return
            end
            data = obj.AllData(1:obj.Count, 2:end);
        end

        function data = getChannel(obj, chann)
        %getChannel Recorded data of one channel
        %
        %   y = getChannel(logger, channID) returns the samples of channel
        %   channID, one row per sample. A channel is one property of one
        %   object; dispChannels lists the IDs.
        %
        % See also phx.Logger.dispChannels

            arguments
                obj
                chann (1, 1) double
            end

            c = (sum(obj.ChannSizes(1:chann-1))+1:sum(obj.ChannSizes(1:chann))) + 1;
            if obj.Count == 0
                data = zeros(0, numel(c));
                return
            end
            data = obj.AllData(1:obj.Count, c);
        end

        function dispChannels(obj)
        %dispChannels Display the channels and their IDs
        %
        %   dispChannels(logger) lists the channel IDs that getChannel takes.
        %
        % See also phx.Logger.getChannel

            disp(" ");
            disp("    Channels:");
            k = 1;
            for i = 1:numel(obj.Parents)
                for j = 1:numel(obj.Parameters)
                    disp("    "+k+" - Object"+i+"."+obj.Parameters(j));
                    k = k + 1;
                end
            end
            disp(" ");
        end
    end

    methods (Access = protected)
        function valid = checkObject(obj)
            % A logger reads whatever it is attached to.
            valid = all(cellfun(@isvalid, obj.Parents));
        end

        function valid = initObject(obj, world)
            % One getter per parameter, called with each parent; cheaper to
            % call than a getter with a captured parent
            parameters = obj.Parameters;
            obj.Getters = cell(1, numel(parameters));
            for k = 1:numel(parameters)
                obj.Getters{k} = str2func("@(p) p." + parameters(k));
            end

            valid = obj.checkObject;
        end

        function destroyObject(obj) %#ok<MANU> function prototype
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};
                % Samples lie on the grid n/Frequency; a step takes the grid
                % points up to its midpoint, i.e. those nearer to it than to
                % the next step. Both the test and the next point are worked
                % out from the same x, so a point exactly mid-step cannot be
                % taken twice, and no float sum has to match another bit for
                % bit.
                f = obj.Frequency;
                x = (time + dt/2)*f;
                if x >= round(obj.NextTime*f)
                    % Collect the pieces of the row and join them once
                    getters = obj.Getters;
                    parents = obj.Parents;
                    nG = numel(getters);
                    row = cell(numel(parents)*nG + 1, 1);
                    row{1} = time;
                    m = 1;
                    for j = 1:numel(parents)
                        p = parents{j};
                        for k = 1:nG
                            data = getters{k}(p);
                            m = m + 1;
                            row{m} = data(:);
                        end
                    end
                    newData = vertcat(row{:});
                    % Grow the buffer by doubling, so a long run copies the
                    % data a few times instead of once per sample
                    k = obj.Count + 1;
                    if k > size(obj.AllData, 1)
                        obj.AllData(max(2*k, 64), numel(newData)) = 0;
                    end
                    obj.AllData(k, :) = newData';
                    obj.Count = k;
                    % First grid point past this step; taken from the grid,
                    % not accumulated, so a long step leaves no backlog
                    obj.NextTime = (floor(x) + 1)/f;
                end
            end
        end

        function updateView(cellObjs, dt, time, world)
        end
    end

end