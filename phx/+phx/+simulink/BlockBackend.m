classdef BlockBackend < handle
%phx.simulink.BlockBackend Support object for the PhxModel block

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

    properties
        Sim = phx.Simulation.empty
        hF = []
        hA = []
        Source (1, 1) string
        InputRefs (1, :) phx.simulink.ParameterReference
        OutputRefs (1, :) phx.simulink.ParameterReference
        Viewer (1, 1) logical = false
        RedrawSteps (1, 1) double {mustBeInteger, mustBeGreaterThanOrEqual(RedrawSteps, -1)} = 1   % as the redrawStep of phx.Simulation.step, counted in sample times
        StepCount (1, 1) double = 0            % sample times stepped since Start
        CameraResolution (1, :) double = []   % [H W]; non-empty/positive enables the rendered-image output port when the viewer is on
        CameraOn (1, 1) logical = false       % resolved in setup (needs the viewer)
        CameraPort (1, 1) double = 0           % index of the image output port
        DefaultCameraPosition (1, 3) double = [-10 -10 10]
        DefaultCameraTarget (1, 3) double = [0 0 0]
    end

    methods
    end

    methods (Static)
        % Build or load the scene of a source: the struct of a MAT file, or
        % what a scene function (.m, or a bare name on the path) returns.
        % The result is what phx.Simulation.addObjects takes. Used both to
        % run the block and to introspect its interface, so the two always
        % see the same scene.
        function scene = loadSource(source)
            arguments
                source (1, 1) string
            end

            [folder, name, ext] = fileparts(source);
            switch lower(ext)
                case ".mat"
                    scene = load(source);
                case {".m", ""}
                    if folder ~= ""
                        addpath(folder);
                    end
                    scene = feval(name);
                otherwise
                    error("phx:PhxModel:unsupportedSource", "Unsupported model source '%s'.", source);
            end
        end

        % Introspect a scene source without creating the physics engine.
        % Returns a struct array (one entry per object) with fields
        % Name, Class, Properties and Methods. Used for edit-time validation
        % and signal sizing of the PhxModel block.
        function iface = getModelInterface(source)
            arguments
                source (1, 1) string
            end

            objs = phx.simulink.BlockBackend.collectObjects(phx.simulink.BlockBackend.loadSource(source));

            iface = struct('Name', {}, 'Class', {}, 'Properties', {}, 'Methods', {});
            for i = 1:numel(objs)
                o = objs{i};
                iface(i) = struct( ...
                    'Name',       string(o.Name), ...
                    'Class',      string(class(o)), ...
                    'Properties', reshape(string(properties(o)), 1, []), ...
                    'Methods',    reshape(string(methods(o)), 1, []));
            end
        end

        % Width (number of elements) of a property, from class metadata only.
        % Returns NaN when the width cannot be determined statically (e.g.
        % unrestricted dimensions or non-numeric/defaultless properties).
        function w = propertyWidth(className, prop)
            arguments
                className (1, 1) string
                prop (1, 1) string
            end

            w = NaN;
            p = findobj(meta.class.fromName(className).PropertyList, 'Name', char(prop));
            if isempty(p)
                return
            end

            % 1) Fixed size validation, e.g. Position (1, 3) -> 3.
            if ~isempty(p.Validation) && ~isempty(p.Validation.Size)
                dims = p.Validation.Size;
                n = ones(1, numel(dims));
                fixed = true;
                for i = 1:numel(dims)
                    if isa(dims(i), 'meta.FixedDimension')
                        n(i) = dims(i).Length;
                    else
                        fixed = false; % unrestricted dimension (:)
                    end
                end
                if fixed
                    w = prod(n);
                    return
                end
            end

            % 2) Fall back to the numeric default value, e.g. [0 0 0] -> 3.
            if p.HasDefault && ~isempty(p.DefaultValue) && isnumeric(p.DefaultValue)
                w = numel(p.DefaultValue);
            end
        end

        % Validate references against a model interface, size bracket-less
        % references and classify their Kind. portKind labels the messages.
        function refs = resolveRefs(refs, iface, portKind)
            arguments
                refs phx.simulink.ParameterReference
                iface struct
                portKind (1, 1) string = "port"
            end

            names = [iface.Name];
            for i = 1:numel(refs)
                r = refs(i);
                idx = find(names == r.ObjectName, 1);
                if isempty(idx)
                    error("phx:PhxModel:objectNotFound", ...
                        "%s reference: object ""%s"" not found in the model.", portKind, r.ObjectName);
                end

                isProp = ismember(r.Property, iface(idx).Properties);
                if ~isProp
                    % Reserved seam: method ports are recognised but not yet supported.
                    if ismember(r.Property, iface(idx).Methods)
                        error("phx:PhxModel:methodPortsUnsupported", ...
                            "%s reference ""%s.%s"": method ports are not yet supported.", ...
                            portKind, r.ObjectName, r.Property);
                    end
                    error("phx:PhxModel:propertyNotFound", ...
                        "%s reference ""%s.%s"": no such public property.", ...
                        portKind, r.ObjectName, r.Property);
                end

                % An input port writes the property every step, so a read-only
                % one can only ever be an output. Checked here rather than at
                % the first write, which would fail mid-simulation.
                if portKind == "input" && ...
                        ~phx.simulink.BlockBackend.propertyIsSettable(iface(idx).Class, r.Property)
                    error("phx:PhxModel:propertyReadOnly", ...
                        "%s reference ""%s.%s"": the property is read-only and can be used as an output only.", ...
                        portKind, r.ObjectName, r.Property);
                end

                if isempty(r.Indices)
                    w = phx.simulink.BlockBackend.propertyWidth(iface(idx).Class, r.Property);
                    if isnan(w)
                        error("phx:PhxModel:cannotSizeProperty", ...
                            "%s reference ""%s.%s"": cannot determine signal width; specify indices, e.g. %s(1:N).", ...
                            portKind, r.ObjectName, r.Property, r.Property);
                    end
                    refs(i).Indices = 1:w;
                    refs(i).Size = w;
                end
            end
        end

        % List the properties of a class usable as signal ports: public,
        % non-hidden and with a statically determinable numeric width.
        % Returns a struct array with fields Name, Width and ReadOnly
        % (ReadOnly = not settable, so usable only as an output). Engine-free
        % (metadata only).
        function props = signalProperties(className)
            arguments
                className (1, 1) string
            end

            props = struct('Name', {}, 'Width', {}, 'ReadOnly', {});
            for p = meta.class.fromName(className).PropertyList'
                if p.Hidden || ~phx.simulink.BlockBackend.accessIsPublic(p.GetAccess)
                    continue
                end
                w = phx.simulink.BlockBackend.propertyWidth(className, p.Name);
                if isnan(w)
                    continue
                end
                settable = phx.simulink.BlockBackend.metaPropIsSettable(p);
                props(end + 1) = struct('Name', string(p.Name), 'Width', w, 'ReadOnly', ~settable); %#ok<AGROW>
            end
        end

        % True when a property can be written from outside the class, i.e. is
        % usable as an input port. A dependent property needs a set method.
        % Unknown properties fail open (reported settable) so that a reference
        % is never rejected on missing metadata alone.
        function tf = propertyIsSettable(className, prop)
            arguments
                className (1, 1) string
                prop (1, 1) string
            end

            tf = true;
            try
                pl = meta.class.fromName(className).PropertyList;
            catch
                return
            end
            i = find(string({pl.Name}) == prop, 1);
            if isempty(i)
                return
            end
            tf = phx.simulink.BlockBackend.metaPropIsSettable(pl(i));
        end

        % Settability of one meta.property (shared by the two callers above).
        function tf = metaPropIsSettable(p)
            tf = phx.simulink.BlockBackend.accessIsPublic(p.SetAccess) ...
                && (~p.Dependent || ~isempty(p.SetMethod));
        end

        % True when a meta property access specifier is plain public (not a
        % restricted access list or private/protected).
        function tf = accessIsPublic(access)
            tf = (ischar(access) || isstring(access)) && string(access) == "public";
        end

        % Edit-time validation of a reference list against the model source.
        % Best-effort: returns quietly when the source is empty, not a MAT
        % file, or not loadable yet (validation is then deferred to block
        % setup). Otherwise throws the same phx:PhxModel:* errors as
        % resolveRefs, which the mask dialog surfaces to the user.
        function validateRefs(source, listText, portKind)
            arguments
                source (1, 1) string
                listText (1, 1) string
                portKind (1, 1) string = "port"
            end

            % Skip .m sources: validating them would run the scene builder on
            % every edit. MAT files only load detached objects (no side effects).
            [~, ~, ext] = fileparts(strtrim(source));
            if lower(ext) ~= ".mat"
                return
            end

            try
                iface = phx.simulink.BlockBackend.getModelInterface(source);
            catch
                return % source not resolvable during editing; defer to setup
            end

            refs = phx.simulink.BlockBackend.processRefList(listText);
            phx.simulink.BlockBackend.resolveRefs(refs, iface, portKind);
        end

        % Collect all phx.base.Object instances reachable from a scene source
        % (struct from load / model script return / body array), walking the
        % DAG via Children. De-duplicated by handle, no engine access.
        function objs = collectObjects(data)
            roots = {};
            switch class(data)
                case 'struct'
                    f = fieldnames(data);
                    for i = 1:numel(f)
                        v = data.(f{i});
                        if isa(v, 'phx.base.Object')
                            roots = [roots num2cell(reshape(v, 1, []))]; %#ok<AGROW>
                        end
                    end
                case 'cell'
                    roots = reshape(data, 1, []);
                otherwise
                    if isa(data, 'phx.base.Object')
                        roots = num2cell(reshape(data, 1, []));
                    end
            end

            % Objects already found, looked up by the hash of their handle
            % (keyHash), so that the walk stays linear in the scene size
            objs = {};
            seen = dictionary(uint64.empty, cell.empty);
            stack = roots;
            while ~isempty(stack)
                o = stack{end};
                stack(end) = [];
                if ~isa(o, 'phx.base.Object')
                    continue
                end
                h = keyHash(o);
                if isKey(seen, h)
                    same = seen(h);
                    same = same{1};
                    if any(cellfun(@(s) s == o, same))
                        continue
                    end
                    seen(h) = {[same {o}]};
                else
                    seen(h) = {{o}};
                end
                objs{end + 1} = o; %#ok<AGROW> unknown count
                if isprop(o, 'Children') && ~isempty(o.Children)
                    kids = reshape(o.Children, 1, []);
                    stack(end + 1:end + numel(kids)) = kids;
                end
            end
        end

        % Parse a comma- or newline-separated reference list into
        % ParameterReference objects
        function refs = processRefList(list)
            defs = strtrim(strsplit(string(list), {newline, ','}));
            refs = phx.simulink.ParameterReference.empty;
            for i = 1:numel(defs)
                if defs(i) ~= ""
                    refs(end + 1) = phx.simulink.ParameterReference(defs(i));
                end
            end
        end
        
        % Set the input port properties of the S-function block
        function sfInput(Block, IDs, DataType, Complexity, Sampling, DimMode, Dimensions)
            dataID = find(strcmpi({'inherited', 'double', 'single', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'boolean'}, DataType)) - 2;
            if isempty(dataID)
                dataID = -1;
            end
            for i = IDs
                Block.InputPort(i).DatatypeID = dataID;
                Block.InputPort(i).Complexity = Complexity;
                Block.InputPort(i).SamplingMode = Sampling;
                Block.InputPort(i).DimensionsMode = DimMode;
                Block.InputPort(i).Dimensions = Dimensions;
            end
        end

        % Set the output port properties of the S-function block
        function sfOutput(Block, IDs, DataType, Complexity, Sampling, DimMode, Dimensions)
            dataID = find(strcmpi({'inherited', 'double', 'single', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'boolean'}, DataType)) - 2;
            if isempty(dataID)
                dataID = -1;
            end
            for i = IDs
                Block.OutputPort(i).DatatypeID = dataID;
                Block.OutputPort(i).Complexity = Complexity;
                Block.OutputPort(i).SamplingMode = Sampling;
                Block.OutputPort(i).DimensionsMode = DimMode;
                Block.OutputPort(i).Dimensions = Dimensions;
            end
        end
    end

end