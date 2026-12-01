classdef PhxTestCase < matlab.unittest.TestCase
%PhxTestCase Shared helpers for the PHX test suite.
%
%   Base class of the t* test classes. It carries the helpers that were
%   otherwise copied into almost every one of them: the engine assumption,
%   headless and on-axes body spawning, the shape lookup, the joint-anchor
%   check, the deleteIfValid teardown and the temporary-file writers.
%
%   It declares no Test methods, so it contributes nothing to the suite that
%   runtests_phx builds from this folder.
%
%   See also runtests_phx

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Access = private)
        CachedTempFolder string = string.empty
    end

    methods (Access = protected)
        function requireEngine(tc)
            % Assume the MEX away rather than fail when it is not installed.
            tc.assumeNotEmpty(which("phxEngine"), ...
                "Physics engine (phxEngine) is not on the path.");
        end

        function b = spawnBody(tc, position, varargin) %#ok<INUSD> tc unused by design
            % Headless body ([] axes) at the given position; any further
            % name-value pairs are passed to the constructor.
            b = phx.Body([], "Position", position, varargin{:});
        end

        function b = spawnBodyOn(~, ax, position, type)
            % Body of the default shape drawn into the given axes, at the
            % given position and of the given type.
            arguments
                ~
                ax
                position (1, 3) double
                type (1, 1) string = "dynamic"
            end
            b = phx.Body(ax, "Position", position, "Type", type);
        end

        function ax = prepareAxes(tc)
            % Axes in an invisible figure, made current for the builders that
            % default to gca. The figure is closed at teardown.
            f = figure("Visible", "off");
            tc.addTeardown(@() close(f));
            ax = axes(f);
        end

        function shape = bodyShape(~, body)
            % The phx.shape.* object a body wears, read off its primitives.
            shape = [];
            for ch = body.Graphics.Children'
                s = getappdata(ch, "phxShape");
                if ~isempty(s)
                    shape = s;
                    return
                end
            end
        end

        function verifyShellAlpha(tc, makeShape)
            % A shell drawn with Alpha a is crossed by a line of sight at two
            % faces, so each takes 1 - sqrt(1 - a), in the patch drawing and
            % in the world primitive of the Viewer; the shape keeps the
            % Alpha given, and an opaque shell stays truecolor. makeShape
            % makes the shell from name-value pairs.
            a = 0.5;
            face = 1 - sqrt(1 - a);
            ax = tc.prepareAxes;
            b = phx.Body(ax, "Type", "static", "Shape", makeShape("Alpha", a));
            tc.verifyEqual(tc.shapePrimitive(b).FaceAlpha, face, "AbsTol", 1e-12, "Patch drawing");
            tc.verifyEqual(tc.bodyShape(b).Alpha, a);

            setappdata(ax, "phxAxes", true);   % the world-primitive path of the Viewer
            b = phx.Body(ax, "Type", "static", "Shape", makeShape("Alpha", a));
            p = tc.shapePrimitive(b);
            tc.verifyEqual(string(p.ColorType), "truecoloralpha");
            tc.verifyEqual(double(p.ColorData(4)), round(255*face), "World-primitive drawing");
            b = phx.Body(ax, "Type", "static", "Shape", makeShape());
            tc.verifyEqual(string(tc.shapePrimitive(b).ColorType), "truecolor", ...
                "An opaque shell stays truecolor.");
        end

        function p = shapePrimitive(~, body)
            % The primitive the shape of a body drew.
            p = [];
            for ch = body.Graphics.Children'
                if ~isempty(getappdata(ch, "phxShape"))
                    p = ch;
                    return
                end
            end
        end

        function verifyAnchorsCoincide(tc, joints, tol, point)
            % Both world-space anchor points of every given joint coincide
            % (and optionally sit at the given point). Accepts a single
            % joint, an array or cell array of them, or a struct of them.
            arguments
                tc
                joints
                tol (1, 1) double = 1e-9
                point double = []
            end
            for j = PhxTestCase.jointList(joints)
                j = j{1}; %#ok<FXSET> one joint of the list
                pa = phx.internal.transformPoint(j.Parents{1}.Transform, j.PointA);
                pb = phx.internal.transformPoint(j.Parents{2}.Transform, j.PointB);
                tc.verifyEqual(pa, pb, "AbsTol", tol, ...
                    "Anchor points of joint '" + j.Name + "' do not coincide.");
                if ~isempty(point)
                    tc.verifyEqual(pa, point, "AbsTol", tol, ...
                        "Joint '" + j.Name + "' does not sit at the expected point.");
                end
            end
        end

        function folder = tempFolder(tc)
            % One temporary folder per test, removed when the test finishes.
            % It is cached so that several files written by one test end up
            % side by side, which the mesh-path tests rely on.
            import matlab.unittest.fixtures.TemporaryFolderFixture
            if isempty(tc.CachedTempFolder) || ~isfolder(tc.CachedTempFolder)
                tc.CachedTempFolder = string(tc.applyFixture(TemporaryFolderFixture).Folder);
            end
            folder = tc.CachedTempFolder;
        end

        function file = writeTextFile(tc, name, content)
            % Write content into a file of that name in the temporary folder
            % of the test. The name may carry subfolders, which are created.
            file = fullfile(tc.tempFolder, name);
            folder = fileparts(file);
            if ~isfolder(folder)
                mkdir(folder);
            end
            fid = fopen(file, "w");
            tc.assertGreaterThan(fid, 0, "Cannot write " + file + ".");
            closer = onCleanup(@() fclose(fid)); %#ok<NASGU>
            fwrite(fid, content);
        end

        function file = writeSTL(tc, name, V, F)
            % ASCII STL of the given vertices and faces in a temporary
            % folder. The facet normals are placeholders - every reader PHX
            % uses takes the geometry from the vertices.
            lines = "solid " + erase(name, ".stl");
            for f = F'
                lines(end + 1) = "  facet normal 0 0 1"; %#ok<AGROW>
                lines(end + 1) = "    outer loop"; %#ok<AGROW>
                for v = f'
                    lines(end + 1) = "      vertex " + ...
                        join(compose("%.17g", V(v, :)), " "); %#ok<AGROW>
                end
                lines(end + 1) = "    endloop"; %#ok<AGROW>
                lines(end + 1) = "  endfacet"; %#ok<AGROW>
            end
            lines(end + 1) = "endsolid";
            file = tc.writeTextFile(name, strjoin(lines, newline));
        end

        function f = kernelFallback(tc, name)
            % A handle to the .m fallback of the per-step kernel
            % phx.internal.<name>, copied into the temporary folder of the
            % test, where no MEX shadows it. Assumed away where the platform
            % has no MEX build, as the regular call is the fallback there.
            source = fullfile(fileparts(which("phx.Simulation")), "+internal", name + ".m");
            tc.assumeTrue(isfile(source), "No .m fallback of " + name + ".");
            tc.assumeFalse(endsWith(which("phx.internal." + name), ".m"), ...
                "No MEX build of " + name + " on this platform: the regular call is the fallback.");
            copyfile(source, tc.tempFolder);
            old = addpath(tc.tempFolder);
            tc.addTeardown(@() path(old));
            f = str2func(name);
        end

        function verifyCubicLattice(tc, P, d, diagnostic)
            % The rows of P lie on a cubic lattice of spacing d, aligned
            % with the axes, each node at most once: the nearest two are d
            % apart (without pdist, which is the Statistics Toolbox's)
            steps = (P - P(1, :))/d;
            tc.verifyEqual(steps, round(steps), "AbsTol", 1e-9, diagnostic);
            tc.verifyEqual(size(unique(round(steps), "rows"), 1), size(P, 1), diagnostic);
        end
    end

    methods (Static, Access = protected)
        function deleteIfValid(obj)
            % Teardown for the tests that may delete the object themselves.
            if isvalid(obj)
                delete(obj);
            end
        end
    end

    methods (Static, Access = private)
        function list = jointList(joints)
            % Normalize the accepted joint containers into a cell row.
            if isstruct(joints)
                list = struct2cell(joints)';
            elseif iscell(joints)
                list = reshape(joints, 1, []);
            else
                list = num2cell(reshape(joints, 1, []));
            end
        end
    end

end
