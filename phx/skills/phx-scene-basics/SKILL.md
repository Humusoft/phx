---
name: phx-scene-basics
description: >
  Build and run a physics scene with the PHX MATLAB toolbox (phx.* objects over
  a physics engine). Use when creating phx.Body objects, attaching phx.shape.*
  geometry, soft and flexible bodies or particle groups (phx.SoftBody,
  phx.FlexibleBody, phx.Particles), liquids (phx.Liquid), importing meshes (STL/OBJ/PLY) or URDF models, using the phx.assembly
  prefab builders (arena, chain, scatter, wall, import), drawing the scene into
  phx.extra.Viewer (the default) or plain axes, stepping a phx.Simulation,
  saving a scene to a MAT file or loading one back, or running a PHX scene
  headlessly. Start here before the other phx-* skills.
---

# PHX scene basics

PHX is a MATLAB toolbox (package root `phx/+phx`, requires MATLAB R2025a or newer) — a thin
object-oriented layer over a physics engine reached through one MEX
gateway (`phxEngine`). You build a scene from `phx.*` handle objects that
draw into MATLAB axes via `hgtransform`, then step it with a `phx.Simulation`.

## Path and how to run

PHX is used as an **installed toolbox** — `phx.*` is simply available, no `addpath`
is needed and scene code must never contain one. The `phxex_*` examples are on the path
too, each one a single command.

```shell
# Headless: -batch exits MATLAB when done and returns non-zero on error
matlab -batch "phxex_minimal"
```

Wrap long runs with a timeout — engine demos can take minutes. Graphics-dependent
scenes still run under `-batch` (invisible figures), so headless verification works.

## The scene shape

**Default to `phx.extra.Viewer("clear", ...)`** — it is what a PHX scene is meant to be
shown in, and what almost every demo does. It gives orbit/pan/zoom, object picking, a
HUD, sky textures and sane lighting for free; you get back the axes and pass it as the
**first** positional argument to everything you create:

```matlab
[viewer, ax] = phx.extra.Viewer("clear", ...
    "DefaultCameraPosition", [6 -7 3], ...   % where the camera starts (Home returns here)
    "DefaultCameraTarget",  [0 0 0]);

phx.Body(ax, "Type", "static");              % a default ground/box, immovable
phx.Body(ax, "Position", [0.6 -0.5 2]);      % a default dynamic body up in the air

sim = phx.Simulation(ax);                    % collects the objects in those axes
sim.step(1, 100);                            % advance 1 s in 100 substeps
delete(sim);                                 % tear down engine counterparts
```

A typical scene is 5–10 lines. The viewer wants the **whole figure** — it is not made
to share a window — so use plain MATLAB axes instead when:

- the scene is a throwaway/minimal illustration (`phxex_minimal`),
- the visualization must live in a **subplot** or an app layout (`phxex_multisim`),
- there is no visualization at all (pass `[]` as the axes — `phxex_noview`).

Plain-axes form: configure `gca` yourself, then let the objects default to it (bodies
created with no axes argument attach to `gca`, `phx.Simulation` with no argument
collects them):

```matlab
clf; view(3); axis("equal"); grid("on"); camlight("headlight");
axis("manual");                              % freeze limits so falling bodies don't rescale

phx.Body("Type", "static");
phx.Body("Position", [0.6 -0.5 2]);

sim = phx.Simulation;
sim.step(1, 100);
delete(sim);
```

Both forms work headless under `-batch` (the viewer included) — headless is *not* a
reason to avoid the viewer; only a `[]` axes really skips the graphics work. Viewer
details (view modes, sky textures, `displayText` HUD, keys) are in **phx-logging-view**.

## phx.Body — the principal object

Bodies are the rigid objects of the scene, static, kinematic or dynamic. Construct with name-value pairs (any public property is
settable at construction via `Options.?phx.Body`):

```matlab
b = phx.Body(ax, ...
    "Type", "dynamic", ...                   % "static" | "kinematic" | "dynamic"
    "Position", [0 0 2], ...
    "EulerAngles", [0 0 pi/3], ...           % z->y->x order; or Quaternion / AxisAngle / Orientation
    "Mass", 50, "Inertia", [40 40 10], ...   % set explicitly, or let the shape's density compute it
    "Friction", 0.5, ...                     % Coulomb coefficient >= 0 (no upper bound)
    "Shape", {"Box", "Size", [4 3 0.1], "Color", [1 1 1]});
```

- **Type**: `static` (infinite mass, never moves — floors, walls), `kinematic`
  (you drive its pose or velocity, it pushes others), `dynamic` (engine-driven).
- **Driving a kinematic body**: a pose (`Position`, `EulerAngles`, …) is reached within
  the **next engine step**, then the body stands still. So set the pose before **every**
  step and step without substeps (`sim.step(dt)` in the loop), never once before
  `sim.step(interval, n)`: the body would jump in the first substep and stand still in the
  others, and friction would jerk whatever rides on it. For motion at a steady rate,
  set `LinearVelocity` / `AngularVelocity` once instead: they hold until changed, over
  any number of substeps (set them to zero to stop). A `phx.Script` or `phx.Function`
  writing the pose runs every substep, so it is fine.
- **"Hold then release" idiom**: to hang a body still and later let it fall, create
  it `kinematic` and switch it to `dynamic` at the release moment
  (`body.Type = "dynamic"`). Do **not** start it `static` for this: a body switched
  from `static` to `dynamic` mid-run keeps simulating in the engine but its graphics
  stay **frozen** (static bodies are excluded from the redraw pipeline, so
  `updateView` never runs for it until a pipeline rebuild) — the object falls
  invisibly. `kinematic` bodies are in the redraw pipeline, so they render correctly
  through the switch.
- **Restitution (bounciness)**: `Restitution` (scalar ≥ 0, default **0** = dead contact),
  settable live mid-run. A contact bounces with **the smaller of the two colliding bodies'
  values**: a bouncy ball dropped on a default floor does **not** bounce — give the floor
  `Restitution` too; a floor of 1 (ideal rigid surface) leaves the ball's own value. The
  rebound height is `e²·h` with `e` the smaller value (exact at a 1 ms step, within 2 % at
  5 ms), so compute `e` from the bounce you want.
- **Compliant contacts — `ContactStiffness` (N/m, default `Inf` = rigid) and
  `ContactDamping` (N·s/m, default 0).** **Keep contacts rigid by default**; make a body's
  contacts compliant only when the scene has a reason:
  - the part *is* compliant and its deflection matters: rubber gripper pads, polyurethane
    wheels, a padded support, a foot on a mat;
  - the **contact force is a result** you report or plot: rigid jaws pressed into an object
    clamp it with whatever the solver needs (kilonewtons for a 0.5 kg object), compliant
    pads with exactly `ContactStiffness*squeeze`;
  - rigid wheels knock on a faceted triangle-mesh track (every bend a hard impulse, wheels
    hop): compliant treads take the knocks (`phxex_coaster`).

  Not for: making a stack or a scene "more stable", softening a collision that only looks
  harsh, or bounces (use `Restitution`; a compliant contact ignores it). Rules:
  - Force `max(0, k*d + c*d')` of the penetration `d`, never pulling. The two bodies act in
    series (`1/k = 1/k1 + 1/k2`, damping likewise), so a compliant body is compliant
    against everything, rigid floor included; the contact is rigid only if both are.
  - **Choose `k` from the deflection** you accept under the working load, `k = F/d`
    (1e4 N/m = 1 mm per 10 N; the 400 kg coaster cars ride 1 mm deep on wheels of 1e6), and `c` from
    the damping ratio `zeta = c/(2*sqrt(k*m))`, `m` the mass the contact carries (0.3: a
    ball rebounds at 0.44 of its impact speed; 0.5-1 for pads that should not ring).
  - Resting, rolling and clamping come out right at any step; **impacts need
    `dt <= T_c/10`**, `T_c = pi*sqrt(m/k)` (coarser: inelastic, but stable).
  - The stiffness belongs to the whole contact face, shared by its points; a body touching
    a triangle mesh in several faces at once is stiffer than set.
  - Read the force through the partner: a static or kinematic body's `TotalForce` is the
    sum of its contact forces (`phxex_grip` plots clamping force and friction this way).

  ```matlab
  pad = phx.Body(ax, "Type", "kinematic", "Shape", {"Box", "Size", [0.04 0.3 0.3]}, ...
      "Friction", 0.6, "ContactStiffness", 1e4, "ContactDamping", 70);  % rubber, 1 mm per 10 N
  ```
- **`SurfaceVelocity` — a virtual moving surface (conveyor belts).** A `[vx vy vz]`
  vector, default `[0 0 0]`, settable live. The body itself is **not** moved by it; contacts
  with it are solved as if its surface were sliding at that velocity, so resting bodies
  are dragged along. A belt is therefore an ordinary **static** box with one extra
  number, no scripting and no moving geometry:

  ```matlab
  belt = phx.Body(ax, "Type", "static", "Position", [0 0 -0.1], ...
      "Friction", 0.9, "SurfaceVelocity", [1.2 0 0], ...
      "Shape", {"Box", "Size", [8 2 0.2]});
  ```

  - The vector is in the **body frame**, so a turned or tilted belt drives along its own
    x axis. Build belts along local `+x` and rotate the body; the built-in `"arrows"`
    texture points along local `+x` on the top face, so it then matches the drive for
    free. For any other drive direction turn the arrows with `TextureTransform`:
    `"rot90"` points them along `+y`, `"rot180"` along `-x` and `"rot270"` along `-y`.
  - It is an ordinary contact constraint, so it is **friction-limited**: both bodies need
    a nonzero `Friction`, a frictionless belt transmits nothing however fast it runs.
    Cargo converges to exactly the commanded speed, and the reaction pushes back on the
    belt (a belt free to move recoils, momentum is conserved).
  - Put it on the **moving** body instead and it drives that body the *opposite* way: it
    describes the relative motion of the touching surfaces. That gives a self-propelled
    body, e.g. a tracked vehicle with no track to model. Differential speeds on two such
    tracks do **not** steer it, though.
  - It cannot express a **rotating** surface (it is one constant vector), so turntables
    and rollers spinning about their own axis are out of scope.
  - Building a belt network (see `phxex_beltmaze`): where one belt hands over to another
    running across it, sweep the drive vector ~15 deg sideways so the cargo lands on the
    middle of the next belt instead of riding its edge, and never let a guard rail reach
    into that hand-over square or the cargo jams against the rail's end.
- **Pose** is read/written through these *dependent* properties (they hit the engine
  live): `Position`, `Orientation` (3x3), `Quaternion`, `AxisAngle`, `EulerAngles`,
  `Transform` (4x4). Reading `b.Position` mid-simulation returns the current state.
- **Pointing a body axis**: `XAxis`/`YAxis`/`ZAxis` read a body axis as a unit vector;
  setting one (any nonzero length) turns the body *from its current orientation* by the
  smallest rotation that points that axis there, without twisting about it. The easy
  way to aim a rod, cylinder or thruster: `"ZAxis", p2 - p1`. Name-value pairs apply in
  the order given, so in `phx.Body(ax, "EulerAngles", e, "ZAxis", d)` the axis turns
  the orientation `e` set; a direction opposite to the axis flips the body 180° about
  its next axis (Y for X, Z for Y, X for Z).
- **State you can read**: `LinearVelocity`, `AngularVelocity`, `TotalForce`,
  `TotalTorque` (resultants of all forces in the last engine step, world axes, torque
  about the centre of mass), `Energy`, and `LinearAcceleration`/`AngularAcceleration` (mean over
  the last step, world axes; gravity included, so a falling body reads g).
- **Mass properties: the shape gives the geometry, the body the material.** `Mass` is
  the body's `Density` (default 1000 kg/m³) times the shape's `Volume` (read-only), and
  the shape gives `Inertia` and `CenterOfMass` at that density. Give the body either
  `"Density", rho` or `"Mass", m` (both is an error) — never a `"Density"` inside the
  `Shape` cell (deprecated, warns `phx:Shape:densityMoved`).
- Writing `Mass` or `Density` **scales `Inertia`** by the ratio of the masses, so a
  uniform body of 4 kg is just `"Mass", 4`. Writing `Inertia` changes neither mass nor
  density, and later mass or density changes scale a custom inertia as it is (it keeps
  its distribution — a hollow rotor, mass near an axis). A new `Shape` sets inertia and
  centre anew and keeps the density.
- The constructor applies `Shape` first, then the other options, then `Density`/`Mass`,
  `Inertia`, `CenterOfMass`, whatever the argument order: `"Mass", 8, "Inertia", 10`
  gives exactly those. Mass, density and each moment must be **positive**; to lock a
  rotation use a `phx.GenericJoint` to a static body, not a zero inertia.
- **`CenterOfMass`** (body frame, from the origin) comes from the shape too: zero for
  box/sphere/cylinder/capsule, on the axis for a cone, the centroid for meshes. The body
  turns about it and gravity acts there, while `Position` stays the origin where the
  shape is drawn. Set it for ballast or cargo (`b.CenterOfMass = [0 0 -0.3]` lowers a
  hull's centre), also mid-run; it changes neither the pose nor `Inertia` (about the
  centre). In the constructor it is applied after the shape, in any argument order.
- Change `b.Type = "static"` etc. at runtime. Adding (`sim.addObjects`) or deleting
  (`delete(obj)`) objects mid-run rebuilds the simulation pipelines automatically —
  no manual rebuild needed (see phx-engine-gotchas).

## Shapes (`phx.shape.*`)

A `Body` wears geometry. The compact form is the `"Shape"` name-value with a cell
array `{ClassName, Name, Value, ...}`:

```matlab
phx.Body("Shape", {"Box",      "Size", [5 3 0.1]});            % Size = [X Y Z]
phx.Body("Shape", {"Sphere",   "Radius", 0.5});               % or "Diameter", 1
phx.Body("Shape", {"Cylinder", "Radius", 0.3, "Height", 2, "Axis", "z"});
phx.Body("Shape", {"Cone",     "Radius", 0.3, "Height", 1});  % [0.3 0] = sharp; [0.3 0.1] = truncated
phx.Body("Shape", {"Capsule",  "Radius", 0.25, "Height", 1});
phx.Body("Shape", {"Tube",     "InnerDiameter", [0.1 0.5], "Height", 1});  % funnel; 0.5 = straight
phx.Body("Shape", {"SphereShell",  "Diameter", 1.2, "WallThickness", 0.04});   % hollow ball / tank
phx.Body("Shape", {"CapsuleShell", "Diameter", 0.6, "Height", 1, "Axis", "x", "WallThickness", 0.02});
phx.Body("Shape", {"BoxShell", "Size", [1.2 0.6 0.8], "WallThickness", 0.02});   % aquarium / crate
phx.Body("Shape", {"path/to/model.stl", "Scale", 0.06*[1 1 1], "Material", "glossy"});
```

Available: `Box`, `Sphere`, `Cylinder`, `Tube`, `Cone`, `Capsule`, `SphereShell`,
`CapsuleShell`, `BoxShell`, `Mesh`, `Extrusion`, `Revolution`, `Rock`, `Terrain`. Sizing properties are
shape-specific — `Box` uses `Size`; round shapes accept **`Radius`** *or* `Diameter`
(interchangeable), and the axial extent is **`Height`** (not `Length`) with a modeling
`Axis` (`"x"`/`"y"`/`"z"`) on `Cylinder`/`Cone`/`Capsule`/`Tube` (on a `Capsule` the
`Height` is the cylindrical part only, without the hemispherical ends). `Cone` sizes and the `Tube`
bore take a pair, at the negative and the positive end of `Axis`, and always read back as
one: a single cone value `d` is `[d 0]`, a single bore `d` is `[d d]` (the wall keeps its
thickness). Round shapes set their visual
detail with `Segments` (`Sphere` default 28; about 10 is plenty for hundreds of small
particles) — the collision shape stays an ideal primitive either way. All accept `Color` and
the appearance options; the density belongs to the body, not the shape. Shapes carry no attachment points: where a joint or spring grabs a body is set
on the connector itself (`PointA`/`PointB` in body-local coordinates).

**Appearance** — `Color`, `Material` (shading preset), `Style` (edges, wireframe) and
`Texture` (built-in patterns, image files or matrices), with when to use each: see
**phx-logging-view**, "Appearance of shapes". Textures show only in the viewer's axes.

**Imported geometry — `phx.shape.Mesh`.** One class covers all file formats: **STL,
Wavefront OBJ and Stanford PLY** (there is no separate `OBJ`/`STL` shape class). The
cell shorthand recognizes the extension, so `{"model.obj", ...}` /`{"part.stl", ...}`
/`{"scan.ply", ...}` builds a `Mesh`; the explicit form is
`{"Mesh", "Source", "model.obj", ...}`. An OBJ loads as **one merged body** with all
its objects and materials (textures and diffuse colors come from the referenced
`.mtl` automatically); use `Group` to keep a single named object, or
`phx.assembly.import` to turn a multi-object OBJ into separate bodies. Other options:
`Scale`, `Centered` (origin at the bounding-box centre, default true), and for STL
`Details` (decimation).

The **collision** geometry is chosen by `Envelope`, and this is the property that
decides whether an imported body behaves:
- `"convex"` (default) — convex hull; the right choice for dynamic bodies.
- `"box"` / `"cylinder"` / `"sphere"` — a fitted bounding primitive; prefer these for
  bodies that must **roll smoothly** (a hull is faceted). `"cylinder"` is aligned
  along `Axis` (`"x"`/`"y"`/`"z"`).
- `"concave"` — the exact triangle mesh, the only envelope that keeps cavities and
  holes open (terrain, funnels, tracks). It works for dynamic bodies too, at a higher
  collision cost than a hull.
  Closed, it collides only from the front of its triangles. Every source (data, STL,
  OBJ, PLY) arrives wound outwards, so set `FlipFaces` only for a file that is itself
  wound inwards. OBJ files are turned from Y-up to Z-up, (x, y, z) to (x, −z, y).

`phx.shape.Tube` defaults to `Envelope = "concave"`, unlike every other shape — a
convex hull would seal the bore shut and nothing could be poured through it.

`phx.shape.Revolution` takes `Envelope` too: `"convex"` (default), `"concave"`,
`"cylinder"` fitted about the revolution axis (its radius the largest radius in the
`Profile`), or `"cones"`: the profile revolved exactly, one truncated cone per segment.
Both round envelopes give a **smooth rolling rim** instead of a faceted hull; prefer
`"cones"` for bottles, skittles, pulleys, wheels with a tread or flange, since it keeps
the shape (grooves, waists, tapers). It needs one radius per height: a profile whose
axial coordinates turn back (a cup, a bore, `phx.shape.Tube`) raises
`phx:Revolution:profileNotMonotonic`; use `"concave"` for those. Tens of profile points
are cheap, hundreds cost like a concave mesh. Neither round envelope needs graphics.

What the `Profile` encloses:
- **Ends on the axis** (radius 0 at both ends): a solid body.
- **Closed loop** (last row repeats the first): a **hollow** body — the loop is the wall's
  cross-section. Run it up the outside and back down the inside to give the wall a
  thickness, and use `Envelope = "concave"` (every other envelope fills the cavity). A
  hollow vase with a bottom:
  ```matlab
  t = linspace(0, 1, 20)'; r = 0.3 + 0.2*sin(t*pi);
  profile = [0 0; t r; flipud([t(2:end) r(2:end) - 0.03]); t(2) 0; 0 0];
  phx.Body("Shape", phx.shape.Revolution("Profile", profile, "Envelope", "concave"));
  ```
- **An end off the axis, not a loop**: drawn as an open surface of no thickness, but
  weighed as the solid closed there by a disc square to the axis — what `"convex"`,
  `"cones"` and `"cylinder"` collide with. Not a way to make a hollow part: with
  `"concave"` it collides as a paper-thin shell yet weighs as the solid. A plain straight
  pipe is `phx.shape.Tube`; a closed hollow ball, capsule or box is `phx.shape.SphereShell` /
  `phx.shape.CapsuleShell` / `phx.shape.BoxShell`.

**Hollow shapes — `SphereShell`, `CapsuleShell`, `BoxShell`.** A wall of `WallThickness`
inside the outer `Diameter` (sphere, capsule) or `Size` (box); the wall grows inwards,
`InnerDiameter` / `InnerSize` read the cavity. `CapsuleShell` adds `Height` of the
cylindrical part and `Axis`, as `Capsule`. `BoxShell` rounds the cavity's edges by
`InnerEdgeRadius` (default 0, sharp) and its outer edges by that plus the wall — drawn and
colliding so, the wall equally thick everywhere. The wall is solid from **both** sides:
what is in the cavity stays in, what is outside rests on it; in a box cavity a body touches
every wall it reaches, corners included. They are analytic engine shapes, as cheap as a
sphere/capsule/box and colliding with everything (meshes, terrains, other shells), so they
are the tank of choice for `phx.Particles` and liquids — an inverted triangle mesh costs
several times more and holds a liquid only if wound inwards, and a tank of `arena` plates is
several bodies that cannot move as one. A static one is a tank, a dynamic one a hollow ball,
a rolling drum or a closed crate that can carry a load. Like any thin wall, it lets through a
body that moves farther in one step than the wall thickness plus its own size, so keep steps
short for fast bodies. The wall must leave a cavity (`phx:SphereShell:badWallThickness`,
`phx:CapsuleShell:...`, `phx:BoxShell:...`, checked when the shape is used). Give the wall
`"Alpha", 0.4` or so to see what it holds (opacity of the whole wall, see
phx-logging-view). They generate no meshes for FlexibleBody/SoftBody.

## Deformable bodies and particles

Besides rigid `phx.Body` objects a scene can hold engine objects of their own kind: soft
and flexible bodies, particles and liquids.
Each takes the axes (or `[]`) as its first argument like a body, is **top-level** (hand it
to `phx.Simulation` / `addObjects` like a body, e.g. `phx.Simulation({floor, ball})` or
the axes) and has `boundingBox`. They are newer than the rest of PHX and their tuning is
still in progress: check the result visually, and prefer rigid bodies unless deformation
or a bulk of grains is the point.

```matlab
% Soft body: a triangle mesh whose vertices are particles held by its edges; the mesh
% from a shape (evenly spaced vertices; the shape's geometry only, Mass stays its own)
ball = phx.SoftBody(ax, "Shape", {"Sphere", "Diameter", 0.6, "ElementResolution", 16}, ...
    "Position", [0 0 1], "Mass", 1, "Compliance", 1e-4, "Pressure", 200);   % closed, inflated
% or your own closed mesh, faces counter-clockwise from outside: "Vertices", V, "Faces", convhull(V)

% Flexible body: an elastic solid of quadratic tetrahedra, here a shape filled with
% tetrahedra as fine as its ElementResolution; the material is the body's Density
block = phx.FlexibleBody(ax, "Shape", {"Box", "Size", [0.4 0.4 0.4]}, "Density", 1100, ...
    "Position", [1 0 0.5], "YoungsModulus", 2e5, "PoissonsRatio", 0.45);
% or a mesh of any shape from PDE Toolbox: "Mesh", generateMesh(fegeometry("part.stl"), Hmax=0.02)
% or your own: "Vertices", W, "Tetrahedra", T (Kx4, edge vertices added, or Kx10)

% A rigid body overlapping it holds it: vertices inside the body are welded to it
plate = phx.Body(ax, "Type", "static", "Position", [1 0 0.7], ...
    "Shape", {"Box", "Size", [0.6 0.6 0.05]});
phx.IntersectionWeld(block, plate);

% Particles: thousands of equal spheres simulated and drawn in bulk; Vertices are in the
% frame of the group (Position/Orientation, default the world), or "Shape" fills a shape
gravel = phx.Particles(ax, "Vertices", P, "Radius", 0.02, "Density", 1600, ...
    "Color", [0.8 0.6 0.4], "RandomTint", 0.4, "MarkerSize", 8);
gravel.add(Pnew); gravel.remove(gravel.CurrentVertices(:, 3) < -1);   % world; any time
```

- `SoftBody` (cloth, cushion, inflated ball) and `FlexibleBody` (rubber block, pad,
  bushing) collide with rigid bodies only, not with each other. **No joint attaches to
  them**: weld a `phx.Body` into them with `phx.IntersectionWeld` (it should overlap at
  least 3 vertices not on one line) and connect joints, springs and forces to that body.
- `"Shape"` meshes a `phx.shape.*` object or a `{name, args...}` cell (not together with
  a mesh). `Box`, `Sphere`, `Cylinder`, `Cone`, `Capsule`, `Tube`, `Revolution` and
  `Extrusion` generate meshes, and so does `Mesh` (STL/OBJ/PLY or data) for solid parts;
  `Rock`, `Terrain` and the shells `SphereShell`, `CapsuleShell`, `BoxShell` raise
  `phx:Shape:noVolumetricMesh` / `noSurfaceMesh`: give those a PDE Toolbox `"Mesh"` or
  `Vertices` of your own. Both take only the shape's geometry: a FlexibleBody has its own `Density` or
  `Mass` (`Volume` read-only), a SoftBody its `Mass`.
- `ElementResolution` of the shape (like `Segments` for drawing) sets the fineness as cell
  counts, independent of the size. A scalar counts cells across the thinnest section, the
  rest near-cubic: Box smallest side, Sphere the diameter, Cylinder/Cone the smaller of
  (larger) diameter and height, Capsule the diameter, Tube the thinner of wall and height,
  Revolution the typical (median) thickness of its section, a solid taken across the
  axis, with sectors making cells about square at the largest radius, Extrusion the
  typical thickness of its profile at the mean Scale, with layers about as long, Mesh
  the LONGEST side of its bounding box.
  A vector gives the counts per direction: Box and Mesh `[nx ny nz]` (read back by
  `ElementDivisions`), Cylinder/Cone `[diameter height]`, Capsule `[diameter Height]`,
  Tube `[across around along]`, Revolution `[across sectors]`, Extrusion
  `[across layers]`; Sphere takes a scalar only.
  Defaults suit a FlexibleBody (cheap; a beam bends within ~5 % of beam theory):
  Box/Cylinder/Cone/Capsule/Revolution/Extrusion 2, Sphere 5, Tube `[1 24 8]`, Mesh 24
  (an elongated solid such as an animal ~2 000 tetrahedra; a compact one fills more of its
  box, a ball ~40 000, so lower it). A SoftBody
  usually wants finer (e.g. 16 for a ball); a scalar on a thin plate or wall makes very
  many cubes, so give a vector there (a hollow Revolution such as a cup: e.g. `[1 24]`;
  a screw flight Extrusion: e.g. `[2 60]`).
- Mesh fills a triangle mesh by a basic isosurface stuffing meant for SOLID parts: a grid
  over the bounding box, cells inside kept, vertices next to the surface moved onto it;
  holes and flipped faces do little harm. Parts thinner than about a cell (thin legs,
  fins, walls) are left out and sharp edges rounded, so the flexible body's mass (from its
  tetrahedra) can fall short of the STL's; a mesh thin everywhere raises
  `phx:Mesh:tooThin`. For thin-walled parts or an exact surface use PDE Toolbox
  (`generateMesh(fegeometry("part.stl"))`, given as `"Mesh"`).
- Revolution meshes its section (the profile closed as for the mass) with triangles,
  corners kept, revolved in sectors, so steps, overhangs, cups and hollow loops work.
  Extrusion sweeps its triangulated profile along the spine in layers (one at each sharp
  bend); the elements follow a curved spine and Scale, a Scale of 0 collapses an end,
  and a spine bending tighter than the profile is wide raises `phx:Extrusion:folded`.
- Round shapes give Kx10 tetrahedra whose surface edge middles lie on the true surface,
  so even a coarse mesh has nearly the shape's volume and mass. Soft-body surfaces space
  their vertices evenly (geodesic sphere, rings for the other round shapes).
  `generateVolumetricMesh` / `generateSurfaceMesh` of the shape return `[V, T]` /
  `[V, F]` themselves, e.g. to scale a sphere surface into an ellipsoid.
- The mesh (`Vertices`, body frame) is the rest shape, placed at `Position`/`Orientation`
  (or `EulerAngles`, `AxisAngle`, `Quaternion`, as on `Body`) when the simulation starts;
  mesh, material and the initial vertex `Velocities` (body frame like `Vertices`, so
  `cross(w, Vertices)` spins it about its own axis; N×3 or one 1×3 row for all) are read
  then, the friction/`LinearDamping`/pressure settings at any time. Every new simulation
  starts again from the rest shape. `CurrentVertices` / `CurrentVelocities`
  (world, read-only) give the present state: the engine's during a run, the last one after
  it. `FlexibleBody.VonMisesStress` gives the stress per vertex (colour it with
  `Colormap`, an N×3 matrix such as `turbo(64)`, and `ColorRange`).
- `Damping` of soft/flexible bodies and `Positions` of particles are PHX 2.0 names: they
  still work with a `renamedProperty` warning; write `LinearDamping` and `Vertices`.
- `FlexibleBody` uses quadratic tetrahedra (a Kx4 mesh gets edge vertices): implicit,
  stiffness right on a coarse mesh (2-3 elements across a section to bend, 3-4 to twist),
  `Tolerance` sets the convergence and `Iterations` caps it. Its contacts are inelastic
  (no `Restitution`). Good for large rotations with strains up to some 10-20 %.
  It touches rigid bodies at its vertices only: keep them well closer together than the
  radius of a curved body it touches.
- Plasticity (bending, denting, forming): a finite `YieldStress` (Pa; default `Inf` =
  elastic) makes a `FlexibleBody` von Mises plastic, `HardeningModulus` (Pa, default 0)
  hardens it linearly (tangent `E*H/(E + H)` in tension); both settable at any time. Past
  the yield it flows at constant volume and keeps that deformation: unloaded it springs
  back only by its elastic part. `PlasticStrain` (N×1, read-only) is the equivalent
  plastic strain per vertex. The flow is taken at the end of each step: keep the steps
  short against the load's build-up. It belongs to the run like the elastic state: a new
  simulation restarts from the rest shape. With `H = 0` a bar in tension necks; give some
  hardening for uniform flow. A clamped beam 1.05×0.1×0.1 m, `YoungsModulus` 2e7,
  `YieldStress` 1.2e5, `HardeningModulus` 2e6 sags 236 mm under its weight and keeps 159.
- `body = flex.copyAsRigidBody` turns a formed part into a `phx.Body` of its present
  surface (concave `phx.shape.Mesh`, same `Mass`/`Friction`/`Color`, principal axes
  nearest the turned axes of the flexible body) with its momentum and angular momentum
  (`KeepVelocity=false`: at rest), added to its simulation (`AddToSimulation=false`: not).
  The mesh is the drawn surface (4 triangles per tetrahedron face, ~2000 for a ring):
  two "concave" copies touching cost seconds per step; give copies that pile up
  `Envelope="convex"` (fast, cavities filled). It deletes nothing: `delete(flex)` before the next step, or the two overlap. Welds are
  not carried over; a joint is added with its body, so to keep the part clamped:

  ```matlab
  part = flex.copyAsRigidBody("AddToSimulation", false);
  delete(flex);                                     % its welds go with it
  phx.FixedJoint(wall, part, "TransformB", part.Transform\wall.Transform);   % as it is now
  sim.addObjects(part);                             % with the joint
  ```
- Masses: `FlexibleBody.Mass` (total) and `Particles.Mass` (total) / `ParticleMass` (one
  particle) are settable views of `Density`; set one of them, not both.
- `Particles`: at most 10 000 per group (use more groups). No rest shape: `Vertices`
  and `Velocities` (group frame; one 1×3 row sets all) are the live state before, during
  and after a run, and a new run goes on from the last state; `CurrentVertices` and
  `CurrentVelocities` read them in the world. Rule for all four classes: no `Current`
  = own frame, `Current` = world. `Position`/`Orientation`
  of a running group are an error. `"Shape"` fills a shape on a lattice of the particle
  diameter (refilled when `Radius` changes, until the run). `add(P, V)` takes world
  points. `applyForce(F)` (world frame; 1×3 = the whole F on every particle, N×3 = one row
  each) acts in the next engine step (one substep) of a running simulation. Set the
  engine's `LengthScale` to the grain size class (`phx.engine.Settings("LengthScale",
  0.01)` for centimetre grains).
- `Particles.Style`: `"points"` (default, cheapest; `MarkerSize` in screen points, so
  they thin out as the view zooms in), `"spheres"` (a sphere of the `Radius` per particle,
  right at any zoom, slowest to draw: ~10 ms per redraw for 3000 particles) or
  `"surface"` (one surface as `Liquid` draws it but less smooth, ~8 ms for 3000; reads
  as wet soil, not separate grains, and a lone particle shows only as a speck). `RandomTint` shades points and
  spheres; the surface has the one `Color`. Settable at any time, also mid-run.

**Liquid — `phx.Liquid`.** A particle group whose particles do not collide with each other:
the pressure of a weakly compressible SPH liquid keeps them apart. It flows, splashes and
fills containers, collides with rigid bodies (not with soft or flexible bodies or another
liquid), and a dynamic body in it floats and is pushed by it (the liquid takes the
reaction). Same frames, `Vertices`/`Velocities`, `Shape` filling, `add`/`remove`/`applyForce` as `Particles`, but no particle limit.

```matlab
tank = phx.assembly.arena(ax, "Size", [1.2 0.4 0.5], "Thickness", 0.04);
water = phx.Liquid(ax, "Shape", {"Box", "Size", [0.2 0.4 0.4]}, "Position", [-0.5 0 0.2], ...
    "Spacing", 0.02, "SoundSpeed", 30);
crate = phx.Body(ax, "Position", [-0.5 0 0.45], "Shape", {"Box", "Size", [0.1 0.1 0.06]}, ...
    "Density", 400);                                   % floats
sim = phx.Simulation(ax, "EngineSettings", phx.engine.Settings("LengthScale", 0.02));
sim.step(2, 4000);                                     % 0.5 ms steps
```

- `Spacing` (default 0.02 m) is the rest distance of the particles, read when the
  simulation is created; their radius is half of it. `Density` (1000 kg/m³), `SoundSpeed`
  (20 m/s, how stiff the liquid is against compression), `Viscosity` (0, the dynamic
  viscosity in Pa s: 0 for water, honey some 10, a thick paste 100 and more; a viscous
  liquid sticks to the walls and drags bodies) and `ArtificialViscosity` (0.1, Monaghan's,
  no unit: damping that keeps water stable, leave it; below about 0.05 water becomes
  unstable) apply at any time. `Viscosity` was Monaghan's coefficient up to PHX 2.1;
  an old `"Viscosity", 0.1` now means 0.1 Pa s.
- **Step:** explicit in time — keep the step (interval/substeps) under
  `Spacing/(SoundSpeed + v)`, v the fastest flow (a falling column of height h reaches
  about `2*sqrt(9.81*h)`). It stays stable to about 1.5× that and breaks up (particles
  shot out, the liquid boils apart) from about 2×; below it the step does not change the
  accuracy. A `SoundSpeed` of about 10× the fastest flow keeps the density within about
  1 %; less compresses the liquid more but moves it much the same.
- **Viscous step:** a viscous liquid also needs a step of at most about
  `0.1*Density*Spacing^2/Viscosity` (0.4 ms at 1 cm and 25 Pa s); a finer `Spacing`
  costs the square.
- **`LengthScale`** of the order of the `Spacing`, or the default 4 cm contact margin
  rounds thin walls and lets the liquid into the corners of a tank.
- `ParticleMass` (0.990 `Density*Spacing^3`) and `Mass` are read-only, derived from
  `Density` (unlike `Particles`). `Densities`/`Pressures` (N×1) read the particles'
  state during a run. `Friction` and `Restitution` default to 0.
- `Style` `"surface"` (default; a smooth surface computed on every redraw, ~15 ms for
  4000 particles) or `"points"`.
- `Bounds` (1×3, m, default `[1000 1000 1000]`): a box centred at `Position`, turned with
  `Orientation`; particles that leave it (spray out of an open tank, a liquid breaking up)
  are removed silently before the next step, so `Count` falls. Give an open scene a box
  a little larger than the tank to drop spray early; `Inf` leaves an axis unbounded.
- Plain unscaled boxes (`Box` shapes, `arena` plates) are the cheapest boundaries; every
  other shape works through the engine's shape queries. A body overlapping the liquid at
  the start blows it apart: leave a gap of about one `Spacing`.
- Accuracy, checked against the SPHERIC dam-break benchmark: water heights within
  2-3 cm and the flow right, so it suits filling, sloshing, where water goes and how
  high; mean pressures 10-20 % low (more next to an edge), noisy, and impact peaks
  1.5-2× too high, so pressures and forces on bodies are not a result to rely on. A
  floating body rides some 10 % high.

## Prefab assemblies (`phx.assembly.*`)

Package functions that build common multi-body setups in one call. Shared
conventions across all five: an optional **leading axes** target like `phx.Body`
(pass the viewer's `ax`; omitted → `gca`; explicit `[]` → no graphics); the base-pose options
**`Position`** / **`Orientation`** (3×3) / **`EulerAngles`** (z→y→x, alternative
to `Orientation` — combining both errors) that rigidly place the whole assembly
(default: world origin); and plain `phx.Body`/joint objects as return values, so
parts can be restyled or retuned afterwards. Error IDs are per function
(`phx:arena:*`, `phx:chain:*`, `phx:scatter:*`, `phx:wall:*`, `phx:import:*`).

```matlab
% Arena: floor + 4 walls. Size = INNER dims [x y z]; origin = middle of the
% floor TOP surface (floor plate below z = 0, walls stand on it).
parts = phx.assembly.arena(ax, "Size", [8 8 1], "Thickness", 0.2);
set(parts.walls, "Color", [0.4 0.55 0.7]);   % parts.floor + parts.walls (-x,+x,-y,+y)

% Chain of rigid links along an N×3 polyline; joints sit at the points.
% Shape "capsule" (default, shortened by one diameter so tips meet) |
% "cylinder" | "box". Axis: 1×3 for all joints or N×3 per point; a zero row
% gives a SphericalJoint (default), non-zero a RevoluteJoint about that axis.
% Anchor "none"|"start"|"end"|"both" pins ends to static mount balls.
p = phx.assembly.chain([0 0 0; 0.4 0 0; 0.8 0 0], "Anchor", "start", "Axis", [0 1 0]);
% p.links (Body array), p.joints (CELL array — joint classes may mix), p.anchors

% Scatter n bodies uniformly in Region [x y z] (spans ±x/2, ±y/2, 0..z — same
% convention as the arena inner space). Spacing > 0 = overlap-free rejection
% sampling (error phx:scatter:regionFull when it does not fit). Draws from the
% GLOBAL rng like rand — reproduce with rng(seed), no state is saved/restored.
% A cell shape spec builds a new shape per body (phx.shape.Rock => variety);
% a shape object is shared by all bodies. Density (kg/m^3, default 1000) is
% the bodies' own, like Density of chain and wall.
% RandomTint (0..1, default 0) darkens each body on its own like in wall:
% bodyColor = color*(1 - rand*RandomTint) over the Color row OR, with no Color,
% over the body's palette color (that palette cycles per created shape, NOT
% from the rng — so seeding reproduces the layout and the tint, not the base hue).
rocks = phx.assembly.scatter({"Rock", "Radius", 0.4}, 30, ...
    "Region", [7 7 4], "Spacing", 0.8, "Position", [0 0 1], ...
    "RandomOrientation", true, "Color", hsv(30));

% Wall of loose bricks (no mortar) in a running bond, origin = middle of the
% BASE, spans ±x/2 in length, ±y/2 in thickness, 0..z up. Size is the WHOLE
% wall; the brick size follows: x/Columns long, y thick, z/Rows high.
% HalfBricks true = even rows closed by half bricks at both sides (flush ends,
% Columns+1 bricks); false = left open (Columns-1 bricks, inset half a brick,
% toothed edge; needs Columns >= 2 => phx:wall:invalidColumns).
% RandomTint (0..1, default 0.1) shades each brick on its own:
% brickColor = Color*(1 - rand*RandomTint) — GLOBAL rng like scatter, 0 = off
% (and no rand call at all). set(bricks,"Color",...) afterwards WIPES the tint.
% Returns a 1xn Body array, bottom row first and left to right, named
% "brick<row>_<col>". Stands on friction alone — put it on a floor first.
bricks = phx.assembly.wall(ax, "Size", [3 0.25 1.2], "Rows", 10, "Columns", 6, ...
    "HalfBricks", true, "Density", 2000, "Color", [0.7 0.35 0.25], "RandomTint", 0.3);

% Multi-body import, format picked from the extension:
%  .urdf/.xml - one Body per link + joints (robots, ragdolls, vehicles, furniture)
%  .obj       - one Body per Wavefront object (o/g group), no joints; flat
%               objects (ground planes, decals) and line/point objects are
%               SKIPPED (no collision volume).
%  .stl/.ply  - a single body from the whole mesh
% A mesh body's frame sits at the centre of its object's bounding box (not the
% centroid). Mesh options of OBJ/STL/PLY: Scale [sx sy sz], Envelope,
% FlipFaces, Density (kg/m^3, default 1000), applied to all its bodies.
% Bodies come back in a struct keyed by link/object/file name (makeValidName,
% made unique; the original is kept in each object's Name).
[bodies, joints] = phx.assembly.import("human.urdf", ...
    "Position", [0 0 1], "EulerAngles", [0 0.6 0]);
bodies.pelvis.Type = "static";               % anchor the root link (here pelvis) when needed

parts = phx.assembly.import("scene.obj", "Envelope", "convex");
```

URDF mapping: revolute/continuous → `phx.RevoluteJoint`, **prismatic →
`phx.PrismaticJoint`**, fixed → `phx.FixedJoint` (planar → `GenericJoint` + a
warning, floating → no joint, the child left free). The `<limit lower upper>` of a
joint (a rigidBodyTree's `PositionLimits`) becomes its `Limits` end stops; continuous
joints, full-turn ranges and ranges a PHX hinge cannot bound (reaching past ±π) stay
free, the last with a `phx:import:jointLimitsIgnored` warning; `"JointLimits", false`
imports every joint free. `Angle`/`Distance` read the URDF joint position. The imported
joints come with their motors off; drive them by setting `TargetVelocity` + `MaxTorque`
(revolute) or `MaxForce` (prismatic) on the joints the importer returns — see the
phx-constraints-forces skill. Nothing in the URDF sets those, so the motor limits are
yours to size.
Geometries map to `Box`/`Cylinder`/`Sphere`/`Capsule`/`Mesh`; `MeshPath`
resolves `package://` URIs (the URDF's own folder is always searched too). An OBJ mesh
in a URDF is turned from Y-up to Z-up like any OBJ file, although URDF mesh vertices
are Z-up already: prefer STL meshes in a URDF (or check the OBJ part's orientation).

## phx.Simulation — lifecycle

```matlab
sim = phx.Simulation(ax);             % a specific axes — the viewer's, the usual form
sim = phx.Simulation;                 % all bodies in gca (+ their children)
sim = phx.Simulation(bodies);         % a Body array / cell array (children auto-included)
sim = phx.Simulation("scene.mat");    % bodies saved in a MAT file (see Saving & loading)

sim.Gravity = [0 0 -9.81];            % default; settable
sim.step(interval, substeps);
sim.addObjects(moreBodies);           % rebuilds pipelines
delete(sim);
```

`step(interval, substeps, redrawStep)`:
- `interval` — seconds of simulated time advanced by this call (default 0.01).
- `substeps` — number of physics substeps (default 1); the engine timestep is `dt = interval/substeps`.
- `redrawStep` — optional, **usually left out**. Default `1` = a redraw may be requested on
  every substep; `0` = no redraw during the step (the graphics are only brought up to date
  at its end); `-1` = headless, the graphics are not touched at all. Pass it only as `-1`
  (headless runs), `0` (the caller redraws itself) or, under `"full"`/`"performance"`, as
  the frame cadence; under the default `"adaptive"` any positive value acts as `1`.

Run it repeatedly to interleave control logic between steps (read body state, set an
actuator, step again) — see the **phx-constraints-forces** skill for the control-loop
pattern. How small `dt` must be: "Practical tips" below.

`sim.RedrawMode` decides how — and in the default mode also how often — the scene is
redrawn:
- `"adaptive"` — the default. Redraws as often as the screen and the cost of a redraw
  allow (at most once per display frame, drawing never takes more than about half the
  run) and skips the rest, so frame-thinning by hand is unnecessary: **don't pass a
  `redrawStep` > 1 and don't throttle with `mod(k, N)`**. The figure stays live during the
  run (orbit/pan/zoom, select and drag bodies, the viewer's keys and app buttons work).
  While the simulation runs ahead of real time, a frame is still drawn at least every
  `sim.FrameSpacing` seconds of *simulation* time (default 1/20 s), so a light scene is
  seen moving. For long time scales (orbits, thousands of simulated seconds) raise it,
  e.g. `"FrameSpacing", 1` for one frame per simulated second, or the run spends its time
  drawing.
- `"full"` — every requested redraw is drawn and waited for (`drawnow`); the slowest. Use it
  when every frame matters — recording a video with `phx.Camera`, frame-by-frame figures.
- `"performance"` — every requested redraw is sent without waiting and without servicing
  callbacks (the window doesn't react while a step runs); the lowest and most predictable
  cost per frame. Use it for benchmarks and timing measurements, with an explicit
  `redrawStep` (e.g. `sim.step(5, 1000, 10)` = a frame every 10th substep).
- `"none"` — no screen update at all; the graphics objects are still updated, so the
  figure catches up once MATLAB goes idle. **Not a headless shortcut** — the graphics are
  still brought up to date on every requested redraw, so a headless run wants
  `redrawStep = -1`, several times cheaper per substep.

```matlab
sim = phx.Simulation(ax, "RedrawMode", "performance");   % a timing measurement
sim.step(5, 1000, 10);                                    % fixed: a frame every 10th substep
```

The simulation itself — and so every result — is the same in all modes; only the drawing
differs.

Because the default services callbacks, an animated `step` is a **re-entrancy point**: a
button callback, key press or timer can fire in the middle of it. Don't `delete` the
simulation or its bodies from such a callback — set a flag and act on it between steps.

`step` already renders when `redrawStep > 0`, so **don't add `drawnow` or `pause(0)` to
the stepping loop** — the animation shows up without them, and keeping the figure
responsive is `RedrawMode`'s job. Your own overlays next to the scene (`text`, `plot`,
`viewer.displayText`) updated between steps reach the screen with the next redraw; a
single `drawnow` is needed only after the last `step` when the code goes on computing.

`sim.PacingRate` caps the speed of the run: `1` = at most real time, `0.5` = half speed,
`Inf` (the default) = as fast as the computer allows. The wait happens at each requested
redraw and at the end of each `step` (a `redrawStep` of 0 or -1 waits only at its end);
delays up to 0.1 s are made up, a scene that falls further behind just runs as fast as it
can and never speeds up to catch up. The wait is a `pause`, so even under
`"performance"` the window reacts while it waits.
**Don't set it on your own.** When a simple scene — a falling ball, a pendulum, an
educational demo — will be over faster than the eye can follow, offer it to the user as an
option in one line of your reply (e.g. "it runs about 10x faster than real time; add
`"PacingRate", 1` to watch it at real speed") and add it only if they want it. Never pace
headless runs, parameter sweeps or anything that reports a timing number.

```matlab
sim = phx.Simulation(ax, "PacingRate", 1);   % at most real time — only on the user's request
```

## Saving and loading scenes (MAT files)

A scene is just `phx.Body` handle objects, so plain `save`/`load` is the whole mechanism —
there is no export format. **Save the bodies**: everything attached to one (shapes, joints,
springs, ropes, force elements, loggers, zones) is a *child* of that body and is written
with it. Variable names are irrelevant on the way back in — loading picks every top-level
object (`phx.Body` or anything else no other object owns) in the file and ignores the rest,
including cell arrays.

```matlab
save("scene.mat", "ground", "arm");            % the joint between them travels along
objs = phx.Simulation.findTopLevel(ax);        % or grab whatever is drawn in an axes (a cell)
bodies = [objs{:}];                            % join them (a cell is not loaded); only when all are phx.Body
save("scene.mat", "bodies");                   % mixed classes: one variable per class, as the viewer's Save model

model.chassis = chassis; model.wheels = [wFL wFR wRL wRR];
save("saved_buggy.mat", "-struct", "model");   % keeps the parts named
```

**Never save a `phx.Simulation`** — it owns a live engine world; the file reloads as a
broken object (`Unrecognized field name "updatePipelines"` on load, then an
error in the destructor).

```matlab
sim = phx.Simulation("scene.mat");   % loads the file itself; works headless
sim.propagate("ParentAxes", ax);     % loaded bodies are UNPARENTED until you do this
sim.addObjects("other.mat");         % a file can also be dropped into a running sim

model = load("saved_buggy.mat");     % keep the struct when parts must stay addressable
parts = struct2cell(model); parts = [parts{:}];   % all bodies in one row
propagate(parts, "ParentAxes", ax);
groupTransform(parts, "Translation", [-3 0 0]);
sim = phx.Simulation(model);         % a struct source is scanned for its phx.Body fields
```

What survives: the object tree, all properties, the graphics (colors/textures included),
and the **full kinematic state** — pose plus linear and angular velocity, whether you save
mid-run or after `delete(sim)` (velocities are read from the engine as the file is
written; `delete(sim)` also copies them back into the objects). They are pushed back into
the engine on the next run, so a reloaded scene *continues* instead of restarting from
rest.
Engine handles are transient and the pipelines are rebuilt — nothing else to restore.

Convention in `examples/`: `model_*.m` builds the bodies and saves them, `phxex_*.m` loads
the MAT file, parents it into the viewer and simulates it.

## Practical tips (physical tuning)

The skills cover the API; the physics still needs sane numbers. Common pitfalls when
building a scene from scratch:

- **Placing bodies that rest on each other.** There is no "place A on top of B" helper
  — compute the resting pose from shape half-extents (a `Box` of height `h` sitting on
  a surface whose top is at `z_s` has its centre at `z_s + h/2`; a `Sphere` of radius
  `r` rests with its centre at `z_s + r`). If exact contact is fiddly, place the body
  a little above and run a short **settle phase** (a few `step` calls) before the main
  action, letting it drop into contact.
- **Placing many bodies at random.** Don't hand-roll `rand` loops with z-stagger
  tricks against initial overlap — `phx.assembly.scatter` places n bodies in a
  region overlap-free (`Spacing`) in one call.
- **`Friction` is one Coulomb coefficient `>= 0` (no upper bound)**, ≈0.5–0.8 for grippy
  contact, 0 for near-frictionless, above 1 for very grippy contact; a contact takes the
  geometric mean `sqrt(mu1*mu2)` of both bodies' values, so two bodies of 0.5 meet at 0.5
  and a body of 0 makes any contact frictionless. (Code with the `[drag roll spin]` triplet of PHX 1.x: see
  **phx-upgrade-from-1x**.)
- **Rolling and spinning resistance are lengths in m, both 0 by default**, and a contact
  adds the values of both bodies. `RollingResistance` b: a rolling contact meets a torque
  of up to `b*N` (a ball slows by `b*g/(R*(1 + I/(m*R^2)))`); steel on steel 1e-5 m, wood
  ~5e-4 m, a tyre a few mm. `SpinRadius` r: a point contact (ball on a floor) resists
  spinning about its normal by `mu*r*N` (`mu` the contact's combined friction), about 2/3 of the real patch radius; flat
  faces resist spinning by their own extent anyway. Without them a ball rolls and a top
  spins on forever; set them only where the scene needs it (Euler's disk, a ball that
  must come to rest, granular piles), and keep b small against the body size, as it also
  resists tipping.
- **Tuning a launch / lever / impact.** Nothing predicts the outcome for you. For a
  seesaw-style launch, make the dropped mass clearly heavier than the launched body
  and give it a real drop height, then **verify by logging the launched body's apex**
  (`max(body.Position(3))` across the run) and iterate. Keep `Inertia` consistent with
  `Mass` (see the note above) or the lever will feel wrong even with the right masses.
- **Choosing the step — the rule all phx-* skills refer to.** Keep
  `dt = interval/substeps ≤ 5 ms` for contact-heavy or tightly constrained scenes (joint
  chains, stacks, mechanisms in contact); raise `substeps` rather than taking bigger
  steps. Springs, ropes and torsion springs are no reason for a smaller `dt`: the engine
  solves them stably at any stiffness.
- **Finer steps only for what the scene is about.** Two motions need a shorter `dt` than
  the 5 ms above, but only when they are the point of the scene (what it measures, plots
  or shows off):
  - a part whose spin, bearing forces or driven motion is the result: at most about
    0.1 rad per substep, `ω·dt ≤ 0.1`, for ~1 % (a rotor at 3000 rpm wants 0.3 ms);
  - an impact, rebound height, rocking or toppling amplitude that is the result: about
    1 ms (at 5–10 ms each impact takes some 15–30 % too much energy).

  Do **not** lower `dt` of a whole scene because such motions occur in a bulk process or
  in secondary parts (parts tumbling in a hopper, a poured pile, debris, the wheels of a
  vehicle whose path is the result): the default step keeps them plausible and a finer one
  only costs run time.
- **Small parts.** For parts of a few centimetres whose contacts matter (rolling,
  resting, stacking), set `phx.engine.Settings("LengthScale", 0.01)` (0.1 for
  decimetres) as `EngineSettings`; at the default scale of 1 m they slip and creep.
- **A scene that misbehaves** (joints stretch, bodies sink or tunnel, jitter): measure
  first with `phx.Simulation(..., "DiagnosticInfo", "warnings")` and
  `sim.getDiagnosticReport` — warnings with remedies, residuals, penetration, joint gaps
  and the bodies concerned. Details in **phx-engine-gotchas**; switch it off when done.

## How the object model works (only when subclassing)

Every simulable object subclasses `phx.base.Object`, which holds a DAG (`Parents`/
`Children`), an `hgtransform` (`Graphics`) and an engine handle (`ObjectHandle`).
Subclasses implement four methods: `initObject(obj, world)` (build/refresh engine
counterpart; return `false` to exclude), `destroyObject(obj)`, and the **static,
batch-by-class** `resolveState(cellObjs, dt, time, world)` and
`updateView(cellObjs, dt, time, world)`. New objects route **all** engine access
through `phxEngine` — never call the engine any other way. Use the `phx.template.Interaction`
class as a starting point.

## Related skills

- **phx-constraints-forces** — joints, springs, ropes, thrusters, buoyancy, fields,
  `applyForce`/`applyTorque`, scripted and closed-loop control.
- **phx-logging-view** — Logger, Trace, Measure, Zone, Raycast, PlanarShadow, Camera, the interactive Viewer, plotting, and the appearance of shapes (colors, materials, textures).
- **phx-engine-gotchas** — accuracy diagnostics, engine settings, known quirks, error IDs, the `phxEngine` gateway.
- **phx-simulink** — drive a PHX scene from Simulink via the PhxModel co-simulation block.
- **phx-upgrade-from-1x** — converting code, saved scenes and Simulink models written for PHX 1.x.
