---
name: partscript
description: "Design real 3D parts without a CAD window: write a short script, run it with the `kern` command, and get exact solids as STEP, print files as STL or 3MF and pictures as PNG. Use it whenever someone wants a thing to make or to 3D print (bracket, enclosure, case, holder, adapter, gear, jig, spare part), asks for a STEP or STL file, or wants a STEP file measured or changed, even if they mention neither PartScript nor CAD."
---

# PartScript: parts from short scripts

`kern` reads a script, builds exact solids and writes files. There is no window. The whole
language is at the end of this file; do not guess other functions.

## Work like this

1. **Settle what decides whether it fits**: outer size, screws, the thing it holds. Ask only for a
   size that nobody can guess. For the rest take a usual value and say which.
2. **Write `NAME.kern`** in the user's folder, with the sizes as named variables at the top so that
   they are easy to change. Run it: `kern run NAME.kern`. Files go beside the script, or to
   `--out DIR`. STEP files and tables that a script reads are looked for beside it, or in `--in DIR`.
   Measured points in a file are read with `table`, never typed in.
3. **Mend by line.** The answer names every independent mistake with its line and a fix. Change only
   those lines and run again.
4. **Look at it.** Export a picture, `export(b,"view.png")`, and open the file. It shows the part from
   above, from below and behind, from the front and from the top. Go through the request point by
   point: is every hole there, on the right side, and does it go through? To look inside, cut the
   part: `export(b&box([0,-999,-999],[999,999,999]),"inside.png")`.
5. **Measure what has to fit**: `b.size`, `b.solids` (1 for one part), `dist(a,b)` for a gap,
   `overlap(a,b)`, which must be 0 for parts that are put together.
6. **Hand over** `.step` for other CAD programs. For printing `.stl`, one file for each part, or one
   `.3mf` with all parts side by side on the bed, which also keeps their names.
   Say the outer size, the values you chose yourself, and what nobody has tried yet, such as the
   print.

A picture shows mistakes of shape, numbers show mistakes of size. Use both before you say it is done.

## For 3D printing

Usual values for a 0.4 mm nozzle; the first print decides.

- Lay every part on its largest flat side, at z=0: `b.rotate(X,180)`, then `.at(z=...)`.
- Gap on each side: 0.3 for parts that move, 0.15 for parts that are pushed together.
- Screws: M3 passes through 3.4, holds in plastic in 2.6, M4 through 4.5 and 3.5.
- Walls from 1.2, floors from 1.
- What hangs over by more than 45 degrees needs support. On the underside use a chamfer, not a
  fillet.

## If something is missing

- `kern` is not found: say so, and install it as the README of PartScript describes. Do not switch to
  another CAD program without saying it.
- An operation fails although the script is right: build that part in another way, for example
  round the 2D outline before `extrude` instead of the edges after it, and do rounds last.
- STL, 3MF and PNG files are compared with the exact body before they are written. If that fails, the
  answer says so and there is no file; the `.step` file still holds the exact shape.

## The language

Python syntax: `=`, `def`, `for`, `while`, `if`, lists, f-strings, `print`, `assert`; no classes or
dicts. `from parts import knob` takes from `parts.kern` in the same folder; nothing else can be
imported. mm and degrees. Z is up, front is -y, right is +x. Write `20*sin(45)`, never a rounded number.

A line that calls a method changes its variable: `b.fillet(2,Z)` is `b=b.fillet(2,Z)`; inside an
expression it returns a changed copy. A line with only a value prints it. Unused results are
errors.

```kern
b=box(80,60,10)
b.fillet(5,Z)
b.hole(6.6,at=grid(2,2,60,40),cbore=[11,6])
boss=cylinder(12,20).at(z=10)
b+=boss
b.fillet(2,boss,concave)
b.hole(14)
b.chamfer(1,top,outer)
b
export(b,"plate.step")
```
```text
b: volume 49417.3, area 15569.8, box [-40,-30,0]..[40,30,30], 27 faces, 46 edges, valid
```

**Bodies** `box(w,d,h)` `cylinder(r,h)` `cone(r1,r2,h)`: centred on the z axis, bottom at z=0, or
the middle with `center=True`. `axis=X` lays them along x (not boxes), from x=0 or centred.
`box([x,y,z],[x,y,z])` between corners. `sphere(r)` `torus(ring,tube,axis=)`: centred at the origin.
`d=` works for `r=`. `a+b` joins, `a-b` cuts, `a&b` keeps the common part; the right side may be a
list. Bodies may just touch: add no tiny overlaps. `load("x.step")`,
or 2D shapes from `load("x.dxf",layer="cut")` or `.svg`; `export(shape,"x.dxf")` writes them;
`table("x.csv")` gives rows of numbers for `at=` and loops.

**2D**, around the origin in xy: `rect(w,h,r=)` or between corners `rect([x,y],[x,y])`,
`circle(r)` `ellipse(rx,ry)` `slot(w,h)` `ngon(n,r=)` or `across=`,
`poly([x,y],...,r=)`; `r` rounds corners. `hull(circle(9),circle(4).at(30,0))` is the tight outline
around shapes or points. `+` `-` `&` as above. `.fillet` `.chamfer` `.offset` work
here too, exact and faster than on upright edges of a body; a wall is `s-s.offset(-2)`. Then
`.extrude(h)` (also `[x,y,z]`, `center=True`, `twist=deg`), `.revolve(deg)` about z with x as radius and y as
height, `.sweep(path)`, `loft(s,t.at(0,0,9),...,ruled=True)`. `sweep` also takes `twist=deg`, `scale=` (size at its end) or
`guides=path` (or two, each from the edge of the shape on) with `grow="even"`, "toward" (stretches) or "turn"; `loft` takes `guides=[...]` that touch every shape,
`middle=path`, `ring=True` (closes). Paths: `path([x,y,z],...,r=)`
`helix(r,pitch,turns)`, with `grow=` radius per turn: cone, or spiral at pitch 0; a shape stood at its start by `.rotate(X,90).at(r,0,0)` keeps that plane (threads). Among the points of `poly` and `path`: `arc([mid],[end])`
`arc([end],r=5)` `spline([x,y],...)`, `arc([end])`, which goes on smoothly, and exact:
`nurbs([x,y],...,degree=3,knots=,weights=)` with the item before as first pole,
`ellipse_arc([center],[a],[b],[end])` with half axes a, b.

**Surfaces** have an area and no inside: `path.extrude(h)` `path.revolve()` `path.sweep(way)` `loft(path,path,...)`, `shape.outline()` as a
closed path (with holes a list), `shape.surface()` flat. `.thicken(t)` makes a solid wall outwards, `-t` to the other side, `center=True` both;
`sew(a,b,...,gap=0.01)` joins them at their edges, and what is closed is solid: `sew(s.outline().extrude(9),s.surface()).thicken(2)` is a tray.
`.offset(d)` moves one aside, `.extend(d,open edges)` lets it go on (`-d` shorter), `behind,before=b.split(surface)` cuts solids and surfaces.
`patch(tube.edges(top),join="curvature")` closes a run of open edges or paths; `join`: "touch", "tangent" (no kink) or "curvature" (bends alike, for product shapes),
a list for several edges. `through=path` lies in it. `blend(a.edges(top),path,b.edges(bottom),along=[p,q],join=,strength=1)` runs from line to line, `along` lines cross them all.
`b.match(a.edges(top),bottom,join=)` bends b's edge onto a's, `.untrim()` drops outline and holes. `seam(edges,to=edges)` measures a join: [gap mm, angle °, curvature jump %].
`ruled(b.edges(top),d,angle=0)` sends lines out of edges: 0 goes on like the face beside them, 90 upright on it, `other=True` the other face, `along=Z` a direction.

**Forms** are soft shapes, shaped like clay by a cage of faces: `f=form(box(60,110,38),n=[2,4,2])`, also from `sphere` (`n=3`), `cylinder` (`n=[8,2]`),
`torus`, `form(shape,h)` or `form(points,[[0,1,2,3],...],sharp=[[0,1]])`. `f.symmetric(X)` first, then both sides follow.
`f.at([0,0,9],sel,reach=20)` `f.rotate(X,20,sel)` `f.scale(0.8,sel)` move parts of the cage; `f.pull(12,sel)` or `f.pull([x,y,z],sel)` grows new faces,
`f.inset(4,sel)` `f.loop(X,parts=3)` `f.bridge(left,right,rings=1)` `f.fill()` `f.delete(sel)` `f.weld(gap=0.1)` `f.sharp(0.5,sel)` (1 hard) `f.relax()`
`f.flatten(bottom)` `f.finer()` `f.union(g)`. Selectors work on the cage; `f.points(front and top)` `f.edges(..)` `f.faces(..)` choose one kind.
`f.solid()` is an exact body for holes, rounds and shells; an open form gives `f.surface()` to thicken.

**Sketch**, when corners would need solving: draw roughly, then give rules and sizes.
`s=sketch()`; `a=s.line([x,y],[x,y])` `s.arc(a.end,[mid],[end])` `s.circle(c,r)` `s.rect([x,y],[x,y])`
`s.poly([x,y],...)` (lists of lines) `s.point([x,y])`; places drawn alike are one point; `help=True` draws guides. Rules:
`level` `upright` `fix` `together(p,q)` `on(p,line)` `middle(p,line)` `parallel` `square` `inline` `tangent` `equal` `concentric`
`alike(p,q,Y)`. Sizes: `len(a,20)` `dist(p,q,20,along=X)` `dia` `rad` `angle(a,b,30)`. `.start` `.end`
`.center` are points; in rules `X` `Y` are the axes and `[0,0]` a fixed place. `s.free` must be 0; `s.shape` is the exact 2D shape.

**Ready-made** `thread("M8",h)` (`inner=True,gap=0.1` to cut a hole with, exactly as deep), `screw("M4",16,head="hex")`
(or `"socket"`, `"flat"`; hangs down from z=0), `nut("M4")`, and in 2D `gear(module,teeth)`
(`x=0.3` shifts the profile; `gear_dist(m,z1,z2,x1=,x2=,inner=)` is how far apart two sit) and
`text("M8\nmax",h)`, capitals `h` high, centred or `align="left"`, `font="x.ttf"`: a list of shapes.

**Moving** `.at(x,y,z)` by that much; `.at(points,z=)` copies, a list. `.rotate(axis,deg,at=)`
`.mirror(normal,at=)` `.scale(k)` or `.scale([1,1,2])` along X, Y, Z (bodies) `.around(n,deg=)` copies about z. `.on(b,top)` puts z=0 on
that face, outwards; `lid.on(case,top,by=bottom,gap=0)` lays its own face there, and
`screw("M3",9).on(lid,concave,d="M3")` fills every such hole. For an upright shape draw `[x,z]` and use `.on(XZ)`, or `[y,z]` and
`.on(YZ)`; `.extrude` then goes towards -y or +x. Points: `grid(nx,ny,dx,dy)` `ring(n,r,start=)`.

**Features** `.fillet(r,sel)` `.chamfer(d,sel)`: without `sel` all edges; both follow edges that
go on smoothly, unless `chain=False`. `.fillet(r,sel,smooth=True)` lets reflections run across without a break,
and `.fillet(1,Z,to=4)` goes evenly from 1 at the lower (left, front) end of the edge to 4,
`to=[3,2]` by way of 3 in the middle to 2, `to=[[0.2,3],[1,2]]` with places from 0 to 1, `ease=True` without kinks.
`.hole(d,at=,depth=,on=,cbore=[wide,depth],csink=[wide,angle])` drills from above, or from
another side with `on=bottom`, starting where it meets the body, and right through without
`depth`; `wide` is the diameter at the surface; `at` is one point or a list in model coordinates.
`.hole("M4",head="socket")` (or `"flat"`) fits that screw and its head.
`.shell(t,open faces)`, with `out=t` outwards or `out=t/2` to both sides and `walls=[[4,bottom]]` for others; `.offset(d)` `.offset(d,faces)` moves only those, `.section(normal,pos)`,
`low,high=b.split(normal,pos)` cuts in two. `.draft(deg,faces)`, without faces all
upright ones, keeps the size at z=0 and narrows upwards; holes widen. `part=10` drafts both ways from that height, or from a surface where the mould parts, `below=` with another angle.
`.full_round(top)` rounds a rib over its whole width, `.face_fillet(5,top,front)` goes from face to face over what lies between. `.remove(faces)` takes a hole, boss
or round away and closes the gap. `b.replace(c.faces(bottom),top)` lets the top of `b` end at that face.
`b.score(circle(5),top)` divides faces along a line, also `b.score(Z,front,pos=5)`; the parts can be
selected alone, such as for `.offset(2,area=[70,80])`.
`b.bend(90)` `b.twist(45)` `b.taper(0.5)` `b.stretch(1.5)` change a finished body along z, or `axis=X`, between two planes `span=[20,60]`
(its ends without it); `to=X` is the side it bends to, `hold="middle"` or `"end"` what stays.

**Selectors** choose edges and faces; different kinds narrow, equal kinds add, and `and` `or`
`not` work: `top` `bottom` `left` `right` `front` `back`; edges along `X` `Y` `Z`; `line` `circle`
`flat` `round` `cone` `torus`; `convex` `concave` `smooth`; `outer` `inner` (rim of a hole);
`facing(dir)` `near(x,y,z)` `r=` `len=` `area=` `x=` `y=` `z=` (number or `[lo,hi]`) `n=` (must
match that many); a body: what came from it; `"name"`: made by the step with `name="name"`;
`new`: made by the last step. `b.edges(sel)` on a line shows what matches.

**Meshes** `load("scan.stl")` (also `.obj` `.ply` `.3mf`) or `b.mesh(off=0.05)` gives a body of triangles. It moves, joins, cuts and splits like
others; `.repair()` closes holes, `.reduce(5000)` or `.reduce(off=0.1)` makes it lighter, `.smooth(0.3)` takes noise out. It has no edges, so no `.fillet`, and no `.step`.

**Questions** `b` (all in one line, also for 2D) `b.volume` `b.area` `b.center` `b.inertia` ([x,y,z], bodies: volume × distance², about the centre) `b.box` `b.size` `b.valid`
`b.solids` `b.inside(x,y,z)` `dist(a,b)` `overlap(a,b)` `b.faces(sel).count`.

```kern
def post(r,h):
 p=cylinder(r,h)
 p.hole(3,depth=8)
 return p

case=box(100,60,30)
case.fillet(6,Z)
case.shell(2,top)
case+=post(4,20).at(grid(2,2,84,44),z=1)
slots=slot(20,3).on(case,front).extrude(-5).at([[0,0,z] for z in [-6,0,6]])
case-=slots
pipe=(circle(5)-circle(4)).sweep(path([0,0,0],[0,0,40],[50,0,40],r=10))
cup=poly([0,0],[20,0],[25,30],[23,30],[18,2],[0,2]).revolve()
wheel=cylinder(20,8)-cylinder(4,8).at(13,0,0).around(5)
print(case.solids,pipe.size,cup.valid,wheel.faces(round).count)
export([case,wheel],"set.step")
```
```text
1 [55,10,45] True 6
```

End with the body on a line of its own, which shows size and validity, and the export: `.step`,
`.stl` for printing, `.3mf` for several parts to print, `.glb` for Blender and the web, `.png`, a picture from four sides, or `.pdf`, a drawing
with three views, hidden lines, overall sizes and hole diameters (`.svg` and `.dxf` of bodies give it too). After an
error only the named line needs a change. Later scripts can use the variables of earlier ones that
had no error.
