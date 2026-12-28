---
name: partscript
description: "Use whenever someone wants a thing to make or to 3D print (bracket, enclosure, case, holder, adapter, gear, jig, spare part), asks for a STEP or STL file, or wants a STEP file measured or changed, even if they mention neither PartScript nor CAD. Works without a CAD window: a short script, run by the command `kern`, gives exact solids, print files and pictures."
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
   point: is every hole there, on the right side, and does it go through? To look inside, cut
   the front half away: `export(b&box([-999,0,-999],[999,999,999]),"inside.png")`.
5. **Measure what has to fit**: `b.size`, `b.solids` (1 for one part), `dist(a,b)` for a gap,
   `overlap(a,b)`, which must be 0 for parts that are put together. Check the way there too: put the
   thing it holds at a few places on its way in, and a cylinder for the screwdriver (10 wide for M5)
   in front of each screw; the overlap must be 0 there as well.
6. **Hand over** `.step` for other CAD programs. For printing `.stl`, one file for each part, or one
   `.3mf` with all parts side by side on the bed, which also keeps their names.
   Say the outer size, the values you chose yourself, and what nobody has tried yet, such as the
   print.

A picture shows mistakes of shape, numbers show mistakes of size. Use both before you say it is done.

## For 3D printing

Usual values for a 0.4 mm nozzle; the first print decides.

- A part that carries a load (hook, bracket, arm, clip): layers come apart easily, so lay it down so
  that they run along the arm and not across it, mostly on its side. Any other part lies on its
  largest flat side. Either way at z=0: `b.rotate(X,180)`, then `.at(z=...)`.
- Walls from 1.2, floors from 1, for what only covers. What carries a load gets 5 or more, and a
  fillet of 3 or more where an arm meets its plate. No load is calculated here: say so.
- Gap on each side: 0.15 for parts that are pushed together, 0.3 for parts that move, 0.5 for a
  bought thing that is laid in loosely.
- Screws: `.hole("M5",head="flat")` has the right width and head for every usual size from M2 to
  M20. To hold in plastic without a nut: 2.6 for M3, 3.5 for M4.
- What hangs over by more than 45 degrees needs support. On the underside use a chamfer, not a
  fillet.

## If something is missing

- `kern` is not found: say so, and get it from https://github.com/falkonda/PartScript/releases/latest.
  The archive holds the program and needs no installation. Do not switch to another CAD program
  without saying it.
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
here too (corners: `convex` `concave` `near(x,y)` `x=` `y=`), exact and faster than on upright edges of a body; a wall is `s-s.offset(-2)`. Then
`.extrude(h)` (also `[x,y,z]`, `center=True`, `twist=deg`), `.revolve(deg)` about z with x as radius and y as
height, `.sweep(path)`, `loft(s,t.at(0,0,9),...,ruled=True)`. Paths: `path([x,y,z],...,r=)`
`helix(r,pitch,turns)`. Among the points of `poly` and `path`: `arc([mid],[end])`
`arc([end],r=5)` `spline([x,y],...)`, and `arc([end])`, which goes on smoothly.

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
`.mirror(normal,at=)` `.scale(k)` `.around(n,deg=)` copies about z. `.on(b,top)` puts z=0 on
that face, outwards; `lid.on(case,top,by=bottom,gap=0)` lays its own face there, and
`screw("M3",9).on(lid,concave,d="M3")` fills every such hole. For an upright shape draw `[x,z]` and use `.on(XZ)`, or `[y,z]` and
`.on(YZ)`; `.extrude` then goes towards -y or +x. Points: `grid(nx,ny,dx,dy)` `ring(n,r,start=)`.

**Features** `.fillet(r,sel)` `.chamfer(d,sel)`: without `sel` all edges; both follow edges that
go on smoothly. `.fillet(r,sel,smooth=True)` lets reflections run across without a break,
and `.fillet(1,Z,to=4)` goes evenly from 1 at the lower (left, front) end of a straight edge to 4.
`.hole(d,at=,depth=,on=,cbore=[wide,depth],csink=[wide,angle])` drills from above, or from
another side with `on=bottom`, starting where it meets the body, and right through without
`depth`; `wide` is the diameter at the surface; `at` is one point or a list in model coordinates.
`.hole("M4",head="socket")` (or `"flat"`) fits that screw and its head.
`.shell(t,open faces)` `.offset(d)` `.section(normal,pos)`,
`low,high=b.split(normal,pos)` cuts in two. `.draft(deg,faces)`, without faces all
upright ones, keeps the size at z=0 and narrows upwards; holes widen.

**Selectors** choose edges and faces; different kinds narrow, equal kinds add, and `and` `or`
`not` work: `top` `bottom` `left` `right` `front` `back`; edges along `X` `Y` `Z`; `line` `circle`
`flat` `round` `cone` `torus`; `convex` `concave` `smooth`; `outer` `inner` (rim of a hole);
`facing(dir)` (faces only) `near(x,y,z)` `r=` `len=` `area=` `x=` `y=` `z=` (number or `[lo,hi]`) `n=` (must
match that many); a body: what came from it; `"name"`: made by the step with `name="name"`;
`new`: made by the last step. `b.edges(sel)` on a line shows what matches.

**Questions** `b` (all in one line, also for 2D) `b.volume` `b.area` `b.center` `b.box` `b.size` `b.valid`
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
