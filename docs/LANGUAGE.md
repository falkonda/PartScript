# kern-script reference

A small language for writing CAD models, meant for LLMs and easy for people. It looks like
Python: names, `=`, `def`, `for`, `if`, lists, f-strings, blocks by indentation. Lengths are
in mm and angles in degrees. For the shortest text that teaches the language to an LLM, see
`LANGUAGE-LLM.md`. How it compares with other languages and how well a model writes it at first
sight is in `LANGUAGE-MEASURED.md`.

```kern
b=box(80,60,10)
b.fillet(5,Z)
b.hole(6.6,at=grid(2,2,60,40),cbore=[11,6])
b.volume
export(b,"plate.step")
```

Every code block marked `kern` in this file is run by the tests, and output shown below a
block is compared.

## Lines and names

- `name=value` stores a value. Values never change behind your back: after `a=b`, changing
  `a` leaves `b` as it was.
- A line that calls a modelling method changes the variable it starts with. `b.fillet(2,Z)`
  alone on a line means `b=b.fillet(2,Z)`. Inside an expression, `c=b.fillet(2,Z)` leaves
  `b` alone.
- A line with only a name or a question prints the answer: `b.volume`, `b`, `b.edges(top)`.
  So does the last line of a script, whatever it is: `b&c`.
- Anywhere else a result that is neither stored nor printed is an error, because it was surely
  meant to be kept.
- `#` starts a comment. Lines may break inside brackets. `;` separates statements on a line.
- Arguments go by position or by name: `cylinder(5,20)`, `cylinder(r=5,h=20)`,
  `cylinder(d=10,h=20)`. Plain arguments fill what the names before them left over, and may be
  mixed with selectors in any order.
- `print(a,b,...)` prints values with spaces between them.

```kern
a=box(10,10,10)
b=a
a.at(5,0,0)
print(a.center,b.center)
w=30;h=w/2
b.volume
```
```text
[5,0,5] [0,0,5]
b.volume = 1000
```

## Values

| Kind | Examples |
|---|---|
| number | `5`, `2.5`, `1e-3`, `1_000`; with a unit: `5mm`, `2cm`, `1in`, `90deg` |
| text | `"a"`, `'a'`, f-strings `f"{x} and {y:.2f}"` |
| logic | `True`, `False`, `None` |
| list | `[1,2]`; `(1,2)` is the same thing |
| direction, plane | `X`, `Y`, `Z` are `[1,0,0]`, `[0,1,0]`, `[0,0,1]`; `-Z` works; planes `XY`, `XZ`, `YZ` |
| body, 2D shape, path | made by the functions below |

Arithmetic is `+ - * / // % **`, comparison `== != < <= > >=`, also chained (`0<x<5`), and
`in`, `not in`, `and`, `or`, `not`, `a if test else b`. `//` rounds down, `%` has the sign of
the divisor. `==` treats numbers as equal when they agree to about 9 digits, so
`0.1+0.2==0.3` is `True`; `is` and `is not` mean the same as `==` and `!=`. A number must stay
finite; dividing by zero is an error.

Lists: `l[0]`, `l[-1]`, `l[1:3]`, `l+m`, `l.append(x)`, `l[0]=x`, `[f(x) for x in l if x>0]`.

## Flow

```kern
def post(r,h=20):
 p=cylinder(r,h)
 p.chamfer(1,top)
 return p

parts=[]
for x in range(0,60,20):
 if x==20: continue
 parts.append(post(4).at(x,0,0))
n=0
while n<2: n+=1
assert len(parts)==2 and n==2,"count"
b=box(80,20,5).at(20,0,-5)+parts
b.solids
```
```text
b.solids = 1
```

- `for a,b in list:`, `while`, `if`/`elif`/`else`, `break`, `continue`, `pass`.
- `def` takes defaults and named arguments. A function can read the variables outside it but
  cannot change them; return the result instead.
- `assert test,"note"` stops with an error if the test is false and shows the values.
- There are no classes and no dictionaries.

### Using other scripts

A part that you need again goes into a script of its own, here `parts.kern`:

```kern
wall=2
def knob(d,h=15):
 k=cylinder(d=d,h=h)
 k.fillet(wall,top)
 k.hole(6,on=bottom,depth=h-wall)
 return k

knob(30)
```

Every script in the same folder can then use what it defines:

```kern
from parts import knob,wall
k=knob(24)
k.size
wall
```
```text
k.size = [24,24,15]
wall = 2
```

- `from parts import knob as handle` gives it another name here. Name everything you need: there is no `import *`.
- A function keeps the variables of its own script. A `wall` in yours does not change its knobs.
- What the other script prints, shows and exports stays out, and bodies that only it uses are not even
  built. So it can end with a trial of its parts, as this one does.
- Scripts that you import from can import from others, but not in a circle.
- An error in another script names it: `parts.kern line 3: ...`.
- Python's modules, such as `math`, are not there. What scripts need of them is built in.

## Bodies

| Call | Result |
|---|---|
| `box(w,d,h)` | centred in x and y, bottom at z=0, or its middle with `center=True` |
| `box([x,y,z],[x,y,z])` | between two corners |
| `cylinder(r,h)` or `cylinder(d=,h=)` | about z, bottom at z=0, or its middle with `center=True`; `axis=X`, `axis=-Y` or `axis=[x,y,z]` lays it along another direction |
| `cone(r1,r2,h)` | bottom radius, top radius; either may be 0; `center=` and `axis=` as above |
| `sphere(r)` or `sphere(d=)` | centred at the origin |
| `torus(r1,r2)` | ring radius, tube radius; centred at the origin, around z or `axis=` |
| `loft(shape,shape,...)` | skin through 2D shapes, each where it lies, as in `s.at(0,0,30)`; `ruled=True` for straight sides. It can [follow lines](#along-guide-lines) too |
| `load("name.step")` | the bodies of a file that the host offers. `.stl`, `.obj`, `.ply` and `.3mf` give a [mesh](#meshes), `.dxf` and `.svg` give [2D shapes](#flat-drawings) |

Combining: `a+b` joins, `a-b` cuts, `a&b` keeps the common part. The right side may be a list
of bodies, `b-=[c,d]`. `union(a,b,...)`, `union(list)` and `sum(list)` join many. The methods
`a.cut(b)`, `a.union(b)`, `a.intersect(b)` do the same. Bodies that were joined and do not touch
give a warning, unless a later line joins them or cuts with them; so does a cut that misses, and
one that leaves a skin of less than 0.05 mm. A cut that leaves nothing and an empty intersection
are errors.

Faces that should touch must do so exactly: write `20*sin(45)`, not `14.142`. Where they miss each
other by up to 0.05 mm, a warning or the error says by how much. A number that looks like a rounded
result gets a warning as well, and so does a body that is shown or exported and almost, but not
quite, a round number of half millimetres long. A number that was given is right as it is.

Bodies may touch, and a cut may end in the plane of a face. Tiny steps such as `.at(z=-0.01)`, which
some other programs need, only shift faces: a pocket 5 deep is 4.99 deep then. A warning says so.

```kern
c=cone(10,5,20)+sphere(5).at(z=20)-torus(12,3).at(z=10)
s=load("motor.step")&box([0,0,0],[5,5,5])
u=union(box(5,5,5),cylinder(d=3,h=9))
v=box(9,9,9).cut(sphere(d=5)).union(box(2,2,20)).intersect(box(50,50,15))
axle=cylinder(4,60,center=True,axis=X)+cone(9,6,10,axis=X).at(30)
```

## 2D shapes

A shape is drawn in the xy plane, centred at the origin, and turned into a body.

| Call | Result |
|---|---|
| `rect(w,h,r=)` | `r` rounds the corners |
| `rect([x,y],[x,y],r=)` | between two corners |
| `circle(r)` or `circle(d=)` | |
| `ellipse(rx,ry)` | |
| `slot(w,h)` | total width and height; the short sides are round |
| `ngon(n,r=)` or `ngon(n,across=)` | corner radius, or width across flats |
| `poly([x,y],[x,y],...,r=)` | closed outline through points; `r` rounds every corner |
| `hull(shape,[x,y],...)` | the outline that a tight string around shapes and points takes; exact, for straight and round sides |
| `path([x,y,z],...,r=)` | open line, for `sweep` and for surfaces |
| `helix(r,pitch,turns)` | path for `sweep`, starting at `[r,0,0]`. With `grow=` the radius changes by that much each turn: a cone, or a flat spiral with `pitch` 0. A flat shape is put there square to the path; one that you stand at the start yourself keeps its plane, as for a thread: `.rotate(X,90).at(r,0,0)` |

Inside `poly` and `path`, an item may also be `arc([mid],[end])`, an arc through a middle
point, `arc([end])`, the arc that goes on from the item before without a corner,
`arc([end],r=5)`, an arc of that radius that turns left (`r=-5` turns right), or
`spline([x,y],...)`, a smooth curve through the points. Each starts where the last item ended.
Two more are exact copies of what other CAD programs draw. `nurbs([x,y],...,degree=3,knots=,weights=)`
is a free curve that its poles pull: the item before is the first pole, the curve ends at the last
one, and without `knots` the poles are spread evenly. With `knots` it takes the number of poles plus
the degree plus one of them, the first and the last one `degree+1` times.
`ellipse_arc([center],[a],[b],[end])` follows the ellipse with the half axes `a` and `b`, two
directions that are square to each other, and turns from `a` towards `b` until `end`.
In a `path` an arc given by its end and `r=` must go on without a corner, and a spline leaves and
meets the items next to it without one. A list of points may be given as one argument.

Shapes in one plane combine like bodies: `a+b` joins, `a-b` cuts, `a&b` keeps the common part,
and either side may be a list. This is exact for straight and round sides. An ellipse or a
spline may lie inside or outside the other shape, but not meet it. A shape that falls apart
becomes a list of shapes, and `.extrude`, `.revolve` and `.sweep` of a list give a list of
bodies.

| Method | Result |
|---|---|
| `.extrude(h)` | straight up; `-h` goes the other way, `center=True` half each way, `[x,y,z]` slanted. `twist=deg` turns it on the way up about its middle or `at=[x,y]`, for spiral vases and helical gears |
| `.revolve(deg=,axis=,at=)` | about z: draw x as the radius and y as the height. With `axis=Y` it turns about an axis in its plane |
| `.sweep(path)` | the shape, drawn flat around the origin or where the path starts, is put square to that start; `path.sweep(shape)` is the same. It can [turn, grow and follow lines](#along-guide-lines) on its way |
| `.fillet(r,sel...)` | rounds corners; all of them if no selector is given |
| `.chamfer(d,sel...)` | cuts corners, `d` from the corner on both sides |
| `.offset(d)` | grows by `d`, shrinks if negative |

Corners are selected like the upright edges that they become in a body: `near(x,y)`, `convex`,
`concave`, `outer`, `inner` (in a hole), `left`, `right`, `front`, `back`, `x=`, `y=`, `n=`.
Rounding them here is exact and faster than rounding the edges of the body. These three methods
need straight and round sides, and work on a list of shapes as a whole. With `offset` a sharp
corner stays sharp, or becomes round if the moved sides would meet only far out or not at all.
`s-s.offset(-2)` is a wall of 2.

```kern
p=rect(40,20,r=3)-circle(4)-[circle(1.5).at(x,0) for x in [-15,15]]
plate=p.extrude(5)
shaft=(circle(6)&rect(12,9)).extrude(30)
helical=gear(2,20).extrude(12,twist=15)
cross=(rect(30,8)+rect(8,30)-circle(2)).extrude(4)
cup=poly([0,0],[20,0],[25,30],[23,30],[18,2],[0,2]).revolve()
pipe=(circle(5)-circle(4)).sweep(path([0,0,0],[0,0,40],[50,0,40],r=10))
spring=circle(1).sweep(helix(10,5,4))
horn=loft(rect(20,20),circle(5).at(0,0,30),ruled=True)
tab=poly([0,0],[10,0],arc([12,5],[10,10]),spline([5,12],[0,10])).extrude(2)
drop=poly([0,0],nurbs([20,-4],[40,-16],[40,16],[20,4],[0,0])).extrude(3)
arch=poly([30,0],ellipse_arc([0,0],[30,0],[0,10],[-30,0])).extrude(5)
lever=(hull(circle(12),circle(6).at(50,0))-circle(7)-circle(3).at(50,0)).extrude(8)
bend=circle(3).sweep(path([0,0,0],[0,0,20],arc([30,0,50]),[60,0,50]))
nut=ngon(6,across=10).extrude(5)
key=slot(20,6).on(YZ).on(XY).on(XZ).extrude(4,center=True)
tray=rect(40,20).fillet(4,left).chamfer(2,near(20,10))-circle(3)
rim=(tray-tray.offset(-2)).extrude(6)
oval=ellipse(10,5).extrude([0,2,5])
half=rect(4,4).at(10,0).revolve(180,axis=Y)
```

### Along guide lines

A sweep and a loft can be led on their way. All of this works for shapes, which give solids, and for paths, which give surfaces.

| Argument | Result |
|---|---|
| `.sweep(way,twist=deg)` | the shape turns evenly about the way, by `deg` in all |
| `.sweep(way,scale=k)` | it grows or shrinks evenly to `k` times its size at the end |
| `.sweep(way,guides=line)` | its edge follows the line: where the line leaves the way, the shape grows, where the line winds around it, the shape turns. `guides=[a,b]` for two lines, such as one for the width and one for the height |
| `.sweep(way,guides=line,grow=)` | what the line does: `"even"` (usual) turns and grows the whole shape alike, `"toward"` stretches it only towards the line, `"turn"` only turns it |
| `loft(a,b,...,guides=)` | the skin runs through the lines, one or several. Each has to touch every shape |
| `loft(a,b,...,middle=line)` | the shapes are carried along this line from one to the next, so that a bend stays round |
| `loft(a,b,...,ring=True)` | goes on from the last shape to the first one and closes; takes at least 3 |

A line starts at the edge of the shape, and it may have corners. One that misses a shape ends in an error that says which one and by how much.
A closed way closes the sweep by itself.

```kern
bar=rect(10,10).sweep(path([0,0,0],[0,0,60]),twist=180,scale=0.5)
print(bar.volume)
edge=path([15,0,0],spline([19,0,25],[15,0,60],[6,0,80]))
bottle=loft(circle(15),circle(15).at(0,0,60),circle(6).at(0,0,80),guides=[edge,edge.rotate(Z,180)])
way=path([0,0,0],[0,0,80])
vase=circle(10).sweep(way,guides=path([10,0,0],spline([16,0,30],[8,0,65],[12,0,80])))
beam=rect(20,10).sweep(way,guides=path([10,0,0],[20,0,80]),grow="toward")
elbow=loft(circle(8),rect(10,10).rotate(Y,90).at(40,0,40),middle=path([0,0,0],arc([40-40*cos(45),0,40*sin(45)],[40,0,40])))
beads=loft([circle(5-i%2).rotate(X,90).at(30,0,0).rotate(Z,60*i) for i in range(6)],ring=True)
```

### Surfaces

A path that is not closed makes a surface: it has an area and no inside. So do the outline of a shape
and the shape itself, laid flat. `thicken` and `sew` make solid bodies of them.

| Call | Result |
|---|---|
| `path.extrude(h)` | pulls the line up, or along `[x,y,z]`; `center=True` half each way |
| `path.revolve(deg=,axis=,at=)` | turns it about z: drawn flat, x is the radius and y the height. A line drawn in space is taken as it stands |
| `path.sweep(way)` | carries it along another path. Drawn flat, it is put at the start, square to it |
| `loft(p,q,...,ruled=)` | a skin through lines, one after the other |
| `shape.outline()` | the outline as a closed path; with holes a list, the outer one first |
| `shape.surface()` | the shape as a flat surface |
| `b.faces(sel...).surface()` | a copy of these faces of a body |
| `surface.thicken(t,center=)` | a solid wall of thickness `t`. Corners stay sharp, and the rims are square to the surface. `-t` goes to the other side, `center=True` half each way |
| `surface.offset(d)` | the same surface `d` further out, or in with `-d`. Corners stay sharp |
| `surface.extend(d,sel...)` | goes on by `d` beyond these open edges, or beyond all of them. Flat and round faces go on as they are, free ones as they bend. `-d` takes as much away |
| `b.split(surface)` | cuts a solid or a surface in two: `behind,before=b.split(s)`, the front of the surface looks at the second. One of them is a trimmed surface |
| `blend(edges or path,...,along=,join=,strength=)` | a surface from one line to the next, in their order. At the first and the last one it goes over into the faces beside them, see below. `along` is one line or a list of lines that cross all others, and the surface runs through those too. Lines may be closed; corners make separate faces. `strength` (1) says how far it keeps the direction it leaves an edge with |
| `patch(edges or path,...,join=,through=,bulge=)` | a surface over a closed run of open edges or lines; `patch(s)` fills all openings of a surface, one body each. Flat where the edges are, else the surface that bends least. `through` is a path inside, or a list of them, that it runs through. `bulge` (1) says how far it swells. `smooth=True` is the same as `join="tangent"` |
| `surface.match(to,sel...,join=,reach=,strength=)` | bends the surface so that these open edges of it lie on the edges or the path `to`. The opposite edge stays as it is; `reach` (1) says how much of the way to it changes. A longer edge is met where it is nearest |
| `surface.untrim(sel...)` | the surface without its outline and its holes, as large as it was made. With edges only the holes they belong to are closed |
| `seam(edges,to=)` | how two faces meet, `[gap, angle, jump]`: the gap in mm, the angle in degrees, and by how many percent one bends more than the other square to the edge, each where it is worst. For edges inside a body, or with `to=` for edges that lie beside others |
| `ruled(edges,d,angle=,along=,other=)` | straight lines of the length `d` out of edges, one surface for each run of them. `angle` counts from the face beside them: 0 goes on like it, 90 stands upright on it, 180 lies back on it. `along=Z` counts from a direction instead, and `angle` leans away from the body. Around the top of a block that face is the top, with `other=True` the sides. Corners close |
| `sew(a,b,...,gap=)` | joins surfaces where their edges meet, up to `gap` apart (0.01). As soon as it is closed all around, the result is solid |

`join` says how a surface goes over into the face beside an edge: `"touch"` only meets it, `"tangent"` has no kink, and with `"curvature"`
both bend alike, so that reflections run over the edge without a break, as on a car body. One word counts for all edges, a list goes edge by
edge: `patch(a.edges(top),b.edges(top),join=["touch","curvature"])`. In `blend` the first two words are for the first and the last line, two more for the
outer lines of `along`. Without `join`, `blend` and `match` take `"curvature"` where there is a face, `along` and `patch` `"touch"`.
The jump that `seam` tells is a part of the stronger bend; a radius of more than ten times the size of the body counts as flat.

The front, to which `thicken` goes, is the outside of an outline and the upper side of a flat shape. With an open line
it is on the right for one who follows the line, seen from the end it is pulled to. After `sew` it is that of the first surface.
Surfaces move, are measured, split and cut by solid bodies as those are, and `.remove(sel...)` leaves faces out. Holes, rounds
and `+` come after they are solid.

```kern
gutter=path([-30,20],[-30,0],[30,0],[30,20],r=8).sweep(path([0,0,0],[0,0,150])).thicken(2)
bowl=path([0,0],[20,0],spline([35,15],[40,40])).revolve().thicken(1.5)
funnel=loft(circle(10).outline(),rect(40,40).outline().at(0,0,30)).thicken(1)
side=rect(40,30).outline().extrude(20)
tray=sew(side,rect(40,30).surface()).thicken(2)
block=sew(side,rect(40,30).surface(),rect(40,30).surface().at(0,0,20))
roof=path([-50,0,0],spline([0,0,20],[50,0,0])).extrude([0,80,0],center=True)
roof=(roof-cylinder(10,60)).thicken(-3)
case=box(60,40,30)
case.fillet(8,Z)
cover=case.faces(top or round).surface().thicken(1.5)
wave=path([-40,-30,10],spline([-10,-30,20],[10,-30,5],[40,-30,15])).extrude([0,60,0])
lower,upper=(box(60,40,30)-cylinder(8,40)).split(wave)
liner=wave.offset(-2).extend(-5)
tube=circle(15).outline().extrude(40)
capsule=sew(tube,patch(tube.edges(top),smooth=True),patch(tube.edges(bottom)))
neck=blend(tube.edges(top),circle(8).outline().extrude(20).at(4,0,65).edges(bottom))
hood=blend(path([0,0,0],[60,0,0]),path([0,50,20],[60,50,20]),along=[path([0,0,0],spline([0,20,18],[0,50,20])),path([60,0,0],spline([60,25,16],[60,50,20]))])
lid=patch(tube.edges(top),join="tangent",through=path([-6,0,51],spline([0,0,52],[6,0,51])))
collar=circle(14).outline().extrude(20).at(0,0,42).match(tube.edges(top),bottom)
print(seam(tube.edges(top),to=collar.edges(bottom)))
whole=(tube-box(5,40,5).at(0,0,20)).untrim()
sail=patch(path([0,0,0],[60,0,20],spline([55,30,35],[40,60,10]),[0,0,0]))
block=box(40,30,20)
parting=ruled(block.edges(top),15)
skirt=ruled(block.edges(bottom),8,along=-Z,angle=20)
```

### Forms

A form is a soft shape that is pushed and pulled like clay: a mouse, a handle, a helmet. It is held by a
cage of flat faces, and the smooth surface follows the cage. `solid()` makes an exact body of it, which takes
holes, rounds, shells and everything else.

| Call | Result |
|---|---|
| `form(body,n=)` | begins from `box`, `sphere`, `cylinder` or `torus`, as large as that body and where it stands. `n` says how many faces: `[3,2,1]` along a box, one number for a ball, `[around,along]` for a cylinder, `[around,around the tube]` for a ring |
| `form(shape,h,n=)` | begins from an outline, `h` high; without `h` it is an open sheet |
| `form(points,faces,sharp=)` | the cage as numbers: faces as the numbers of their corners, walked around as seen from outside. `sharp=[[0,1],[1,2,0.5]]` names edges by two points |
| `f.at([x,y,z],sel...,reach=)` | moves faces, edges or points; without a choice all of it. With `reach` what is near comes along, less and less up to that distance |
| `f.rotate(axis,deg,sel...)`, `f.scale(k,sel...)` | turns and scales them around their own middle, or around `at=` |
| `f.pull(d,sel...)` | pulls new faces out of these, `d` straight out or along `[x,y,z]`. An open border grows by its edges: `f.pull(8,f.edges(outer))` |
| `f.inset(d,sel...)` | a smaller face inside of the face |
| `f.loop(sel...,at=,parts=)` | a loop of new edges across these edges, in the middle, at `at` (0 to 1) or in `parts` |
| `f.bridge(a,b,rings=)` | joins two faces, or two openings named by an edge, with a tunnel or a neck |
| `f.fill(sel...)` | closes the opening at this edge, or all of them |
| `f.delete(sel...)` | takes faces away and leaves an opening; deleted edges and points join the faces beside them |
| `f.weld(sel...)`, `f.weld(gap=0.1)` | makes one point of these, or of all that are so close |
| `f.sharp(k,sel...)` | how sharp edges are: 0 soft, 1 hard (as without `k`). Chosen faces mean the edges around them |
| `f.relax(k,sel...)`, `f.flatten(sel...,dir=)` | evens the cage out; lays faces into one plane |
| `f.finer()` | four faces for each one, without a change of the shape |
| `f.symmetric(X,at=)` | from now on both sides follow each step; `f.symmetric(False)` ends it |
| `f.union(g,...)`, `f+g` | several cages in one form, to be bridged |
| `f.solid()`, `f.surface()` | the exact body; an open form gives a surface for `thicken` |

Parts are chosen with the usual words, on the cage: `top` are the faces that look up, `near(x,y,z)` is what is nearest,
`new` is what the last step made, `x=` `y=` `z=` go by the middle. `f.faces(...)`, `f.edges(...)` and `f.points(...)` choose
one kind: `f.points(front and top)`. They have `count` and `center`. On its own line `f` tells its size. The body stays within
0.005 mm of the soft surface and is smooth everywhere except where edges are hard.

```kern
f=form(box(62,110,38),n=[2,4,2])
f.symmetric(X)
f.sharp(bottom)
f.at([0,0,-14],f.points(front and top))
f.at([0,0,-8],f.points(back and top))
f.scale([0.85,1,1],f.points(y=[-20,0]))
mouse=f.solid()
mouse.shell(2,bottom)
grip=form(cylinder(14,110),n=[8,5])
grip.pull([18,0,4],right,z=[70,110])
grip.scale(1.3,bottom)
handle=grip.solid()
handle.hole(8,depth=60)
hood=form(sphere(115),n=4)
hood.delete(bottom)
hood.sharp(outer)
cap=hood.surface().thicken(4)
a=form(torus(30,8),n=[8,4])
a.pull(12,near(36,15,0))
a.loop(near(44,18,9),at=0.3)
hook=a.solid()
b=form(rect(40,20),12)
b+=form(box(40,20,12)).at(0,0,40)
b.bridge(near(0,0,12),near(0,0,40),rings=2)
link=b.solid()
tent=form([[-20,-20,0],[20,-20,0],[20,20,0],[-20,20,0],[0,0,30]],[[3,2,1,0],[0,1,4],[1,2,4],[2,3,4],[3,0,4]],sharp=[[0,1],[1,2],[2,3],[3,0]])
g=form(box(30,30,30))
g.delete(right)
g+=g.mirror(X,at=g.edges(outer).center)
g.weld(gap=0.1)
g.inset(4,near(0,-15,15))
g.pull(-3,new)
g.flatten(bottom)
g.relax(0.2)
g.finer()
pod=g.solid()
print(f.faces(top).count,mouse.valid,handle.valid,cap.valid,link.valid,tent.solid().valid)
```

### Sketches that solve themselves

Often it is known how parts of an outline lie to each other, but not where its corners are: this line
touches that arc, and those two holes are 60 apart. Draw such an outline roughly in a `sketch()`, say
what must hold, and `.shape` is the exact 2D shape.

```kern
s=sketch()
low=s.line([0,-9],[60,-6])
nose=s.arc(low.end,[66,0],[60,6])
high=s.line(nose.end,[0,9])
tail=s.arc(high.end,[-9,0],low.start)
s.fix(tail.center)
s.together(tail.center,[0,0])
s.level(tail.center,nose.center)
s.dist(tail.center,nose.center,60)
s.rad(tail,12)
s.rad(nose,7)
s.tangent(low,nose)
s.tangent(nose,high)
s.tangent(high,tail)
s.tangent(tail,low)
s
lever=(s.shape-circle(7)-circle(3).at(60,0)).extrude(8)
```
```text
s = sketch of 2 lines, 2 arcs, nothing can move
```

| Drawing, roughly | Gives |
|---|---|
| `s.line(a,b)` | a line, with `.start` and `.end` |
| `s.arc(a,[mid],b)` | an arc, with `.start`, `.end` and `.center`; `mid` only says how it bends |
| `s.circle(c,r)` or `s.circle(c,d=)` | a circle, with `.center` |
| `s.rect([x,y],[x,y])` | the lower, right, upper and left side, which stay level and upright |
| `s.poly([x,y],[x,y],...)` | the sides of a closed outline, a list |
| `s.point([x,y])` | a point to measure from |

Ends are places `[x,y]` or points such as `low.end`. What is drawn at the same place is one point and
stays together. `help=True` makes a line, arc or circle a guide that is not part of the shape.

| Rule | What it does |
|---|---|
| `s.level(line)` `s.upright(line)` | along x, along y; also for two points: `s.level(p,q)` |
| `s.fix(point)` | keeps it where it was drawn, as in `s.fix(low.start)` or `s.fix([0,-9])`; also lines, arcs and circles |
| `s.together(p,q)` | two points at one place |
| `s.on(p,line)` | a point on a line or its extension, on a circle or on an arc |
| `s.middle(p,line)` | a point in the middle of a line or an arc |
| `s.parallel(a,b)` `s.square(a,b)` `s.inline(a,b)` | two lines, `inline` in one row |
| `s.tangent(a,b)` | a line and an arc or circle, or two of these, touch without a corner |
| `s.equal(a,b,...)` | lines of one length, or circles and arcs of one radius |
| `s.concentric(a,b)` | circles and arcs around one centre |
| `s.alike(p,q,line)` | mirror images of each other: points, lines, arcs or circles |

| Size | What it sets |
|---|---|
| `s.len(line,20)` | its length |
| `s.dist(a,b,20)` | from point to point, from a point to a line, or between two lines, which become parallel. `along=X` or `along=Y` measures two points in that direction only |
| `s.dia(circle,8)` `s.rad(arc,4)` | diameter, radius |
| `s.angle(a,b,30)` | between two lines |

In a rule `[x,y]` is a fixed place, and `X` and `Y` are the axes: `s.on(p,X)`. Sizes have no sign. On
which side something lies, and whether circles touch from inside or outside, comes from the drawing,
so draw it roughly as it should be. Lists such as the sides of `rect` can be given as they are.

`s.free` is the number of ways in which the sketch can still move. At 0 everything is settled. What is
open stays about as it was drawn, and `.shape` gives a warning that says what can move. Rules that
contradict each other are an error that names their lines. The results can be measured: `line.len`,
`arc.r` and `point.xy`, which is `[x,y]`. Rules can still be added after that. A sketch has no splines
and no ellipses: join them to its shape with `+` and `-`.

```kern
s=sketch()
base,slope,roof,edge=s.poly([-20,0],[21,0],[12,18],[-11,17])
s.on(base.start,X)
s.level(base,roof)
s.alike(edge,slope,Y)
s.len(base,40)
s.angle(base,edge,70)
s.dist(base,roof,16)
o=s.circle([0,9],3)
p=s.point([0,8])
s.middle(p,s.line(base.start,roof.start,help=True))
s.on(o.center,Y)
s.level(p,o.center)
s.dia(o,8)
assert s.free==0
print(roof.len,o.center.xy)
key=s.shape.extrude(5)

t=sketch()
a,b,c,d=t.rect([0,0],[50,28])
t.fix(a.start)
t.len(a,48)
t.equal(b,t.line([60,0],[60,28],help=True))
big,small=t.circle([25,14],9,help=True),t.circle([24,15],5)
t.concentric(big,small)
t.tangent(big,a)
t.tangent(big,c)
t.rad(big,12)
t.rad(small,6)
t.dist(small.center,d,24)
w=t.line([50,5],[60,20],help=True)
t.together(w.start,b.start)
t.upright(w)
t.inline(w,b)
t.parallel(w,d)
t.square(w,a)
print(b.len,small.r)
frame=t.shape.extrude(3)
```

## Text

`text(text,h,font=,align=,gap=)` gives the letters as 2D shapes, a list of them, that you extrude, move
and cut with like others. Capital letters are `h` high. The text is centred on the origin;
`align="left"` starts it at x=0 and `"right"` ends it there. `\n` starts a new line. `gap` puts that
much more room between letters, which helps small print.

The letters are DejaVu Sans Bold. `font="my.ttf"` takes a TrueType font from the input files. Latin,
Greek and Cyrillic and all scripts whose letters stand side by side work; Arabic, Hebrew and the scripts
of India and South-East Asia don't yet and are an error. The outlines are lines and arcs that lie within
`h/1000` of the font. Cut right through a plate, the inside of letters such as `o` falls out: cut less deep.

```kern
label=box(70,16,3)+text("PartScript",8).at(z=3).extrude(0.8)
sign=box(50,30,4)-text("Ø 8\nmax",7,gap=0.3).at(z=3).extrude(1)
tag=box(40,10,2)-text("FILL",6,align="left").at(-18,0).extrude(2)
```

## Flat drawings

`load("plate.dxf")` and `load("logo.svg")` give the closed outlines of a drawing as 2D shapes: one, or a
list. An outline inside another one is a hole. `layer="cut"` takes only what is on that layer of a DXF
file, or in the group with that id or label of an SVG file. Lines that meet within 0.01 mm belong
together. What isn't an outline, such as text, dimensions or an open line, is left out, and a warning says
so.

`export(shape,"plate.dxf")` or `.svg` writes 2D shapes, for a laser, a water jet or another program. A
list gives a layer for each of its parts, named after the variable. Lines, arcs and circles are exact;
splines and ellipses are followed by arcs.

Files are in mm. A drawing in inches or another unit is converted; an SVG file without a size counts 96
units to the inch. In an SVG file y runs down, so what is drawn at y=10 there is at y=-10 here.

```kern
plate=rect(60,40,r=5)-circle(3).at([-22,0])
mark=text("A7",10)
export([plate,mark],"cut.dxf")
```

## Threads, screws, nuts and gears

| Call | Result |
|---|---|
| `thread(size,h,pitch=,inner=,gap=)` | a rod with a thread, standing on z=0. `size` is `"M8"`, `"M8x1"` for a finer pitch, or a diameter together with `pitch=`. `inner=True` makes what a hole is cut with |
| `screw(size,length,head=,plain=)` | `head=` is `"socket"` (ISO 4762, if nothing is said), `"hex"` (ISO 4017) or `"flat"` (ISO 10642, countersunk). It hangs down from z=0, where the head rests; the top of a flat head is at z=0 and counts in the length |
| `nut(size,gap=,plain=)` | ISO 4032, standing on z=0 |
| `gear(m,z,angle=,inner=,gap=,x=)` | the 2D shape of a spur gear with module `m` and `z` teeth, one of them along x; `angle` is 20 if nothing is said. `inner=True` is what a ring is cut with. `x` is the profile shift in modules: `x=0.3` puts the teeth further out by 0.3 `m`, which makes small gears stronger |
| `gear_dist(m,z1,z2,x1=,x2=,angle=,inner=)` | how far apart the middles of two gears are, also with profile shift. With `inner=True` the second is a ring |

Sizes go from M1.6 to M24, flat heads from M2 to M20. The thread is a right-hand one of the ISO form; the round at its root is flat
here. `thread` ends flat at both sides; screws have a thinner point and nuts are wider at their ends, so
that one finds its way into the other. `plain=True` leaves the thread out, which is quicker and enough for most drawings.

Put a thread on top of a body, not into it, and for a hole make it as long as the hole is deep, not
longer. A flat face that cuts through the flanks of a thread often leaves an invalid body, which is
reported.

For printing, parts need room: `gap` moves the thread of a nut outwards by that much, 0.1 to 0.2 for most
printers. The `gap` of two gears is the play between their teeth, so give both the same.

Gears that run together have the same `m` and `angle`, and `gear_dist` gives their distance. A gear with
fewer than 18 teeth gets a hint with the `x` it needs. `x1=0.3,x2=-0.3` keeps the distance as it was. Side by side they mesh as drawn if the second one has an odd
number of teeth; with an even number turn it by half a tooth, `.rotate(Z,180/z)`.

```kern
lid=box(40,40,6)
s=screw("M4",16)
lid.hole("M4",at=[12,12],head="socket")
s.at(12,12,1.6)
plug=cylinder(8,3)+thread("M10",12).at(z=3)
block=box(30,30,15)-thread("M10",15,inner=True,gap=0.1)
bolt=screw("M8",30,head="hex")
mother=nut("M8",gap=0.1).at(z=-12)
sun=(gear(1.5,20,gap=0.1)-circle(4)).extrude(8)
planet=gear(1.5,31,gap=0.1).extrude(8).at(gear_dist(1.5,20,31))
pinion=gear(1.5,10,x=0.45).extrude(8).at(-gear_dist(1.5,20,10,x2=0.45))
countersunk=screw("M2.5",6,head="flat")
ring=(circle(56)-gear(1.5,70,inner=True)).extrude(8)
```

## Moving

These work on bodies, 2D shapes, paths, points and lists of them.

| Method | Result |
|---|---|
| `.at(x,y,z)`, `.at([x,y,z])` or `.at([x,y],z=)` | moves by that much; missing values are 0 |
| `.at([[x,y],...],z=)` | a list of copies, one for each point |
| `.rotate(axis,deg,at=)` | about an axis through the origin, or through `at` |
| `.mirror(normal,at=)` | `b.mirror(X)` swaps left and right |
| `.scale(k,at=)` | `k` times as large. For bodies and points `k` may be a list with a factor for each of X, Y and Z: `b.scale([1,1,2])` is twice as high. A ball becomes an egg, exactly |
| `.around(n,axis=,deg=,at=)` | a list of `n` copies about Z; `deg=` for part of a circle, first to last copy |
| `.on(body,selectors...,by=,gap=)` | puts z=0 on the middle of a face, pointing outwards; the top if no selector is given. [More](#putting-parts-together) |
| `.on(XZ)` | into a plane: XZ faces front (-y), YZ faces right (+x) |

`grid(nx,ny,dx,dy)` gives points centred at the origin with spacing `dx`, `dy` (`dy=dx` if left
out), and `ring(n,r,start=)` gives points on a circle, the first at angle `start`.

```kern
b=box(40,40,10)
b+=cylinder(3,8).at(grid(2,2,20),z=10)
b+=cylinder(4,6).on(b,right)
b-=box(2,10,20).at(16,0).around(6)
b-=[cylinder(1,50).at(p) for p in ring(3,8,start=90)]
b+=cylinder(2,9).at(b.center)
m=b.mirror(X,at=[30,0,0])
r=b.rotate(Z,45,at=[20,20,0]).scale(2)
```

### Putting parts together

- `lid.on(case,top,by=bottom)` puts a face of the part itself against the other one, middle to middle:
  its bottom, whatever its height was. If the two faces look at each other already, the part is only
  moved, not turned.
- `gap=` keeps that distance from the face; a negative one goes into it.
- On holes, a part sits at the mouth of each selected one, pointing outwards. So `screw("M3",12).on(lid,concave,d="M3")`
  puts a screw into every hole made for an M3 screw, as one body of several pieces. (A 2D shape goes on one hole only.) For a flat head select the `cone` of the
  countersunk hole. A hole that is open at both ends counts from its upper end, a pin from its free end.
- `overlap(a,b)` is the volume that two parts share, to check that nothing collides.

```kern
case=box(60,40,20)
case.shell(2,top)
case+=[cylinder(4,18.5).at(p,z=1) for p in grid(2,2,46,26)]
lid=box(60,40,3)
lid.hole("M3",at=grid(2,2,46,26))
lid=lid.on(case,top,by=bottom)
screws=screw("M3",12,plain=True).on(lid,concave,d="M3")
knob=cylinder(6,8).rotate(Y,90).on(case,right,by=left,gap=0.5)
print(lid.box,screws.solids,overlap(lid,screws),knob.box)
```
```text
[[-30,-20,20],[30,20,23]] 4 0 [[30.5,-6,4],[38.5,6,16]]
```

`table("holes.csv")` gives the rows of a text file that the host offers, each a list of numbers, so
measured places need no typing. It reads `.csv`, `.tsv` and `.txt`; columns are separated by commas,
semicolons, tabs or blanks. A first line of titles, empty lines and lines with `#` are left out, and
cells that are no numbers stay text. A file with two columns can be used as it is.

```kern
rows=table("holes.csv")
b=box(60,40,5)
for r in rows:
 b.hole(r[2],at=[r[0],r[1]])
b-=cylinder(1,9).at([[r[0],r[1]+8] for r in rows])
b
```

## Selecting faces and edges

Faces and edges are chosen by what they are, never by number. Selectors go into `fillet`,
`chamfer`, `shell`, `draft`, `faces`, `edges`, `on` and the `on=` of `hole`.

| Selector | Meaning |
|---|---|
| `top` `bottom` `left` `right` `front` `back` | faces that face that way at the outermost level; edges that lie there |
| `X` `Y` `Z` or `along(dir)` | straight edges in that direction |
| `facing(dir)` | flat faces that face that way, at any level |
| `line` `circle` `curve` | kinds of edges; `curve` is any other |
| `flat` `round` `cone` `sphere` `torus` `curve` | kinds of faces; `round` is a cylinder |
| `convex` `concave` `smooth` | outside corner, inside corner, no corner; faces: bulging or hollow |
| `outer` `inner` | edges on the outline of a face, or around a hole in it |
| `near(x,y,z)` | the closest one |
| `r=` `d=` `len=` `area=` | size: a number or a range `[lo,hi]` |
| `x=` `y=` `z=` | position: everything within that value or range |
| `n=` | how many there must be, else an error |
| a body, or a list of bodies | what came from that body; for edges also where it was joined or cut |
| `"name"` | what was made by the step with `name="name"` |
| `new` | what the last step made |
| `all` | everything |

With commas, selectors of the same kind are alternatives and different kinds narrow:
`top,bottom,circle` means circles at the top or the bottom. `top,right` gives both sides; for
the edge where they meet write `top and right`. `and`, `or`, `not` work as you expect, also
with sizes and positions: `circle and z=12`. `&` and `|` mean the same as `and` and `or`.

Together with a body, a side means the outermost level of that body's faces, whichever way
they face: the floor of a cut `pocket` is `pocket,bottom`.

A body keeps its meaning after moves, copies and joins, so `b.fillet(2,boss)` works after
`b+=boss`.

If nothing matches, or a single place is needed and several match, that is an error that lists
what exists. `b.edges(...)` and `b.faces(...)` on a line of their own print what they match,
which is the way to look before changing anything. A selection can also be used directly:
`b.edges(Z).fillet(2)`, `b.faces(top).hole(3)`. `.count` is the number of matches, 0 allowed.

```kern
b=box(60,40,10)
boss=cylinder(8,15).at(-15,0,10)
pocket=box(20,20,5).at(15,0,5)
b=b+boss-pocket
b.edges(boss,concave)
b.fillet(2,boss,concave,name="root")
b.fillet(2,pocket,Z)
b.chamfer(1,boss,top)
b.faces(pocket,bottom)
b.faces(flat,facing(Z),area=[100,5000]).count
b.edges(top and circle)
b.edges(line,len=60,near(0,-20,0),n=1)
b.faces("root")
b.edges(new)
b.edges(along(X),back,convex)
b.edges(inner or curve or smooth).count
b.faces(all).count>5
```
```text
b.edges(boss,concave): 1 edge: 1 circle r 8
b.faces(pocket,bottom): 1 face: 1 flat Z
b.faces(flat,facing(Z),area=[100,5000]).count = 3
b.edges(top and circle): 1 edge: 1 circle r 7
b.edges(line,len=60,near(0,-20,0),n=1): 1 edge: 1 line X len 60
b.faces("root"): 1 face: 1 torus r 2 concave
b.edges(new): 2 edges: 1 circle r 7, 1 circle r 8
b.edges(along(X),back,convex): 2 edges: 2 line X len 60
b.edges(inner or curve or smooth).count = 18
b.faces(all).count>5 = True
```

## Features

| Method | Result |
|---|---|
| `.fillet(r,sel...,to=,ease=,smooth=,chain=)` | rounds edges; all of them if no selector is given. It goes on along edges that follow smoothly; with `chain=False` it ends where the chosen edges end. Where a wall is lower than the round needs, the round rolls over its rim or on over the next face. With `to=` the radius changes along the edge and all that it goes on into smoothly, from `r` at the lower end, on a level one from the left or the front. `to=4` goes evenly to 4, `to=[3,2]` by way of 3 in the middle to 2, `to=[[0.2,3],[1,2]]` gives the places as parts of the length, and `ease=True` leaves out the kinks. An edge that comes back to its start needs the same radius there. With `smooth=True` the curve starts without a jump in curvature, so reflections run across it unbroken, and `r` is how far it reaches from the edge into each face |
| `.chamfer(d,sel...,d2=,on=,chain=)` | cuts edges; with two sizes, `d` is measured on the face `on=`. `chain=False` as for `.fillet` |
| `.hole(d,at=,depth=,on=,cbore=,csink=,head=)` | `d` is the diameter, or a screw such as `"M4"`, which gives the hole that it goes through; `head="socket"` or `"flat"` makes room for its head |
| `.shell(t,sel...,out=,walls=)` | hollows with wall `t` inwards; the selected faces are open. `out=` says how much of the wall lies outside the body: `out=t` all of it, `out=t/2` half. `walls=[[4,bottom],[1,left]]` gives some faces another thickness, with the same share outside |
| `.draft(deg,sel...,pull=,at=)` | tilts faces, without `sel` all flat and round ones that stand along `pull`, z by default; the size stays at the level `at`, z=0 by default, and gets smaller above |
| `.draft(deg,sel...,part=,below=,at=,ledges=)` | tilts to both sides of a parting line, away from which the body gets narrower. `part=` is a height along `pull`, a 2D shape for its plane, or a surface or faces. `below=` is the angle under the line if it is another one; 0 leaves that side as it is. A line that runs level or straight over each flat face stays. Any other one gets ledges: both sides keep their size at the height `at`, or else where most of the line lies. `ledges=True` asks for them, `ledges=False` forbids them |
| `.full_round(sel...,between=)` | rounds these faces over their whole width: the top of a rib, the floor of a slot, the end of a pin. The radius follows from the faces beside them. `between=[front,back]` names the two sides if the long ones are not meant |
| `.face_fillet(r,a,b)` | a round of radius `r` from the faces `a` to the faces `b`, which need not touch: it covers steps, grooves and small edges that lie between them |
| `.remove(sel...)` | takes faces away, and those around them go on until the body is closed again: a hole, a pocket, a boss, rounds or chamfers are gone as if they had never been there. `b.remove("screw")` takes all faces of a named step |
| `.replace(by,sel...)` | puts another surface in the place of faces, and those around them follow: `b.replace(c.faces(bottom),top)` lets the top end at the bottom of `c`, with its slope or curve. `by` is a face, a ball or other body with one fitting face, or a 2D shape for its whole plane |
| `.score(by,sel...)` | divides faces along a line and leaves the body as it is: `b.score(circle(5),top)` draws a circle on the top. `by` is a 2D shape, whose outline goes straight through; a direction for a plane, with `pos=` as in `.split`; or faces of a surface or body; a list of them divides by all at once, and then a line may end on another one. The line stays when the body is changed later. Then a part of a face can be selected alone: `.offset(2,near(0,-15,15))` raises it, `.draft` tilts it from the line on |
| `.offset(d,sel...)` | grows by `d`, shrinks if negative. With faces only those move, and the others follow: `b.offset(5,top)` makes a part higher, `b.offset(-1,round and r=4)` a hole of radius 4 larger by one. Rounds between a moved face and one that stays go along and keep their radius |
| `.section(normal,pos)` | the flat cut at that position along the normal |
| `.split(normal,pos)` | cuts the body in two there and gives both pieces, first the one below the plane: `low,high=b.split(Z,5)`. For parts that are printed in halves. A surface can cut as well: `b.split(s)` |

All of them take `name="..."` for later selection. `fillet`, `chamfer` and `offset` also work on
2D shapes, see above.

- Rounds and chamfers go on along edges that continue a chosen one smoothly, where that is
  possible: one edge of a rounded rim is enough for the whole rim. A later step for edges that
  were done in this way changes nothing and gives a warning.
- Where three chamfers meet, a small flat triangle closes the corner.
- `draft` makes walls thinner and holes wider above the level `at`. Faces that go on smoothly from
  a chosen one tilt too, so round other edges afterwards. A tilted face still counts as part of the
  body it came from, and `new` and the name of the step find it as well.
- `remove` needs all faces of what shall go: for a blind hole its wall and its floor. If the faces around it never
  meet, such as those around the top of a block, it says that they cannot close the gap.
- `replace` takes the surface of the new face, not its outline. A flat, round or conical one goes on as far as it has to,
  a freely formed one has to reach past the walls.
- `offset` with faces measures along their normals, away from the material. The other faces stay on their own surfaces, so
  leaning walls go on leaning. A chamfer or step beside them that the move uses up is gone. If a face goes over
  smoothly into one that cannot follow, choose both.
- `score` needs lines that go across the whole face or close; one that ends inside a face gives an error. A part of a flat face
  that `offset` moves alone goes straight out or in, as if it were cut out there.
- `shell` and `offset` keep sharp edges sharp. Rounds that they use up become sharp edges,
  and pins and ribs thinner than two walls stay solid. If the wall does not fit, the error
  says how thick it may be.

Holes: without `depth` they go through everything. `at=` is a point or a list of points in
model coordinates: the two that vary over the face, `[x,y]` on top, `[y,z]` on the right,
`[x,z]` in front; or all three. Without `at=` the hole is in the middle of the face, or of
several faces with the same middle. `on=` names the side to drill from, by default the top, or a
face; `on=X` means from the right and `on=-X` from the left. From a side, a hole starts where the
drill first meets the body at that point: in the low rim of a flange beside its hub, on the floor
of a pocket, or across a round shaft. On a round place depths count from where the middle of the drill
meets it. Without `at=`, a side that has no flat face, such as the top of a ball, is drilled in the middle of
the body. `cbore=[wide,depth]` and `csink=[wide,angle]` widen its start;
`wide` is the diameter at the surface, above that of the hole.

For screws, `b.hole("M4",head="socket")` needs no numbers: the hole is 4.5 mm wide (ISO 273, medium), and the
head sinks in (DIN 974-1). With `head="flat"` it is countersunk so that the screw ends flush, and without `head=`,
or with `"hex"`, the head stays on the surface. `d="M4"` finds these holes again, for example to put the screws in.

```kern
b=box(60,40,20)
b.draft(3,left,right)
b.shell(2,top)
b.hole(5,on=front,at=[[-15,10],[15,10]],name="screw")
b.chamfer(0.5,"screw",front)
plain=box(20,20,5)-cylinder(3,20,center=True)
plain.remove(round)
plain.replace(sphere(40).at(0,0,50),top)
plate=box(40,30,10)
plate.score(circle(5).at(10,0),top)
plate.offset(2,near(10,0,10))
c=box(30,30,10)
c.chamfer(1,top,d2=2,on=top)
c.hole(4,depth=6,csink=[8,90])
c.hole("M3",at=[-10,-10],head="socket")
c.hole(3,at=[10,10],cbore=[6,3])
d=c.offset(-0.2)
f=c.section(Z,5)
f.area
low,high=c.split(Z,5)
low.hole(2,at=[8,8],depth=3)
```

For a mould, a part usually leaves to both sides. `part=` says where its two halves meet, and the walls lean away from
there. Here the floor is thicker than the walls, a rib gets a full round, and a large round goes over a step:

```kern
case=box(60,40,30)
case.fillet(5,Z)
case.draft(2,part=18,below=1)
case.shell(2,top,walls=[[3,bottom]])
rib=box(50,4,15)
rib.full_round(top)
block=box(40,20,20)-box(40,6,6).at(y=7,z=14)
block.face_fillet(12,block.faces(top,z=20),block.faces(back,y=10))
```

### Bending, twisting, tapering and stretching

These change a finished body between two planes. What lies outside of the planes goes along as it is.

| | |
|---|---|
| `.bend(deg,axis=,to=,span=,at=,hold=)` | bends it by an angle towards `to`. The line through its middle keeps its length, so a bar keeps its volume |
| `.twist(deg,axis=,span=,at=,hold=)` | turns the end of it against its beginning, anticlockwise when one looks against the axis |
| `.taper(k,axis=,to=,span=,at=,hold=)` | `k` times as wide at its end. `k` may be a list: the first factor counts along `to`, the second one across it |
| `.stretch(k,axis=,span=,hold=)` | `k` times as long between the planes |

- `axis` is the direction along the body, z without it; `to` is x, or z if the axis is x.
- `span=[20,60]` are the places of the two planes along the axis. Without it they are at the ends of the body.
- `at` is a point of the line that keeps its length, or that a twist or a taper goes around. It is the middle of the box around the body without it.
  With a point on the inside of a bar its inside keeps its length and the rest gets longer.
- `hold` says which part stays where it is: `"start"`, `"middle"` or `"end"`. For a taper it is the plane where the width does not change.
- What can be exact is exact: a flat side becomes a cylinder when it is bent, a round bar a ring, and a tapered cylinder a cone.
  Everything else becomes a smooth surface, at most 0.00001 mm off.
- A body that would run into itself is not bent, and the message says from which angle on that is so.

```kern
b=box(10,20,100)
hook=b.bend(90,span=[30,70])
screw=b.twist(180)
leg=b.taper(0.5,span=[50,100])
blade=b.taper([0.3,1])
long=b.stretch(1.5,span=[40,60],hold="middle")
clip=box(80,10,2).bend(-120,axis=X,at=[0,0,2],hold="middle")
```

## Meshes

A mesh is a body that is only triangles: a scan, or a file for a printer. `load("scan.stl")` reads one, also from
`.obj`, `.ply` and `.3mf`, and leaves it as it is; each object that the file names is a body. It stands among the solids like any other body: it moves, turns,
gets another size, joins and cuts with solids and meshes, splits at a plane, gives a `.section`, and goes into
`.stl`, `.3mf`, `.glb` and `.png`.

| | |
|---|---|
| `.mesh(off=)` | makes a mesh of a solid; its triangles lie at most `off` away from it |
| `.repair(holes=,loose=)` | closes holes, turns what faces the wrong way, joins what runs through itself, and leaves out doubled triangles and loose crumbs. `holes=5` closes only holes up to 5 mm wide, `holes=0` none; `loose=True` keeps the crumbs |
| `.reduce(n)` or `.reduce(off=)` | fewer triangles: so many, or as few as stay within `off` mm of the present ones |
| `.smooth(much,keep=,most=)` | takes noise out, `much` from 0 to 1 (0.3). Edges that turn by more than `keep` degrees (40) stay, no place moves by more than `most` mm |

```kern
knob=(cylinder(30,20)-cylinder(8,50)).mesh(off=0.02)
knob=knob.repair().reduce(off=0.05).smooth(0.2,most=0.05)
b=knob-box(4,40,6).at(z=10)
export(b,"knob.stl")
```

A mesh with holes has no inside: `.repair()` it before it is joined or cut. What cannot be repaired is said in a
warning. A mesh has no faces and edges to choose, so `.fillet`, `.shell` and the like do not work on it, and it
cannot become a `.step` file or a drawing.

## Questions

| Expression | Answer |
|---|---|
| `b` or `b.info` | volume, area, box, counts and validity in one line |
| `b.volume` `b.area` `b.center` | |
| `b.inertia` | `[x,y,z]`: moments of inertia about the axes through the centre, in mm⁵: times the density they are those of the mass. For a section second moments of its area, in mm⁴ |
| `b.box` `b.size` | `[[x,y,z],[x,y,z]]`, `[w,d,h]` |
| `s.area` `s.box` `s.size` | the same for a 2D shape without splines |
| `b.solids` `b.valid` | number of separate solids; whether the kernel's checks pass |
| `b.inside(x,y,z)` | whether the point is in the body |
| `dist(a,b)` `overlap(a,b)` | gap between bodies; volume they share, which is also `(a&b).volume`, 0 if they only touch. Also `a.dist(b)`, `a.overlap(b)`; `dist` of two points |
| `b.edges(...)` `b.faces(...)` | what matches |

The answers are numbers, lists and logic values that can be used in the script; `b.center` is a
point, as in `c.at(b.center)`. Asking costs time: the part of the model that the answer needs is
computed at that point.

```kern
a=box(10,10,10)
b=cylinder(2,30).at(20,0,0)
a
print(dist(a,b),overlap(a,b),a.box[1][2],a.size,a.valid,a.inside(0,0,5))
if a.volume>500: a.hole(3)
a.solids
print(box(20,10,30).inertia)
print(a.dist(b),a.overlap(b))
```
```text
a: volume 1000, area 600, box [-5,-5,0]..[5,5,10], 6 faces, 12 edges, valid
13 0 10 [10,10,10] True True
a.solids = 1
[500000,650000,250000]
13 0
```

## Functions on numbers and lists

`sqrt` `sin` `cos` `tan` `asin` `acos` `atan` `atan2(y,x)` (degrees) `hypot` `abs` `floor`
`ceil` `round(x,places)` `int` `str` `min` `max` `sum` `len` `range(a,b,step)` `zip`
`enumerate(list,start=)` `sorted` `list` and the constant `pi`. `range` accepts fractions:
`range(0,1,0.25)`.

```kern
print(sqrt(2),sin(30),cos(60),tan(45),asin(1),acos(0),atan(1),atan2(1,-1),hypot(3,4))
print(abs(-2),floor(2.7),ceil(2.1),round(7/3,2),int(2.9),str(5)+"x",min(3,1),max([1,4]),sum([1,2]))
print(len([1,2]),range(0,1,0.25),zip([1,2],[3,4]),enumerate([7,8],start=1),sorted([3,1,2]),list(range(2)),pi)
```
```text
1.41421 0.5 0.5 1 90 90 45 135 5
2 2 3 2.33 2 5x 1 4 3
2 [0,0.25,0.5,0.75] [[1,3],[2,4]] [[1,7],[2,8]] [1,2,3] [0,1] 3.14159
```

## Export

2D shapes go to [`.dxf` or `.svg`](#flat-drawings), bodies to the others: `export(b,"part.step")`,
`.pdf` for a [drawing with sizes](#drawings-with-sizes), or
`.stl` for one part to print, `.3mf` for several parts to print at their places, `.glb` for
Blender, web pages and games, or `.png` for a picture. A list of bodies becomes one file with several
parts, named like the variables, the ones of a list `lid_1`, `lid_2` (an `.stl` has no names), or one picture. In a `.glb` and a picture each
part has its own colour. A picture shows the part from above, from below and
behind, from the front and from the top, all in one scale.

Triangles are compared with the exact body before an `.stl`, `.3mf`, `.glb` or `.png` is written: if a wall is
missing or the surface is not closed, that is an error. A `.step` file with an invalid body gets a
warning. The host decides where files go; a folder in
the name is left out, with a warning. Nothing is written if the script has an error. If only one of the files
cannot be made, the others are still written, and the error names it. This is the only way a script can touch
the outside.

If a later script in the same session changes the part and exports nothing, the answer says that
the file `still holds the earlier` one.

```kern
base=box(20,20,5)
lid=box(20,20,2).at(z=10)
export([base,lid],"set.step")
export(base,"base.stl")
export([base,lid.at(30)],"print.3mf")
export([base,lid],"scene.glb")
export([base,lid],"look.png")
```

To save every part of an assembly under its own name, keep the names beside the parts:

```kern
parts=[["base",box(20,20,5)],["lid",box(20,20,2).at(z=10)]]
for name,part in parts:
 export(part,f"{name}.stl")
export([p[1] for p in parts],"all.step")
```

## Drawings with sizes

`export(b,"part.pdf")` makes a finished drawing of a body or a list of bodies. `.svg` and `.dxf` hold the
same sheet when they get bodies instead of 2D shapes; the `.dxf` is in the size of the part.

```kern
b=box(80,60,12)
b.fillet(6,Z)
b.hole(6.6,at=grid(2,2,60,40),cbore=[11,6])
b.hole(24)
export(b,"plate.pdf")
```

- Three views in first angle: the front, below it the view from above, at its right the view from the
  left. A view from a corner stands at the lower right.
- Hidden lines are dashed. Hidden lines of threads are left out.
- Sizes: width, height and depth over all, and the diameter of each whole round that a view sees from its
  end, with their number, such as `4× Ø6.6`. Other sizes, tolerances and depths of holes are not written.
- The scale and the paper, A4 or A3, are chosen so that everything fits. Both stand in the title.
- Smooth edges, where a rounding begins, are not drawn.

## Errors

A run reports all independent mistakes, each with its line, the cause and a suggestion. What
follows from an earlier mistake is not reported.

```kern-error
b=box(20,20,5)
b.filet(1,Z)
c=cylinder(5)
d=b.volume+q
```
```text
line 2: a body has no `.filet`
  fix: did you mean .fillet?
line 3: cylinder needs `h`
  fix: usage: cylinder(r=, h, d=, center=, axis=)
line 4: `q` is not defined
  fix: assign it first: q = ...
```

```kern-error
b=box(20,20,5)
b.fillet(1,circle)
c=box(9,9,9)
c.fillet(6,Z)
```
```text
line 2: fillet: no edges match `circle`
  fix: choose from: the body has 4 line X len 20, 4 line Y len 20, 4 line Z len 5
line 4: fillet: a radius of 6 does not fit these 4 edges
  fix: use r of at most 4.4
```

First the whole script is checked without running it: spelling, names, arguments, unused
results. Then it runs, and errors of the modelling steps are collected.

## Limits

The host can change these; the values are the defaults: script size 1 MB, 5 million
evaluation steps, nesting and recursion 400 levels, 5 million list items and characters,
20 000 modelling operations, 1000 output lines, 4 GB of bodies, no time limit. Coordinates and
lengths are limited to 1e6 mm. Reaching a limit stops the script with an error that names it.

## Style

The formatter writes no spaces around operators and commas and one space per block level,
because that costs the fewest tokens. Any other spacing is accepted.

## The `kern` tool

| Command | Does |
|---|---|
| `kern run part.kern` | runs a script; exported files go beside it, or into `--out DIR` |
| `kern view part.kern` | shows the parts in the browser, and again after each change of the file or of one that it uses |
| `kern check part.kern` | finds mistakes without running |
| `kern fmt part.kern` | writes the script in the canonical style |
| `kern guide` | prints the short guide to give to an LLM |
| `kern version` | prints the version |
| `kern serve` | serves an LLM directly, over MCP on standard input and output |

`-` as the file is standard input. `--in DIR` is the folder for `load` and for scripts to import from, `--threads N` and
`--limit SECONDS` bound the work, `--time` shows how long it took. The exit code is 0 if the
script ran without errors, 1 if not and 2 if the command itself is wrong.

`kern view` stays open until Ctrl+C. Turn, move and zoom the parts with the mouse or your fingers, switch
them on and off, cut them open, and click a face for its diameter. While the script has an error, the
page shows it beside the last good version. Exports are not written: the page has them as downloads. Only
your own computer can open the page. Without a browser it prints the address (`KERN_NO_BROWSER=1` never
opens one).

`kern serve` offers three tools: `guide`, `run` with a script, and `edit` with pieces of text to
replace in the last script, or in the latest that has them, so that a small change costs few tokens
and only what it affects is computed again.

A script can use what earlier scripts have set, as in a notebook: the latest value of each name
counts. The answer then starts with a note such as `(goes on from the script before)`. It has only
what the new lines print, and counts lines from the first of them. Names such as `outer` and `top`
keep their meaning as selectors, but anywhere else they are what an earlier script has set. Nothing
is left of a script with an error: what it would have set cannot be used until it is corrected.

Scripts run in a process of their own: one that crashes or takes longer than the limit, 60 seconds
by default, costs an answer and not the server.

## For hosts in Rust

`Runner::run(source,options)` returns a `Report`; its `Display` text is what an LLM should
see. A `Runner` keeps results between runs, keyed by the content of each operation and
everything it depends on, so a small edit costs only the operations it affects, and gives the
same result as a fresh run. `Runner::go_on` runs a `Talk`, a script that was sent in parts.
`check` finds mistakes without running, `check_with` also in the scripts that it imports from, `format` gives the canonical style. `Options` holds the
limits, the cancel flag, the export folder, the input files for `load`, `table`, `font=` and `from parts import`, and the threads to use. A
kernel is connected by implementing the `Kernel` trait; `Recorder` is a stand-in for tests.

### Words of your own

A program that uses the language can add words for its own things, such as the parts of a circuit
board. It lists them in a `Words` table, answers them as a `World`, and runs scripts with
`Runner::run_in(world,source,options)`. The checker, the messages and the hints then know them like
the built-in words, and 2D shapes, paths and lists go in and out. `check_in` finds mistakes without
running.

```text
item(name:str) item                    a function; its result has to be used
put(name:str,x:num|item,side:str=) +item    + it does something, so the result need not be used
shelf shelf                            without brackets: a constant
items(name:str=) list
item.at(x:num|list=,y:num=) list/same  a method: `i.at` reads a list, `i.at(3,4)` sets and gives the item
item.drop() +none
!text(text:str) item                  ! takes the place of the function that the language has
```

A host can take bodies too. When a word is called they are not built yet, so the host gets a
`Datum::Body` with a number and the name of the variable. The finished body is in the report,
in `given` under that number.

```text
paint(what:body|list,color:str) +none
```

Each call reaches the host once, in the order of the script. If the report has errors, some calls
may have been made: a host that wants all or nothing takes them back. `tests/world.rs` is a small
host.
