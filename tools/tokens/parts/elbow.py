import cadquery as cq

path = cq.Workplane("XZ").lineTo(0, 30).radiusArc((30, 60), 30).lineTo(80, 60)
f = cq.Workplane("XY").circle(25).circle(10).extrude(6).faces(">Z").workplane().polarArray(19, 0, 360, 4).hole(5)
b = cq.Workplane("XY").circle(12).circle(10).sweep(path).union(f)
b = b.union(f.rotate((0, 0, 0), (0, 1, 0), 90).translate((74, 0, 60)))
cq.exporters.export(b, "elbow.step")
