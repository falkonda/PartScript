**New since 0.2.0**
- **Sketches that solve themselves.** Draw an outline roughly, say what is level, what touches what and how long it is. The corners are found for you.
- **Surfaces.** Lines become thin skins that you can thicken, trim, close with a patch and sew into a solid.
- **Change faces of a finished part.** `.remove` closes a hole as if it had never been there, `.offset(d,faces)` moves single faces, `.replace` lets one end at another shape, `.score` divides one.
- **Free curves.** `nurbs` and `ellipse_arc` follow the curves of other CAD programs exactly.
- **More shapes.** Springs on a cone, flat spirals, rounds whose radius changes along a whole run of edges, and `.scale` with a factor for each direction.
- **Newer 3D kernel.** Cuts and rounds fail less often, and STEP files open much faster: one with 85 parts took 8 seconds, now it takes 1.
- **A new example:** `examples/radial-engine.kern`, an engine of 85 parts.
- If one file of a script can't be written, the others still are.

There was no public 0.3.0: all of it is in here.

Unpack the file for your computer and run `./kern run examples/plate.kern`, or `./kern view examples/plate.kern` to see the part in your browser. The files are not signed, so Windows and macOS warn at the first start; the [README](https://github.com/falkonda/PartScript#install) says what to do.

`partscript-kernel-source.tar.gz` is the source of the 3D kernel inside, OCCT-Rust with our changes, under LGPL 2.1 with the Open CASCADE exception. You don't need it to use PartScript.
