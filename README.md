<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/pictures/radial-engine.webp">
    <img src="docs/pictures/engine-turning.webp" width="100%" alt="A radial engine with seven finned cylinders runs: its crank turns, and in two cylinders that are cut open the pistons go up and down">
  </picture>
</p>

# PartScript

PartScript is a small scripting language for 3D parts. An AI can write it in few words, and people can
still read it. The program `kern` turns a script into exact solids and writes STEP, STL, 3MF,
GLB for Blender, and pictures. It runs on your own computer and has no window.

The engine above is a [script of 123 lines](examples/radial-engine.kern). It has 85 parts, and `kern` makes them in about 5 seconds.

```kern
b=box(80,60,10)
b.fillet(5,Z)
b.hole(6.6,at=grid(2,2,60,40),cbore=[11,6])
boss=cylinder(12,20).at(z=10)
b+=boss
b.fillet(2,boss,concave)
b.hole(14)
b
export(b,"plate.step")
export(b,"plate.png")
```

```text
b: volume 49454, area 15615.3, box [-40,-30,0]..[40,30,30], 26 faces, 45 edges, valid
exported plate.step
exported plate.png
```

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/pictures/gears.webp">
    <img src="docs/pictures/gears-turning.webp" width="100%" alt="A planetary gearbox turning: an orange gear in the middle drives five brass gears inside a black ring">
  </picture>
</p>

This gearbox takes [95 lines](examples/gearbox.kern).

Both films were made in [Falkonda](https://github.com/falkonda/falkonda), our free program for 3D parts and circuit boards, which knows
the same language and lets parts move. `kern` alone draws simple pictures like this one, for people and AIs to check a part:

![The gearbox as kern draws it by itself, from four sides](docs/pictures/gearbox.png)

## Install

Download the file for your computer from [Releases](https://github.com/falkonda/PartScript/releases/latest)
and unpack it. There is nothing to install: the folder holds the program `kern` (`kern.exe` on Windows),
the examples and the language guide.

| Computer | File |
|---|---|
| Linux, since 2022 | `partscript-linux-x64.tar.gz`, or `linux-arm64` for ARM |
| Windows | `partscript-windows-x64.zip` |
| Mac with Apple chip | `partscript-macos-arm64.tar.gz` |

The files are not signed, so Windows and macOS warn at the first start. On a Mac, run
`xattr -d com.apple.quarantine kern` in the folder once. On Windows, choose "More info", then "Run anyway".

No file for your computer? [Build it yourself](#build-it-yourself) in about 4 minutes.

Open a terminal in the folder. Write `./kern` instead of `kern`, or put the program into a folder of your
`PATH`; an AI needs the second.

Try it:

```bash
kern run --out . examples/plate.kern
```

Write a part and watch it: this opens your browser, and each time you save the file, the part is new.

```bash
kern view examples/plate.kern
```

![A gearbox in the browser, cut open, with its parts listed at the side](docs/pictures/view.png)

## Let an AI use it

**Claude Code**: copy the [skill](skill/partscript/SKILL.md) to your own skills:

```bash
mkdir -p ~/.claude/skills && cp -r skill/partscript ~/.claude/skills/
```

Then ask in a new conversation for a part in plain words: "a wall holder for a 32 mm pipe with two M4
screws, for my 3D printer". The skill teaches Claude the language, and to look at its own part and
measure it before it says it is done.

**Any program that speaks MCP**: start `kern serve --out FOLDER` as a server. It has three tools:
`guide` (the language on one page), `run`, and `edit`, which sends only what changed and computes only
what depends on it. A picture that a script exports comes with the answer.

**Anything else**: `kern guide` prints that page, and you put it into the prompt.

## Length and accuracy

We wrote the same twelve small parts in three languages, each as short as good style allows:

| | Tokens | |
|---|---:|---|
| PartScript | 841 | |
| CadQuery | 1,597 | 1.9 times as many |
| OpenSCAD | 1,672 | 2.0 times as many |

Models already know the other two languages, but they have to read our guide first. That costs about
2,290 tokens once in each conversation, so PartScript starts to save tokens after about 37 parts of
this size, or fewer large ones.

Claude Haiku 5.5, a small model that had never seen the language, got 224 of 234 attempts right. An
attempt counts as right if the volume matches to a millionth, the outer sizes match to 0.001 mm and
the solid is valid. [docs/LANGUAGE-MEASURED.md](docs/LANGUAGE-MEASURED.md) says how we measured this
and what went wrong in the others.

## What it can do

You start with boxes, cylinders, cones, balls and rings, or with 2D outlines of lines, arcs and splines
that you extrude (also twisted), turn, sweep or loft. You need not work out the corners: draw an outline roughly in a
[sketch](docs/LANGUAGE.md#sketches-that-solve-themselves), say what is level, what touches what and how long it is, and it
solves itself. If something is still open or two rules contradict each other, it says so and names the lines. You can join and cut them, add rounds, chamfers, shells and drafts,
repeat them in patterns, and drill holes that fit a screw and its head. Threads, screws and nuts from
M1.6 to M24 and gears, also with profile shift, are ready-made, and text comes in any TrueType font. You pick edges and faces by
words such as `top`, `outer` or `concave`, cut a part in two with `split`, and put parts together by
their faces: a lid onto its case,
a screw into every hole. A part that you need again goes into its own script: `from parts import knob`.
A script can also measure parts, check distance and overlap,
load STEP, DXF and SVG files and tables of numbers, and write 2D shapes as DXF or SVG for a laser cutter.
One line, `export(b,"plate.pdf")`, makes a drawing with three views, hidden lines, sizes and hole diameters.
The whole language is in [docs/LANGUAGE.md](docs/LANGUAGE.md).

Soft shapes are pushed and pulled like clay: [forms](docs/LANGUAGE.md#forms) begin as a box, a ball or a sketch, become a handle, a
[mouse](examples/mouse.kern) or a [game controller](examples/controller.kern), and end as exact solids that take holes, rounds and walls like any other.

Before `kern` writes a print file, it compares it with the exact body. If a wall is missing or the
surface isn't closed, you get an error and no file.

## What it cannot do yet

- There are no joints that move. Sketches with rules know lines, arcs and circles, but no splines.
- A round can change its radius only along an edge that ends at corners, not around a rim or a rounded outline.
- Some rounds fail with an error: where two pipes of the same size cross, on some lofts and at the foot of twisted
  blades. So does a wall inside many lofts. [Which ones](docs/LANGUAGE-MEASURED.md#hard-shapes).
- Cutting a chamfer or a flat face into the flanks of a thread often breaks the body. You nearly always get told, but
  we know one case where the body was wrong and counted as valid. Threads, screws and nuts as they come are fine.
- `overlap` of two bodies that are almost, but not quite, the same can say 0.
- `hull` works on 2D outlines, not on solids.
- STEP is the only format that it reads bodies from.
- There is no download for Macs with an Intel chip: [build it yourself](#build-it-yourself).
- Parts with hundreds of rounded edges take seconds, because rounds and chamfers are slow. `dist`
  between bodies with hundreds of curved faces, such as gears, takes seconds too.
- The language is new, and names may still change before version 1.

## Something is wrong?

[Tell us](https://github.com/falkonda/falkonda/issues/new/choose), with the script that shows it. That is the place for all of
Falkonda, PartScript included. Ideas and questions are welcome there too.

## Build it yourself

You need [Rust](https://rustup.rs), git and bash (on Windows: Git Bash). The first build compiles the
whole kernel, so it takes about 4 minutes on four cores and 300 MB on the disk.

```bash
git clone https://github.com/falkonda/PartScript.git && cd PartScript
```
```bash
./kernel/setup.sh
```
```bash
cargo install --locked --path crates/kern-cli
```

## What is where

| Folder | |
|---|---|
| `crates/kern-script` | the language: reads, checks and runs scripts, computes only what changed. Knows nothing about the kernel: it asks for solids through one trait |
| `crates/kern-occt` | connects the language to the kernel |
| `crates/kern-cli` | the program `kern` and its MCP server |
| `crates/kern-mesh` | meshes: reads, checks, repairs, thins, smooths, cuts and joins triangles. Of use without the rest |
| `crates/kern-math` | vectors, frames and boxes |
| `kernel/` | [our changes to the kernel](kernel/README.md) and the script that applies them |
| `skill/` | the skill for Claude Code |
| `tools/tokens` | counts the tokens of the twelve parts in all three languages |

It's all written in Rust. Apart from the kernel, `rayon` is the only library.

To run all tests:

```bash
cargo test --workspace --locked
```

## Licence

PartScript is under [Apache 2.0](LICENSE): use it, change it, build it into your own software. The
kernel is [OCCT-Rust](https://github.com/Thrivima-Labs/OCCT-Rust) by Thrivima, a port of Open CASCADE,
under the LGPL 2.1 with the Open CASCADE exception. If you pass on a program with the kernel in it, its
licence asks you to offer the source of the kernel too. [NOTICE](NOTICE) says how.
