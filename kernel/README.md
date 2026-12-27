# The kernel and our changes to it

All geometry comes from [OCCT-Rust](https://github.com/Thrivima-Labs/OCCT-Rust), Thrivima's port of
Open CASCADE Technology 8.0.2 to Rust. PartScript uses the public revision named in `Cargo.toml`
and adds the changes in `patches/`. They are meant for OCCT-Rust itself, which has some of
them already ([pull request 1](https://github.com/Thrivima-Labs/OCCT-Rust/pull/1)). Once all are in, this
folder goes away.

The revision is ec89e00 of 27 December 2026, from the branch `conformance/wave3-98pct`, which is ahead of `main`.

| Patches | What they do |
|---|---|
| `0001`, `0002` | volumes of swept surfaces at least as exact as in OCCT; a test that fits the tighter boxes of free-form shapes |
| `0003` to `0007`, `0018` | sines and cosines computed in Rust in nearly all places, so that results depend less on the computer |
| `0008` | draft every wall by its own angle |
| `0009` | a circle round the axis of a cone, sphere or torus meets it without a search |
| `0010` | mark the outline of a face, not a hole in it, as its outer bound in STEP files |
| `0011`, `0012` | round solids with one face, exact rounds of whole rings |
| `0013` | rounds and chamfers at bosses and balls |
| `0014` | volumes on every processor core |
| `0015` | round and bevel solids with left-handed frames: the ends of an extruded circle, edges of mirrored bodies |
| `0016`, `0017`, `0019` | draft and hollow such solids, keep the hollow inside them, and tell which way their flat faces look |
| `0020` | a round or chamfer along an edge that a hole touches goes on along the edge, not round the hole |
| `0021` | joining parts that miss each other by a hair: a bent pipe could lose its flange |
| `0022`, `0023` | smooth rounds run along lines and arcs without cutting into the solid beside them, and do not overlap on a narrow face |

`setup.sh` fetches the public revision into `.kernel` (about 30 MB), applies the patches in order and
compares the result with `expected-tree`, the git tree that was tested. `[patch]` in `Cargo.toml`
makes cargo use it. Run it once after cloning, and again after a patch or the revision changed.

**Licence.** The patches change OCCT-Rust, so they have its licence: LGPL-2.1-only
([text](LICENSE-LGPL-2.1.txt)) with the Open CASCADE exception 1.0
([text](OCCT_LGPL_EXCEPTION.txt)). One of them adds `occt-libm`, translated from glibc, under
LGPL-2.1-or-later.
