# Porting and audit map

This is the contributor's map from Box2D v3.2.0 to `box2d-go`. It answers three
questions: where an upstream file lives in Go, how closely it was ported, and
which differences are intentional.

For a quick overview, start with [the root README](../README.md). Use this file
when reviewing the implementation or adding a ported subsystem. The map is
append-only: a changed decision keeps its row and gains a note.

## How to read this file

- **T0** mirrors the upstream structure, names, and operation order.
- **T1** keeps the same algorithm while replacing the scalar with the active
  mode's `Q` type.
- **T2** is a deliberate language or arithmetic divergence and must have an
  entry in [DIVERGENCES.md](DIVERGENCES.md).
- **T3** is outside the current port scope.

The public solver stays in one Go package because its subsystems share
unexported state. The samples and conformance tools are separate modules.

## Provenance

- Upstream: <https://github.com/erincatto/box2d>, tag `v3.2.0`
- Commit: `178495ba35695aefe9c321e569d2277f06db3b90`, 2026-10-18
- Local branch: `reference/box2d-v3.2.0`, with the upstream history
- Earlier: tag `v3.1.1`, commit `8c661469c9507d3ad6fbd2fea3f1aa71669c2fe3`,
  branch `reference/box2d-v3.1.1`, ported by v1.0.0

Read the reference with `git show`, `git log` and `git blame` against that
branch. Blame is part of the method: when an upstream line looks strange, the
commit that introduced it usually names the bug it answers.

## Layout

The reference keeps its 59 sources flat in `src/`. The port mirrors that: one
upstream file becomes one Go file at the module root, and the whole solver is
one package. Go binds a package to a directory, so a subdirectory would split
the solver into several packages and force its internals to become public. The
flat layout keeps the internals internal and keeps each file beside the
upstream file it answers to.

A name is exported when the reference exports it from `include/box2d/`, plus
the tolerances of `constants.h`, which content authoring needs. Everything
else that the reference keeps under `src/` stays unexported here.

The scalar has two owners: `scalar_float.go` is the default float32 mode, and
`scalar_fixed.go` is the `box2d_fixed` Q32.32 mode. Both declare `Q`, `Vec2`
and `Rot` and the constructors that build a scalar. Every other file calls those
constructors; only the fixed SIMD lanes and the tests that read the raw format
still import the fixed module. A second scalar mode is a second file under
another build tag, not a sweep of the solver.

A sizing constant lands with the file that reads it, not before. A constant
with no consumer is dead weight that the compiler cannot check.

The reference's `samples/` tree is a second module, `samples/`, with its
own `go.mod`. It ports `sample.h`, `sample.cpp`, `draw.cpp` and the scene
files, and replaces OpenGL and Dear ImGui with WebGPU and a vendored
microui. See [samples/README.md](../samples/README.md). Its checksum tests
pin the scenes the way the witness pins the solver.

## The order of operations

Two rules follow from the arithmetic and apply to every file of the port.

**A negation goes before the product.** The reference writes `-s * x`, which
in C negates the operand. `Q.Mul` floors its result, and the floor of a
negative product is not the negative of the floor, so negating the product
instead shifts the result by one raw unit. Write `s.Neg().Mul(x)`.

**A reciprocal becomes a division.** See `D-006`. The reference computes
`1/d` once and multiplies by it; the port divides each term by `d`.

## Stages

| Stage | Content |
|---|---|
| `foundation` | Constants, transforms, geometry, mass, world state, integration only. |
| `manifolds` | Narrowphase and contact bookkeeping. |
| `solver` | Soft Step, warm starting, relax, restitution, islands, coloring. |
| `broadphase` | Dynamic tree, pair finding, and the executor. |
| `joints` | The seven joint solvers plus the filter joint, their solver stages, islands and colors. |
| `surface` | The rest of the public surface: accessors, chains, sensors, the mover, explosions and the closure-based callbacks. |

## The map

`Order` is the port sequence. A dash means the file waits for a later stage.

| Upstream | Go | Tier | Stage | Order | Notes |
|---|---|---|---|---|---|
| `src/constants.h` | `constants.go` | T1 | foundation | 1 | Each constant keeps the upstream value in a comment. `B2_LINEAR_SLOP` is 0.005 m; the speculative distance is four slops. |
| `include/box2d/base.h`, `src/core.h`, `src/core.c` | `core.go` | T1/T2 | foundation | 2 | Platform, SIMD and profiler macros do not cross. Allocation hooks become Go allocation. |
| `include/box2d/math_functions.h`, `src/math_functions.c` | `math.go` | T1/T2 | foundation | 3 | Vector and rotation use the per-mode scalar implementations: fixed-module functions in fixed mode, and the reference Bhaskara cosine/sine approximation plus atan polynomial in float mode. Only the shapes those implementations lack stay here: `Transform`, sweeps, validation. |
| `src/aabb.h` | `aabb.go` | T0 | foundation | 4 | Union, overlap and contains. |
| `include/box2d/id.h` | `id.go` | T0 | foundation | 5 | Index plus generation handles. |
| `src/id_pool.h`, `src/id_pool.c` | `internal/container/id_pool.go` | T0 | foundation | 6 | Free list over a monotonic index. |
| `include/box2d/collision.h` | `collision.go` | T0 | foundation | 7 | Shape structs, manifold structs, cast input and output. |
| `src/aabb.c` | `aabb.go` | T0/T2 | foundation | 7 | AABB ray cast, unexported: `src/aabb.h` declares it, `include/box2d/` does not. `IsValidAABB` landed with order 4. See D-006, D-008 and D-009. |
| `src/hull.c` | `hull.go` | T0/T2 | foundation | 8 | Recursive quickhull. Its tolerances are multiples of the linear slop, so only the `FLT_MAX` seed diverged. See D-009. |
| `src/geometry.c` | `geometry.go` | T0/T1/T2 | foundation | 9 | Shape constructors, mass data, AABB per shape, point tests, ray casts. The shape casts landed with order 32; the mover collisions landed with order 34. |
| `include/box2d/types.h`, `src/types.c` | `types.go` | T1 | foundation | 10 | Definition structs and their defaults. |
| `src/body.h`, `src/body.c` | `body.go` | T0/T2 | foundation | 11 | `body`, `bodySim`, `bodyState`, unexported: `src/body.h` declares them. Layout preserved. The body state keeps the angular velocity in radians per second; see D-004. The island hooks landed with order 25; the body events landed with order 28; the proxy destroy and the body collision rule landed with order 30; `makeSweep` landed with order 32. |
| `src/shape.h`, `src/shape.c` | `shape.go` | T0/T2 | foundation | 12 | Shape storage and the mass, AABB, centroid and extent dispatchers. The proxies and the filter rules landed with order 30; the ray cast dispatcher landed with the public queries. The shape cast dispatcher and the distance proxy landed with order 32. The sensors and chains landed with order 34; see D-003, D-010 and D-012. |
| `src/solver_set.h`, `src/solver_set.c` | `solver_set.go` | T0 | foundation | 13 | Static, awake, disabled and sleeping sets; body transfer, wake, sleep and set merge. The joint arrays and transfers landed with order 33. |
| `src/world.h`, `src/world.c` | `world.go` | T0/T2 | foundation | 14 | Split across stages. The foundation takes the registry, creation, destruction, the validity checks and the trimmed set validation. `b2World_Step` landed with order 16 in `step.go`; the events landed with order 28; the broadphase and the enlarged body bit set landed with order 30; `OverlapAABB` and `CastRay` landed with the public queries. `OverlapShape`, `CastShape`, `CastMover` and `CastRayClosest` landed with order 32. `Explode`, `SetCustomFilterCallback`, `SetPreSolveCallback`, `SetRestitutionCallback`, `CollideMover`, debug draw, `GetProfile` and `DumpMemoryStats` landed. See D-004, D-006, D-009, D-012, D-014 and D-015. v3.2: queries take a `Pos` origin; `b2World_Draw` takes the bounded tree walk with visited sets, checked against `testdata/draw_golden.txt` from `tools/drawgolden`; `EnableSpeculative` is gone. |
| `src/array.h`, `src/array.c` | `internal/container/array.go` | T2 | foundation | 15 | The macro-generated array template becomes a Go slice; `RemoveSwap` keeps the swap-remove contract. Capacity follows the Go runtime and never enters a result. See D-010. |
| `src/world.c` (`b2World_Step`), `src/solver.h` (`b2StepContext`) | `step.go` | T1/T2 | foundation | 16 | The step surface: validation, the context, the sub-step split, the locked flag. Assertions become panics per D-003. The softness setup landed with order 24; the collide block and the events landed with order 28; the pair update and the tree rebuild landed with order 30; the bullet buffer landed with order 32. |
| — | `checksum.go` | T2 | foundation | 17 | Port-only determinism witness over the complete canonical world state, commutative over bodies and shapes. See D-011. |
| `src/arena_allocator.h`, `src/arena_allocator.c` | `internal/container/arena.go` | T1 | foundation | 18 | Per-step scratch. It is how the step allocates nothing. |
| `src/distance.c` (segment distance, proxies) | `distance.go` | T0 | manifolds | 19 | Closed-form part. The iterative part is order 32. |
| `src/manifold.c` | `manifold.go` | T0/T1 | manifolds | 20 | Nine `FLT_EPSILON` sites become exact zero tests, one T2 entry each. The chain segment colliders landed with order 32. |
| `src/contact.h`, `src/contact.c` | `contact.go` | T0 | manifolds | 21 | Contact bookkeeping and the collide dispatch table. The island and graph branches landed with orders 25 and 26. |
| `src/table.h`, `src/table.c` | `internal/container/table.go` | T0 | manifolds | 22 | Open-addressing set of contact pairs. |
| `src/solver.h`, `src/solver.c` | `solver.go` | T0/T1/T2 | solver | 23 | Nine ordered stages, from prepare joints to store impulses. `makeSoft` landed with order 24. The integration tasks and the body finalize landed with order 16; the stage script with the per-color contact stages, the island split and the sleep tail landed with order 23; the stage blocks and the worker pool landed with D-016; the enlarged body bits and the broadphase refit landed with order 30; the continuous stage landed with order 32; the joint stages landed with order 33; see D-004 and D-006. Under `box2d_simd`, the stage table packs each color's contacts into lanes and pads to the lane width; see D-019. v3.2: the recycled contacts, the push and relax stages, deferred restitution with its own iterations, and the island split and merge of v3.2 landed in phase 5; the sleep tie break follows upstream. |
| `src/contact_solver.h`, `src/contact_solver.c` | `contact_solver.go` | T0/T1/T2 | solver | 24 | The scalar stages landed and serve every color; see D-004 and D-006. The SIMD `Task` family landed under `box2d_simd` in both modes; see D-019 and D-020. v3.2: the stages of `src/contact_solver_wide.inl` (push, relax, Poisson restitution, on-demand normal velocity, hit-event bits per worker) landed in phase 5; see D-021. |
| `src/island.h`, `src/island.c` | `island.go` | T0 | solver | 25 | Island linking, merging and splitting landed; the wake calls and the sleep path landed when order 13 completed. The joint lists landed with order 33. v3.2: islands hold arrays of body, contact and joint links; merging runs when a constraint links two islands, and the split is a union-find over the links. |
| `src/constraint_graph.h`, `src/constraint_graph.c` | `constraint_graph.go` | T0 | solver | 26 | Eleven colors plus the overflow color landed. The color schedule is the parallel contract. The joint functions landed with order 33. v3.2: 24 colors, dynamic pairs from color 0 and constraints with one dynamic body from the last color down; a kinematic body is colored like a static one. |
| `src/bitset.h`, `src/bitset.c` | `internal/container/bitset.go` | T0 | broadphase | 27 | Set, clear, test, grow and union landed. Backs the constraint graph and the contact state of the step. |
| `src/ctz.h` | `math/bits` | T2 | broadphase | 28 | The standard library replaces the compiler intrinsics. Landed with the collide block in `step.go`. |
| `src/dynamic_tree.c` | `dynamic_tree.go` | T0/T2 | broadphase | 29 | Landed. Fattened AABBs, surface-area heuristic, rotation rebalance, box query, ray cast, shape cast, partial rebuild. See D-009 and D-014. |
| `src/broad_phase.h`, `src/broad_phase.c` | `broad_phase.go` | T0/T2 | broadphase | 30 | Landed (v3.2). Three trees with moved flags, the cross and self pair search, the pair set and the global sort of new pairs by key, so any equivalent tree gives the same world. See D-010; D-013 is retired. |
| `src/atomic.h` | `sync/atomic` | T1 | broadphase | 31 | Landed with the executor: the sync bits and the block indices of the solver script, the completion counts and the pool's generation. The pair index of the broadphase is the length of each worker's pair slice; see D-016. |
| `include/box2d/box2d.h` | public API | T0/T2 | all stages | 34 | Landed. The whole 3.1.1 surface is ported; see the surface note above, D-014 and D-015. |
| `src/joint.h`, `src/joint.c` | `joint.go` | T0/T2 | joints | 33 | Landed. Types, definitions, storage, creation, destruction, the island and graph hooks, the set transfers and the prepare, warm start and solve dispatch. Accessors landed with order 34; dump does not cross. See D-003, D-004 and D-006. v3.2: `b2DrawJoint` landed with `jointScale` and the extras label. |
| `src/distance_joint.c`, `src/motor_joint.c`, `src/prismatic_joint.c`, `src/revolute_joint.c`, `src/weld_joint.c`, `src/wheel_joint.c` | one file each | T0/T2 | joints | 33 | Landed. Force and torque reports, prepare, warm start and solve of each type; the filter joint has no solver. Accessors landed with order 34; each type draws itself and dump does not cross. See D-004, D-006 and D-009. v3.2: `mouse_joint.c` is gone upstream (M-04); the mover and pogo joints are `mover_joint.go` and `pogo_joint.go`. |
| `src/distance.c` (simplex solver, shape cast, time of impact), `src/solver.c` (continuous stage) | `distance.go`, `solver.go` | T0/T2 | manifolds | 32 | Landed. The only iterative geometry in the library. Each stopping criterion keeps its form; the tests pin the iteration bounds, a float64 mirror and a bit witness. |
| `src/sensor.h`, `src/sensor.c` | `sensor.go` | T0/T2 | surface | 34 | Landed. Double-buffered overlap sets, begin and end touch events, `WorldId.GetSensorEvents`. The overlap test is an exact zero distance; see D-012. |
| `include/box2d/recording.h`, `src/recording.h`, `src/recording.c`, `src/recording_ops.inl` | `recording.go`, `recording_ops.go`, `recording_jointops.go`, `recording_query.go`, `clayout.go` | T0/T2 | surface | 35 | Landed. Writes the upstream binary format v3.13 byte for byte (checked against `testdata/recording/` from `tools/recordgolden`). Hooks are a nil check when no recording is active; installing a pre-solve or custom filter callback refuses to start one. Struct images come from reflected layout plans in `clayout.go`. See D-022 to D-027. |
| `src/snapshot.c` | `snapshot.go`, `clayout.go` | T0/T2 | surface | 35 | Landed. `GetSnapshot`, `RestoreFromSnapshot`, `CreateWorldFromSnapshot` read and write the `BNS2` v13 image. Fixed mode uses an 8 byte `Q` and a distinct layout hash. See D-022, D-023 and D-024. |
| `include/box2d/replay.h`, `src/replay.c` | `replay.go`, `replay_read.go`, `replay_dispatch.go`, `replay_query.go`, `replay_draw.go` | T0/T2 | surface | 35 | Landed. `ValidateRecording`, `Replay` with keyframed seek, frame queries, body tracking and `DrawFrameQueries`. `replay_dispatch.go` is generated from `recording_ops.inl` by a scratch script. See D-026 and D-027. |
| `src/mover.c` | `mover.go` | T0/T2 | surface | 34 | Landed. `SolvePlanes`, `ClipVector`, the four `CollideMoverAnd*` functions and `WorldId.CollideMover`. The rigid push limit is `Huge`, not `FLT_MAX`; see D-009 and D-014. |
| `src/timer.c` | `time` package (`step.go`) | T2 | — | — | The standard clock replaces the platform timers; the profile is its only consumer. Timing never enters a deterministic result. |
| `src/CMakeLists.txt`, `src/box2d.natvis` | none | — | — | — | Build system and debugger visualizers do not apply. |

### Port-only files

The reference selects its scalar type, its SIMD width and its task system
with preprocessor conditions inside the files above. Go selects them with
build tags, and a build tag needs a file of its own. These files have no
upstream counterpart; each one carries the tag that selects it.

| Go | Tag | Notes |
|---|---|---|
| `scalar_fixed.go`, `scalar_float.go` | `box2d_fixed`, its negation | The scalar layer of each mode: `Q`, `Vec2`, `Rot`, the constructors, the contact grid types and the Q32 contact hooks. See D-017 and D-020. |
| `pos_alias.go`, `pos_double.go`, `pos_fixed_double.go` | `!box2d_double \|\| box2d_fixed`, `box2d_double && !box2d_fixed`, `box2d_double && box2d_fixed` | The world position types of `b2Pos` and `b2WorldTransform` and every upstream conversion point (`b2SubPos`, `b2OffsetPos`, `b2TransformWorldPoint`, the outward-rounded AABB build). By default `Pos` and `WorldTransform` alias `Vec2` and `Transform`; under `box2d_double` (the `BOX2D_DOUBLE_PRECISION` mode) `Pos` is two `float64` and the rest of the engine stays `float32`. `IsDoublePrecision` reports the mode. Combining the tag with `box2d_fixed` is a compile error. |
| `contact_solver_q32.go` | `box2d_fixed` | The contact stages over Q32.32 for the contacts outside the lane window. `go generate` derives it from `contact_solver.go` through `internal/q32gen` and `tools/q32gen`. See D-020. |
| `math_float.go`, `aabb_float.go`, `contact_solver_float.go` | `!box2d_fixed` | The float bodies of `math.go`, `aabb.go` and `contact_solver.go`, which build in fixed mode only. `go generate` writes them through `internal/floatgen` and `tools/floatgen`: the same code on the raw `float32` of `Q`, so the arithmetic does not fill the inlining budget of the caller. |
| `contact_solver_simd.go` | `box2d_simd` | The SIMD `Task` family with its dispatch and its scratch layout. See D-019. v3.2: the wide stages of `src/contact_solver_wide.inl`; see D-021. |
| `contact_solver_wide_amd64.go`, `contact_solver_wide_asm_amd64.go`, `contact_solver_wide_amd64.s`, `contact_solver_wide_purego_amd64.go`, `contact_solver_wide_other.go` | `box2d_simd && !box2d_fixed` with archsimd on amd64, split by `purego`, or the rest | The AVX2 kernels of the contact stages: the assembly of `tools/asmgen`, the Go code that `purego` selects, and the fallback to `contact_solver_simd.go`. |
| `simd_off.go` | `!box2d_simd` | The scalar family behind the same hooks. |
| `simd_lane_amd64.go`, `simd_lane_arm64.go`, `simd_lane_wasm.go`, `simd_lane_generic.go`, `simd_lane_float.go`, `simd_lane_float_archsimd.go`, `simd_lane_gather_generic.go` | `box2d_simd && !box2d_fixed` plus the target | The float lanes: one width and vector type per target, the shared lane algebra, and the body gather of each path. See D-019. |
| `simd_box_amd64.go`, `simd_box_generic.go` | `box2d_simd && !box2d_fixed` with archsimd on amd64, or the rest | The tree box kernels of `src/simd.h`: the pair union of the refit and the 2x2 overlap test of the pair search. |
| `simd_lane_fixed.go` | `box2d_simd && box2d_fixed` | The fixed lanes and their body gather, over the fixed module. See D-019. |
| `simd_lane_integrate_amd64.go`, `simd_lane_integrate_generic.go` | `box2d_simd && !box2d_fixed` with archsimd on amd64, or the rest | The position integration of `src/solver.c`, eight bodies at a time where no lock or speed limit applies. |
| `executor.go`, `executor_wasm.go`, `executor_pool.go`, `internal/cpu` | target | The worker pool and its spin wait; the reference leaves the task system to the caller. See D-016. |

## Conformance

The conformance harness lives in `tools/conformance/` and its frozen traces
live in `testdata/conformance/`. The traces cover collision functions and
benchmark scenes in both scalar modes.

Regenerate the traces with the exact commands in `testdata/conformance/SOURCE.md`;
they build the reference with one worker, without SIMD and without FMA.

The test reads every trace in fixed and float mode. Function traces use ULP
budgets in float mode and absolute budgets in fixed mode. Scene step 1 uses a
per-scene absolute budget in each mode, while hashes and later dumps are logged.
See DIVERGENCES.md D-018 for the exact budgets and known differences.

Regenerate only when the reference checkout or the trace format changes. Keep
`-ffp-contract=off` and `BOX2D_DISABLE_SIMD=ON` in the reference build.

## Coverage

Every file under `src/` and `include/box2d/` of the reference has a row. The
59 entries of `src/` and the 6 headers of `include/box2d/` are accounted for.
