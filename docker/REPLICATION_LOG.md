---
venue: IROS
year: 2024
repo: GreedyPerspectives__GreedyPerspectives
url: https://github.com/GreedyPerspectives/GreedyPerspectives
commit: ea0d6e4
paper: "Greedy Perspectives: Multi-Drone View Planning for Collaborative Perception in Cluttered Environments"
languages: C++ (C++20), Python scripts
ros: none
upstream_docker: Dockerfile works (docker/my.dockerfile builds once the AI-Toolbox submodule is checked out; ctest 5/5 pass; its CMD is shadowed by the base image ENTRYPOINT /bin/bash, so ctest needs --entrypoint ctest)
replication_files: docker/Dockerfile.demo, docker/run_demo.sh
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled (res/experiments maps and actor trajectories)
demo: ctest (5 GoogleTest suites), then formation baseline and sequential greedy MDP planner (4 drones, 2 actors, 17 steps) on the merge scenario with offscreen Mesa/Xvfb coverage rendering
run_command: docker build -f docker/Dockerfile.demo -t osrr/greedyperspectives__greedyperspectives:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/greedyperspectives__greedyperspectives:demo
result: partial
result_detail: "ctest 5/5 passed; merge scenario average coverage: formation 4596.8 (1 s), sequential greedy 5607.7 (~5.8 min on 3 CPUs, 4 agents planned by value iteration, 0 inter-robot collisions); CSV + BEV PNG written; RESULT: PASS"
fixes: AI-Toolbox submodule cloned at pinned commit 9314b92 when missing; vcpkg pinned to tag 2026.10.16 (manifest baseline 6336644 kept); Xvfb + Mesa llvmpipe for the planner's hidden GLFW window; planner run from a writable copy of res/ because it writes CSV/PNG next to the config; build limited to 3 jobs (MAKEFLAGS/VCPKG_MAX_CONCURRENCY)
image_size: 1.96 GB
build_minutes: 8
work_minutes: 60
date: "2026-12-15"
---

## Summary

Greedy Perspectives plans camera viewpoints for a team of drones filming moving
actors in a cluttered 2.5D map. Coverage (pixels per area of each actor face,
with square-root diminishing returns over views) is computed by OpenGL
rendering; the paper's planner solves one finite-horizon MDP per agent
(AI-Toolbox value iteration) in sequence, each maximising marginal coverage
given the agents already planned, and is compared with a formation baseline.
The repository builds with vcpkg in Docker and both planners run headless on
CPU (Mesa llvmpipe under Xvfb). On the bundled `merge` scenario the sequential
greedy planner reaches an average coverage of 5607.7 vs. 4596.8 for the
formation baseline (+22%), matching the paper's qualitative claim.

## Repository

- C++20, CMake + vcpkg manifest (`range-v3, eigen3, blend2d, gtest, glfw3,
  glew, glm, spdlog, imgui, yaml-cpp`, baseline `6336644`), plus apt boost /
  lp_solve / eigen for the `libs/AI-Toolbox` submodule (commit 9314b92).
- `coverage-planner <config.yaml> [-v]`; configs in
  `res/experiments/{corridor,forest,large,merge,split}/{form,seq,nocol,rr}.yaml`.
- Upstream Docker: `docker/my.dockerfile` (atlassian/default-image:4, vcpkg at
  HEAD, `make -j8`, `CMD ctest --verbose`), plus `bitbucket-pipelines.yml`.
- Raw paper data on Google Drive (not needed for the demo).

## Steps

1. Read README, CMakeLists, `src/main.cpp`, planner/renderer. The planner
   always opens a hidden GLFW window for coverage rendering (GL 3.3 core
   shaders), so headless runs need an X server.
2. Upstream Dockerfile: the local checkout has an empty `libs/AI-Toolbox`
   submodule, so I tested it on a scratch clone with the submodule checked out
   at 9314b92, and changed (in the scratch copy only) `-j8` to `-j3` and added
   `VCPKG_MAX_CONCURRENCY=3` for the host's job limit. It built in ~5 min
   (vcpkg downloaded CMake 4.4.5 itself). `docker run` with the default CMD
   fails: `/usr/bin/ctest: cannot execute binary file`, because the base
   image's `ENTRYPOINT ["/bin/bash"]` turns the CMD into `bash ctest`. With
   `--entrypoint ctest`: `100% tests passed, 0 tests failed out of 5`.
3. Wrote `docker/Dockerfile.demo`: ubuntu:22.04, vcpkg pinned to tag
   2026.10.16, manifest dependencies installed in their own layer, AI-Toolbox
   cloned at the submodule commit if the submodule is missing, Release build
   with 3 jobs, Xvfb + Mesa DRI, non-root `demo` user. Built first try
   (~8 min).
4. `docker/run_demo.sh`: ctest, then `form` and `seq` configs of a scenario
   (default `merge`) under `xvfb-run`, run from a writable copy of the
   resources in a `mktemp -d` dir (or `$DEMO_OUT`), parses `Average Coverage`,
   compares sequential vs. formation, prints `[demo] RESULT: PASS|FAIL`.
5. Mesa reports `OpenGL Version: 4.5 (Compatibility Profile) Mesa 23.2.1`.
   Formation run takes 1 s; sequential takes ~5.4-5.8 min with `--cpus=3`
   (state exploration of up to ~2000 states per time step for each agent and
   rendering every state). Output CSV and BEV PNG images checked (PNG shows the
   map, the actor boxes and the drone trajectories).
6. Cosmetic fix to the output listing in the script, rebuilt and re-ran.

All containers were run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`;
builds used at most 3 parallel jobs (`MAKEFLAGS=-j3`, `make -j3`,
`VCPKG_MAX_CONCURRENCY=3`).

## Result

```
[demo] ctest (GoogleTest unit tests)
1/5 Test #1: ConfigTestsGTest .................   Passed    0.00 sec
2/5 Test #2: GeometryTestsGTest ...............   Passed    0.00 sec
3/5 Test #3: MapGeneratorTestsGTest ...........   Passed    0.00 sec
4/5 Test #4: ModelTestsGTest ..................   Passed    0.00 sec
5/5 Test #5: SpaceTestsGTest ..................   Passed    0.00 sec
[demo] ctest: OK
[demo] planner: experiments/merge/form.yaml
[23:05:33.733992] [I] OpenGL Version: 4.5 (Compatibility Profile) Mesa 23.2.1-1ubuntu3.1~22.04.4
[23:05:34.571243] [I] Average Coverage: 4596.849881630992
[demo] merge/form: exit=0 average_coverage=4596.849881630992 time=1s
[demo] planner: experiments/merge/seq.yaml
[23:05:34.680259] [I] OpenGL Version: 4.5 (Compatibility Profile) Mesa 23.2.1-1ubuntu3.1~22.04.4
[23:07:21.825531] [I] Agent [0] Reward: 37465.71242763652
[23:08:35.794263] [I] Agent [1] Reward: 63170.420749578385
[23:10:00.083134] [I] Agent [2] Reward: 82066.84183037539
[23:11:23.986939] [I] Agent [3] Reward: 98030.91204671322
[23:11:23.990965] [I] Average Coverage: 5607.700708630186
[demo] merge/seq: exit=0 average_coverage=5607.700708630186 time=350s
[demo] sequential greedy (5607.700708630186) > formation (4596.849881630992)
[demo] outputs in /tmp/tmp.8ZObR2FYIk:
[demo]   /tmp/tmp.8ZObR2FYIk/experiments/merge/form_2026-12-15_23-05-34.csv
[demo]   /tmp/tmp.8ZObR2FYIk/experiments/merge/seq_1_col_2026-12-15_23-11-23.csv
[demo]   /tmp/tmp.8ZObR2FYIk/experiments/merge/form_2026-12-15_23-05-34.png
[demo]   /tmp/tmp.8ZObR2FYIk/experiments/merge/form_2026-12-15_23-05-34_s.png
[demo]   /tmp/tmp.8ZObR2FYIk/experiments/merge/seq_1_col_2026-12-15_23-11-23.png
[demo]   /tmp/tmp.8ZObR2FYIk/experiments/merge/seq_1_col_2026-12-15_23-11-23_s.png
[demo] RESULT: PASS
real	5m50.685s
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/GreedyPerspectives__GreedyPerspectives.git
cd GreedyPerspectives__GreedyPerspectives
docker build -f docker/Dockerfile.demo -t greedyperspectives:demo .
docker run --rm greedyperspectives:demo
# other scenario / methods, keep outputs:
mkdir -p out && chmod 777 out
docker run --rm -e DEMO_SCENARIO=forest -e DEMO_METHODS="form seq nocol" \
    -e DEMO_OUT=/out -v "$PWD/out":/out greedyperspectives:demo
```

## Limitations / notes

- Only the `merge` scenario (form vs. seq) was run end to end; the paper's
  full evaluation (5 scenarios x 10 random starts x 4 methods via
  `scripts/run_exps.py`) was not repeated, so the numbers in the paper's
  tables/figures were not compared one by one. The qualitative result
  (sequential greedy > formation) is reproduced on this scenario.
- Rendering is on Mesa llvmpipe instead of a GPU; coverage values are pixel
  counts and could differ slightly from GPU rasterisation.
- The interactive viewer (`-v`) needs an X display and was not tested.
- Upstream Dockerfile issues (not fixed in upstream files): requires the
  submodule to be checked out before `docker build`; default CMD fails due to
  the base image's bash ENTRYPOINT; uses vcpkg HEAD (unpinned) and `-j8`.

## Reviewer note (2026-12-16)
Downgraded from success to partial. Only the bundled `merge` scenario ran (sequential greedy 5607.7 vs formation 4596.8, about 22% better, which matches the direction of the paper's claim). The paper's full evaluation (5 scenarios × 10 random starts × several methods, via scripts/run_exps.py) was not repeated, so its table numbers were not compared. Rendering used Mesa llvmpipe instead of a GPU.
