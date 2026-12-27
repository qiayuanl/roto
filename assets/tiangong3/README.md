# Tiangong 3

The Tiangong 3 URDF and 39 STL meshes come from
[Open-X-Humanoid/TienKung_URDF](https://github.com/Open-X-Humanoid/TienKung_URDF/tree/6ce4972dab9d59c10b18e6e739af50267624a05f/tiangong3_urdf),
commit `6ce4972`, under the [OpenAtom Open Hardware License, Version 1.0](LICENSE).
See also the [third-party notices](../../THIRD_PARTY_NOTICES.md).

**Modification notice.** ROTO changed the URDF mesh references from ROS package URLs to relative
paths and simplified the STL meshes. ROTO also converted the model to MJCF with a free pelvis,
merged the seven fixed links into their parents and generated convex colliders, floor samples and
SOMA and PARC bindings. The 31 revolute joints retain their original names, order, axes and limits.

| file | content |
|---|---|
| `LICENSE` | OpenAtom Open Hardware License, Version 1.0, in Chinese and English |
| `urdf/tiangong3.urdf` | source URDF with mesh references relative to the URDF |
| `meshes/` | 39 visual meshes reduced from the source STLs |
| `tiangong3_retarget.xml` | the MJCF with a free root joint, the URDF limits and the hull colliders |
| `retarget_slots.npz` | the bind pose, 426 robot slots, 4454 floor samples on 32 bodies and the foot and centre bodies |
| `soma_targets.npz` | SOMA skin faces, barycentric weights and T-pose normals |
| `parc_targets.npz` | PARC character binding and 256 robot slots |

## Model

The root is `pelvis`. The 38 entries of `qpos` are its translation, its quaternion (w, x, y, z) and the hinges in
URDF order. The legs have six hinges each, the waist three, the head two (yaw and pitch) and the arms seven each.
The joint ranges and velocities in rad/s come from the URDF. The seven fixed leaves, including the two hands,
contribute their meshes and spatial inertias to their parent bodies. Each hand and its wrist roll link share a
collider. The [collider rule](../../docs/robots.md#collision-geometry) gives 32 hulls and 376 self-collision pairs.
The ankle pitch links have floor samples and hulls but participate in no self-collision pair.

The bind pose has the root at the origin, left and right shoulder roll at +π/2 and −π/2, respectively, and
all other hinges at zero. The centre frame is `waist_yaw_link` and the feet are the ankle roll links.
The shoulder mounts put both wrists about 45 mm above the shoulder roll origins (5° above horizontal).
Both feet are level and face forward. The minimum distance over the selected pairs is 9.99 mm at zero
and 60.60 mm at the bind pose.

## Rebuild

Run these commands from a roto checkout. The first block checks out only the Tiangong 3 directory
and top-level files from the public repository. Rebuilding replaces files in `assets/tiangong3/`.
To use the shipped URDF and meshes, skip to the second block.

```sh
set -e
REPO=$(mktemp -d)/TienKung_URDF
git clone --filter=blob:none --no-checkout https://github.com/Open-X-Humanoid/TienKung_URDF.git "$REPO"
git -C "$REPO" sparse-checkout set tiangong3_urdf
git -C "$REPO" checkout --detach 6ce4972dab9d59c10b18e6e739af50267624a05f
SOURCE="$REPO/tiangong3_urdf"
T=assets/tiangong3
mkdir -p "$T/urdf"
cp "$REPO/licence" "$T/LICENSE"
sed 's|package://tiangong3_urdf/meshes/|../meshes/|g' "$SOURCE/urdf/tiangong3.urdf" > "$T/urdf/tiangong3.urdf"
uv run --no-project --python 3.12 --with meshoptimizer==0.2.30a0 --with libigl==2.6.3 \
  --with trimesh==5.2.6 --with numpy==2.5.5 --with scipy==1.18.1 \
  python tools/simplify_tiangong3.py "$SOURCE/meshes" "$T/meshes" > "$T/geometry.csv"
```

The mesh tool preserves the coordinate extrema. For each STL it checks the distance from every vertex and
triangle centre of each surface to the other surface, in both directions, and repeats the check on the
two convex hulls. Its tolerance is 0.5 mm on ankles,
wrists and hands and 1 mm elsewhere. It locks neighbourhoods that exceed the tolerance and retries with a
lower error target. It keeps the original mesh if no candidate passes. These are sampled errors. The floor
and collision rules apply to the resulting meshes. The 2,851,388 source triangles reduce to 739,626 triangles.

Set `SOMA_RIG` to the uniform BONES-SEED rig built by [roto prepare](../../docs/installation.md#soma-rig)
and `PARC` to a checkout of [PARC](https://github.com/mshoe/PARC) at commit `846ed98`.

```sh
set -e
: "${SOMA_RIG:?Set SOMA_RIG to the output of roto prepare}" "${PARC:?Set PARC to the PARC checkout}"
T=assets/tiangong3
M=$T/tiangong3_retarget.xml
uv run python tools/build_tiangong3.py "$T"
uv run python tools/write_urdf_limits.py "$M" "$T/urdf/tiangong3.urdf"
uv run python tools/build_retarget_slots.py "$T" --model tiangong3_retarget.xml \
  --foot-bodies ankle_roll_l_link ankle_roll_r_link --center-body waist_yaw_link \
  --bind-qpos shoulder_roll_l_joint=1.5707963267948966 shoulder_roll_r_joint=-1.5707963267948966
uv run python tools/build_colliders.py "$M" --jobs 12
uv run --no-project --python 3.12 --with-requirements tools/bind_requirements.txt \
  python tools/bind_robot.py "$T" "$SOMA_RIG" --seed 1
uv run --no-project --python 3.12 --with-requirements tools/bind_requirements.txt \
  python tools/bind_robot.py "$T" "$PARC/data/assets/humanoid.xml" --seed 0
```

The SOMA command updates both `retarget_slots.npz` and `soma_targets.npz`.
The PARC binding is independent of the SOMA rig.

## Local validation

The source URDF SHA-256 is `ecee615e1d20bd4ca7316f09be610c20ae7109ba35f6911a8bd026f307d71439`.
[Geometry checks](geometry.csv) include SHA-256 hashes of each input and output mesh. The STLs went
from 135.97 to 35.27 MiB. The largest sampled distances were 0.9982 mm on surfaces and 0.8954 mm on
hulls (upper bounds rounded up); on ankles, wrists and hands they were below 0.478 and 0.451 mm.
Bounds and zero-pose sole heights did not change. Rebuilding the meshes, MJCF with colliders and
PARC binding reproduced the files byte for byte.

`uv run pytest -q tests/test_tiangong3.py tests/test_robots.py` checks the bind pose, joint limits,
mass distribution and forward kinematics against the URDF at zero, at bind and at 100 random poses.
The tolerances are 0.01 mm for position and 0.001° for rotation.

### SOMA seed selection

Each binding used the same 1,000 clips (202,315 output frames), a local sample rather than the A3/G1
clip list. Of the 142,220 BVH files in `soma_uniform.tar.gz`, take the 1,000 smallest SHA-256 digests
of `roto-tg3-v1:` followed by the UTF-8 archive path starting at `soma_uniform/bvh/`.
The baseline uses seed 2 trained on the test rig. All solves use the uniform rig and default settings.

| Binding | Direction (°) | Debiased distance (mm) | Sum of z-scores | Stationary | Iteration limit | Trust region collapsed |
|---|---:|---:|---:|---:|---:|---:|
| Baseline | 6.579 | 19.239 | — | 959 | 24 | 17 |
| 0 | 6.819 | 18.562 | 0.309 | 977 | 18 | 5 |
| 1 | 6.356 | 18.658 | -1.257 | 974 | 16 | 10 |
| 2 | 6.258 | 19.010 | 0.401 | 968 | 26 | 6 |
| 3 | 6.527 | 18.909 | 1.034 | 969 | 22 | 9 |
| 4 | 6.231 | 18.882 | -0.487 | 964 | 28 | 8 |

Compare shoulder roll, elbow pitch and wrist pitch with Arm, ForeArm and Hand, and hip roll,
knee pitch and ankle roll with Leg, Shin and Foot, on both sides. Average the eight segment angles
and the twelve world distances after subtracting each joint's mean position difference per clip.
Weight clips equally. Standardize each mean across the five candidates (population standard deviation).
Seed 1 has the lowest sum. It has five head yaw slots and two head pitch slots.

All candidates passed the synthetic fixture and the cap of 30 `max_iter` stops (1.25 times 24).
Trust-region stops are separate nonconvergences, not stationary solves. No candidate had measured
ground or self-penetration or exceeded the hard constraint tolerance of 1e-6. The local branch screen
found no single-frame hinge jump above π/2 and no three-hinge chain with both outer angles changing
by more than 2.35 rad over 6 or 9 frame steps while the middle hinge came within 0.2 rad of a
singularity. This heuristic can miss slower flips.

### PARC

Three PARC clips (running, jumping a gap and climbing) had no joint or velocity violations and no
measured terrain or self-penetration. All three reached velocity caps. Climbing stopped at the default
30 iterations; a diagnostic run with a larger budget reached stationarity at 34. These observations
do not establish performance on the full release.
