# gramian-map-workshop

**Put your actuator on the map.**

A small tool for the ARIA workshop. You describe an actuator and it becomes a
**record**, in the format of the Gramian capability map
(`geojenks/Gramain_extraction`, not public). The record goes on a map of
actuators, drawn as the path its tip takes while its input rises
(`python tools/figure_map_tip_paths.py --record my_actuator.json --tag mine`,
with the `figures` extra). Once it is there, copies of it can be arranged as
a manipulator and checked against a manipulation **task**. The tool then says
whether the task can be done and, if not, **why**.

> The simulations and records here are not calibrated against real experiments
> unless marked.

The workflow is three swappable modules.

| Piece | What you need | Entry | Output |
|---|---|---|---|
| **Actuator** | Bench or simulation curves | a CSV table, `tools/curves_to_record.py` (`docs/ADD_YOUR_ACTUATOR.md`) | a record |
| | Datasheet numbers | `forms/record_form.html`, in a browser | a record |
| | An analytical model | your formula in `examples/analytical_model_to_curves.py`, then as curves | a record |
| | A rigid finger | a table of joints, `tools/joint_table_to_record.py` (`docs/JOINT_TABLE_FORMAT.md`) | a record |
| | A mesh | the scripts in `mesh_route/`, with one worked pneu-net (`docs/ACTUATOR_FROM_A_MESH.md`); your own runs need SOFA | a record |
| **Manipulator** | Copies of your actuator | a short file saying where each finger is mounted, `tools/build_record_hand.py` (`docs/PARTICIPANT_SCRIPT.md`, steps 4 to 6) | a hand |
| | A hand you have a model of | a MuJoCo or URDF model and a description file, `tools/add_hand.py` (`docs/BRING_YOUR_HAND.md`) | a hand |
| **Task** | Contacts from a MuJoCo simulation | `examples/mujoco_contacts_to_leader.py` (`docs/TASK_FROM_MUJOCO.md`) | a task file |
| | Contacts from another simulator or an experiment | the same fields written by your own script (`docs/TASK_FILE_FORMAT.md`, "Bringing your own task") | a task file |

What reads what:

- A **record** alone goes on the map picture and into the three cup demos
  (`--record`). The cup demos use our two stored cup tasks.
- A **hand** and a **task file** go into the follow check
  (`tools/run_follow.py`), which says frame by frame whether that hand can
  be at those contacts with those forces. A hand made of copies of your
  actuator is a hand like any other there.
- Check each file before using it: `tools/check_record.py` for a record,
  `tools/check_leader.py` for a task file (the code calls a task file a
  "leader").

## Install

You need Python 3.9 or newer and git. Clone the repository and install it
into a fresh virtual environment:

```bash
git clone https://github.com/geojenks/gramian-map-workshop
cd gramian-map-workshop
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -e .                 # the core: numpy only
```

On Windows, in PowerShell, the same steps are:

```powershell
git clone https://github.com/geojenks/gramian-map-workshop
cd gramian-map-workshop
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -e .
```

If PowerShell refuses to run `Activate.ps1`, skip that line and put
`.venv\Scripts\python.exe` in place of `python` (and
`.venv\Scripts\python.exe -m pip` in place of `pip`) in every command.
Check `python --version` first: with Python 3.8 or older, `pip install -e .`
stops with `File "setup.py" or "setup.cfg" not found`.
The clone downloads between 250 and 300 MB.
Clone into a short folder such as `C:\work`: some file names here are long,
and under a folder path of more than about 90 characters git on Windows
stops with `Filename too long`.

That is enough for the three demos, the record form and the record checker.
To check rigid robot hands as well, add MuJoCo and fetch the hand models
(about 70 MB, downloaded from GitHub into `external/`, which is not
committed):

```bash
pip install -e ".[hands]"
python tools/fetch_hands.py
```

The whole-motion check, `follow(trajectory=True)`, also needs scipy:
`pip install -e ".[trajectory]"`.
The builder of the actuator map, `tools/export_map_paths.py`, needs scipy too:
`pip install -e ".[map]"`. Without it the map's tests skip themselves.
The tools that draw pictures (`tools/figure_map_tip_paths.py` and the other
figure tools) need matplotlib: `pip install -e ".[figures]"`.
Its speed search, `tools/trajectory_top_speed.py`, finds how fast a hand
could do a stored motion and writes a retimed copy of the leader to
`outputs/retimed_leaders/` (never over a stored one).

Install from a clone, not with `pip install git+https://...`: the demos read
`data/` and write `outputs/` inside the repository.

**Check it worked.**

```bash
python demos/cup_hold.py
python tools/compare_outputs.py outputs/cup_hold.json
```

The demo rewrites `outputs/cup_hold.*`. The second command compares the new
file with the one stored in git and should end `reproduces HEAD`; numbers
may differ from ours by round-off only. Then run the tests:

```bash
python -m unittest discover -s tests
```

Without MuJoCo, the hand tests skip themselves; so do the source checks
that need a private repository of ours. With MuJoCo installed, fetch the hand
models as well: two of the hand tests stop with an error without them.

**Hands available.** Allegro, Shadow and LEAP come from MuJoCo Menagerie
(BSD, Apache-2.0 and MIT, each licence kept with its model). `l20_public` is
Linker's published L20 model (Apache-2.0, `linker-bot/linkerhand-urdf`),
built into MuJoCo by `fetch_hands.py`. The hand we call `l20` is the one in
our lab, built from vendor files we cannot share; Linker's public model
differs from it (finger bases and joint ranges), so stored `follow_l20__*`
results do not apply to `l20_public`. The human-finger hands are in
`data/hands/` and need nothing extra.

Every step above is run on clean Linux and Windows machines by
`.github/workflows/install-check.yml` on each push. The demos reproduce the
stored results on both. The check as a whole is still marked as failed: some
tests of the robot hands fail on both systems, and on Linux one stored number
differs in its last digit.

## Quick start (about two minutes)

```bash
python demos/cup_hold.py                             # Demo 1
python demos/cup_turn.py                             # Demo 2
python demos/passive.py                              # Demo 3 (passive stiffness)
```

Then open `outputs/cup_hold.html` and `outputs/cup_turn.html` in a browser
(hover any cell). The same tables are in `outputs/*.txt`.

**Try your own actuator.** Open `forms/record_form.html` in a browser, type
datasheet numbers or paste a measured table in whatever units you have, and
download the record. `docs/RECORDS.md` says what data is needed and how the
tool reads it; `python tools/check_record.py my_actuator.json` checks a file.
Then run:

```bash
python demos/cup_hold.py --record my_actuator.json
python demos/cup_turn.py --record my_actuator.json
python tools/figure_map_tip_paths.py --record my_actuator.json --tag mine
```

The last line draws your actuator on the picture of the roster
(`outputs/map_tip_paths/`); it needs the `figures` extra.

To see it on the map you can turn in a browser, run
`python tools/export_map_paths.py --record my_actuator.json --tag mine`
(it needs the `map` extra) and choose the file it writes under
"Your own record" on the map page.

The map page can also draw a target of your own beside the actuators'
paths: values on the map's own axes, drawn as a point, a line, a surface or
a box. `python tools/leader_to_map_target.py my_task.json --tag mine` writes
one from a task file, as the path of each contact, and
`docs/MAP_TARGET_FORMAT.md` gives the format for writing one by hand.

**What you can bring today.**

- An actuator, as numbers: datasheet values typed into the form, or measured
  or simulated curves in a CSV file (`docs/TEST_CURVE_FORMAT.md`), or a table
  of joints for a rigid finger (`docs/JOINT_TABLE_FORMAT.md`). One input per
  actuator. To push in the tool, the record needs a blocked force with a
  direction; a force given only as a size leaves it able to move but not
  push.
- A hand made of copies of your actuator, if it bends: a short file that
  says where each finger is mounted (`docs/PARTICIPANT_SCRIPT.md`, steps 4
  to 6). A record that only extends is refused unless it carries stiffness.
  Needs the `hands` extra.
- A hand you have as a MuJoCo model (`docs/BRING_YOUR_HAND.md`, which also
  describes URDF). Needs the `hands` extra, and a recent git to fetch the
  example models.
- An actuator as a mesh (`docs/ACTUATOR_FROM_A_MESH.md`). Turning a mesh
  into a record needs a material, a labelled pressure face and a
  finite-element simulation. The scripts are in `mesh_route/`, with one
  worked pneu-net whose simulation runs are stored: the record is rebuilt
  from them with the `mesh` extra and no simulator. Runs of your own mesh
  need SOFA 24.06 with its SoftRobots plugin, which this repository does
  not install.

A datasheet-level (Tier 0) record needs only `scalars`: stroke, motion
direction, polarity and blocked force. Richer records (blocked force vectors
per input level) are read automatically.

## The three demos

**Demo 1, cup_hold.** N fingers (N = 1 to 8) on the ring where the Allegro's
pads held a ball in an earlier simulation of ours (ball 32.9 mm, 0.05 kg, μ = 1, contacts
43.6° below the centre). The demand is the ball's weight. Mounts:
`aimed` (the finger's push points into the ball) and `palm` (the finger
stands upright on a palm), each at yaw 0° and 90°.

**Demo 2, cup_turn.** The same cup, turned about the vertical by a travelling
make/break wave (duty 0.82 from the banked ring; 0.5 as a sensitivity).
On every tick the fingers in contact alone must carry the weight. A finger
can drive the turn only if its tip moves along the azimuth.

**Demo 3, passive.** Demos 1 and 2 again, but each finger can also resist as a
spring (its record's tip stiffness) within a deflection budget of 2 mm, the
depth the Allegro's pads pressed into the ball (1 and 4 mm as sensitivity).
Only 9 of the 27 records carry stiffness data; the rest are unchanged.

## How to read a result: the reason ladder

Each arrangement is tested against nested sets, and the **first one it fails
names the reason**:

| | reason | meaning |
|---|---|---|
| – | no contact | no finger touches, or the record has no force data |
| d | direction | the fingers cannot push the object that way at all, at any force |
| f | friction | they could, but only by slipping (or by pulling) |
| e | cone edge | only at the very edge of the friction cone |
| k | deflection | held, but short on *comparative* passive spring force (Demo 3; not scored) |
| s | strength | held, but short on *comparative* force (not scored) |
| ✓ | met | can be done |

The **ideal contacts** row shows what any hand touching at the same points
could do. The gap between it and your actuator is what your actuator lacks.

Also reported: the **input count**, meaning how many independent motions the
fingers can give the object while their contacts stick (full control = 6).

## What the first run shows

From `outputs/*.txt`. These are draft results against a registration still
awaiting sign-off.

- **One finger never holds; two opposed fingers aimed at the ball always do**
  (ideal contacts and every record with force data). Comparative strength
  then sets N: 2 for the bellows, 3 to 4 for the pneu-nets, 7 for the 60°
  McKibben.
- **Palm-mounted pushers sit right at the friction-cone edge** at this cup
  height: the contact normal is 46.4° from vertical and the cone's half-angle
  is 45°.
- **Single-input fingers with sticking contacts can hold but not move the
  ball.** The input count is 0 with three or more fingers in contact, *unless*
  the arrangement's motion is itself a rigid motion. Palm-mounted benders at
  yaw 90° screw the ball (turn plus lift) with input count 1. That is the
  jar-lid helical path.
- **Why a wave.** With duty 0.82, four fingers hold on every tick while one at
  a time breaks; three fingers drop it whenever only two are in contact.
  With duty 0.5, nothing up to eight fingers holds at μ = 1 (half-ring
  contact sets need μ ≈ 1.5).
- **Turners and holders.** Only the pneu-nets and the cable finger can drive
  the turn (azimuthal share 0.96 to 0.99). The bellows and McKibbens can hold
  but not turn.
- **Counting passive stiffness removes the push-only model's brittleness.**
  Palm-mounted pneu-nets, which failed on a tiny out-of-plane part of their
  push, now hold from N = 2, 3 or 4, depending on the wall thickness and the
  mount (2 mm budget). Contracting McKibbens on a palm hold too: their
  stiff axial spring props the ball up while the active part pulls. The cable
  finger still fails, because its record has no out-of-plane stiffness. The
  turn results are unchanged: four fingers at duty 0.82, nothing at 0.5.

## Where every number comes from

- `data/records/` holds the gramian_map records, **copied byte for byte**
  (`tools/import_records.py`). `MANIFEST.json` pins each one by commit and
  sha256 and carries its trust flags (the 55° McKibben's floor noise is
  shown, not cleaned).
- `data/tasks/` holds the task files, written by `tools/export_tasks.py` from
  stored simulation logs in a private repository of ours. Each constant names
  its file, key, commit and sha256.
- `gramian_workshop/vendor/` holds the readout core, **copied verbatim** from
  that repository. Do not edit it; regenerate it.
- `python -m gramian_workshop.gates` runs gates V0 to V5. They check the
  solver against brute force, the frames, closure, symmetry and provenance,
  and they write `outputs/gates.json`. `python -m unittest discover -s tests`
  runs them as tests. The checks that compare the copied code with its source
  need that private repository and are reported as skipped without it.

## Limits, stated

- One input per finger. The finger pushes only along its blocked-force
  direction and moves only along its free direction. Demos 1 and 2 count no
  **passive stiffness**, which makes them brittle to small out-of-plane
  components in a record; Demo 3 counts it, as the minimum over the record's
  probed inputs, with negative or missing axes as zero.
- Placement is assumed (every tip touches its ring point); reach is not
  checked yet.
- Forces are comparative only, until a record is calibrated against a
  measured actuator.
- The turn is a kinematic duty schedule read for capability, not a
  controller; nothing is simulated.
