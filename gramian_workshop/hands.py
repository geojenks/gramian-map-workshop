"""Rigid hands from MuJoCo models: fingers, inputs, limits, fingertip reach.

Needs `mujoco` (pip install -e .[hands]) and the hand models: run
tools/fetch_hands.py once (it also builds `l20_public` from Linker's public
URDF), or set GMW_MENAGERIE / GMW_SIM_PROJECT to local checkouts (sim_project
is our own simulation code, which is not public).

One rule for every hand, stated rather than tuned per hand:
  fingertip point  the vertex of the distal link's collision geometry
                   farthest from that link's own joint (for primitive geoms,
                   the farthest point of their bounding box). Hands built
                   from actuator records (tools/build_record_hand.py) are
                   the exception (ruled on issue 16): their fingertip is the
                   record's own tip point, the end of the fitted chain. A
                   hand counts as built from records when the build tool's
                   fit_report.json sits beside its model and names it; see
                   record_report
  inputs           actuators whose moment touches the finger's joints (the
                   model's own actuators); a model with no actuators (the
                   L20 here) counts its uncoupled joints as inputs
  torque limits    from the model only: actuator forcerange through the
                   actuator moment, or joint actuatorfrcrange; none if the
                   model gives none (the tool then says "strength not
                   checked", never an invented number)
  no-load speed    never from the model: a published figure in its
                   published unit, with its source ("datasheet_no_load_speed",
                   read by no_load_rad_s; follow.py's torque at speed); none
                   if none is published, and that check then says so
"""
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DEFAULT_MENAGERIE = os.path.join(ROOT, "external", "mujoco_menagerie")
DEFAULT_SIM_PROJECT = os.path.join(ROOT, "external", "sim_project_models")
DEFAULT_LINKER = os.path.join(ROOT, "external", "linker_l20_public")

HANDS = {
    "allegro": {
        "name": "Allegro (Wonik)", "base": "menagerie",
        "file": "wonik_allegro/right_hand.xml",
        "fingers": {"index": "ff_tip", "middle": "mf_tip", "ring": "rf_tip",
                    "thumb": "th_tip"},
        # the model has no torque limits; a reseller's V4 "max joint torque"
        # (Wonik publishes none): DATASHEET, used only where the model is silent
        "datasheet_torque_Nm": (0.70, "Allegro V4 max joint torque (reseller page)"),
        # the same page's "max joint speed", 0.11 s per 60 degrees; taken as
        # the no-load speed (the page does not say at what load): DATASHEET
        "datasheet_no_load_speed": (0.11, "s/60deg", "Allegro V4 max joint speed (reseller page)")},
    "shadow": {
        "name": "Shadow Dexterous Hand", "base": "menagerie",
        "file": "shadow_hand/right_hand.xml",
        "fingers": {"index": "rh_ffdistal", "middle": "rh_mfdistal",
                    "ring": "rh_rfdistal", "little": "rh_lfdistal",
                    "thumb": "rh_thdistal"}},
    "leap": {
        "name": "LEAP Hand", "base": "menagerie",
        "file": "leap_hand/right_hand.xml",
        "fingers": {"index": "if_ds", "middle": "mf_ds", "ring": "rf_ds",
                    "thumb": "th_ds"},
        "datasheet_torque_Nm": (0.93, "Dynamixel XC330-M288-T stall at 5 V (ROBOTIS e-manual)"),
        # the same motor's no-load speed at the same voltage (the e-manual
        # also gives 59 rev/min at 3.7 V and 97 at 6.0 V): DATASHEET
        "datasheet_no_load_speed": (81.0, "rev/min",
                                    "Dynamixel XC330-M288-T no-load speed at 5 V (ROBOTIS e-manual)")},
    "dexee": {
        # three identical four-joint fingers, each joint with its own actuator;
        # the model gives position actuators with force ranges and no speed
        "name": "Shadow DEX-EE", "base": "menagerie",
        "file": "shadow_dexee/shadow_dexee.xml",
        "fingers": {"f0": "F0/finger_distal", "f1": "F1/finger_distal",
                    "f2": "F2/finger_distal"}},
    "l20": {
        "name": "Linker L20", "base": "sim_project",
        "file": "linker_l20_right/l20_right.xml",
        "fingers": {"thumb": "thumb_distal", "index": "index_distal",
                    "middle": "middle_distal", "ring": "ring_distal",
                    "little": "pinky_distal"}},
    "l20_public": {
        # Linker's published URDF (Apache-2.0), built by tools/fetch_hands.py;
        # not the lab's hand above: finger bases and joint ranges differ
        "name": "Linker L20 (Linker's public model)", "base": "linker",
        "file": "l20_right.xml",
        "fingers": {"thumb": "thumb_distal", "index": "index_distal",
                    "middle": "middle_distal", "ring": "ring_distal",
                    "little": "pinky_distal"}},
    "human_vc": {
        "name": "Human-finger hand (Valero-Cuevas 1998 index finger x5)", "base": "local",
        "file": "human_vc1998/hand.xml",       # tools/build_human_hand.py
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human_vc_prop": {
        "name": "Human-finger hand, measured proportions (flat palm)", "base": "local",
        "file": "human_vc1998_prop/hand.xml",  # tools/build_human_hand.py --proportions
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human_vc_arch_prop": {
        "name": "Human-finger hand, measured proportions and palmar arch", "base": "local",
        "file": "human_vc1998_arch_prop/hand.xml",  # tools/build_human_hand.py --arch --proportions
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human1_clip": {
        "name": "A person's right hand, skeleton of the tennis-cup clip itself (thumb from keypoints; VC 1998 muscles)",
        "base": "local", "file": "human_vc1998_measured_human1_right_tennis_cup_clip_arch_thumbkp_wide/hand.xml",
        # tools/build_human_hand.py --measured data/hands/measured/human1_right_tennis_cup_clip.json --arch
        #   --thumb-keypoints data/hands/measured/human1_thumb_from_keypoints.json --wide-ranges
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human1_kp_wide": {
        "name": "A person's right hand (measured; thumb from keypoints; ranges from their demo; VC 1998 muscles)",
        "base": "local", "file": "human_vc1998_measured_human1_right_arch_thumbkp_wide/hand.xml",
        # tools/build_human_hand.py --measured ... --arch --thumb-keypoints ... --wide-ranges
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human1_kp": {
        "name": "A person's right hand (measured; thumb from keypoints; VC 1998 muscles; arch assumed)",
        "base": "local", "file": "human_vc1998_measured_human1_right_arch_thumbkp/hand.xml",
        # tools/build_human_hand.py --measured data/hands/measured/human1_right_2026-10-25.json --arch
        #   --thumb-keypoints data/hands/measured/human1_thumb_from_keypoints.json
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human1_measured_thumb": {
        "name": "A person's right hand, measured thumb base (26 Oct; VC 1998 muscles; arch assumed)",
        "base": "local", "file": "human_vc1998_measured_human1_right_arch_thumb/hand.xml",
        # tools/build_human_hand.py --measured data/hands/measured/human1_right_2026-10-25.json --arch
        #   --thumb data/hands/measured/human1_right_thumb_base_2026-10-26.json
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human1_measured": {
        "name": "A person's right hand (measured 25 Oct; VC 1998 muscles; arch assumed)", "base": "local",
        "file": "human_vc1998_measured_human1_right_arch/hand.xml",
        # tools/build_human_hand.py --measured data/hands/measured/human1_right_2026-10-25.json --arch
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "human_vc_arch": {
        "name": "Human-finger hand with a palmar arch (assumed)", "base": "local",
        "file": "human_vc1998_arch/hand.xml",  # tools/build_human_hand.py --arch
        "fingers": {"index": "index_distal", "middle": "middle_distal",
                    "ring": "ring_distal", "little": "little_distal",
                    "thumb": "thumb_distal"}},
    "wall_x3_ring": {
        "name": "Three record-fitted stand-ins of wall_0.0010m on a ring (example)",
        "base": "local", "file": "wall_0.0010m_x3_ring/hand.xml",
        # tools/build_record_hand.py data/hands/wall_0.0010m_x3_ring/hand.json
        "fingers": {"f0": "f0_distal", "f1": "f1_distal", "f2": "f2_distal"},
        # follow() copies this into every result for this hand
        "caveat": ("PROVISIONAL: each motor's force is the record's unitless drive "
                   "level a(u), not newtons, and the simulated record's forces are "
                   "comparative; strength verdicts wait on the units ruling")},
}


# a published no-load speed's unit -> radians per second; the published
# figure is stored as published and converted here, never by hand
SPEED_UNITS = {
    "rad/s": lambda v: v,
    "deg/s": lambda v: np.radians(v),
    "rev/min": lambda v: v * 2.0 * np.pi / 60.0,
    "s/60deg": lambda v: (np.pi / 3.0) / v,       # seconds to turn 60 degrees
}


def no_load_rad_s(spec):
    """The hand's published no-load joint speed in rad/s, with its record,
    from spec["datasheet_no_load_speed"] = (value, unit, source): (rad/s,
    {"value", "unit", "source", "rad_s"}); None when the spec has none.
    ValueError for a unit not in SPEED_UNITS or a value not above 0."""
    ds = spec.get("datasheet_no_load_speed")
    if ds is None:
        return None
    value, unit, source = ds
    if unit not in SPEED_UNITS:
        raise ValueError(f'no-load speed unit "{unit}" is not one of {sorted(SPEED_UNITS)}')
    value = float(value)
    if not value > 0:
        raise ValueError("no-load speed must be above 0")
    w = float(SPEED_UNITS[unit](value))
    return w, {"value": value, "unit": unit, "source": str(source), "rad_s": w}


def model_path(key):
    spec = HANDS[key]
    if spec["base"] == "local":
        return os.path.join(ROOT, "data", "hands", spec["file"])
    if spec["base"] == "menagerie":
        base = os.environ.get("GMW_MENAGERIE", DEFAULT_MENAGERIE)
    elif spec["base"] == "linker":
        base = DEFAULT_LINKER
    else:
        base = os.environ.get("GMW_SIM_PROJECT", DEFAULT_SIM_PROJECT)
    return os.path.join(base, spec["file"])


def record_report(path):
    """The build tool's fit report for the model at `path`, or None if the
    hand was not built from records. The signal is the report itself: the
    build tool writes fit_report.json beside every model it writes, with
    "model" naming that file, and nothing else writes one. It cannot be
    left out when a new hand is registered, as a flag in HANDS could."""
    rp = os.path.join(os.path.dirname(os.path.abspath(path)), "fit_report.json")
    if not os.path.exists(rp):
        return None
    import json
    with open(rp, encoding="utf-8") as fh:
        rep = json.load(fh)
    named = os.path.basename(str(rep.get("model", "")).replace("\\", "/"))
    if rep.get("status") != "built" or named != os.path.basename(path):
        return None
    return rep


def _mj():
    try:
        import mujoco
    except ImportError as e:                                   # pragma: no cover
        raise ImportError("rigid hands need mujoco: pip install -e .[hands]") from e
    return mujoco


class Finger:
    """One finger of a rigid hand."""

    def __init__(self, hand, label, tip_body):
        mj = _mj()
        m = hand.model
        self.hand, self.label = hand, label
        self.tip_body = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, tip_body)
        if self.tip_body < 0:
            raise ValueError(f"{hand.key}: no body {tip_body}")
        joints, b = [], self.tip_body
        while b > 0:
            for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
                if int(m.jnt_type[j]) in (int(mj.mjtJoint.mjJNT_HINGE), int(mj.mjtJoint.mjJNT_SLIDE)):
                    joints.append(j)
            b = int(m.body_parentid[b])
        self.joints = sorted(joints)
        self.dof = np.array([m.jnt_dofadr[j] for j in self.joints])
        self.qadr = np.array([m.jnt_qposadr[j] for j in self.joints])
        self.ranges = np.array([m.jnt_range[j] for j in self.joints])
        rec = self._record_tip()
        if rec is None:
            self.tip_local, self.tip_rule = self._tip_point(), "farthest collision point"
        else:
            self.tip_local, self.tip_rule = rec, "record chain end"

    def _record_tip(self):
        """For a hand built from records (hand.record), the record's own tip
        point in the distal body's frame: the end of the fitted chain, one
        link length (the record's length over the hinge count) along the
        distal link, as tools/build_record_hand.py builds it and checks it
        in its round trip. None for any other hand."""
        rep = self.hand.record
        if rep is None:
            return None
        mj = _mj()
        m = self.hand.model
        names = sorted(m.joint(j).name for j in self.joints)
        fit = [f for f in rep["fingers"] if sorted(f["joints"]) == names]
        if len(fit) != 1:
            raise ValueError(f"{self.hand.key}/{self.label}: the fit report beside the "
                             "model has no finger with these joints")
        hinge = int(mj.mjtJoint.mjJNT_HINGE)
        n_h = sum(int(m.jnt_type[j]) == hinge for j in self.joints)
        return np.array([float(fit[0]["length_m"]) / n_h, 0.0, 0.0])

    def _tip_point(self):
        """Farthest collision point of the distal link from its own joint,
        in the distal body's frame."""
        mj = _mj()
        m = self.hand.model
        b = self.tip_body
        jnt = m.body_jntadr[b]
        anchor = np.array(m.jnt_pos[jnt]) if m.body_jntnum[b] else np.zeros(3)
        best, bestd = None, -1.0
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b:
                continue
            if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
                continue                                   # visual only
            R = np.array(m.geom_quat[g])
            Rm = np.zeros(9)
            mj.mju_quat2Mat(Rm, R)
            Rm = Rm.reshape(3, 3)
            if int(m.geom_type[g]) == int(mj.mjtGeom.mjGEOM_MESH):
                mid = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid]
                                + m.mesh_vertnum[mid]]
                pts = v @ Rm.T + m.geom_pos[g]
            else:
                s = m.geom_size[g]
                ext = np.array([s[0], s[0] if int(m.geom_type[g]) != int(mj.mjtGeom.mjGEOM_BOX)
                                else s[1], s[0] if int(m.geom_type[g]) == int(mj.mjtGeom.mjGEOM_SPHERE)
                                else (s[2] if int(m.geom_type[g]) == int(mj.mjtGeom.mjGEOM_BOX)
                                      else s[1] + s[0])])
                corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1)
                                    for z in (-1, 1)]) * ext
                pts = corners @ Rm.T + m.geom_pos[g]
            d = np.linalg.norm(pts - anchor, axis=1)
            i = int(np.argmax(d))
            if d[i] > bestd:
                best, bestd = pts[i], float(d[i])
        if best is None:
            raise ValueError(f"{self.hand.key}/{self.label}: no collision geometry on the tip link")
        return best

    def tip_pos(self, data):
        R = data.xmat[self.tip_body].reshape(3, 3)
        return data.xpos[self.tip_body] + R @ self.tip_local

    def tip_jacobian(self, data):
        mj = _mj()
        m = self.hand.model
        jacp = np.zeros((3, m.nv))
        mj.mj_jac(m, data, jacp, None, self.tip_pos(data), self.tip_body)
        return jacp


class Hand:
    def __init__(self, key, path=None):
        mj = _mj()
        self.key = key
        self.spec = HANDS[key]
        self.path = path or model_path(key)
        if not os.path.exists(self.path):
            raise FileNotFoundError(
                f"{self.path} not found: run tools/fetch_hands.py, or set "
                "GMW_MENAGERIE / GMW_SIM_PROJECT")
        self.model = mj.MjModel.from_xml_path(self.path)
        # the build tool's fit report if the hand was built from records
        self.record = record_report(self.path)
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.fingers = [Finger(self, lab, body)
                        for lab, body in self.spec["fingers"].items()]
        # joints every finger passes through (a wrist) belong to the hand,
        # not to any one finger
        shared = set.intersection(*[set(f.joints) for f in self.fingers])
        self.shared_joints = sorted(shared)
        for f in self.fingers:
            keep = [i for i, j in enumerate(f.joints) if j not in shared]
            f.joints = [f.joints[i] for i in keep]
            f.dof, f.qadr, f.ranges = f.dof[keep], f.qadr[keep], f.ranges[keep]
        self._coupling()
        # the pose of everything not being solved for (wrist joints at rest,
        # unless follow(wrist=True) moves them)
        self.base_q = np.array(self.model.qpos0)

    def _coupling(self):
        """Joint couplings: equality constraints (joint-joint polynomials)."""
        mj = _mj()
        m = self.model
        self.coupled = {}                              # dependent -> (master, polycoef)
        for e in range(m.neq):
            if int(m.eq_type[e]) == int(mj.mjtEq.mjEQ_JOINT) and m.eq_active0[e]:
                self.coupled[int(m.eq_obj1id[e])] = (int(m.eq_obj2id[e]),
                                                     np.array(m.eq_data[e][:5]))

    def apply_coupling(self, q):
        m = self.model
        for dep, (master, c) in self.coupled.items():
            x = q[m.jnt_qposadr[master]]
            q[m.jnt_qposadr[dep]] = c[0] + c[1] * x + c[2] * x ** 2 + c[3] * x ** 3 + c[4] * x ** 4
        return q

    def inputs(self, finger):
        """(number of independent inputs, torque limits per joint or None,
        source)."""
        mj = _mj()
        m, d = self.model, self.data
        if m.nu:
            mom = np.zeros((m.nu, m.nv))
            mj.mju_sparse2dense(mom, d.actuator_moment, d.moment_rownnz,
                                d.moment_rowadr, d.moment_colind)
            acts = [a for a in range(m.nu) if np.any(mom[a, finger.dof] != 0)]
            lim = None
            if acts and all(m.actuator_forcelimited[a] for a in acts):
                lim = "actuator forcerange"
            return len(acts), lim, "model actuators"
        free = [j for j in finger.joints if j not in self.coupled]
        lim = "joint actuatorfrcrange" if all(m.jnt_actfrclimited[j] for j in free) else None
        return len(free), lim, "uncoupled joints (model has no actuators)"

    def workspace(self, finger, n=3000, seed=0):
        """Fingertip points (hand frame) over uniform joint samples within
        their ranges, couplings applied."""
        mj = _mj()
        rng = np.random.default_rng(seed)
        m, d = self.model, mj.MjData(self.model)
        pts = np.zeros((n, 3))
        lo, hi = finger.ranges[:, 0], finger.ranges[:, 1]
        for i in range(n):
            q = np.array(m.qpos0)
            q[finger.qadr] = rng.uniform(lo, hi)
            d.qpos[:] = self.apply_coupling(q)
            mj.mj_kinematics(m, d)
            pts[i] = finger.tip_pos(d)
        return pts


def hand_card(key, n=3000):
    """Summary per finger: joints, inputs, limits, reach extent (mm)."""
    h = Hand(key)
    out = {"key": key, "name": h.spec["name"], "model": os.path.relpath(h.path, ROOT),
           "n_joints": int(h.model.njnt), "n_actuators": int(h.model.nu),
           "shared_joints": [h.model.joint(j).name for j in h.shared_joints],
           "couplings": len(h.coupled), "fingers": []}
    for f in h.fingers:
        n_in, lim, src = h.inputs(f)
        pts = h.workspace(f, n)
        out["fingers"].append({
            "finger": f.label, "joints": len(f.joints), "inputs": n_in,
            "inputs_source": src, "torque_limits": lim,
            "reach_mm": float(1e3 * np.linalg.norm(pts - pts.mean(0), axis=1).max()),
            "workspace_extent_mm": (1e3 * (pts.max(0) - pts.min(0))).round(1).tolist(),
        })
    return out


# ----------------------------------------------------------------------
# hands added from a model file we did not prepare (tools/add_hand.py,
# docs/BRING_YOUR_HAND.md)
# ----------------------------------------------------------------------
# tools/add_hand.py checks a model file against a small description file
# and writes one entry file per hand, <folder>/<key>/hand.json. Every entry
# found here at import joins HANDS, so the hand is found by name with no
# edit to the table above. Nothing above this line reads any of this: the
# entry is an ordinary "local" one whose "file" is the model's path
# (model_path joins it to data/hands, and an absolute path passes through).
DEFAULT_ADDED = os.path.join(ROOT, "external", "added_hands")
ADDED_SCHEMA = "gramian-workshop/added-hand@1"
ADDED_ENTRY = "hand.json"
BUILT_IN = tuple(HANDS)          # the table as typed above
ADDED_PROBLEMS = []              # entries skipped at the last load_added, in words


def added_dir():
    """The folder of added hands: GMW_ADDED_HANDS, else external/added_hands."""
    return os.environ.get("GMW_ADDED_HANDS") or DEFAULT_ADDED


def added_entry(path):
    """(key, spec for HANDS) from one entry file. ValueError, in plain
    words, if the file is not an entry this code can use."""
    import json
    try:
        with open(path, encoding="utf-8") as fh:
            e = json.load(fh)
    except (OSError, ValueError) as err:
        raise ValueError(f"cannot be read as JSON ({err})") from None
    if not isinstance(e, dict) or e.get("schema") != ADDED_SCHEMA:
        raise ValueError(f'is not an added-hand entry ("schema" is not "{ADDED_SCHEMA}")')
    key, fingers, model = e.get("key"), e.get("fingers"), e.get("model")
    if not isinstance(key, str) or not key:
        raise ValueError('has no "key"')
    if key in BUILT_IN:
        raise ValueError(f'uses the name "{key}", which a hand in the table already has')
    if not isinstance(model, str) or not model:
        raise ValueError('has no "model"')
    if (not isinstance(fingers, dict) or len(fingers) < 2
            or not all(isinstance(k, str) and isinstance(v, str) for k, v in fingers.items())):
        raise ValueError('needs "fingers": two or more, each a label and a body name')
    here = os.path.dirname(os.path.abspath(path))
    full = os.path.normpath(model if os.path.isabs(model) else os.path.join(here, model))
    try:                         # a path that does not name this machine, where it can
        file = os.path.relpath(full, os.path.join(ROOT, "data", "hands")).replace("\\", "/")
    except ValueError:           # another drive
        file = full
    spec = {"name": str(e.get("name") or key), "base": "local", "file": file,
            "fingers": dict(fingers), "added": True}
    ds = e.get("datasheet_torque_Nm")
    if ds is not None:
        try:
            spec["datasheet_torque_Nm"] = (float(ds[0]), str(ds[1]))
        except (TypeError, ValueError, IndexError, KeyError):
            raise ValueError('"datasheet_torque_Nm" must be [a number in N.m, '
                             'where it was published]') from None
    sp = e.get("datasheet_no_load_speed")
    if sp is not None:
        try:
            spec["datasheet_no_load_speed"] = (float(sp[0]), str(sp[1]), str(sp[2]))
            no_load_rad_s(spec)
        except (TypeError, ValueError, IndexError, KeyError):
            raise ValueError('"datasheet_no_load_speed" must be [a number above 0, its unit '
                             f'(one of {sorted(SPEED_UNITS)}), where it was published]') from None
    if e.get("caveat"):
        spec["caveat"] = str(e["caveat"])
    return key, spec


def load_added(folder=None, warn=True):
    """Add every entry in `folder` (default added_dir()) to HANDS and return
    the names added. An entry that cannot be used is skipped, never raised:
    what was wrong goes to ADDED_PROBLEMS and, with warn, to stderr. Hands
    added from that folder by an earlier call and no longer there are
    dropped."""
    import sys
    folder = added_dir() if folder is None else folder
    for k in [k for k, s in HANDS.items() if s.get("added")]:
        del HANDS[k]
    del ADDED_PROBLEMS[:]
    names = []
    try:
        subs = sorted(os.listdir(folder)) if os.path.isdir(folder) else []
    except OSError:
        subs = []
    for sub in subs:
        p = os.path.join(folder, sub, ADDED_ENTRY)
        if not os.path.isfile(p):
            continue
        try:
            key, spec = added_entry(p)
            if key in HANDS:
                raise ValueError(f'uses the name "{key}", which another added hand has')
        except ValueError as err:
            ADDED_PROBLEMS.append(f"added hand skipped: {p} {err}")
            if warn:
                print(ADDED_PROBLEMS[-1], file=sys.stderr)
            continue
        HANDS[key] = spec
        names.append(key)
    return names


load_added()
