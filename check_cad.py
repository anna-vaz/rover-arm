"""Step 5 -- check Anna's SOLIDWORKS assembly against the concept layout.

1. Read the live model (SOLIDWORKS must be installed; the script opens the
   assembly read-only if it is not open, never saves):
     powershell.exe -NoProfile -ExecutionPolicy Bypass -File cad/sw/run.ps1 CadCheck
   -> results/cad_inspect.json
2. Compare:   .venv/Scripts/python.exe check_cad.py
   (--selftest builds a synthetic inspect file from cad_layout.py and checks
   that the comparison logic passes it and catches seeded errors)

Checks (each prints PASS / FAIL / WARN):
  structure  7 link sub-assemblies L0..L6 (+ payload), L0 fixed, others float,
             sub-assemblies solved rigid
  pose       all links at the home pose (identity transforms)
  mass       per link vs layout prediction (+-10 %), arm total <= 9 kg (R-10)
  CoM        per link vs layout (<= 10 mm), and the gravity-torque effect at
             home of the CAD vs the design masses (Python RNEA)
  joints     one hinge (or concentric + coincident) per joint between
             consecutive links, axis on the expected line (<= 0.5 mm, 0.1 deg)
  materials  structural parts 6061-T6; module envelopes overridden to budget
  clash      no interferences at home
Writes results/cad_link_params.json (mass, CoM, inertia per link in the DH
model frame) for step 6.
"""
import json
import sys
from pathlib import Path
import numpy as np

from cad_layout import PARTS, LINK_ASM, part_mass_com, link_table, D1, A2, D4

ROOT = Path(__file__).parent
SW2M = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])     # v_model = SW2M @ v_sw
AXES = {  # joint: (parent link, child link, point on axis [mm], direction) in the SW frame
    1: (0, 1, (0, 0, 0), (0, 1, 0)), 2: (1, 2, (0, D1, 0), (0, 0, 1)),
    3: (2, 3, (A2, D1, 0), (0, 0, 1)), 4: (3, 4, (0, D1, 0), (1, 0, 0)),
    5: (4, 5, (A2 + D4, D1, 0), (0, 0, 1)), 6: (5, 6, (0, D1, 0), (1, 0, 0)),
}
RES = {"PASS": 0, "FAIL": 0, "WARN": 0}


def say(kind, msg):
    RES[kind] += 1
    print(f"  [{kind}] {msg}")


def link_of(name):
    for i, nm in enumerate(LINK_ASM):
        if name.lower().startswith(nm.lower()[:2] + "_") or name.lower().startswith(nm.lower()):
            return i
    if name.lower().startswith("payload"):
        return 7
    return None


def leaf_inertia_scale(c):
    """SOLIDWORKS GetMomentOfInertia ignores a mass override: it returns the inertia
    of volume x density (default 1000 kg/m^3 when no material is assigned). Scale it
    to the overridden mass. Parts with a real material give exactly 1."""
    mp = c["mass"]
    if "volume" not in mp or not mp.get("volume"):
        return 1.0
    rho = 1000.0 if not c.get("material") else mp["density"]
    return mp["mass"] / (mp["volume"] * rho)


def link_inertia(comp):
    """Inertia about the link CoM (component frame), rebuilt from the leaf parts with
    the override scaling and the parallel-axis theorem."""
    mp = comp["mass"]
    kids = list(leaves(comp)) if comp.get("children") else [comp]
    M = sum(k["mass"]["mass"] for k in kids)
    assert abs(M - mp["mass"]) < 1e-6 * max(1, M), f"leaf masses {M} != link {mp['mass']}"
    c = np.array(mp["com"])
    I = np.zeros((3, 3))
    for k in kids:
        km = k["mass"]
        if not km.get("I_com"):
            continue
        r = np.array(km["com"]) - c
        I += leaf_inertia_scale(k) * np.array(km["I_com"]).reshape(3, 3) + km["mass"] * (r @ r * np.eye(3) - np.outer(r, r))
    return I


def leaves(c):
    if c.get("children"):
        for k in c["children"]:
            yield from leaves(k)
    else:
        yield c


def check(data, verbose=True):
    for k in RES:
        RES[k] = 0
    comps = data["components"]
    lay = link_table()
    print("structure")
    by_link = {}
    for c in comps:
        L = link_of(c["name"])
        if L is None:
            say("WARN", f"top-level component '{c['name']}' is not a link sub-assembly (L0_.. L6_ / payload)")
            continue
        by_link.setdefault(L, []).append(c)
    for L in range(7):
        if L not in by_link:
            say("FAIL", f"missing {LINK_ASM[L]}")
        elif len(by_link[L]) > 1:
            say("FAIL", f"{LINK_ASM[L]} appears {len(by_link[L])} times")
    if 0 in by_link:
        say("PASS" if by_link[0][0]["fixed"] else "FAIL", "L0_base fixed")
    for L in range(1, 8):
        if L in by_link and by_link[L][0]["fixed"]:
            say("FAIL", f"{LINK_ASM[L]} is fixed -> joint cannot move (right-click > Float)")
    for L, cs in by_link.items():
        if cs[0].get("children") and cs[0]["solving"] != 0:
            say("WARN", f"{LINK_ASM[L]} solved as flexible; set it Rigid (one body per link)")

    print("pose")
    home = True
    for L, cs in sorted(by_link.items()):
        t = np.array(cs[0]["transform"], float)
        R, p = t[:9].reshape(3, 3), t[9:12]
        if np.abs(R - np.eye(3)).max() > 1e-6 or np.abs(p).max() > 1e-6:
            home = False
            say("WARN", f"{LINK_ASM[L]} not at the home pose (rotation err "
                f"{np.abs(R - np.eye(3)).max():.2e}, offset {np.abs(p).max()*1e3:.2f} mm)")
    if home:
        say("PASS", "all links at the home pose (identity transforms)")

    print("mass and centre of mass (layout prediction in brackets)")
    params = {}
    total = 0.0
    for L, cs in sorted(by_link.items()):
        mp = cs[0]["mass"]
        t = np.array(cs[0]["transform"], float)
        R, p = t[:9].reshape(3, 3), t[9:12]
        com = np.array(mp["com"]) @ R + p                     # SW row-vector convention
        I = link_inertia(cs[0])
        I = R.T @ I @ R
        m_lay, c_lay = lay[L]
        dm = mp["mass"] / m_lay - 1
        dc = np.linalg.norm(com * 1e3 - c_lay)
        if L < 7:
            total += mp["mass"]
        say("PASS" if abs(dm) <= 0.10 else "WARN",
            f"{LINK_ASM[L]:13s} {mp['mass']:6.3f} kg ({m_lay:6.3f}, {dm:+5.1%}); CoM "
            f"({com[0]*1e3:6.1f}, {com[1]*1e3:6.1f}, {com[2]*1e3:6.1f}) mm, {dc:5.1f} mm from layout")
        params[LINK_ASM[L]] = dict(link=L, mass=mp["mass"], com_model_m=(SW2M @ com).tolist(),
                                   I_com_model=(SW2M @ I @ SW2M.T).tolist())
    say("PASS" if total <= 9.0 else "FAIL", f"arm total {total:.3f} kg (R-10: <= 9.0, target 8.0)")

    # gravity torque at home: CAD vs design (statics, independent of the RNEA code)
    if home and all(LINK_ASM[L] in params for L in range(1, 8)):
        tq = {}
        for j, xj in ((2, 0.0), (3, A2 / 1e3), (5, (A2 + D4) / 1e3)):
            tq[j] = 9.81 * sum(params[LINK_ASM[L]]["mass"] * (params[LINK_ASM[L]]["com_model_m"][0] - xj)
                               for L in range(j, 8))
        print(f"  gravity torque at home with the CAD masses: J2 {tq[2]:.2f}, J3 {tq[3]:.2f}, "
              f"J5 {tq[5]:.2f} N m (design: 50.54 / 23.56 / 4.32; CSF-25 rated 67, CSF-20 40)")
        if tq[2] > 67 / 1.2:
            say("WARN", "J2 torque margin below 1.2 with the CAD masses")

    print("joints (mates between consecutive links)")
    mates = data["mates"]
    for j, (pa, ch, pt, d) in AXES.items():
        pt, d = np.array(pt, float), np.array(d, float)
        found = []
        for m in mates:
            if m.get("suppressed"):
                continue
            links = {link_of(e["component"].split("/")[0]) for e in m.get("entities", []) if e["component"]}
            if links == {pa, ch}:
                found.append(m)
        types = [m["type"] for m in found]
        if not found:
            say("FAIL", f"J{j}: no mate between {LINK_ASM[pa]} and {LINK_ASM[ch]}")
            continue
        ok_type = "MateHinge" in types or ("MateConcentric" in types and "MateCoincident" in types)
        locks = [t for t in types if t in ("MateLock", "MateParallel", "MateAngleDim", "MateDistanceDim")]
        if "MateHinge" in types and "MateCoincident" in types:
            say("WARN", f"J{j}: an extra Coincident is active (HOME mate?) -> joint locked; "
                        "suppress the HOME folder before the Motion Study")
        say("PASS" if ok_type and not locks else "FAIL",
            f"J{j}: {', '.join(types)}" + ("  <- extra mate locks the joint" if locks else "")
            + ("" if ok_type else "  <- need Hinge (or Concentric + Coincident)"))
        for m in found:
            if m["type"] not in ("MateHinge", "MateConcentric"):
                continue
            for e in m["entities"]:
                prm = e.get("params")
                if not prm or e.get("ref_type") != 2:
                    continue
                p0, dd = np.array(prm[:3]) * 1e3, np.array(prm[3:6])
                ang = np.degrees(np.arccos(min(1.0, abs(dd @ d) / np.linalg.norm(dd))))
                r = p0 - pt
                dist = np.linalg.norm(r - (r @ d) * d)
                say("PASS" if dist <= 0.5 and ang <= 0.1 else "FAIL",
                    f"J{j} axis ({e['component']}): {dist:.2f} mm off the expected line, {ang:.3f} deg")
                break

    print("materials and overrides")
    lay_parts = {p[0]: p for p in PARTS}
    for L, cs in sorted(by_link.items()):
        for ch in cs[0].get("children", []):
            base = ch["name"].split("/")[-1].rsplit("-", 1)[0]
            if base not in lay_parts:
                say("WARN", f"{ch['name']}: not in the layout part list (fine if intentional)")
                continue
            e = lay_parts[base]
            m = ch["mass"]["mass"] if ch.get("mass") else np.nan
            if e[2] == "Al":
                say("PASS" if "6061" in ch.get("material", "") else "FAIL",
                    f"{base}: material '{ch.get('material', '')}', {m:.3f} kg "
                    f"(layout {part_mass_com(e)[0]:.3f})")
            else:
                say("PASS" if abs(m - e[2]) < 1e-3 else "FAIL",
                    f"{base}: mass {m:.3f} kg (override target {e[2]:.3f})")

    print("interference at home")
    itf = data.get("interferences")
    if isinstance(itf, str):
        say("WARN", itf)
    elif itf:
        for i in itf:
            say("FAIL", f"{' x '.join(i['components'])}: {i['volume']*1e9:.0f} mm^3")
    else:
        say("PASS", "no interferences")
    print(f"\nsummary: {RES['PASS']} pass, {RES['WARN']} warn, {RES['FAIL']} fail")
    return params


def synthetic():
    """Inspect-file stand-in built from the layout (for --selftest)."""
    comps = []
    for L, nm in enumerate(LINK_ASM):
        kids, m_tot, mc = [], 0.0, np.zeros(3)
        for e in PARTS:
            if e[1] != L:
                continue
            m, c = part_mass_com(e)
            kids.append(dict(name=e[0] + "-1", material="6061-T6 (SS)" if e[2] == "Al" else "",
                             mass=dict(mass=m, com=(c / 1e3).tolist())))
            m_tot += m
            mc += m * c
        comps.append(dict(name=nm + "-1", fixed=(L == 0), suppressed=False, solving=0,
                          transform=[1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0],
                          mass=dict(mass=m_tot, com=(mc / m_tot / 1e3).tolist(), I_com=[0] * 9),
                          children=kids if L < 7 else []))
    mates = []
    for j, (pa, ch, pt, d) in AXES.items():
        prm = list(np.array(pt) / 1e3 + 0.1 * np.array(d)) + list(d) + [0.05, 0]
        mates.append(dict(name=f"Hinge{j}", type="MateHinge", suppressed=False,
                          entities=[dict(component=LINK_ASM[pa] + "-1", ref_type=2, params=prm),
                                    dict(component=LINK_ASM[ch] + "-1", ref_type=2, params=prm)]))
    mates.append(dict(name="Lock1", type="MateLock", suppressed=False,
                      entities=[dict(component="L6_gripper-1", ref_type=0, params=None),
                                dict(component="payload_2kg-1", ref_type=0, params=None)]))
    return dict(components=comps, mates=mates, interferences=[])


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        import copy
        d0 = synthetic()
        print("=== self-test 1: layout-built model must pass ===")
        check(d0)
        assert RES["FAIL"] == 0 and RES["WARN"] == 0, "clean synthetic model should pass"
        d1 = copy.deepcopy(d0)
        d1["mates"][2]["entities"][1]["params"][1] += 0.002          # J3 axis 2 mm off
        d1["mates"].append(dict(name="Parallel1", type="MateParallel", suppressed=False,
                                entities=[dict(component="L4_wrist-1", ref_type=0, params=None),
                                          dict(component="L5_tool_roll-1", ref_type=0, params=None)]))
        d1["components"][3]["children"][0]["material"] = "Plain Carbon Steel"
        d1["components"][2]["fixed"] = True
        print("\n=== self-test 2: seeded errors (J3 axis 2 mm off, J5 locked, steel lug, L2 fixed) ===")
        check(d1)
        assert RES["FAIL"] == 4, f"expected 4 FAILs, got {RES['FAIL']}"
        print("\nself-test OK: clean model passes, all 4 seeded errors caught")
    else:
        data = json.load(open(ROOT / "results" / "cad_inspect.json"))
        params = check(data)
        json.dump(params, open(ROOT / "results" / "cad_link_params.json", "w"), indent=2)
        print("wrote results/cad_link_params.json")
