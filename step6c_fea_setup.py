"""Step 6c setup -- load cases for the link FEA (SOLIDWORKS Simulation, cad/sw/FeaLink.cs).

Static carry case at full horizontal reach (q = 0, the CAD home pose), gravity -Y_sw, 2 kg payload.
For each analysed link (L2 upper arm, L3 forearm, L4 wrist yoke):
  * fixture  = the face bolted to the proximal joint's OUTPUT (or, as a bracketing case, only the bore)
  * structure = the link's 6061-T6 parts (Simulation uses their density -> their weight by gravity)
  * envelopes (drive modules, harness) are suppressed -- Simulation ignores mass overrides -- and
    replaced by loads:
      - the module that sits on the distal seat + everything beyond the link (distal links, payload)
        -> ONE rigid remote load on the distal seat face: F = sum m g, M = sum (c - P) x m g about P
      - the harness rod -> a distributed remote load (its weight) on the tube bore at its CoM
  * expected reaction at the fixture = minus (all weights of the link + everything beyond), and the
    moment of those weights about the fixture reference point -> the reaction-sum gate.
All coordinates in the SOLIDWORKS assembly frame (X forward, Y up, Z = -y_DH), from
results/cad_inspect.json (part masses/CoMs read from the CAD).

Writes results/step6c_fea_loads.txt (read by FeaLink.cs) and results/step6c_fea_cases.json.
"""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).parent
G = 9.81
g = np.array([0, -G, 0])

LINK_OF = {"L0": 0, "L1": 1, "L2": 2, "L3": 3, "L4": 4, "L5": 5, "L6": 6, "pa": 7}

CASES = {
    "L1": dict(fix_pt=(0, 39, 0), seat_module="J2_module", load_pt=(0, 120, -29), harness=None),
    # link: (fixture reference point mm, distal seat module, seat load point mm, harness part, tube bore)
    "L2": dict(fix_pt=(0, 120, 35), seat_module="J3_module", load_pt=(390, 120, 35), harness="harness_upper"),
    "L3": dict(fix_pt=(390, 120, -35), seat_module="J4_module", load_pt=(660, 120, 0), harness="harness_fore"),
    "L4": dict(fix_pt=(720, 120, 0), seat_module="J5_module", load_pt=(790, 120, -30), harness=None),
}


def parts():
    d = json.load(open(ROOT / "results" / "cad_inspect.json"))
    out = []
    for top in d["components"]:
        kids = top.get("children") or [top]
        L = LINK_OF[top["name"][:2]]
        for k in kids:
            nm = k["name"].split("/")[-1].rsplit("-", 1)[0]
            out.append(dict(name=nm, link=L, mass=k["mass"]["mass"],
                            c=np.array(k["mass"]["com"]) * 1e3, struct=bool(k.get("material"))))
    return out


def wrench(items, P):
    F = sum((p["mass"] * g for p in items), np.zeros(3))
    M = sum((np.cross((p["c"] - P) / 1e3, p["mass"] * g) for p in items), np.zeros(3))
    return F, M


def build():
    P = parts()
    cases, lines = {}, []
    for key, cs in CASES.items():
        L = LINK_OF[key]
        mine = [p for p in P if p["link"] == L]
        distal = [p for p in P if p["link"] > L]
        seat = [p for p in mine if p["name"] == cs["seat_module"]]
        harn = [p for p in mine if p["name"] == cs["harness"]]
        struct = [p for p in mine if p["struct"]]
        assert len(seat) == 1 and len(mine) == len(struct) + len(seat) + len(harn), key
        Pl = np.array(cs["load_pt"], float)
        F, M = wrench(distal + seat, Pl)
        lines.append(f"{key} SEAT {Pl[0]:.3f} {Pl[1]:.3f} {Pl[2]:.3f} {F[0]:.6f} {F[1]:.6f} {F[2]:.6f} "
                     f"{M[0]:.6f} {M[1]:.6f} {M[2]:.6f}")
        if harn:
            h = harn[0]
            Fh = h["mass"] * g
            lines.append(f"{key} HARNESS {h['c'][0]:.3f} {h['c'][1]:.3f} {h['c'][2]:.3f} "
                         f"{Fh[0]:.6f} {Fh[1]:.6f} {Fh[2]:.6f} 0 0 0")
        Pf = np.array(cs["fix_pt"], float)
        Ft, Mt = wrench(mine + distal, Pf)
        cases[key] = dict(
            structure=[(p["name"], round(p["mass"], 4)) for p in struct],
            suppressed=[p["name"] for p in seat + harn],
            seat_load=dict(point_mm=Pl.tolist(), F_N=F.round(4).tolist(), M_Nm=M.round(4).tolist()),
            harness_load=(dict(point_mm=harn[0]["c"].round(2).tolist(),
                               F_N=(harn[0]["mass"] * g).round(4).tolist()) if harn else None),
            fixture_ref_mm=Pf.tolist(),
            expected_reaction_F_N=(-Ft).round(4).tolist(),
            expected_reaction_M_Nm=(-Mt).round(4).tolist(),
            structure_weight_N=round(sum(p["mass"] for p in struct) * G, 4))
    (ROOT / "results" / "step6c_fea_loads.txt").write_text("\n".join(lines) + "\n")
    json.dump(cases, open(ROOT / "results" / "step6c_fea_cases.json", "w"), indent=2)
    return cases, lines


if __name__ == "__main__":
    cases, lines = build()
    print("\n".join(lines))
    for k, c in cases.items():
        print(k, "suppress", c["suppressed"], "| structure", c["structure"])
        print("   expected reaction F", c["expected_reaction_F_N"], "N, M about", c["fixture_ref_mm"],
              c["expected_reaction_M_Nm"], "N m")
    # cross-check against the step-6 FEA inputs computed earlier by different code (step6_verify)
    old = json.load(open(ROOT / "results" / "step6_fea_inputs.json"))["links"]
    for k, nm in (("L2", "L2_upper_arm"), ("L3", "L3_forearm")):
        print(f"{k}: expected Fy {cases[k]['expected_reaction_F_N'][1]:.2f} vs step6_verify "
              f"{old[nm]['expected_reaction_force_N'][1]:.2f} N")
