"""Figure for step 6c: von Mises on the surface nodes of each link (from the FEA exports) +
deformed-seat summary. Writes figures/step6c_fea.png."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).parent
FEA = ROOT / "results" / "fea"
S = json.load(open(ROOT / "results" / "step6c_fea_summary.json"))
TITLE = {"L2": "L2 upper arm (lug_J2, upper tube, mount_J3)", "L3": "L3 forearm (lug_J3, fore tube, mount_J4)",
         "L4": "L4 wrist yoke"}
FIXTXT = {"L2": "fixed via a steel clamp flange D90/D50 (J2 output)", "L3": "fixed via a clamp flange D80/D50 (J3 output)",
          "L4": "fixed: yoke disc face X 720 (J4 output)"}

fig = plt.figure(figsize=(18, 6.2))
for i, L in enumerate(("L2", "L3", "L4")):
    fx = "flange" if L in ("L2", "L3") else "face"
    tag = f"{L}_{fx}_h2.5" if (FEA / f"{L}_{fx}_h2.5_vm.csv").exists() else f"{L}_{fx}_h4"
    V = np.genfromtxt(FEA / f"{tag}_vm.csv", delimiter=",", names=True, dtype=None, encoding=None)
    V = V[V["part"] != "flange"]                       # steel stand-in for the drive flange, not arm structure
    ax = fig.add_subplot(1, 3, i + 1, projection="3d")
    o = np.argsort(V["vm_MPa"])
    sc = ax.scatter(V["x_mm"][o], -V["z_mm"][o], V["y_mm"][o], c=V["vm_MPa"][o], s=1.2, cmap="turbo",
                    vmin=0, vmax=np.percentile(V["vm_MPa"], 99.9))
    r = S[tag]
    hs = r["hotspots"][0]
    ax.scatter([hs["at"][0]], [-hs["at"][2]], [hs["at"][1]], s=260, facecolors="none", edgecolors="k", lw=2.0)
    ax.set_title(f"{TITLE[L]}\n{FIXTXT[L]}; h {r['h']:g} mm", fontsize=10)
    ax.set_xlabel("X [mm]"); ax.set_ylabel("-Z [mm]"); ax.set_zlabel("Y [mm]")
    ax.view_init(elev=22, azim=-60)
    ax.locator_params(axis="y", nbins=3)
    try:
        ax.set_box_aspect((np.ptp(V["x_mm"]), np.ptp(V["z_mm"]), np.ptp(V["y_mm"])))
    except Exception:
        pass
    cb = fig.colorbar(sc, ax=ax, shrink=0.55, pad=0.12)
    cb.set_label("von Mises [MPa]")
    ax.text2D(0.0, -0.06, f"peak {r['vm_max']:.1f} MPa (circled, sharp CAD corner) -> FS {276/r['vm_max']:.0f} on yield\n"
              f"TCP sag from this link {abs(r['tcp_sag_mm'])*1e3:.0f} um", transform=ax.transAxes, fontsize=9)
fig.suptitle("Step 6c: link FEA, static carry at full reach, 1 g, 2 kg payload (SOLIDWORKS Simulation, 6061-T6)",
             fontsize=12)
fig.tight_layout()
fig.savefig(ROOT / "figures" / "step6c_fea.png", dpi=110)
print("wrote figures/step6c_fea.png")
