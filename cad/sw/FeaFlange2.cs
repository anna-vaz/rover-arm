// Step 6d helper - steel stand-ins for the L1 (turntable) FEA, saved in cad/fea/ (not arm CAD).
//   flange_J1 : annulus D80/D40 about the Y axis, Y 39..45 (J1 output flange under the disc; fixture face Y 39)
//   flange_J2s: annulus D90/D50 about (0,120), Z -35..-29 (J2 drive stator flange on the cheek; load face Z -29)
// Sizes ASSUMED (inside the drive envelopes J1 D88, J2 D100).
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class FeaFlange2
{
    static ModelDoc2 doc;

    static double[] Mp()
    {
        var m = (MassProperty)doc.Extension.CreateMassProperty();
        double[] c = (double[])m.CenterOfMass;
        return new[] { m.Volume, c[0], c[1], c[2] };
    }

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        Build(sw, "flange_J1", "Top Plane", 0, 0, 0.040, 0.020, 0.039, 0.006, 2);
        Build(sw, "flange_J2s", "Front Plane", 0, 0.120, 0.045, 0.025, 0.029, 0.006, 3);
    }

    // annulus in `plane` centred at sketch (a, b); extruded from offset `off` over `depth`, along model axis `ax`;
    // the variant whose centroid lies at |coord| = off + depth/2 on that axis with the right sign is kept
    static void Build(SldWorks sw, string name, string plane, double a, double b, double ro, double ri,
                      double off, double depth, int ax)
    {
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        var fm = doc.FeatureManager; var sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
        double want = name == "flange_J1" ? (off + depth / 2) : -(off + depth / 2);   // Y +42 / Z -32
        double vHand = Math.PI * (ro * ro - ri * ri) * depth;
        bool done = false;
        foreach (double sb in new[] { 1.0, -1.0 })
            foreach (bool flipStart in new[] { false, true })
                foreach (bool dir in new[] { false, true })
                {
                    if (done) break;
                    doc.Extension.SelectByID2(plane, "PLANE", 0, 0, 0, false, 0, null, 0);
                    sk.InsertSketch(true);
                    sk.CreateCircleByRadius(a, sb * b, 0, ro);
                    sk.CreateCircleByRadius(a, sb * b, 0, ri);
                    sk.InsertSketch(true);
                    var skf = (Feature)doc.FeatureByPositionReverse(0);
                    doc.ClearSelection2(true); skf.Select2(false, 0);
                    var f = fm.FeatureExtrusion2(true, false, dir, 0, 0, depth, 0, false, false, false, false,
                                                 0, 0, false, false, false, false, true, true, true, 3, off, flipStart);
                    if (f != null)
                    {
                        double[] m = Mp();
                        bool ok = Math.Abs(m[ax] - want) < 1e-6 && Math.Abs(m[0] - vHand) < 1e-9 &&
                                  (ax == 2 || Math.Abs(m[2] - b) < 1e-6);
                        Console.WriteLine(string.Format("  {0}: V {1:F0} (hand {2:F0}) mm3, centroid ({3:F2}, {4:F2}, {5:F2}) {6}",
                            name, m[0] * 1e9, vHand * 1e9, m[1] * 1e3, m[2] * 1e3, m[3] * 1e3, ok ? "ok" : "retry"));
                        if (ok) { done = true; break; }
                        doc.EditUndo2(1);
                    }
                    doc.ClearSelection2(true); skf.Select2(false, 0); doc.EditDelete();
                }
        if (!done) throw new Exception("flange failed " + name);
        ((PartDoc)doc).SetMaterialPropertyName2("", "SOLIDWORKS Materials", "Alloy Steel");
        var mp = (MassProperty)doc.Extension.CreateMassProperty();
        Console.WriteLine(string.Format("  {0}: mass {1:F4} kg", name, mp.Mass));
        int e = 0, w = 0;
        doc.Extension.SaveAs(@"D:\Projects\rover-arm\cad\fea\" + name + ".SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("  saved err " + e);
        sw.CloseDoc(doc.GetTitle());
    }
}
