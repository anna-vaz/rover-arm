// Step 6c helper - clamp flanges for a realistic joint fixture in the link FEA (not part of the arm CAD).
// A harmonic drive's output flange is bolted to the lug plate over an annulus, not over the whole
// teardrop. These steel discs stand in for it: bonded to the plate over the annulus only, the
// fixture goes on their far face. Sizes are ASSUMED (inside the drive envelopes):
//   flange_J2: annulus D90 / D50 about (0, 120), Z 29..35   (CSF-25 drive, envelope D100)
//   flange_J3: annulus D80 / D50 about (390, 120), Z -35..-29 (CSF-20 drive, envelope D90)
// Saved to cad/fea/ (FEA only).
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class FeaFlange
{
    static ModelDoc2 doc; static FeatureManager fm;

    static double[] Mp()
    {
        var m = (MassProperty)doc.Extension.CreateMassProperty();
        double[] c = (double[])m.CenterOfMass;
        return new[] { m.Volume, c[0], c[1], c[2] };
    }

    static string MatName() { string db; return ((PartDoc)doc).GetMaterialPropertyName2("", out db); }

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        Build(sw, "flange_J2", 0.000, 0.120, 0.045, 0.025, 0.029, 0.035);
        Build(sw, "flange_J3", 0.390, 0.120, 0.040, 0.025, -0.035, -0.029);
    }

    static void Build(SldWorks sw, string name, double cx, double cy, double ro, double ri, double z0, double z1)
    {
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        fm = doc.FeatureManager; var sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
        doc.Extension.SelectByID2("Front Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(cx, cy, 0, ro);
        sk.CreateCircleByRadius(cx, cy, 0, ri);
        sk.InsertSketch(true);
        var skf = (Feature)doc.FeatureByPositionReverse(0);
        double depth = z1 - z0, zc = (z0 + z1) / 2, off = Math.Min(Math.Abs(z0), Math.Abs(z1));
        bool done = false;
        foreach (bool flipStart in new[] { false, true })
            foreach (bool dir in new[] { false, true })
            {
                if (done) break;
                doc.ClearSelection2(true);
                skf.Select2(false, 0);
                var f = fm.FeatureExtrusion2(true, false, dir, 0, 0, depth, 0, false, false, false, false,
                                             0, 0, false, false, false, false, true, true, true, 3, off, flipStart);
                if (f == null) continue;
                double[] m = Mp();
                double vHand = Math.PI * (ro * ro - ri * ri) * depth;
                Console.WriteLine(string.Format("  {0}: V {1:F0} mm3 (hand {2:F0}), centroid ({3:F2}, {4:F2}, {5:F2}) mm",
                    name, m[0] * 1e9, vHand * 1e9, m[1] * 1e3, m[2] * 1e3, m[3] * 1e3));
                if (Math.Abs(m[3] - zc) < 1e-6 && Math.Abs(m[0] - vHand) < 1e-9) { done = true; break; }
                doc.EditUndo2(1);
            }
        if (!done) throw new Exception("flange extrusion failed " + name);
        ((PartDoc)doc).SetMaterialPropertyName2("", "SOLIDWORKS Materials", "Alloy Steel");
        var mp = (MassProperty)doc.Extension.CreateMassProperty();
        Console.WriteLine(string.Format("  {0}: material '{1}', mass {2:F4} kg", name,
            MatName(), mp.Mass));
        int e = 0, w = 0;
        Directory.CreateDirectory(@"D:\Projects\rover-arm\cad\fea");
        doc.Extension.SaveAs(@"D:\Projects\rover-arm\cad\fea\" + name + ".SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("  saved err " + e);
        sw.CloseDoc(doc.GetTitle());
    }
}
