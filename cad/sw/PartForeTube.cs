// Parts 10 + 11: fore_tube (6061-T6, D60 x 2, X 450..650) and harness_fore (override 0.150 kg,
// D15, X 450..650), both on the forearm / J4 axis (Y 120, Z 0). Built in place.
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class PartForeTube
{
    const double mm = 1e-3;

    static double[] Mp(ModelDocExtension ext)
    {
        var mp = (MassProperty)ext.CreateMassProperty();
        if (mp == null || mp.Volume <= 0) return new double[] { 0, 0, 0, 0 };
        double[] c = (double[])mp.CenterOfMass;
        return new[] { mp.Volume, c[0], c[1], c[2] };
    }

    // Right-plane circles (sketch x = -Z, y = Y) extruded X 450..650
    static ModelDoc2 Build(SldWorks sw, double[] radii, string name)
    {
        var doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        var ext = doc.Extension; var fm = doc.FeatureManager; var sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        foreach (double r in radii) sk.CreateCircleByRadius(0, 120 * mm, 0, r * mm);
        sk.InsertSketch(true);
        var skf = (Feature)doc.FeatureByPositionReverse(0);
        foreach (bool flipStart in new[] { false, true })
            foreach (bool dir in new[] { false, true })
            {
                doc.ClearSelection2(true);
                skf.Select2(false, 0);
                var f = fm.FeatureExtrusion2(true, false, dir, 0, 0, 200 * mm, 0, false, false, false, false,
                                             0, 0, false, false, false, false, true, true, true, 3, 450 * mm, flipStart);
                if (f == null) continue;
                double[] q = Mp(ext);
                if (Math.Abs(q[1] - 0.550) < 1e-6 && Math.Abs(q[3]) < 1e-6) { f.Name = name; return doc; }
                doc.EditUndo2(1);
            }
        throw new Exception("extrusion failed " + name);
    }

    static void Report(ModelDoc2 doc, string tag)
    {
        var mp = (MassProperty)doc.Extension.CreateMassProperty();
        double[] c = (double[])mp.CenterOfMass;
        double[] b = (double[])((PartDoc)doc).GetPartBox(true);
        string db; string mat = ((PartDoc)doc).GetMaterialPropertyName2("", out db);
        Console.WriteLine(string.Format("{0}: material '{1}' mass {2:F4} kg volume {3:F0} mm3 CoM ({4:F2}, {5:F2}, {6:F2})",
            tag, mat, mp.Mass, mp.Volume * 1e9, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3));
        Console.WriteLine(string.Format("   box X {0:F1}..{1:F1} Y {2:F1}..{3:F1} Z {4:F1}..{5:F1}",
            b[0]*1e3, b[3]*1e3, b[1]*1e3, b[4]*1e3, b[2]*1e3, b[5]*1e3));
    }

    static void Save(ModelDoc2 doc, string part, string shot)
    {
        int e = 0, w = 0;
        doc.Extension.SaveAs(@"D:\Projects\rover-arm\cad\parts\" + part + ".SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("   saved " + part + " err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(@"D:\Projects\rover-arm\cad\reference\" + shot + ".bmp", 1600, 1200);
    }

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;

        var tube = Build(sw, new[] { 30.0, 28.0 }, "Tube");
        ((PartDoc)tube).SetMaterialPropertyName2("", "SOLIDWORKS Materials", "6061-T6 (SS)");
        tube.ForceRebuild3(false);
        Report(tube, "fore_tube");
        Console.WriteLine(string.Format("   hand: pi/4*(60^2-56^2)*200 = {0:F0} mm3 -> {1:F4} kg at 2700",
            Math.PI / 4 * (3600 - 3136) * 200, Math.PI / 4 * (3600 - 3136) * 200 * 2.7e-6));
        Save(tube, "fore_tube", "fore_tube_iso");

        var har = Build(sw, new[] { 7.5 }, "Bundle");
        var mp = (MassProperty)har.Extension.CreateMassProperty();
        mp.OverrideMass = true;
        Console.WriteLine("   override set: " + mp.SetOverrideMassValue(0.150, 2, null));
        mp.UserAssigned = true;
        Report(har, "harness_fore");
        Save(har, "harness_fore", "harness_fore_iso");
    }
}
