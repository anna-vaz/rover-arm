// Part 15: J5_module (L4_wrist) - envelope of the wrist-pitch drive (cycloid 25:1 + NEMA17 brake).
//   Front Plane, circle D70 at (X 790, Y 120), two-direction extrude 30 + 30 -> Z -30..30.
//   No material; mass override 0.750 kg. -Z face (stator) on wrist_yoke, +Z face = output.
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class PartJ5
{
    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        var doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        var ext = doc.Extension; var fm = doc.FeatureManager; var sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
        ext.SelectByID2("Front Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(0.790, 0.120, 0, 0.035);
        sk.InsertSketch(true);
        var skf = (Feature)doc.FeatureByPositionReverse(0);
        Feature f = null;
        foreach (bool flip in new[] { false, true })
        {
            doc.ClearSelection2(true); skf.Select2(false, 0);
            // two-direction blind: D1 = 35, D2 = 25
            f = fm.FeatureExtrusion2(false, flip, false, 0, 0, 0.030, 0.030, false, false, false, false,
                                     0, 0, false, false, false, false, true, true, true, 0, 0, false);
            if (f == null) continue;
            double[] bb = (double[])((PartDoc)doc).GetPartBox(true);
            if (Math.Abs(bb[5] - 0.030) < 1e-6 && Math.Abs(bb[2] + 0.030) < 1e-6) break;
            doc.EditUndo2(1); f = null;
        }
        f.Name = "Body";
        doc.ClearSelection2(true);
        var mp = (MassProperty)ext.CreateMassProperty();
        Console.WriteLine(string.Format("volume {0:F0} mm3 (pi*35^2*60 = {1:F0})", mp.Volume * 1e9,
                                        Math.PI * 1225 * 60));
        mp.OverrideMass = true;
        bool ok = mp.SetOverrideMassValue(0.750, 2, null);
        mp.UserAssigned = true;
        var m2 = (MassProperty)ext.CreateMassProperty();
        double[] c = (double[])m2.CenterOfMass;
        double[] b = (double[])((PartDoc)doc).GetPartBox(true);
        Console.WriteLine(string.Format("override {0}; mass {1:F3} kg; CoM ({2:F2}, {3:F2}, {4:F2}) mm",
            ok, m2.Mass, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3));
        Console.WriteLine(string.Format("box X {0:F1}..{1:F1} Y {2:F1}..{3:F1} Z {4:F1}..{5:F1}",
            b[0]*1e3, b[3]*1e3, b[1]*1e3, b[4]*1e3, b[2]*1e3, b[5]*1e3));
        int e = 0, w = 0;
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\J5_module.SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        string dir = @"D:\Projects\rover-arm\cad\reference";
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "J5_module_iso.bmp"), 1600, 1200);
    }
}
