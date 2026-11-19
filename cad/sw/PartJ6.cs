// Part 17: J6_module (L5_tool_roll) - CubeMars AK45-36 envelope (D55 x 56.5).
//   Right Plane, circle D55 at (Y 120, Z 0), extruded From: Offset 832, 56.5 mm -> X 832..888.5.
//   No material; mass override 0.399 kg (0.349 actuator + 0.05 driver/connector allowance).
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class PartJ6
{
    public static void Run(string outDir)
    {
        const double mm = 1e-3;
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        var doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        var ext = doc.Extension; var fm = doc.FeatureManager; var sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(0, 120 * mm, 0, 27.5 * mm);
        sk.InsertSketch(true);
        var skf = (Feature)doc.FeatureByPositionReverse(0);
        Feature f = null;
        foreach (bool flipStart in new[] { false, true })
        {
            foreach (bool dir in new[] { false, true })
            {
                doc.ClearSelection2(true); skf.Select2(false, 0);
                f = fm.FeatureExtrusion2(true, false, dir, 0, 0, 56.5 * mm, 0, false, false, false, false,
                                         0, 0, false, false, false, false, true, true, true, 3, 832 * mm, flipStart);
                if (f == null) continue;
                double[] c0 = (double[])((MassProperty)ext.CreateMassProperty()).CenterOfMass;
                if (Math.Abs(c0[0] - 0.86025) < 1e-6) break;
                doc.EditUndo2(1); f = null;
            }
            if (f != null) break;
        }
        f.Name = "Body";
        doc.ClearSelection2(true);
        var mp = (MassProperty)ext.CreateMassProperty();
        Console.WriteLine(string.Format("volume {0:F0} mm3 (pi*27.5^2*56.5 = {1:F0})", mp.Volume * 1e9, Math.PI * 27.5 * 27.5 * 56.5));
        mp.OverrideMass = true;
        bool ok = mp.SetOverrideMassValue(0.399, 2, null);
        mp.UserAssigned = true;
        var m2 = (MassProperty)ext.CreateMassProperty();
        double[] c = (double[])m2.CenterOfMass;
        double[] b = (double[])((PartDoc)doc).GetPartBox(true);
        Console.WriteLine(string.Format("override {0}; mass {1:F3} kg; CoM ({2:F2}, {3:F2}, {4:F2}) mm",
            ok, m2.Mass, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3));
        Console.WriteLine(string.Format("box X {0:F1}..{1:F1} Y {2:F1}..{3:F1} Z {4:F1}..{5:F1}",
            b[0]*1e3, b[3]*1e3, b[1]*1e3, b[4]*1e3, b[2]*1e3, b[5]*1e3));
        int e = 0, w = 0;
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\J6_module.SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(@"D:\Projects\rover-arm\cad\reference\J6_module_iso.bmp", 1600, 1200);
    }
}
