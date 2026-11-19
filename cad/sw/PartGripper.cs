// Parts 18 + 19: gripper envelope (L6) and payload_2kg (Motion Study only). Built in place.
//   gripper : adapter disc D55 X 888.5..892.5 on the tool axis; palm X 892.5..940, Y 80..160, Z -40..40;
//             fingers X 940..980, Z -10..10 at Y 150..165 and Y 75..90. Override 0.800 kg.
//   payload : block X 940..1000, Y 90..150, Z -30..30 between the fingers. Override 2.000 kg.
// Every feature is sketched on the Right Plane (sketch x = -Z, sketch y = Y) and extruded along +X
// From: Offset x0; each is verified by the centroid of the material it adds.
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class PartGripper
{
    const double mm = 1e-3;
    static ModelDoc2 doc; static ModelDocExtension ext; static FeatureManager fm; static SketchManager sk;

    static double[] Mp()
    {
        var mp = (MassProperty)ext.CreateMassProperty();
        if (mp == null || mp.Volume <= 0) return new double[] { 0, 0, 0, 0 };
        double[] c = (double[])mp.CenterOfMass;
        return new[] { mp.Volume, c[0], c[1], c[2] };
    }

    static void Add(string name, double x0, double x1, double[] cen, Action draw)
    {
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        draw();
        sk.InsertSketch(true);
        var skf = (Feature)doc.FeatureByPositionReverse(0);
        foreach (bool flipStart in new[] { false, true })
            foreach (bool dir in new[] { false, true })
            {
                double[] a = Mp();
                doc.ClearSelection2(true); skf.Select2(false, 0);
                var f = fm.FeatureExtrusion2(true, false, dir, 0, 0, (x1 - x0) * mm, 0, false, false, false, false,
                                             0, 0, false, false, false, false, true, true, true, 3, x0 * mm, flipStart);
                if (f == null) continue;
                double[] b = Mp(); double dv = b[0] - a[0];
                double[] c = { (b[1] * b[0] - a[1] * a[0]) / dv, (b[2] * b[0] - a[2] * a[0]) / dv,
                               (b[3] * b[0] - a[3] * a[0]) / dv };
                Console.WriteLine(string.Format("   {0}: dV {1:F0} mm3 centroid ({2:F2}, {3:F2}, {4:F2})",
                    name, dv * 1e9, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3));
                if (Math.Abs(c[0] * 1e3 - cen[0]) < 0.01 && Math.Abs(c[1] * 1e3 - cen[1]) < 0.01 &&
                    Math.Abs(c[2] * 1e3 - cen[2]) < 0.01) { f.Name = name; return; }
                doc.EditUndo2(1);
            }
        throw new Exception("feature failed: " + name);
    }

    static Action Rect(double y0, double y1, double z0, double z1)
    {
        return () => sk.CreateCornerRectangle(-z1 * mm, y0 * mm, 0, -z0 * mm, y1 * mm, 0);
    }

    static void Finish(double massKg, string part, string tag)
    {
        doc.ClearSelection2(true);
        var mp = (MassProperty)ext.CreateMassProperty();
        double v = mp.Volume;
        mp.OverrideMass = true;
        bool ok = mp.SetOverrideMassValue(massKg, 2, null);
        mp.UserAssigned = true;
        var m2 = (MassProperty)ext.CreateMassProperty();
        double[] c = (double[])m2.CenterOfMass;
        double[] b = (double[])((PartDoc)doc).GetPartBox(true);
        Console.WriteLine(string.Format("{0}: volume {1:F0} mm3; override {2} -> {3:F3} kg; CoM ({4:F2}, {5:F2}, {6:F2}); bodies {7}",
            tag, v * 1e9, ok, m2.Mass, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3,
            ((object[])((PartDoc)doc).GetBodies2(0, true)).Length));
        Console.WriteLine(string.Format("   box X {0:F1}..{1:F1} Y {2:F1}..{3:F1} Z {4:F1}..{5:F1}",
            b[0]*1e3, b[3]*1e3, b[1]*1e3, b[4]*1e3, b[2]*1e3, b[5]*1e3));
        int e = 0, w = 0;
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\" + part + ".SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("   saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(@"D:\Projects\rover-arm\cad\reference\" + part + "_iso.bmp", 1600, 1200);
    }

    static void NewPart(SldWorks sw)
    {
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        ext = doc.Extension; fm = doc.FeatureManager; sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
    }

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;

        NewPart(sw);
        Add("Adapter", 888.5, 892.5, new[] { 890.5, 120, 0 },
            () => sk.CreateCircleByRadius(0, 120 * mm, 0, 27.5 * mm));
        Add("Palm", 892.5, 940, new[] { 916.25, 120, 0 }, Rect(80, 160, -40, 40));
        Add("FingerUpper", 940, 980, new[] { 960.0, 157.5, 0 }, Rect(150, 165, -10, 10));
        Add("FingerLower", 940, 980, new[] { 960.0, 82.5, 0 }, Rect(75, 90, -10, 10));
        Console.WriteLine(string.Format("   hand volume: {0:F0} mm3",
            Math.PI * 27.5 * 27.5 * 4 + 47.5 * 80 * 80 + 2 * 40 * 15 * 20));
        Finish(0.800, "gripper", "gripper");

        NewPart(sw);
        Add("Block", 940, 1000, new[] { 970.0, 120, 0 }, Rect(90, 150, -30, 30));
        Finish(2.000, "payload_2kg", "payload_2kg");
    }
}
