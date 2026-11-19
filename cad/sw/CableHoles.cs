// Retrofit: D20 cable hole through the tube-stop end wall of lug_J2, mount_J3, lug_J3
// (the harness must pass from the tube into the joint). Opens each part, cuts, verifies the
// removed volume = pi*10^2*5 at the right place, saves.
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class CableHoles
{
    const double mm = 1e-3;
    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        // part, wall X start, axis z (model Z), expected removed centroid x
        var jobs = new object[][] {
            new object[] { "lug_J2", 65.0, 80.0 }, new object[] { "mount_J3", 330.0, 80.0 },
            new object[] { "lug_J3", 445.0, 0.0 } };
        foreach (var j in jobs)
        {
            string name = (string)j[0]; double x0 = (double)j[1], zc = (double)j[2];
            string path = Path.Combine(@"D:\Projects\rover-arm\cad\parts", name + ".SLDPRT");
            int e = 0, w = 0;
            var doc = (ModelDoc2)sw.OpenDoc6(path, 1, 1, "", ref e, ref w);
            if (((PartDoc)doc).FeatureByName("CableHole") != null) { Console.WriteLine(name + ": already has CableHole"); sw.CloseDoc(doc.GetTitle()); continue; }
            var ext = doc.Extension; var fm = doc.FeatureManager; var sk = doc.SketchManager;
            doc.SetUserPreferenceToggle(10, false);
            sk.AddToDB = true;
            var m0 = (MassProperty)ext.CreateMassProperty(); double v0 = m0.Volume; double[] c0 = (double[])m0.CenterOfMass;
            ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
            sk.InsertSketch(true);
            sk.CreateCircleByRadius(-zc * mm, 120 * mm, 0, 10 * mm);
            sk.InsertSketch(true);
            var skf = (Feature)doc.FeatureByPositionReverse(0);
            bool ok = false;
            foreach (bool flipStart in new[] { false, true })
            {
                foreach (bool dir in new[] { false, true })
                {
                    doc.ClearSelection2(true); skf.Select2(false, 0);
                    var f = fm.FeatureCut4(true, false, dir, 0, 0, 5 * mm, 0, false, false, false, false, 0, 0,
                                           false, false, false, false, false, true, true, true, true, false,
                                           3, x0 * mm, flipStart, false);
                    if (f == null) continue;
                    var m1 = (MassProperty)ext.CreateMassProperty(); double[] c1 = (double[])m1.CenterOfMass;
                    double dv = m1.Volume - v0;
                    double xr = (c1[0] * m1.Volume - c0[0] * v0) / dv;
                    double zr = (c1[2] * m1.Volume - c0[2] * v0) / dv;
                    Console.WriteLine(string.Format("  {0}: removed {1:F0} mm3 at x {2:F2} z {3:F2}", name, -dv * 1e9, xr * 1e3, zr * 1e3));
                    if (Math.Abs(-dv - Math.PI * 100 * 5 * 1e-9) < 1e-9 && Math.Abs(xr * 1e3 - (x0 + 2.5)) < 0.01 && Math.Abs(zr * 1e3 - zc) < 0.01)
                    { f.Name = "CableHole"; ok = true; break; }
                    doc.EditUndo2(1);
                }
                if (ok) break;
            }
            if (!ok) { Console.WriteLine(name + ": FAILED, not saved"); sw.CloseDoc(doc.GetTitle()); continue; }
            var mp = (MassProperty)ext.CreateMassProperty();
            Console.WriteLine(string.Format("  {0}: new mass {1:F4} kg", name, mp.Mass));
            doc.Save3(1, ref e, ref w);
            Console.WriteLine("  saved err " + e + " warn " + w);
            sw.CloseDoc(doc.GetTitle());
        }
    }
}
