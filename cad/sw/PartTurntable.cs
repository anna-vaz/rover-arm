// Part 2: turntable (L1_shoulder), 6061-T6, rev B. Built in place (assembly frame, home pose).
//   Disc    : Top Plane, circle D100, from offset Y 45, depth 10 (Y 45..55)
//   Cheek   : Front Plane, X -50..50 from Y 55 up to an R50 arc about (0,120);
//             holes: bore D50 at (0,120) + window X -22..22, Y 63..85 with R5 corners;
//             extruded Z -41..-35
//   Gussets : two 5 mm triangular ribs at X +-30 (X 27.5..32.5 and -32.5..-27.5),
//             corners (Y55,Z-35), (Y78,Z-35), (Y55,Z-10): tie the cheek to the disc
using System;
using System.IO;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class PartTurntable
{
    static ModelDoc2 doc; static ModelDocExtension ext; static FeatureManager fm; static SketchManager sk;

    static Feature CloseSketch()
    {
        sk.InsertSketch(true);
        return (Feature)doc.FeatureByPositionReverse(0);
    }

    // extrude sketch `skf`; keep the flag variant whose result passes `ok`
    static Feature Extrude(Feature skf, double depth, double offset, string name, Func<double[], bool> ok)
    {
        foreach (bool flipStart in new[] { false, true })
            foreach (bool dir in new[] { false, true })
            {
                doc.ClearSelection2(true);
                skf.Select2(false, 0);
                var f = fm.FeatureExtrusion2(true, false, dir, 0, 0, depth, 0, false, false, false, false,
                                             0, 0, false, false, false, false, true, true, true,
                                             offset > 0 ? 3 : 0, offset, flipStart);
                if (f == null) continue;
                var mp = (MassProperty)ext.CreateMassProperty();
                double[] c = (double[])mp.CenterOfMass;
                if (ok(new[] { mp.Volume, c[0], c[1], c[2] })) { f.Name = name; return f; }
                doc.EditUndo2(1);
            }
        throw new Exception("extrusion failed: " + name);
    }

    static void Rounded(double x0, double y0, double x1, double y1, double r)
    {
        sk.CreateLine(x0 + r, y0, 0, x1 - r, y0, 0);
        sk.CreateArc(x1 - r, y0 + r, 0, x1 - r, y0, 0, x1, y0 + r, 0, 1);
        sk.CreateLine(x1, y0 + r, 0, x1, y1 - r, 0);
        sk.CreateArc(x1 - r, y1 - r, 0, x1, y1 - r, 0, x1 - r, y1, 0, 1);
        sk.CreateLine(x1 - r, y1, 0, x0 + r, y1, 0);
        sk.CreateArc(x0 + r, y1 - r, 0, x0 + r, y1, 0, x0, y1 - r, 0, 1);
        sk.CreateLine(x0, y1 - r, 0, x0, y0 + r, 0);
        sk.CreateArc(x0 + r, y0 + r, 0, x0, y0 + r, 0, x0 + r, y0, 0, 1);
    }

    static double[] Mp()
    {
        var mp = (MassProperty)ext.CreateMassProperty();
        double[] c = (double[])mp.CenterOfMass;
        return new[] { mp.Volume, c[0], c[1], c[2] };
    }

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        ext = doc.Extension; fm = doc.FeatureManager; sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;
        const double mm = 1e-3;

        // Disc D100, Y 45..55 -> CoM y 50
        ext.SelectByID2("Top Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(0, 0, 0, 50 * mm);
        Extrude(CloseSketch(), 10 * mm, 45 * mm, "Disc", v => Math.Abs(v[2] - 0.050) < 1e-6);

        // Cheek: its own centroid must be at z = -38 mm (Z -41..-35)
        double[] a = Mp();
        ext.SelectByID2("Front Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateLine(-50 * mm, 55 * mm, 0, 50 * mm, 55 * mm, 0);
        sk.CreateLine(50 * mm, 55 * mm, 0, 50 * mm, 120 * mm, 0);
        sk.CreateArc(0, 120 * mm, 0, 50 * mm, 120 * mm, 0, -50 * mm, 120 * mm, 0, 1);
        sk.CreateLine(-50 * mm, 120 * mm, 0, -50 * mm, 55 * mm, 0);
        sk.CreateCircleByRadius(0, 120 * mm, 0, 25 * mm);
        Rounded(-22 * mm, 63 * mm, 22 * mm, 85 * mm, 5 * mm);
        Extrude(CloseSketch(), 6 * mm, 35 * mm, "Cheek", v =>
        {
            double vc = v[0] - a[0];
            return Math.Abs((v[3] * v[0] - a[3] * a[0]) / vc + 0.038) < 1e-5;
        });

        // Gussets on the Right Plane (normal +X)
        foreach (int s in new[] { +1, -1 })
        {
            double[] b = Mp();
            ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
            sk.InsertSketch(true);
            // try sketch-x = -Z first (SOLIDWORKS Right-plane convention); verified below
            sk.CreateLine(35 * mm, 55 * mm, 0, 35 * mm, 78 * mm, 0);
            sk.CreateLine(35 * mm, 78 * mm, 0, 10 * mm, 55 * mm, 0);
            sk.CreateLine(10 * mm, 55 * mm, 0, 35 * mm, 55 * mm, 0);
            double xt = s * 0.030;
            Extrude(CloseSketch(), 5 * mm, 27.5 * mm, s > 0 ? "Gusset_px" : "Gusset_nx", v =>
            {
                double vg = v[0] - b[0];
                double xg = (v[1] * v[0] - b[1] * b[0]) / vg;
                double yg = (v[2] * v[0] - b[2] * b[0]) / vg;
                double zg = (v[3] * v[0] - b[3] * b[0]) / vg;
                Console.WriteLine(string.Format("   gusset try: vol {0:F0} mm3 centroid ({1:F2}, {2:F2}, {3:F2})",
                                                vg * 1e9, xg * 1e3, yg * 1e3, zg * 1e3));
                return Math.Abs(xg - xt) < 1e-5;
            });
        }
        doc.ClearSelection2(true);

        ((PartDoc)doc).SetMaterialPropertyName2("", "SOLIDWORKS Materials", "6061-T6 (SS)");
        doc.ForceRebuild3(false);
        var mpf = (MassProperty)ext.CreateMassProperty();
        double[] c = (double[])mpf.CenterOfMass;
        Console.WriteLine(string.Format("mass {0:F4} kg; volume {1:F0} mm3; CoM ({2:F2}, {3:F2}, {4:F2}) mm",
            mpf.Mass, mpf.Volume * 1e9, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3));
        var bodies = (object[])((PartDoc)doc).GetBodies2(0, true);
        Console.WriteLine("bodies: " + bodies.Length);
        var zs = new SortedSet<double>();
        foreach (Face2 fc in (object[])((Body2)bodies[0]).GetFaces())
        {
            var su = (Surface)fc.GetSurface();
            if (!su.IsPlane()) continue;
            double[] p = (double[])su.PlaneParams;
            if (Math.Abs(Math.Abs(p[2]) - 1) < 1e-9) zs.Add(Math.Round(p[5] * 1e3, 3));
        }
        Console.WriteLine("planar faces normal to Z at Z = " + string.Join(", ", zs));
        double[] bx = (double[])((PartDoc)doc).GetPartBox(true);
        Console.WriteLine(string.Format("box X {0:F1}..{1:F1} Y {2:F1}..{3:F1} Z {4:F1}..{5:F1}",
            bx[0]*1e3, bx[3]*1e3, bx[1]*1e3, bx[4]*1e3, bx[2]*1e3, bx[5]*1e3));
        int e = 0, w = 0;
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\turntable.SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        string dir = @"D:\Projects\rover-arm\cad\reference";
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "turntable_iso.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Front", 1); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "turntable_front.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Right", 4); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "turntable_right.bmp"), 1600, 1200);
    }
}
