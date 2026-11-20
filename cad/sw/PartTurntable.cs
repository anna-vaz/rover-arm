// Part 2: turntable (L1_shoulder), 6061-T6, rev B. Built in place (assembly frame, home pose).
//   Disc    : Top Plane, circle D100, from offset Y 45, depth 10 (Y 45..55)
//   Cheek   : Front Plane, X -50..50 from Y 55 up to an R50 arc about (0,120);
//             holes: bore D50 at (0,120) + window X -22..22, Y 63..85 with R5 corners;
//             extruded Z -41..-35
//   Gussets : two 5 mm triangular ribs at X +-30 (X 27.5..32.5 and -32.5..-27.5),
//             corners (Y55,Z-35), (Y78,Z-35), (Y55,Z-10): tie the cheek to the disc
// REV C (step 6d): base tab under the full cheek root, +Z segment trimmed, centre hole, gussets moved out (env TT_*; TT_REVB=1 rebuilds rev B).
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

    static double Env(string k, double d) { var v = System.Environment.GetEnvironmentVariable(k);
        return string.IsNullOrEmpty(v) ? d : double.Parse(v, System.Globalization.CultureInfo.InvariantCulture); }

    // rectangle X x0..x1, Z z0..z1 on the Top Plane, extruded/cut through the disc (Y 45..55).
    // The Top-plane sketch y axis is +-Z: both signs are tried; `ok` tests the centroid of the
    // material added (cut=false) or removed (cut=true) [mm].
    static void TopRect(double x0, double x1, double z0, double z1, bool cut, string name, Func<double[], bool> ok)
    {
        const double mm = 1e-3;
        foreach (double sz in new[] { -1.0, 1.0 })
            foreach (bool flipStart in new[] { false, true })
                foreach (bool dir in new[] { false, true })
                {
                    double[] a = Mp();
                    ext.SelectByID2("Top Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
                    sk.InsertSketch(true);
                    sk.CreateCornerRectangle(x0 * mm, sz * z0 * mm, 0, x1 * mm, sz * z1 * mm, 0);
                    var skf = CloseSketch();
                    doc.ClearSelection2(true); skf.Select2(false, 0);
                    Feature f = cut
                        ? fm.FeatureCut4(true, false, dir, 0, 0, 10 * mm, 0, false, false, false, false, 0, 0,
                                         false, false, false, false, false, true, true, true, true, false, 3, 45 * mm, flipStart, false)
                        : fm.FeatureExtrusion2(true, false, dir, 0, 0, 10 * mm, 0, false, false, false, false,
                                               0, 0, false, false, false, false, true, true, true, 3, 45 * mm, flipStart);
                    if (f != null)
                    {
                        double[] b = Mp(); double dv = b[0] - a[0];
                        double[] c = { dv * 1e9, (b[1] * b[0] - a[1] * a[0]) / dv * 1e3, (b[2] * b[0] - a[2] * a[0]) / dv * 1e3,
                                       (b[3] * b[0] - a[3] * a[0]) / dv * 1e3 };
                        Console.WriteLine(string.Format("   {0} try: dV {1:F0} mm3 centroid ({2:F2}, {3:F2}, {4:F2})", name, c[0], c[1], c[2], c[3]));
                        if (Math.Abs(dv) > 1e-12 && (cut ? dv < 0 : dv > 0) && Math.Abs(c[2] - 50) < 0.01 && ok(c)) { f.Name = name; return; }
                        doc.EditUndo2(1);
                    }
                    doc.ClearSelection2(true); skf.Select2(false, 0); doc.EditDelete();
                }
        throw new Exception("TopRect failed: " + name);
    }

    public static void Run(string outDir)
    {
        // rev C parameters (step 6d): disc trimmed at Z = +ZT (dead weight; frees lug_J2 at J2 < -32 deg),
        // centre hole D HOLE (inside the J1 clamp ring), base tab X -50..50, Z -41..TABZ under the
        // whole cheek root, gussets at X = +-GX, GH high on the cheek, reaching Z = GZE on the base
        double ZT = Env("TT_ZT", 25), HOLE = Env("TT_HOLE", 36), TABZ = Env("TT_TABZ", -15);
        double GX = Env("TT_GX", 42), GH = Env("TT_GH", 85), GZE = Env("TT_GZE", -5);
        bool REVB = Env("TT_REVB", 0) > 0;
        Console.WriteLine(REVB ? "turntable rev B geometry" : string.Format("turntable rev C: trim Z>{0}, hole D{1}, tab to Z {2}, gussets X+-{3} H{4} to Z {5}", ZT, HOLE, TABZ, GX, GH, GZE));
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
        if (!REVB)
        {
            TopRect(-50, 50, -41, TABZ, false, "BaseTab", q => q[3] < TABZ && Math.Abs(q[1]) < 0.01);
            TopRect(-50, 50, ZT, 50, true, "TrimPlusZ", q => q[3] > ZT && Math.Abs(q[1]) < 0.01);
            ext.SelectByID2("Top Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
            sk.InsertSketch(true);
            sk.CreateCircleByRadius(0, 0, 0, HOLE / 2 * mm);
            var hs = CloseSketch();
            bool hok = false;
            foreach (bool flipStart in new[] { false, true })
                foreach (bool hdir in new[] { false, true })
                {
                    if (hok) break;
                    double v0 = Mp()[0];
                    doc.ClearSelection2(true); hs.Select2(false, 0);
                    var f = fm.FeatureCut4(true, false, hdir, 0, 0, 10 * mm, 0, false, false, false, false, 0, 0,
                                           false, false, false, false, false, true, true, true, true, false, 3, 45 * mm, flipStart, false);
                    if (f == null) continue;
                    double dv = (Mp()[0] - v0) * 1e9, hand = -Math.PI * HOLE * HOLE / 4 * 10;
                    Console.WriteLine(string.Format("   CentreHole try: dV {0:F0} (hand {1:F0}) mm3", dv, hand));
                    if (Math.Abs(dv - hand) < 1) { f.Name = "CentreHole"; hok = true; } else doc.EditUndo2(1);
                }
            if (!hok) throw new Exception("centre hole failed");
        }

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
        double GX2 = Env("TT_GX2", 0), GH2 = Env("TT_GH2", 75);
        var gsets = new List<double[]> { new double[] { +1, GX, GH }, new double[] { -1, GX, GH } };
        if (GX2 > 0 && !REVB) { gsets.Add(new double[] { +1, GX2, GH2 }); gsets.Add(new double[] { -1, GX2, GH2 }); }
        foreach (var gs in gsets)
        {
            int s = (int)gs[0];
            double[] b = Mp();
            ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
            sk.InsertSketch(true);
            // try sketch-x = -Z first (SOLIDWORKS Right-plane convention); verified below
            double gh = REVB ? 78 : gs[2], gz = REVB ? -10 : GZE, gx = REVB ? 30 : gs[1];
            sk.CreateLine(35 * mm, 55 * mm, 0, 35 * mm, gh * mm, 0);
            sk.CreateLine(35 * mm, gh * mm, 0, -gz * mm, 55 * mm, 0);
            sk.CreateLine(-gz * mm, 55 * mm, 0, 35 * mm, 55 * mm, 0);
            double xt = s * gx * mm;
            Extrude(CloseSketch(), 5 * mm, (gx - 2.5) * mm, (s > 0 ? "Gusset_px" : "Gusset_nx") + gx, v =>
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
