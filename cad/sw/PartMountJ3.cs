// Part 7: mount_J3 (L2_upper_arm), mirror of lug_J2 at the elbow (see body), 6061-T6. Built in place (assembly frame, home pose).
//   Plate  : Front Plane teardrop = R50 about (0,120) + R39 about (80,120) + external tangents;
//            holes: D50 cable bore at (0,120), window X 33..58, Y 104..136, R5 corners;
//            extruded Z 35..41 (bolts to the J2 output face at Z 35)
//   Neck   : Right Plane rectangle Y 95..145, Z 41..80, extruded X 65..95 (ties socket to plate;
//            the layout had the socket only touching the plate along a line)
//   Socket : Right Plane circle D78 at (Y 120, Z 80), extruded X 65..95
//   Bore   : Right Plane circle D70 at (Y 120, Z 80), cut X 70..95 (5 mm end wall at X 65..70
//            is the tube stop)
// REV C (step 6c stiffness fix): neck Y 84..156, 2 gussets, window filled, D20 cable hole built in.
using System;
using System.IO;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class PartMountJ3
{
    static ModelDoc2 doc; static ModelDocExtension ext; static FeatureManager fm; static SketchManager sk;
    const double mm = 1e-3;

    static Feature CloseSketch() { sk.InsertSketch(true); return (Feature)doc.FeatureByPositionReverse(0); }
    static double[] Mp()
    {
        var mp = (MassProperty)ext.CreateMassProperty();
        if (mp == null || mp.Volume <= 0) return new double[] { 0, 0, 0, 0 };
        double[] c = (double[])mp.CenterOfMass;
        return new[] { mp.Volume, c[0], c[1], c[2] };
    }
    // centroid of the material added (sign +1) or removed (-1) by the last feature
    static double[] Delta(double[] a, double[] b)
    {
        double dv = b[0] - a[0];
        return new[] { dv, (b[1] * b[0] - a[1] * a[0]) / dv, (b[2] * b[0] - a[2] * a[0]) / dv,
                       (b[3] * b[0] - a[3] * a[0]) / dv };
    }

    static Feature Extrude(Feature skf, double depth, double offset, string name, bool cut,
                           Func<double[], bool> ok)
    {
        foreach (bool flipStart in new[] { false, true })
            foreach (bool dir in new[] { false, true })
            {
                double[] a = Mp();
                doc.ClearSelection2(true);
                skf.Select2(false, 0);
                Feature f = cut
                    ? fm.FeatureCut4(true, false, dir, 0, 0, depth, 0, false, false, false, false, 0, 0,
                                     false, false, false, false, false, true, true, true, true, false,
                                     offset > 0 ? 3 : 0, offset, flipStart, false)
                    : fm.FeatureExtrusion2(true, false, dir, 0, 0, depth, 0, false, false, false, false,
                                           0, 0, false, false, false, false, true, true, true,
                                           offset > 0 ? 3 : 0, offset, flipStart);
                if (f == null) continue;
                double[] d = Delta(a, Mp());
                Console.WriteLine(string.Format("   {0} try: dV {1:F0} mm3 centroid ({2:F2}, {3:F2}, {4:F2})",
                    name, d[0] * 1e9, d[1] * 1e3, d[2] * 1e3, d[3] * 1e3));
                if (ok(d)) { f.Name = name; return f; }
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

    static double Env(string k, double d) { var v = System.Environment.GetEnvironmentVariable(k);
        return string.IsNullOrEmpty(v) ? d : double.Parse(v, System.Globalization.CultureInfo.InvariantCulture); }

    public static void Run(string outDir)
    {
        double NY0 = Env("RC_NY0", 84), NY1 = Env("RC_NY1", 156), GL = Env("RC_GL", 30), GZ = Env("RC_GZ", 66);
        bool WIN = Env("RC_WIN", 0) > 0; double SX = Env("RC_SX", 0);
        Console.WriteLine("rev C: neck Y " + NY0 + ".." + NY1 + ", gusset length " + GL + ", height " + GZ + ", window " + WIN);
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        ext = doc.Extension; fm = doc.FeatureManager; sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;

        // ---------------- Plate (teardrop): R50 about the J3 axis (390,120), R39 about (320,120)
        double R = 50, r = 39, xb = 390, xs = 320, yc = 120, d = xb - xs;
        double th = Math.Acos((R - r) / d);
        double c = Math.Cos(th), s = Math.Sin(th);
        Console.WriteLine(string.Format("tangent angle {0:F2} deg", th * 180 / Math.PI));
        ext.SelectByID2("Front Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        double[] P1u = { xb - R * c, yc + R * s }, P1l = { xb - R * c, yc - R * s };
        double[] P2u = { xs - r * c, yc + r * s }, P2l = { xs - r * c, yc - r * s };
        sk.CreateLine(P1u[0] * mm, P1u[1] * mm, 0, P2u[0] * mm, P2u[1] * mm, 0);
        sk.CreateArc(xs * mm, yc * mm, 0, P2u[0] * mm, P2u[1] * mm, 0, P2l[0] * mm, P2l[1] * mm, 0, 1);
        sk.CreateLine(P2l[0] * mm, P2l[1] * mm, 0, P1l[0] * mm, P1l[1] * mm, 0);
        sk.CreateArc(xb * mm, yc * mm, 0, P1l[0] * mm, P1l[1] * mm, 0, P1u[0] * mm, P1u[1] * mm, 0, 1);
        sk.CreateCircleByRadius(xb * mm, yc * mm, 0, 25 * mm);
        if (WIN) Rounded(340 * mm, 104 * mm, 360 * mm, 136 * mm, 5 * mm);
        var skP = CloseSketch();
        var skObj = (Sketch)skP.GetSpecificFeature2();
        Console.WriteLine("plate sketch regions " + skObj.GetSketchRegionCount());
        Extrude(skP, 6 * mm, 35 * mm, "Plate", false, q => Math.Abs(q[3] - 0.038) < 1e-5);

        // ---------------- Neck (Right Plane: sketch x = -Z, sketch y = Y), X 305..335
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCornerRectangle(-80 * mm, NY0 * mm, 0, -41 * mm, NY1 * mm, 0);
        Extrude(CloseSketch(), (30 + SX) * mm, (305 - SX) * mm, "Neck", false,
                q => Math.Abs(q[1] - (320 - SX / 2) * mm) < 1e-5 && q[3] > 0.05);

        // ---------------- Socket X 305..335
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(-80 * mm, 120 * mm, 0, 39 * mm);
        Extrude(CloseSketch(), (30 + SX) * mm, (305 - SX) * mm, "Socket", false, q => Math.Abs(q[1] - (320 - SX / 2) * mm) < 1e-4 && q[3] > 0.07);

        // ---------------- Gussets (rev C): Top Plane sketch (x = X, y = -Z), extruded 6 mm in Y
        foreach (double gy in new[] { NY0, NY1 - 6 })
        {
            double ga = 334, gb = 335 + GL;   // 1 mm into the neck
            bool made = false;
            foreach (double sz in new[] { -1.0, 1.0 })
            {
                if (made) break;
                ext.SelectByID2("Top Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
                sk.InsertSketch(true);
                sk.CreateLine(ga * mm, sz * 41 * mm, 0, gb * mm, sz * 41 * mm, 0);
                sk.CreateLine(gb * mm, sz * 41 * mm, 0, ga * mm, sz * GZ * mm, 0);
                sk.CreateLine(ga * mm, sz * GZ * mm, 0, ga * mm, sz * 41 * mm, 0);
                var gsk = CloseSketch();
                try
                {
                    double xc = (2 * ga + gb) / 3, zc = (2 * 41 + GZ) / 3;
                    Extrude(gsk, 6 * mm, gy * mm, "Gusset_Y" + gy, false,
                        q => q[0] > 0 && Math.Abs(q[2] - (gy + 3) * mm) < 2e-4 && Math.Abs(q[3] - zc * mm) < 4e-3
                             && Math.Abs(q[1] - xc * mm) < 4e-3);
                    made = true;
                }
                catch (Exception) { doc.ClearSelection2(true); gsk.Select2(false, 0); doc.EditDelete(); }
            }
            if (!made) throw new Exception("gusset failed at Y " + gy);
        }

        // ---------------- Bore: cut X 305..330 (end wall X 330..335 = tube stop)
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(-80 * mm, 120 * mm, 0, 35 * mm);
        Extrude(CloseSketch(), (25 + SX) * mm, (305 - SX) * mm, "Bore", true,
                q => q[0] < 0 && Math.Abs(q[1] - (317.5 - SX / 2) * mm) < 1e-4 && Math.Abs(q[3] - 0.080) < 1e-3);
        doc.ClearSelection2(true);

        // ---------------- D20 cable hole through the tube-stop wall X 330..335 (rev C: built in)
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(-80 * mm, 120 * mm, 0, 10 * mm);
        Extrude(CloseSketch(), 5 * mm, 330 * mm, "CableHole", true,
                q => q[0] < 0 && Math.Abs(q[1] - 0.3325) < 1e-4 && Math.Abs(q[3] - 0.080) < 1e-4);
        doc.ClearSelection2(true);

        ((PartDoc)doc).SetMaterialPropertyName2("", "SOLIDWORKS Materials", "6061-T6 (SS)");
        doc.ForceRebuild3(false);
        var mpf = (MassProperty)ext.CreateMassProperty();
        double[] cm = (double[])mpf.CenterOfMass;
        Console.WriteLine(string.Format("mass {0:F4} kg; volume {1:F0} mm3; CoM ({2:F2}, {3:F2}, {4:F2}) mm",
            mpf.Mass, mpf.Volume * 1e9, cm[0] * 1e3, cm[1] * 1e3, cm[2] * 1e3));
        var bodies = (object[])((PartDoc)doc).GetBodies2(0, true);
        Console.WriteLine("bodies: " + bodies.Length);
        double[] bx = (double[])((PartDoc)doc).GetPartBox(true);
        Console.WriteLine(string.Format("box X {0:F1}..{1:F1} Y {2:F1}..{3:F1} Z {4:F1}..{5:F1}",
            bx[0]*1e3, bx[3]*1e3, bx[1]*1e3, bx[4]*1e3, bx[2]*1e3, bx[5]*1e3));
        foreach (Face2 fc in (object[])((Body2)bodies[0]).GetFaces())
        {
            var su = (Surface)fc.GetSurface();
            if (su.IsCylinder())
            {
                double[] p = (double[])su.CylinderParams;
                Console.WriteLine(string.Format("  cyl r {0:F2} axis ({1:F0},{2:F0},{3:F0}) through ({4:F1}, {5:F1}, {6:F1})",
                    p[6]*1e3, p[3], p[4], p[5], p[0]*1e3, p[1]*1e3, p[2]*1e3));
            }
        }
        int e = 0, w = 0;
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\mount_J3.SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        string dir = @"D:\Projects\rover-arm\cad\reference";
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "mount_J3_iso.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Front", 1); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "mount_J3_front.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Right", 4); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "mount_J3_right.bmp"), 1600, 1200);
    }
}
