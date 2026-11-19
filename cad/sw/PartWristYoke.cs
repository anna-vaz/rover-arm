// Part 14: wrist_yoke (L4_wrist): disc on the J4 output (X 720..730), web, side plate Z -36..-30
// carrying the J5 stator (J5 axis at (790,120)), cable holes D20 (disc) and D30 (plate), 6061-T6. Built in place (assembly frame, home pose).
//   Plate  : Front Plane teardrop = R50 about (0,120) + R39 about (80,120) + external tangents;
//            holes: D50 cable bore at (0,120), window X 33..58, Y 104..136, R5 corners;
//            extruded Z 35..41 (bolts to the J2 output face at Z 35)
//   Neck   : Right Plane rectangle Y 95..145, Z 41..80, extruded X 65..95 (ties socket to plate;
//            the layout had the socket only touching the plate along a line)
//   Socket : Right Plane circle D78 at (Y 120, Z 80), extruded X 65..95
//   Bore   : Right Plane circle D70 at (Y 120, Z 80), cut X 70..95 (5 mm end wall at X 65..70
//            is the tube stop)
using System;
using System.IO;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class PartWristYoke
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

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0);
        ext = doc.Extension; fm = doc.FeatureManager; sk = doc.SketchManager;
        doc.SetUserPreferenceToggle(10, false);
        sk.AddToDB = true;

        // ---------------- Disc D70, X 720..730 on the J4 axis (sketch (0,120) on the Right Plane)
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(0, 120 * mm, 0, 35 * mm);
        Extrude(CloseSketch(), 10 * mm, 720 * mm, "Disc", false, q => Math.Abs(q[1] - 0.725) < 1e-5);

        // ---------------- Side plate (teardrop): R40 about the J5 axis (790,120), R35 about (755,120)
        double R = 40, r = 35, xb = 790, xs = 755, yc = 120, d = xb - xs;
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
        sk.CreateCircleByRadius(xb * mm, yc * mm, 0, 15 * mm);          // J5 cable hole D30
        Rounded(756 * mm, 108 * mm, 770 * mm, 132 * mm, 5 * mm);       // window
        var skP = CloseSketch();
        Console.WriteLine("plate sketch regions " + ((Sketch)skP.GetSpecificFeature2()).GetSketchRegionCount());
        // plate alone would sit at centroid z = -33; it overlaps the disc, so test the bounding box instead
        Extrude(skP, 6 * mm, 30 * mm, "SidePlate", false, q =>
        {
            double[] bb = (double[])((PartDoc)doc).GetPartBox(true);
            return Math.Abs(bb[2] + 0.036) < 1e-6 && Math.Abs(bb[5] - 0.035) < 1e-6;
        });

        // ---------------- Web: Y 95..145, Z -30..-15, X 720..734 (ties plate to disc)
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCornerRectangle(15 * mm, 95 * mm, 0, 30 * mm, 145 * mm, 0);
        Extrude(CloseSketch(), 14 * mm, 720 * mm, "Web", false, q =>
        {
            double[] bb = (double[])((PartDoc)doc).GetPartBox(true);
            return Math.Abs(bb[0] - 0.720) < 1e-6 && q[3] < 0;
        });

        // ---------------- Cable hole D20 through the disc (X 720..730)
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(0, 120 * mm, 0, 10 * mm);
        Extrude(CloseSketch(), 10 * mm, 720 * mm, "CableHole", true,
                q => q[0] < 0 && Math.Abs(q[1] - 0.725) < 1e-5 && Math.Abs(q[3]) < 1e-5);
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
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\wrist_yoke.SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        string dir = @"D:\Projects\rover-arm\cad\reference";
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "wrist_yoke_iso.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Front", 1); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "wrist_yoke_front.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Right", 4); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "wrist_yoke_right.bmp"), 1600, 1200);
    }
}
