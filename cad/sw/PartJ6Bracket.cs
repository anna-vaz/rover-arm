// Part 16: J6_bracket (L5_tool_roll): slot plate Z 30..36 on the J5 output (R35 about (790,120) and
// (829,120)), flange X 826..832, Y 88..152, Z -30..36 carrying the AK45-36; cable holes D30 / D20
using System;
using System.IO;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class PartJ6Bracket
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

        // ---------------- Plate (Z 30..36): R35 about the J5 axis (790,120) + R35 about (829,120)
        double R = 35, xb = 790, xs = 829, yc = 120;
        ext.SelectByID2("Front Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        // equal radii -> straight tangent lines at Y 85 and Y 155 (a slot shape)
        sk.CreateLine(xb * mm, (yc + R) * mm, 0, xs * mm, (yc + R) * mm, 0);
        sk.CreateArc(xs * mm, yc * mm, 0, xs * mm, (yc + R) * mm, 0, xs * mm, (yc - R) * mm, 0, -1);
        sk.CreateLine(xs * mm, (yc - R) * mm, 0, xb * mm, (yc - R) * mm, 0);
        sk.CreateArc(xb * mm, yc * mm, 0, xb * mm, (yc - R) * mm, 0, xb * mm, (yc + R) * mm, 0, -1);
        sk.CreateCircleByRadius(xb * mm, yc * mm, 0, 15 * mm);           // J5-side cable hole D30
        Rounded(809 * mm, 108 * mm, 822 * mm, 132 * mm, 5 * mm);        // window
        var skP = CloseSketch();
        Console.WriteLine("plate sketch regions " + ((Sketch)skP.GetSpecificFeature2()).GetSketchRegionCount());
        Extrude(skP, 6 * mm, 30 * mm, "Plate", false, q => Math.Abs(q[3] - 0.033) < 1e-5);

        // ---------------- Flange X 826..832, Y 88..152, Z -30..36 (AK45 mounts on its +X face)
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCornerRectangle(-36 * mm, 88 * mm, 0, 30 * mm, 152 * mm, 0);   // sketch x = -Z
        Extrude(CloseSketch(), 6 * mm, 826 * mm, "Flange", false, q => Math.Abs(q[1] - 0.829) < 1e-5);

        // ---------------- Cable hole D20 on the J6 axis through the flange
        ext.SelectByID2("Right Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        sk.InsertSketch(true);
        sk.CreateCircleByRadius(0, 120 * mm, 0, 10 * mm);
        Extrude(CloseSketch(), 6 * mm, 826 * mm, "CableHole", true,
                q => q[0] < 0 && Math.Abs(q[1] - 0.829) < 1e-5 && Math.Abs(q[3]) < 1e-5);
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
        ext.SaveAs(@"D:\Projects\rover-arm\cad\parts\J6_bracket.SLDPRT", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        string dir = @"D:\Projects\rover-arm\cad\reference";
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "J6_bracket_iso.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Front", 1); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "J6_bracket_front.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Right", 4); doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "J6_bracket_right.bmp"), 1600, 1200);
    }
}
