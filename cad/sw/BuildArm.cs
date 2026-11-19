// Top assembly rover_arm.SLDASM: insert L0..L6 + payload_2kg at the home pose, fix L0,
// float the rest, add 6 Hinge mates (concentric cylinder + coincident face per joint), Lock the
// payload to the gripper, add HOME_Jk plane mates (coincident, used to snap back to q = 0).
// Checks: every mate created without error; with HOME on all links fully defined; with HOME
// suppressed every moving link under-defined (free to rotate); interference at home; mass.
using System;
using System.IO;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class BuildArm
{
    const string ASM = @"D:\Projects\rover-arm\cad\asm\";
    const string PARTS = @"D:\Projects\rover-arm\cad\parts\";
    static AssemblyDoc asm; static ModelDoc2 doc;

    // leaf (part) components under c, paired with their part-level faces
    static IEnumerable<KeyValuePair<Component2, Face2>> Faces(Component2 c)
    {
        var ch = c.GetChildren() as object[];
        if (ch != null && ch.Length > 0)
        {
            foreach (object k in ch) foreach (var kv in Faces((Component2)k)) yield return kv;
            yield break;
        }
        var pd = c.GetModelDoc2() as PartDoc;
        if (pd == null) yield break;
        foreach (object b in (object[])pd.GetBodies2(0, true))
            foreach (object f in (object[])((Body2)b).GetFaces())
                yield return new KeyValuePair<Component2, Face2>(c, (Face2)f);
    }
    static Face2 InContext(KeyValuePair<Component2, Face2> kv)
    {
        var f = kv.Key.GetCorrespondingEntity(kv.Value) as Face2;
        if (f == null) throw new Exception("no assembly-context face on " + kv.Key.Name2);
        return f;
    }

    // part-level geometry == assembly geometry here (every transform is identity at home)
    static Face2 Cyl(Component2 c, double r, int axis, double a, double b)
    {   // axis 0=X 1=Y 2=Z; (a, b) = the axis position in the other two coordinates (mm, X/Y/Z order)
        foreach (var kv in Faces(c))
        {
            var s = (Surface)kv.Value.GetSurface();
            if (!s.IsCylinder()) continue;
            double[] p = (double[])s.CylinderParams;
            if (Math.Abs(p[6] * 1e3 - r) > 1e-3) continue;
            if (Math.Abs(Math.Abs(p[3 + axis]) - 1) > 1e-6) continue;
            int i1 = axis == 0 ? 1 : 0, i2 = axis == 2 ? 1 : 2;
            if (Math.Abs(p[i1] * 1e3 - a) < 1e-3 && Math.Abs(p[i2] * 1e3 - b) < 1e-3)
            {
                Console.WriteLine("   cyl r" + r + " on " + kv.Key.Name2);
                return InContext(kv);
            }
        }
        throw new Exception("cylinder not found on " + c.Name2 + " r " + r);
    }
    static Face2 Plane(Component2 c, int axis, double v)
    {
        KeyValuePair<Component2, Face2> best = new KeyValuePair<Component2, Face2>(); double area = 0;
        foreach (var kv in Faces(c))
        {
            var s = (Surface)kv.Value.GetSurface();
            if (!s.IsPlane()) continue;
            double[] p = (double[])s.PlaneParams;
            if (Math.Abs(Math.Abs(p[axis]) - 1) > 1e-6 || Math.Abs(p[3 + axis] * 1e3 - v) > 1e-3) continue;
            if (kv.Value.GetArea() > area) { area = kv.Value.GetArea(); best = kv; }
        }
        if (best.Key == null) throw new Exception("plane not found on " + c.Name2 + " axis " + axis + " at " + v);
        Console.WriteLine("   face " + "XYZ"[axis] + "=" + v + " on " + best.Key.Name2);
        return InContext(best);
    }

    static Feature LastMate()
    {
        var f = (Feature)asm.FeatureByName("Mates");
        Feature last = null;
        var s = (Feature)f.GetFirstSubFeature();
        while (s != null) { last = s; s = (Feature)s.GetNextSubFeature(); }
        return last;
    }

    static int hingeMode = -1;   // which method works, found on the first joint

    static Feature MakeHinge(string name, Face2 c1, Face2 c2, Face2 p1, Face2 p2)
    {
        var sm = (SelectionMgr)doc.SelectionManager;
        Func<int, bool> sel = mark =>
        {
            doc.ClearSelection2(true);
            var d1 = sm.CreateSelectData(); d1.Mark = mark == 0 ? 0 : 1;
            var d2 = sm.CreateSelectData(); d2.Mark = mark == 0 ? 0 : 2;
            return ((Entity)c1).Select4(true, d1) & ((Entity)c2).Select4(true, d1) &
                   ((Entity)p1).Select4(true, d2) & ((Entity)p2).Select4(true, d2);
        };
        int err = 0;
        // method A: AddMate5(hinge) with marks 1 (concentric) / 2 (coincident)
        if (hingeMode < 0 || hingeMode == 0)
        {
            sel(1);
            var m = asm.AddMate5(22, 2, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out err);
            Console.WriteLine("   " + name + " A: AddMate5 hinge -> " + (m == null ? "null" : "ok") + " err " + err);
            if (m != null && err == 1) { hingeMode = 0; var f = LastMate(); f.Name = name; return f; }
        }
        // method B: CreateMate with the entities pre-selected
        if (hingeMode < 0 || hingeMode == 1)
        {
            sel(1);
            var md = (HingeMateFeatureData)asm.CreateMateData(22);
            md.set_EntitiesToMate(0, new object[] { c1, c2 });
            md.set_EntitiesToMate(1, new object[] { p1, p2 });
            md.MateAlignment = 2;
            var f = (Feature)asm.CreateMate(md);
            Console.WriteLine("   " + name + " B: CreateMate(selected) -> " + (f == null ? "null" : "ok"));
            if (f != null) { hingeMode = 1; f.Name = name; return f; }
        }
        // method C: concentric + coincident pair (kinematically identical revolute joint)
        hingeMode = 2;
        doc.ClearSelection2(true);
        ((Entity)c1).Select4(true, null); ((Entity)c2).Select4(true, null);
        asm.AddMate5(1, 2, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out err);
        if (err != 1) throw new Exception(name + " concentric err " + err);
        LastMate().Name = name + "_concentric";
        doc.ClearSelection2(true);
        ((Entity)p1).Select4(true, null); ((Entity)p2).Select4(true, null);
        asm.AddMate5(0, 2, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out err);
        if (err != 1) throw new Exception(name + " coincident err " + err);
        var fc = LastMate(); fc.Name = name + "_coincident";
        Console.WriteLine("   " + name + " C: concentric + coincident ok");
        return fc;
    }

    static string Status(Component2 c)
    {
        // swConstrainedStatus_e: 1 under, 2 fully, 3 over (via Name2 suffix is not reliable; use API)
        return c.GetConstrainedStatus().ToString();
    }

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        int e = 0, w = 0;
        string[] names = { "L0_base", "L1_shoulder", "L2_upper_arm", "L3_forearm", "L4_wrist",
                           "L5_tool_roll", "L6_gripper" };
        foreach (var n in names) sw.OpenDoc6(ASM + n + ".SLDASM", 2, 1, "", ref e, ref w);
        sw.OpenDoc6(PARTS + "payload_2kg.SLDPRT", 1, 1, "", ref e, ref w);
        doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(9), 0, 0, 0);
        asm = (AssemblyDoc)doc;
        var mu = (MathUtility)sw.GetMathUtility();
        var ident = (MathTransform)mu.CreateTransform(new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 });
        var L = new Component2[8];
        for (int i = 0; i < 7; i++)
        {
            L[i] = (Component2)asm.AddComponent5(ASM + names[i] + ".SLDASM", 0, "", false, "", 0, 0, 0);
            L[i].Transform2 = ident;
        }
        L[7] = (Component2)asm.AddComponent5(PARTS + "payload_2kg.SLDPRT", 0, "", false, "", 0, 0, 0);
        L[7].Transform2 = ident;
        doc.ClearSelection2(true);
        L[0].Select4(false, null, false); asm.FixComponent();
        for (int i = 1; i < 8; i++) { doc.ClearSelection2(true); L[i].Select4(false, null, false); asm.UnfixComponent(); }
        // set the link sub-assemblies to rigid (default) - report
        for (int i = 0; i < 7; i++) Console.WriteLine(L[i].Name2 + " fixed " + L[i].IsFixed() + " solving " + L[i].Solving);

        // ---- 6 hinges: (parent cylinder, child cylinder, parent face, child face)
        var mates = new List<Feature>();
        mates.Add(MakeHinge("J1", Cyl(L[0], 44, 1, 0, 0), Cyl(L[1], 50, 1, 0, 0), Plane(L[0], 1, 45), Plane(L[1], 1, 45)));
        mates.Add(MakeHinge("J2", Cyl(L[1], 50, 2, 0, 120), Cyl(L[2], 50, 2, 0, 120), Plane(L[1], 2, 35), Plane(L[2], 2, 35)));
        mates.Add(MakeHinge("J3", Cyl(L[2], 45, 2, 390, 120), Cyl(L[3], 45, 2, 390, 120), Plane(L[2], 2, -35), Plane(L[3], 2, -35)));
        mates.Add(MakeHinge("J4", Cyl(L[3], 35, 0, 120, 0), Cyl(L[4], 35, 0, 120, 0), Plane(L[3], 0, 720), Plane(L[4], 0, 720)));
        mates.Add(MakeHinge("J5", Cyl(L[4], 35, 2, 790, 120), Cyl(L[5], 35, 2, 790, 120), Plane(L[4], 2, 30), Plane(L[5], 2, 30)));
        mates.Add(MakeHinge("J6", Cyl(L[5], 27.5, 0, 120, 0), Cyl(L[6], 27.5, 0, 120, 0), Plane(L[5], 0, 888.5), Plane(L[6], 0, 888.5)));
        // ---- payload locked to the gripper
        int er = 0;
        doc.ClearSelection2(true);
        L[6].Select4(true, null, false); L[7].Select4(true, null, false);
        asm.AddMate5(16, 0, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out er);
        if (er != 1) throw new Exception("lock err " + er);
        var lf = LastMate(); lf.Name = "Payload_lock";
        // ---- HOME: coincident reference planes of consecutive links (plane NOT normal to the joint axis)
        string[] homePlane = { "Front Plane", "Top Plane", "Top Plane", "Top Plane", "Top Plane", "Top Plane" };
        var home = new List<Feature>();
        for (int j = 0; j < 6; j++)
        {
            var pa = L[j].FeatureByName(homePlane[j]); var ch = L[j + 1].FeatureByName(homePlane[j]);
            doc.ClearSelection2(true);
            pa.Select2(true, 0); ch.Select2(true, 0);
            asm.AddMate5(0, 2, false, 0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out er);
            if (er != 1) throw new Exception("home mate err " + er + " J" + (j + 1));
            var hf = LastMate();
            hf.Name = "HOME_J" + (j + 1);
            home.Add(hf);
        }
        doc.ForceRebuild3(false);
        // ---- checks
        Console.WriteLine("mate errors (0 = ok):");
        foreach (var f in mates) { bool wrn; Console.WriteLine("  " + f.Name + " [" + f.GetTypeName2() + "] err " + f.GetErrorCode2(out wrn) + " warn " + wrn); }
        foreach (var f in home) { bool wrn; Console.WriteLine("  " + f.Name + " err " + f.GetErrorCode2(out wrn) + " warn " + wrn); }
        Console.Write("HOME on  -> constrained status (3 = fully):");
        for (int i = 1; i < 8; i++) Console.Write(" " + L[i].Name2 + "=" + Status(L[i]));
        Console.WriteLine();
        // suppress HOME, check freedom
        doc.ClearSelection2(true);
        foreach (var f in home) f.Select2(true, 0);
        doc.EditSuppress2();
        doc.ForceRebuild3(false);
        Console.Write("HOME off -> constrained status (2 = under):");
        for (int i = 1; i < 8; i++) Console.Write(" " + L[i].Name2 + "=" + Status(L[i]));
        Console.WriteLine();
        bool still = true;
        for (int i = 0; i < 8; i++)
        {
            double[] t = (double[])((MathTransform)L[i].Transform2).ArrayData;
            double d = Math.Abs(t[0] - 1) + Math.Abs(t[4] - 1) + Math.Abs(t[8] - 1) + Math.Abs(t[9]) + Math.Abs(t[10]) + Math.Abs(t[11]);
            if (d > 1e-9) { still = false; Console.WriteLine("  moved: " + L[i].Name2 + " " + d); }
        }
        Console.WriteLine("all components still at home after mating: " + still);
        var mp = (MassProperty)doc.Extension.CreateMassProperty();
        double[] cm = (double[])mp.CenterOfMass;
        Console.WriteLine(string.Format("assembly mass {0:F4} kg (incl. 2 kg payload); CoM ({1:F1}, {2:F1}, {3:F1}) mm",
            mp.Mass, cm[0] * 1e3, cm[1] * 1e3, cm[2] * 1e3));
        var idm = asm.InterferenceDetectionManager;
        idm.TreatCoincidenceAsInterference = false;
        object[] ints = (object[])idm.GetInterferences();
        Console.Write("interferences at home: " + (ints == null ? 0 : ints.Length));
        if (ints != null) foreach (object oi in ints)
            {
                var itf = (IInterference)oi; var nm = new List<string>();
                foreach (object cc in (object[])itf.Components) nm.Add(((Component2)cc).Name2);
                Console.Write("  [" + string.Join(" x ", nm) + " " + (itf.Volume * 1e9).ToString("F0") + " mm3]");
            }
        Console.WriteLine();
        idm.Done();
        doc.Extension.SaveAs(ASM + "rover_arm.SLDASM", 0, 1, null, ref e, ref w);
        Console.WriteLine("saved err " + e + " warn " + w);
        doc.SetUserPreferenceToggle(196, false);
        string R = @"D:\Projects\rover-arm\cad\reference\";
        doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2(); doc.SaveBMP(R + "rover_arm_iso.bmp", 1800, 1100);
        doc.ShowNamedView2("*Front", 1); doc.ViewZoomtofit2(); doc.SaveBMP(R + "rover_arm_front.bmp", 1800, 1100);
        doc.ShowNamedView2("*Top", 5); doc.ViewZoomtofit2(); doc.SaveBMP(R + "rover_arm_top.bmp", 1800, 1100);
        doc.ShowNamedView2("*Trimetric", 8); doc.ViewZoomtofit2(); doc.SaveBMP(R + "rover_arm_tri.bmp", 1800, 1100);
    }
}
