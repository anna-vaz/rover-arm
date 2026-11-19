// Step 6b - SOLIDWORKS Motion Analysis of the pick -> stow trajectory.
// Run on a throw-away COPY cad/asm/rover_arm_motion.SLDASM (the caller copies rover_arm.SLDASM;
// the copy is closed without saving).
//   Study "PickStow", Motion Analysis, 16.09 s, 100 frames/s, accuracy 1e-5, gravity -Y 9.81.
//   6 rotary motors, Displacement, Function = exact STEP5 expressions (cad/motion/expr_deg.txt,
//   written by motion_profiles.step5_expressions; same quintic as cad/motion/Jk.csv).
//   Each motor sits on the child link's joint cylinder, relative to the parent link.
//   MS_REVERSE=1,1,0,1,1,1 makes every motor turn the DH-positive way (found in the first run
//   from the link poses: the face normals of J1, J2, J4, J5, J6 point against the DH axes).
// Outputs (results/motion/):
//   Jk_torque_xyz.csv  motor torque [N m], X/Y/Z in the PARENT link frame (the joint-axis
//                      component is the torque; the other two must be ~0)
//   link_pose.csv      every link's transform at t = 0, 0.25 .. 16 s (kinematics check)
//   motor_readback.txt what each motor feature holds after creation
// Why expressions and not Data Points: through the API, SOLIDWORKS 2025 played one motor's
// spline on a neighbouring joint (J1 got J2's data, etc.); readback looked correct.
using System;
using System.IO;
using System.Text;
using System.Collections.Generic;
using System.Globalization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swmotionstudy;

public static class MotionStudyRun
{
    const string ASM = @"D:\Projects\rover-arm\cad\asm\";
    static string[] EXPR;
    static AssemblyDoc asm; static ModelDoc2 doc;
    static CultureInfo IC = CultureInfo.InvariantCulture;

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
    static Face2 Cyl(Component2 c, double r, int axis, double a, double b)
    {
        foreach (var kv in Faces(c))
        {
            var s = (Surface)kv.Value.GetSurface();
            if (!s.IsCylinder()) continue;
            double[] p = (double[])s.CylinderParams;
            if (Math.Abs(p[6] * 1e3 - r) > 1e-3) continue;
            if (Math.Abs(Math.Abs(p[3 + axis]) - 1) > 1e-6) continue;
            int i1 = axis == 0 ? 1 : 0, i2 = axis == 2 ? 1 : 2;
            if (Math.Abs(p[i1] * 1e3 - a) < 1e-3 && Math.Abs(p[i2] * 1e3 - b) < 1e-3)
                return (Face2)kv.Key.GetCorrespondingEntity(kv.Value);
        }
        throw new Exception("cylinder not found on " + c.Name2 + " r " + r);
    }

    public static void Run(string outDir)
    {
        string unit = System.Environment.GetEnvironmentVariable("MS_UNIT") ?? "deg";
        EXPR = File.ReadAllLines(@"D:\Projects\rover-arm\cad\motion\expr_" + unit + ".txt");
        Console.WriteLine("expressions in " + unit + "; J2: " + EXPR[1]);
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        int st = sw.LoadAddIn(@"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\cmotionsw.dll");
        Console.WriteLine("LoadAddIn(Motion) status " + st + " (0 loaded, 2 already)");
        string mdir = Path.Combine(outDir, "motion");
        Directory.CreateDirectory(mdir);
        int e = 0, w = 0;
        doc = (ModelDoc2)sw.OpenDoc6(ASM + "rover_arm_motion.SLDASM", 2, 1, "", ref e, ref w);
        if (doc == null) throw new Exception("open failed " + e);
        asm = (AssemblyDoc)doc;
        var L = new Dictionary<string, Component2>();
        foreach (object o in (object[])asm.GetComponents(true))
        {
            var c = (Component2)o; L[c.Name2.Split('-')[0] == "payload_2kg" ? "P" : c.Name2.Substring(0, 2)] = c;
        }
        Console.WriteLine("components: " + string.Join(",", L.Keys));

        var msm = (MotionStudyManager)doc.Extension.GetMotionStudyManager();
        var study = msm.CreateMotionStudy();
        study.Name = "PickStow";
        study.Activate();
        study.StudyType = 4;   // Motion Analysis
        Console.WriteLine("study type " + study.StudyType);
        study.SetDuration(16.09);
        var props = study.GetProperties(4);
        try { ((MotionStudyProperties)props).SetFrameRate(100); } catch (Exception ex) { Console.WriteLine("frame rate: " + ex.Message); }
        try
        {
            var cp = (CosmosMotionStudyProperties)props;
            cp.ErrorTolerance = 1e-5;
            cp.DeleteRedundantConstraints = true;
            Console.WriteLine("precision " + cp.ErrorTolerance + " maxstep " + cp.MaxStepSize);
        }
        catch (Exception ex) { Console.WriteLine("cosmos props: " + ex.Message); }

        // gravity -Y
        var gd = (SimulationGravityFeatureData)study.CreateDefinition(74);
        gd.Axis = 1;
        gd.Strength = 9.81;
        var gf = study.CreateFeature(gd);
        Console.WriteLine("gravity feature " + (gf == null ? "null" : "ok") + "; reverse " + gd.ReverseDirection + " strength " + gd.Strength);

        // motors
        string[] parentK = { "L0", "L1", "L2", "L3", "L4", "L5" };
        string[] childK = { "L1", "L2", "L3", "L4", "L5", "L6" };
        var cyl = new Func<Component2, Face2>[] {
            c => Cyl(c, 50, 1, 0, 0), c => Cyl(c, 50, 2, 0, 120), c => Cyl(c, 45, 2, 390, 120),
            c => Cyl(c, 35, 0, 120, 0), c => Cyl(c, 35, 2, 790, 120), c => Cyl(c, 27.5, 0, 120, 0) };
        string rev = System.Environment.GetEnvironmentVariable("MS_REVERSE") ?? "0,0,0,0,0,0";
        string[] revs = rev.Split(',');
        var motors = new object[6];
        var rb = new StringBuilder();
        string mode = System.Environment.GetEnvironmentVariable("MS_MODE") ?? "";
        Console.WriteLine("creation mode: '" + mode + "'");
        int[] order = mode.Contains("rev") ? new[] { 5, 4, 3, 2, 1, 0 } : new[] { 0, 1, 2, 3, 4, 5 };
        foreach (int j in order)
        {
            var md = (SimulationMotorFeatureData)study.CreateDefinition(78);
            if (md.MotorType != 1) throw new Exception("definition 78 is not a rotary motor: " + md.MotorType);
            var face = cyl[j](L[childK[j]]);
            md.Location = face;
            md.DirectionReference = face;
            md.RelativeComponent = L[parentK[j]];
            md.DriveType = 0;
            md.MotionType = 3;                      // Function: exact STEP5 expression (cad/motion/expr_<unit>.txt)
            md.Expression = EXPR[j];
            bool ok = md.Expression == EXPR[j];
            md.ReverseDirection = revs[j].Trim() == "1";
            var before = new HashSet<string>();
            var fl0 = study.GetMotionFeatures() as object[];
            if (fl0 != null) foreach (object o in fl0) before.Add(((Feature)o).Name);
            var mf = study.CreateFeature(md);
            Feature created = null;
            var fl1 = study.GetMotionFeatures() as object[];
            if (fl1 != null) foreach (object o in fl1) if (!before.Contains(((Feature)o).Name)) created = (Feature)o;
            if (created != null && mode.Contains("modify"))
            {
                var d2 = (SimulationMotorFeatureData)created.GetDefinition();
                d2.MotionType = 3; d2.Expression = EXPR[j]; d2.ReverseDirection = revs[j].Trim() == "1";
                Console.WriteLine("  J" + (j + 1) + " new feature " + created.Name + " re-set expression: " + created.ModifyDefinition(d2, doc, null));
            }
            motors[j] = created;
            rb.Append("J" + (j + 1) + " load " + ok + " feature " + (mf == null ? "null" : ((Feature)mf).Name) +
                      " reverse " + md.ReverseDirection + " | expression set");
            rb.AppendLine();
        }
        var feats = study.GetMotionFeatures() as object[];
        rb.AppendLine("motion features in the study: " + (feats == null ? 0 : feats.Length));
        if (feats != null) foreach (object o in feats)
            {
                var ff = o as Feature;
                rb.AppendLine("  " + (ff == null ? o.GetType().Name : ff.Name + " [" + ff.GetTypeName2() + "]"));
            }
        File.WriteAllText(Path.Combine(mdir, "motor_readback.txt"), rb.ToString());
        Console.Write(rb.ToString());

        // verify every motor feature: where it sits, what it is relative to, what it will play
        Func<object, string> Owner = ent =>
        {
            var c = ((Entity)ent).GetComponent() as Component2;
            if (c == null) return "?";
            var top = c; while (top.GetParent() != null) top = (Component2)top.GetParent();
            return top.Name2 + "/" + c.Name2;
        };
        for (int pass = 0; pass < 2; pass++)
        {
            bool allOk = true;
            foreach (object o in (object[])study.GetMotionFeatures())
            {
                var ff = (Feature)o;
                if (!ff.Name.StartsWith("RotaryMotor")) continue;
                var d = (SimulationMotorFeatureData)ff.GetDefinition();
                string loc = Owner(d.Location);
                var rc = d.RelativeComponent as Component2;
                string v1 = d.Expression;
                // which joint is it really on? -> by the child link owning the location face
                int j = Array.IndexOf(childK, loc.Substring(0, 2));
                string want = EXPR[j];
                bool good = v1 == want && d.MotionType == 3 && rc != null && rc.Name2.StartsWith(parentK[j]);
                Console.WriteLine("  pass " + pass + " " + ff.Name + ": location " + loc + ", relative " + (rc == null ? "null" : rc.Name2) +
                                  ", type " + d.MotionType + ", expr " + v1 + (good ? "  ok" : "  MISMATCH"));
                if (!good)
                {
                    allOk = false;
                    d.MotionType = 3; d.Expression = EXPR[j];
                    bool m = ff.ModifyDefinition(d, doc, null);
                    Console.WriteLine("     reloaded J" + (j + 1) + " data, ModifyDefinition " + m);
                }

                motors[j] = ff;
            }
            if (allOk) break;
        }
        var t0 = DateTime.Now;
        bool calc = study.Calculate();
        Console.WriteLine("Calculate -> " + calc + " in " + (DateTime.Now - t0).TotalSeconds.ToString("F0") + " s");

        ICosmosMotionStudyResults res = null;
        foreach (int k in new[] { 4, 16, 8, 2, 1, 0, 3, 5 })
        {
            object r0 = null;
            try { r0 = study.GetResults(k); } catch (Exception ex) { Console.WriteLine("GetResults(" + k + ") threw " + ex.Message); continue; }
            Console.WriteLine("GetResults(" + k + "): " + (r0 == null ? "null" : string.Join(",", Array.ConvertAll(r0.GetType().GetInterfaces(), x => x.Name))));
            res = r0 as ICosmosMotionStudyResults;
            if (res != null) { Console.WriteLine("  -> cosmos results with type " + k); break; }
        }
        if (res == null) throw new Exception("no cosmos results interface");
        // values via GetValues with DispatchWrapper y-axes (as in the SOLIDWORKS API example)
        Func<MotionPlotAxisFeatureData[], string, string[], bool> Values = (yax, file, cols) =>
        {
            var pd = (MotionPlotFeatureData)res.CreatePlotFeatureData();
            var xa = (MotionPlotAxisFeatureData)res.CreatePlotXAxisFeatureData();
            xa.Type = 0;
            var wr = new System.Runtime.InteropServices.DispatchWrapper[yax.Length];
            for (int k = 0; k < yax.Length; k++) wr[k] = new System.Runtime.InteropServices.DispatchWrapper(yax[k]);
            var outp = (MotionPlotFeatureOutput)res.GetValues(pd, xa, wr);
            if (outp == null) { Console.WriteLine("  GetValues null for " + file); return false; }
            double[] tx = (double[])outp.GetXAxis();
            var ycols = new List<double[]>();
            foreach (var y in yax) ycols.Add((double[])outp.GetYAxis(y));
            var sb = new StringBuilder("t_s," + string.Join(",", cols) + System.Environment.NewLine);
            for (int i = 0; i < tx.Length; i++)
            {
                sb.Append(tx[i].ToString("R", IC));
                foreach (var c in ycols) sb.Append("," + c[i].ToString("R", IC));
                sb.AppendLine();
            }
            File.WriteAllText(file, sb.ToString());
            Console.WriteLine("  " + Path.GetFileName(file) + ": " + tx.Length + " samples, t " + tx[0] + ".." + tx[tx.Length - 1]);
            // also keep a plot feature in the study for viewing in the GUI (first y-axis)
            try { res.InsertPlotFeature(pd, xa, yax[0]); } catch (Exception ex) { Console.WriteLine("  (plot feature not inserted: " + ex.Message + ")"); }
            return true;
        };
        for (int j = 0; j < 6; j++)
        {
            // all three components in the parent link frame; the one along the joint axis is used
            var yax = new MotionPlotAxisFeatureData[3];
            for (int k = 0; k < 3; k++)
            {
                yax[k] = (MotionPlotAxisFeatureData)res.CreatePlotYAxisFeatureData();
                yax[k].Type = 22;
                yax[k].Component = k;
                yax[k].Entities = new Feature[] { (Feature)motors[j] };   // typed array required (object[] -> null)
                yax[k].ReferencePart = L[parentK[j]];
            }
            Values(yax, Path.Combine(mdir, "J" + (j + 1) + "_torque_xyz.csv"), new[] { "Tx", "Ty", "Tz" });
        }
        {   // link poses in THIS session (same solve as the torques) -> link_pose.csv
            var comps = new SortedDictionary<string, Component2>();
            foreach (object o in (object[])asm.GetComponents(true)) comps[((Component2)o).Name2] = (Component2)o;
            var sbp = new StringBuilder("t_s,link,r0,r1,r2,r3,r4,r5,r6,r7,r8,tx,ty,tz" + System.Environment.NewLine);
            for (int i = 0; i <= 64; i++)
            {
                double tt = i * 0.25;
                study.SetTime(tt);
                foreach (var kv in comps)
                {
                    var a = (double[])kv.Value.Transform2.ArrayData;
                    sbp.Append(tt.ToString(IC) + "," + kv.Key);
                    for (int k = 0; k < 12; k++) sbp.Append("," + a[k].ToString("R", IC));
                    sbp.AppendLine();
                }
            }
            File.WriteAllText(Path.Combine(mdir, "link_pose.csv"), sbp.ToString());
            Console.WriteLine("link_pose.csv written (same session)");
        }
        // NOT saved: when a file with these API-created motors is reopened, SOLIDWORKS 2025
        // re-binds some motors to a neighbouring joint (seen 4 times, different joints each
        // time). Every result is therefore taken in this session; the copy is thrown away.
        sw.CloseDoc(doc.GetPathName());
        Console.WriteLine("closed without saving");
    }
}
