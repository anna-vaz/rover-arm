// Step 6c - static FEA of one arm link (SOLIDWORKS Simulation), one solve per SOLIDWORKS session.
// Env:  FEA_LINK = L2 | L3 | L4      FEA_H = global element size mm (default 4)
//       FEA_FIX  = face (default: the whole face bolted to the proximal joint output)
//                | bore (only the cable bore of that plate: softer, conservative bracket)
// Model: cad/fea/<link>_fea.SLDASM = a file copy of cad/asm/<link>.SLDASM (made by the caller);
// the envelope parts (drive modules, harness) are suppressed in it because Simulation ignores
// mass overrides; their weight + everything beyond the link come in as remote loads from
// results/step6c_fea_loads.txt (written by step6c_fea_setup.py). Structure: 6061-T6 from the parts.
// Contacts global bonded, gravity -Y 9.81, standard mesher, high quality (quadratic) elements.
// Output: results/fea/<tag>_*.csv (+ .txt log, BMP plots); the post-processing and all checks are
// in step6c_fea.py.
using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.cosworks;

public static class FeaLink
{
    static TextWriter log;
    static CultureInfo IC = CultureInfo.InvariantCulture;
    static void P(string s) { Console.WriteLine(s); if (log != null) { log.WriteLine(s); log.Flush(); } }
    static double[] ToD(object o) { return ((Array)o).Cast<object>().Select(x => Convert.ToDouble(x)).ToArray(); }
    static string F(double v) { return v.ToString("R", IC); }

    static Dictionary<string, Component2> comps = new Dictionary<string, Component2>();

    static IEnumerable<Face2> FacesOf(string comp)
    {
        var c = comps[comp];
        foreach (Body2 b in (object[])c.GetBodies2(0))
            foreach (Face2 f in (object[])b.GetFaces()) yield return f;
    }
    // planar faces lying in coordinate[axis] = v (m), optional extra box filter
    static object[] Plane(string comp, int axis, double v, Func<double[], bool> keep = null)
    {
        var r = new List<object>();
        foreach (var f in FacesOf(comp))
        {
            if (!((Surface)f.GetSurface()).IsPlane()) continue;
            double[] bx = (double[])f.GetBox();
            if (Math.Abs(bx[axis] - v) < 1e-7 && Math.Abs(bx[axis + 3] - v) < 1e-7 && (keep == null || keep(bx))) r.Add(f);
        }
        return r.ToArray();
    }
    // cylindrical faces of radius r (m) with axis along `axis` through (a, b) = the other two coords
    static object[] Cyl(string comp, double rad, int axis, double a, double b)
    {
        var r = new List<object>();
        int i1 = axis == 0 ? 1 : 0, i2 = axis == 2 ? 1 : 2;
        foreach (var f in FacesOf(comp))
        {
            var s = (Surface)f.GetSurface();
            if (!s.IsCylinder()) continue;
            double[] p = (double[])s.CylinderParams;
            if (Math.Abs(p[6] - rad) > 1e-6 || Math.Abs(Math.Abs(p[3 + axis]) - 1) > 1e-6) continue;
            if (Math.Abs(p[i1] - a) < 1e-6 && Math.Abs(p[i2] - b) < 1e-6) r.Add(f);
        }
        return r.ToArray();
    }
    static double Area(object[] faces) { return faces.Sum(f => ((Face2)f).GetArea()) * 1e6; }

    public static void Run(string outDir)
    {
        string link = System.Environment.GetEnvironmentVariable("FEA_LINK") ?? "L2";
        double h = double.Parse(System.Environment.GetEnvironmentVariable("FEA_H") ?? "4", IC);
        string fix = System.Environment.GetEnvironmentVariable("FEA_FIX") ?? "face";
        string tag = link + "_" + fix + "_h" + h.ToString(IC);
        string feaDir = Path.Combine(outDir, "fea");
        Directory.CreateDirectory(feaDir);
        log = new StreamWriter(Path.Combine(feaDir, tag + "_log.txt"));
        P("FEA " + tag + "  " + DateTime.Now);

        // ---- loads from the Python setup
        var loads = File.ReadAllLines(Path.Combine(outDir, "step6c_fea_loads.txt"))
            .Select(l => l.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
            .Where(t => t.Length == 11 && t[0] == link)
            .ToDictionary(t => t[1], t => t.Skip(2).Select(x => double.Parse(x, IC)).ToArray());
        P("loads: " + string.Join(" | ", loads.Select(kv => kv.Key + " " + string.Join(",", kv.Value.Select(F)))));

        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        int e = 0, w = 0;
        string asmPath = @"D:\Projects\rover-arm\cad\fea\" + link + "_fea.SLDASM";
        var doc = (ModelDoc2)sw.OpenDoc6(asmPath, 2, 1, "", ref e, ref w);
        if (doc == null) throw new Exception("open failed " + e + " " + asmPath);
        var asm = (AssemblyDoc)doc;
        foreach (Component2 c in (object[])asm.GetComponents(true))
            comps[c.Name2.Substring(0, c.Name2.LastIndexOf('-'))] = c;
        P("components: " + string.Join(", ", comps.Keys));

        // ---- suppress the envelopes (Simulation would use density, not the override)
        string[] env = { "J2_module", "J3_module", "J4_module", "J5_module", "harness_upper", "harness_fore" };
        foreach (var n in env.Where(n => comps.ContainsKey(n)))
        {
            comps[n].SetSuppression2(0);
            P("  suppressed " + n + " -> state " + comps[n].GetSuppression2());
        }
        double mFlange = 0;
        if (fix == "flange" || link == "L1")
        {   // steel stand-ins (cad/fea/*.SLDPRT, built in place by FeaFlange.cs / FeaFlange2.cs)
            var fl = link == "L1" ? new[] { new[] { "flange", "flange_J1" }, new[] { "flange2s", "flange_J2s" } }
                                  : new[] { new[] { "flange", link == "L2" ? "flange_J2" : "flange_J3" } };
            var mu = (MathUtility)sw.GetMathUtility();
            foreach (var kf in fl)
            {
                string fp = @"D:\Projects\rover-arm\cad\fea\" + kf[1] + ".SLDPRT";
                int fe = 0, fw = 0;
                sw.OpenDoc6(fp, 1, 1, "", ref fe, ref fw);
                sw.ActivateDoc3(doc.GetTitle(), false, 0, ref fe);
                var fc = (Component2)asm.AddComponent5(fp, 0, "", false, "", 0, 0, 0);
                fc.Transform2 = (MathTransform)mu.CreateTransform(new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 });
                comps[kf[0]] = fc;
                double mf = ((MassProperty)((ModelDoc2)fc.GetModelDoc2()).Extension.CreateMassProperty()).Mass;
                mFlange += mf;
                P("inserted " + Path.GetFileName(fp) + ", mass " + mf.ToString("F4", IC) + " kg");
            }
            File.WriteAllText(Path.Combine(feaDir, tag + "_extra.txt"), "flange_mass_kg " + mFlange.ToString("R", IC) + "\n");
        }
        double mStruct = ((MassProperty)doc.Extension.CreateMassProperty()).Mass;
        P("structure mass (unsuppressed parts) " + mStruct.ToString("F4", IC) + " kg -> weight " + (mStruct * 9.81).ToString("F3", IC) + " N");

        // ---- geometry selections
        object[] fixF, seatF, harnF = null;
        if (link == "L1")
        {
            fixF = Plane("flange", 1, 0.039);                 // J1 output flange, bottom face
            seatF = Plane("flange2s", 2, -0.029);             // J2 stator flange, face the drive bolts to
        }
        else if (link == "L2")
        {
            fixF = fix == "bore" ? Cyl("lug_J2", 0.025, 2, 0, 0.120) : fix == "flange" ? Plane("flange", 2, 0.029) : Plane("lug_J2", 2, 0.035);
            seatF = Plane("mount_J3", 2, 0.035);
            harnF = Cyl("upper_tube", 0.033, 0, 0.120, 0.080);
        }
        else if (link == "L3")
        {
            fixF = fix == "bore" ? Cyl("lug_J3", 0.025, 2, 0.390, 0.120) : fix == "flange" ? Plane("flange", 2, -0.029) : Plane("lug_J3", 2, -0.035);
            seatF = Plane("mount_J4", 0, 0.660);
            harnF = Cyl("fore_tube", 0.028, 0, 0.120, 0.0);
        }
        else
        {
            fixF = fix == "bore" ? Cyl("wrist_yoke", 0.010, 0, 0.120, 0.0) : Plane("wrist_yoke", 0, 0.720);
            seatF = Plane("wrist_yoke", 2, -0.030, bx => bx[3] > 0.755);
        }
        P(string.Format(IC, "fixture faces {0} ({1:F0} mm2), seat faces {2} ({3:F0} mm2), harness faces {4} ({5:F0} mm2)",
            fixF.Length, Area(fixF), seatF.Length, Area(seatF), harnF == null ? 0 : harnF.Length, harnF == null ? 0 : Area(harnF)));
        if (fixF.Length == 0 || seatF.Length == 0 || (harnF != null && harnF.Length == 0)) throw new Exception("face selection failed");
        doc.Save3(1, ref e, ref w);

        // ---- Simulation
        var cb = (CwAddincallback)sw.GetAddInObject("SldWorks.Simulation");
        if (cb == null) { sw.LoadAddIn(@"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\Simulation\cosworks.dll"); cb = (CwAddincallback)sw.GetAddInObject("SldWorks.Simulation"); }
        for (int i = 0; i < 10 && cb == null; i++) { System.Threading.Thread.Sleep(1000); cb = (CwAddincallback)sw.GetAddInObject("SldWorks.Simulation"); }
        CosmosWorks cw = cb.CosmosWorks;
        var sm = cw.ActiveDoc.StudyManager;
        int err;
        string name = "Static_" + tag.Replace(".", "p");
        var names = new HashSet<string>();
        for (int i = 0; i < sm.StudyCount; i++) { var s0 = sm.GetStudy(i); if (s0 != null) names.Add(s0.Name); }
        for (int k = 2; names.Contains(name); k++) name = "Static_" + tag.Replace(".", "p") + "_r" + k;
        CWStudy st = sm.CreateNewStudy3(name, 0, 0, out err);
        if (st == null) throw new Exception("study creation failed " + err);
        st.ContactManager.SetGlobalContact(0, 0);
        var lr = st.LoadsAndRestraintsManager;
        lr.AddRestraint(0, fixF, null, out err); P("fixture err " + err);
        var front = (Feature)asm.FeatureByName("Front Plane");
        CWGravity g = lr.AddGravity(front, out err);
        g.GravityBeginEdit(); g.SetGravitationalAcclerationValues(0, -9.81, 0);
        P("gravity err " + err + " / end " + g.GravityEndEdit());

        Func<object[], double[], int, string, bool> Remote = (faces, v, conn, what) =>
        {
            CWRemoteLoad rl = lr.AddRemoteLoad(1, faces, 0, v[0], v[1], v[2], out err);
            if (rl == null) { P(what + " AddRemoteLoad err " + err); return false; }
            rl.RemoteLoadBeginEdit();
            rl.ConnectionType = conn;               // 0 rigid, 1 distributed
            rl.LocationUnit = 0;                    // mm
            rl.ForceUnit = 0; rl.MomentUnit = 0;    // N, N m
            rl.SetLocationValues(v[0], v[1], v[2]);
            rl.SetForceOrTranslationValues2(true, true, v[3], true, v[4], true, v[5]);
            bool mom = Math.Abs(v[6]) + Math.Abs(v[7]) + Math.Abs(v[8]) > 0;
            rl.SetMomentOrRotationValues2(mom, mom, v[6], mom, v[7], mom, v[8]);
            int ee = rl.RemoteLoadEndEdit();
            // read back
            bool bi, bx, by, bz; double fx, fy, fz, mx, my, mz, lx, ly, lz;
            rl.GetForceOrTranslationValues2(out bi, out bx, out fx, out by, out fy, out bz, out fz);
            bool mi, mbx, mby, mbz;
            rl.GetMomentOrRotationValues2(out mi, out mbx, out mx, out mby, out my, out mbz, out mz);
            rl.GetLocationValues(out lx, out ly, out lz);
            P(string.Format(IC, "{0}: end-edit err {1}; read back F ({2:F4}, {3:F4}, {4:F4}) M ({5:F4}, {6:F4}, {7:F4}) at ({8:F2}, {9:F2}, {10:F2}) unit {11}, conn req {12}",
                what, ee, fx, fy, fz, mx, my, mz, lx, ly, lz, rl.LocationUnit, conn));
            return ee == 0;
        };
        if (!Remote(seatF, loads["SEAT"], 0, "seat load (rigid)")) throw new Exception("seat load failed");
        if (harnF != null && !Remote(harnF, loads["HARNESS"], 1, "harness load (distributed)")) throw new Exception("harness load failed");

        var mesh = st.Mesh;
        mesh.MesherType = 0; mesh.Quality = 1;
        var tubes = new[] { "upper_tube", "fore_tube" }.Where(n => comps.ContainsKey(n)).Select(n => (object)comps[n]).ToArray();
        if (tubes.Length > 0)
        {
            var mc = mesh.ApplyMeshControl(tubes, out err);
            if (mc != null) { mc.Units = 0; mc.ElementSize = Math.Min(h, 2.0); }
            P("tube mesh control " + Math.Min(h, 2.0) + " mm err " + err);
        }
        var t0 = DateTime.Now;
        int me = st.CreateMesh(0, h, h * 0.05);
        P(string.Format(IC, "mesh err {0}, nodes {1}, elements {2}, {3:F0} s", me, mesh.NodeCount, mesh.ElementCount, (DateTime.Now - t0).TotalSeconds));
        if (mesh.GetNoOfFailedComponents() > 0 || me != 0) throw new Exception("mesh failed");
        t0 = DateTime.Now;
        int re = st.RunAnalysis();
        P(string.Format(IC, "solve err {0}, {1:F0} s", re, (DateTime.Now - t0).TotalSeconds));
        if (re != 0) throw new Exception("solve failed");

        var res = st.Results;
        double[] d = ToD(res.GetMinMaxDisplacement(3, 1, null, 0, out err));
        double[] s = ToD(res.GetMinMaxStress(9, 0, 1, null, 3, out err));
        P(string.Format(IC, "max URES {0:F5} mm (node {1}); max von Mises {2:F3} MPa (node {3})", d[3], d[2], s[3], s[2]));

        // all node coordinates in ONE call (per-node GetNodeLocation is ~10 ms each over COM)
        double[] nodesRaw = ToD(st.Mesh.GetNodes());
        int nn = st.Mesh.NodeCount;
        int stride = nodesRaw.Length / Math.Max(nn, 1);
        P("GetNodes: " + nodesRaw.Length + " values for " + nn + " nodes (stride " + stride + "); first: " +
          string.Join(", ", nodesRaw.Take(8).Select(v => v.ToString("G6", IC))));
        var xyz = new Dictionary<int, double[]>();
        for (int i = 0; i + stride - 1 < nodesRaw.Length; i += stride)
        {
            if (stride == 4) xyz[(int)nodesRaw[i]] = new[] { nodesRaw[i + 1] * 1e3, nodesRaw[i + 2] * 1e3, nodesRaw[i + 3] * 1e3 };
            else xyz[i / 3 + 1] = new[] { nodesRaw[i] * 1e3, nodesRaw[i + 1] * 1e3, nodesRaw[i + 2] * 1e3 };
        }
        {   // spot-check the table against GetNodeLocation for 3 nodes
            foreach (int k in new[] { 1, nn / 2, nn })
            {
                double ax, ay, az; st.Mesh.GetNodeLocation(k, out ax, out ay, out az);
                P(string.Format(IC, "  node {0}: table ({1:F3}, {2:F3}, {3:F3}) vs GetNodeLocation ({4:F3}, {5:F3}, {6:F3}) mm",
                    k, xyz[k][0], xyz[k][1], xyz[k][2], ax * 1e3, ay * 1e3, az * 1e3));
            }
        }
        Func<int, string> XYZ = k => F(xyz[k][0]) + "," + F(xyz[k][1]) + "," + F(xyz[k][2]);
        // reactions per node -> CSV with node coordinates (moments are computed in Python)
        double[] rf = ToD(res.GetReactionForcesAndMoments(1, null, 0, out err));
        P("reaction array length " + rf.Length + " (first 10: " + string.Join(", ", rf.Take(10).Select(v => v.ToString("G5", IC))) + ")");
        var sb = new StringBuilder("node,x_mm,y_mm,z_mm,Fx,Fy,Fz\n");
        int nr = 0;
        for (int i = 0; i + 8 < rf.Length; i += 9)
        {
            if (rf[i + 1] == 0 && rf[i + 2] == 0 && rf[i + 3] == 0) continue;   // only loaded fixture nodes
            nr++;
            sb.Append((int)rf[i] + "," + XYZ((int)rf[i]) + "," + F(rf[i + 1]) + "," + F(rf[i + 2]) + "," + F(rf[i + 3]) + "\n");
        }
        P("reaction nodes with force: " + nr);
        File.WriteAllText(Path.Combine(feaDir, tag + "_reactions.csv"), sb.ToString());

        // nodal von Mises + displacement on every structural part's faces
        var sbv = new StringBuilder("part,node,x_mm,y_mm,z_mm,vm_MPa\n");
        foreach (var kv in comps.Where(k => k.Value.GetSuppression2() != 0))
        {
            var faces = FacesOf(kv.Key).Cast<object>().ToArray();
            object v = res.GetStressForEntities2(true, 9, 1, null, faces, 3, out err);
            if (v == null || v is DBNull) { P("  no stress for " + kv.Key + " err " + err); continue; }
            double[] pv = ToD(v);
            for (int i = 0; i + 1 < pv.Length; i += 2)
                sbv.Append(kv.Key + "," + (int)pv[i] + "," + XYZ((int)pv[i]) + "," + F(pv[i + 1]) + "\n");
            P("  " + kv.Key + ": " + pv.Length / 2 + " surface nodes, max vM " + Enumerable.Range(0, pv.Length / 2).Max(i => pv[2 * i + 1]).ToString("F3", IC) + " MPa");
        }
        File.WriteAllText(Path.Combine(feaDir, tag + "_vm.csv"), sbv.ToString());
        {   // displacement of every surface node of every part (UX, UY, UZ) -> compliance map
            var sba = new StringBuilder("part,node,x_mm,y_mm,z_mm,ux,uy,uz\n");
            foreach (var kv in comps.Where(k => k.Value.GetSuppression2() != 0))
            {
                var faces = FacesOf(kv.Key).Cast<object>().ToArray();
                var cc = new double[3][];
                bool okc = true;
                for (int c = 0; c < 3 && okc; c++)
                {
                    object o = res.GetDisplacementForEntities(c, 1, null, faces, 0, out err);
                    if (o == null || o is DBNull) okc = false; else cc[c] = ToD(o);
                }
                if (!okc) { P("  no displacement for " + kv.Key); continue; }
                for (int i = 0; i + 1 < cc[0].Length; i += 2)
                    sba.Append(kv.Key + "," + (int)cc[0][i] + "," + XYZ((int)cc[0][i]) + "," + F(cc[0][i + 1]) + "," + F(cc[1][i + 1]) + "," + F(cc[2][i + 1]) + "\n");
            }
            File.WriteAllText(Path.Combine(feaDir, tag + "_disp_all.csv"), sba.ToString());
        }
        // displacement of the seat faces (UX, UY, UZ) = how far the distal joint moves
        var sbd = new StringBuilder("node,x_mm,y_mm,z_mm,ux,uy,uz\n");
        var comp3 = new double[3][];
        var nodes = new List<int>();
        for (int c = 0; c < 3; c++)
        {
            double[] pv = ToD(res.GetDisplacementForEntities(c, 1, null, seatF, 0, out err));
            comp3[c] = pv;
        }
        for (int i = 0; i + 1 < comp3[0].Length; i += 2)
        {
            sbd.Append((int)comp3[0][i] + "," + XYZ((int)comp3[0][i]) + "," + F(comp3[0][i + 1]) + "," + F(comp3[1][i + 1]) + "," + F(comp3[2][i + 1]) + "\n");
        }
        File.WriteAllText(Path.Combine(feaDir, tag + "_seat_disp.csv"), sbd.ToString());

        // plots (von Mises, URES) for the report
        foreach (var plot in new[] { new[] { 1, 9, 3 }, new[] { 0, 3, 0 } })
        {
            CWPlot p = res.CreatePlot(plot[0], plot[1], plot[2], false, out err);
            if (p == null) { P("plot failed " + err); continue; }
            p.ActivatePlot();
            doc.ShowNamedView2("*Trimetric", -1);
            doc.ViewZoomtofit2();
            doc.GraphicsRedraw2();
            doc.SaveBMP(Path.Combine(feaDir, tag + (plot[0] == 1 ? "_vonmises" : "_disp") + ".bmp"), 1600, 1200);
        }
        doc.Save3(1, ref e, ref w);
        P("done " + DateTime.Now);
        log.Close();
    }
}
