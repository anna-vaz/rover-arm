// Read-only check of Anna's rover-arm assembly. Never modifies or saves anything.
// Writes results/cad_inspect.json:
//   - every top-level component (link sub-assembly or part): name, fixed?, solving
//     (0 rigid / 1 flexible), transform (rotation row-major 9 + translation m),
//     mass properties in its OWN frame (mass, CoM, inertia about CoM) incl. overrides,
//     and its children (name, mass) for the budget table;
//   - every top-level mate: name, type, the components it joins and, for
//     concentric/hinge references, the axis point + direction (assembly frame);
//   - assembly total mass + CoM and an interference count at the current pose.
// check_cad.py turns this into the report against cad/cad_targets.json.
using System;
using System.IO;
using System.Text;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class CadCheck
{
    static string F(double v) { return v.ToString("R", CultureInfo.InvariantCulture); }
    static string Arr(double[] a)
    {
        if (a == null) return "null";
        var s = new List<string>();
        foreach (var v in a) s.Add(F(v));
        return "[" + string.Join(",", s) + "]";
    }
    static string Q(string s) { return "\"" + (s ?? "").Replace("\\", "\\\\").Replace("\"", "'") + "\""; }

    static string MassJson(ModelDoc2 doc)
    {
        try
        {
            var mp = (MassProperty)doc.Extension.CreateMassProperty();
            double[] c = (double[])mp.CenterOfMass;
            double[] I = null;
            try { I = (double[])mp.GetMomentOfInertia(0); } catch (Exception) { }
            // volume and density are recorded because GetMomentOfInertia ignores a mass override:
            // the inertia it returns belongs to volume * density, not to the overridden mass
            return "{\"mass\":" + F(mp.Mass) + ",\"com\":" + Arr(c) + ",\"I_com\":" + Arr(I) +
                   ",\"volume\":" + F(mp.Volume) + ",\"density\":" + F(mp.Density) + "}";
        }
        catch (Exception e) { return "{\"error\":" + Q(e.Message) + "}"; }
    }

    public static void Run(string outDir)
    {
        string path = System.Environment.GetEnvironmentVariable("ARM_ASM");
        if (string.IsNullOrEmpty(path)) path = @"D:\Projects\rover-arm\cad\asm\rover_arm.SLDASM";
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        int err = 0, warn = 0;
        var doc = (ModelDoc2)sw.GetOpenDocumentByName(path);
        bool openedHere = false;
        if (doc == null)
        {
            doc = (ModelDoc2)sw.OpenDoc6(path, 2, 1 /*silent*/, "", ref err, ref warn);
            openedHere = true;
        }
        if (doc == null) { Console.WriteLine("could not open " + path + " err " + err); return; }
        var asm = (AssemblyDoc)doc;
        Console.WriteLine("assembly: " + doc.GetPathName() + "  unsaved changes: " + doc.GetSaveFlag());
        var sb = new StringBuilder();
        sb.Append("{\"path\":" + Q(doc.GetPathName()) + ",\"total\":" + MassJson(doc) + ",\"components\":[");
        object[] comps = (object[])asm.GetComponents(true);
        bool first = true;
        foreach (object o in comps)
        {
            var c = (Component2)o;
            if (!first) sb.Append(","); first = false;
            var tr = (MathTransform)c.Transform2;
            double[] t = tr == null ? null : (double[])tr.ArrayData;
            var md = (ModelDoc2)c.GetModelDoc2();
            sb.Append("{\"name\":" + Q(c.Name2) + ",\"file\":" + Q(c.GetPathName()) +
                      ",\"fixed\":" + (c.IsFixed() ? "true" : "false") +
                      ",\"suppressed\":" + (c.IsSuppressed() ? "true" : "false") +
                      ",\"solving\":" + c.Solving + ",\"transform\":" + Arr(t) +
                      ",\"mass\":" + (md == null ? "null" : MassJson(md)) + ",\"children\":[");
            object[] ch = (object[])c.GetChildren();
            bool f2 = true;
            if (ch != null)
                foreach (object oc in ch)
                {
                    var cc = (Component2)oc;
                    var cd = (ModelDoc2)cc.GetModelDoc2();
                    string mat = "";
                    var pd = cd as PartDoc;
                    if (pd != null) { string db; mat = pd.GetMaterialPropertyName2("", out db); }
                    if (!f2) sb.Append(","); f2 = false;
                    sb.Append("{\"name\":" + Q(cc.Name2) + ",\"material\":" + Q(mat) +
                              ",\"mass\":" + (cd == null ? "null" : MassJson(cd)) + "}");
                }
            sb.Append("]}");
            Console.WriteLine("component " + c.Name2 + (c.IsFixed() ? " (fixed)" : "") + " solving " + c.Solving);
        }
        sb.Append("],\"mates\":[");
        var mf = (Feature)asm.FeatureByName("Mates");
        var mates = new List<string>();
        if (mf != null)
        {
            var sub = (Feature)mf.GetFirstSubFeature();
            while (sub != null)
            {
                string tn = sub.GetTypeName2();
                var s2 = new StringBuilder();
                s2.Append("{\"name\":" + Q(sub.Name) + ",\"type\":" + Q(tn) +
                          ",\"suppressed\":" + (sub.IsSuppressed() ? "true" : "false") + ",\"entities\":[");
                try
                {
                    var m = sub.GetSpecificFeature2() as Mate2;
                    if (m != null)
                    {
                        int n = m.GetMateEntityCount();
                        for (int i = 0; i < n; i++)
                        {
                            var me = m.MateEntity(i);
                            string cn = me.ReferenceComponent == null ? "" : me.ReferenceComponent.Name2;
                            double[] prm = null;
                            try { prm = (double[])me.EntityParams; } catch (Exception) { }
                            if (i > 0) s2.Append(",");
                            s2.Append("{\"component\":" + Q(cn) + ",\"ref_type\":" + me.ReferenceType2 +
                                      ",\"params\":" + Arr(prm) + "}");
                        }
                        s2.Append("],\"mate_type\":" + m.Type + ",\"alignment\":" + m.Alignment);
                    }
                    else s2.Append("]");
                }
                catch (Exception e) { s2.Append("],\"error\":" + Q(e.Message)); }
                s2.Append("}");
                if (tn != "FtrFolder") mates.Add(s2.ToString());
                Console.WriteLine("mate " + sub.Name + " [" + tn + "]");
                sub = (Feature)sub.GetNextSubFeature();
            }
        }
        sb.Append(string.Join(",", mates));
        sb.Append("],\"interferences\":");
        try
        {
            var idm = asm.InterferenceDetectionManager;
            idm.TreatCoincidenceAsInterference = false;
            idm.IncludeMultibodyPartInterferences = false;
            object[] ints = (object[])idm.GetInterferences();
            var li = new List<string>();
            if (ints != null)
                foreach (object oi in ints)
                {
                    var itf = (IInterference)oi;
                    var names = new List<string>();
                    foreach (object cc in (object[])itf.Components) names.Add(Q(((Component2)cc).Name2));
                    li.Add("{\"components\":[" + string.Join(",", names) + "],\"volume\":" + F(itf.Volume) + "}");
                }
            idm.Done();
            sb.Append("[" + string.Join(",", li) + "]");
        }
        catch (Exception e) { sb.Append(Q("error: " + e.Message)); }
        sb.Append("}");
        Directory.CreateDirectory(outDir);
        string file = Path.Combine(outDir, "cad_inspect.json");
        File.WriteAllText(file, sb.ToString());
        Console.WriteLine("written " + file + (openedHere ? " (opened read-only by script; not saved)" : ""));
        if (openedHere) sw.CloseDoc(doc.GetTitle());
    }
}
