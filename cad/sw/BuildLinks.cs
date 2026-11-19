// Build the 7 link sub-assemblies L0..L6 from the in-place parts (cad/parts) into cad/asm.
// Each part is inserted with an identity transform (part origin = assembly origin) and FIXED.
// Reports mass, CoM and an interference check per sub-assembly; saves isometric screenshots.
using System;
using System.IO;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

public static class BuildLinks
{
    const string PARTS = @"D:\Projects\rover-arm\cad\parts\";
    const string ASM = @"D:\Projects\rover-arm\cad\asm\";
    const string REF = @"D:\Projects\rover-arm\cad\reference\";

    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        Directory.CreateDirectory(ASM);
        var links = new List<KeyValuePair<string, string[]>> {
            new KeyValuePair<string, string[]>("L0_base", new[] { "J1_module" }),
            new KeyValuePair<string, string[]>("L1_shoulder", new[] { "turntable", "J2_module" }),
            new KeyValuePair<string, string[]>("L2_upper_arm", new[] { "lug_J2", "upper_tube", "harness_upper", "mount_J3", "J3_module" }),
            new KeyValuePair<string, string[]>("L3_forearm", new[] { "lug_J3", "fore_tube", "harness_fore", "mount_J4", "J4_module" }),
            new KeyValuePair<string, string[]>("L4_wrist", new[] { "wrist_yoke", "J5_module" }),
            new KeyValuePair<string, string[]>("L5_tool_roll", new[] { "J6_bracket", "J6_module" }),
            new KeyValuePair<string, string[]>("L6_gripper", new[] { "gripper" }),
        };
        var mu = (MathUtility)sw.GetMathUtility();
        string tmpl = sw.GetUserPreferenceStringValue(9);   // default assembly template
        foreach (var L in links)
        {
            int e = 0, w = 0;
            foreach (var p in L.Value) sw.OpenDoc6(PARTS + p + ".SLDPRT", 1, 1, "", ref e, ref w);
            var doc = (ModelDoc2)sw.NewDocument(tmpl, 0, 0, 0);
            var asm = (AssemblyDoc)doc;
            foreach (var p in L.Value)
            {
                var c = (Component2)asm.AddComponent5(PARTS + p + ".SLDPRT", 0, "", false, "", 0, 0, 0);
                c.Transform2 = (MathTransform)mu.CreateTransform(new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 });
            }
            doc.ClearSelection2(true);
            foreach (object o in (object[])asm.GetComponents(true))
                ((Component2)o).Select4(true, null, false);
            asm.FixComponent();
            doc.ClearSelection2(true);
            doc.ForceRebuild3(false);
            // report
            var mp = (MassProperty)doc.Extension.CreateMassProperty();
            double[] cm = (double[])mp.CenterOfMass;
            Console.WriteLine(string.Format("{0}: {1} parts, mass {2:F4} kg, CoM ({3:F1}, {4:F1}, {5:F1}) mm",
                L.Key, L.Value.Length, mp.Mass, cm[0] * 1e3, cm[1] * 1e3, cm[2] * 1e3));
            foreach (object o in (object[])asm.GetComponents(true))
            {
                var c = (Component2)o;
                double[] t = (double[])((MathTransform)c.Transform2).ArrayData;
                bool ident = Math.Abs(t[0] - 1) + Math.Abs(t[4] - 1) + Math.Abs(t[8] - 1) +
                             Math.Abs(t[9]) + Math.Abs(t[10]) + Math.Abs(t[11]) < 1e-9;
                Console.WriteLine("   " + c.Name2 + (c.IsFixed() ? " fixed" : " FLOATING") + (ident ? " at origin" : " MOVED"));
            }
            try
            {
                var idm = asm.InterferenceDetectionManager;
                idm.TreatCoincidenceAsInterference = false;
                object[] ints = (object[])idm.GetInterferences();
                int n = ints == null ? 0 : ints.Length;
                Console.Write("   interferences: " + n);
                if (ints != null)
                    foreach (object oi in ints)
                    {
                        var itf = (IInterference)oi;
                        var names = new List<string>();
                        foreach (object cc in (object[])itf.Components) names.Add(((Component2)cc).Name2);
                        Console.Write("  [" + string.Join(" x ", names) + " " + (itf.Volume * 1e9).ToString("F0") + " mm3]");
                    }
                Console.WriteLine();
                idm.Done();
            }
            catch (Exception ex) { Console.WriteLine("   interference check error: " + ex.Message); }
            doc.Extension.SaveAs(ASM + L.Key + ".SLDASM", 0, 1, null, ref e, ref w);
            Console.WriteLine("   saved err " + e + " warn " + w);
            doc.SetUserPreferenceToggle(196, false);
            doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
            doc.SaveBMP(REF + L.Key + "_iso.bmp", 1600, 1200);
            sw.CloseAllDocuments(true);
        }
    }
}
