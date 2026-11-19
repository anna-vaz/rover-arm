// Positive control for the interference check: J2_module inserted twice at the same place must
// report one interference of the full body volume (pi*50^2*70 = 549,779 mm3). Nothing is saved.
using System;
using SolidWorks.Interop.sldworks;

public static class InterfControl
{
    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        string p = @"D:\Projects\rover-arm\cad\parts\J2_module.SLDPRT";
        int e = 0, w = 0;
        sw.OpenDoc6(p, 1, 1, "", ref e, ref w);
        var doc = (ModelDoc2)sw.NewDocument(sw.GetUserPreferenceStringValue(9), 0, 0, 0);
        var asm = (AssemblyDoc)doc;
        asm.AddComponent5(p, 0, "", false, "", 0, 0, 0);
        asm.AddComponent5(p, 0, "", false, "", 0, 0, 0);
        var idm = asm.InterferenceDetectionManager;
        idm.TreatCoincidenceAsInterference = false;
        object[] ints = (object[])idm.GetInterferences();
        Console.WriteLine("interferences: " + (ints == null ? 0 : ints.Length));
        if (ints != null) foreach (object o in ints)
            Console.WriteLine("  volume " + (((IInterference)o).Volume * 1e9).ToString("F0") + " mm3 (expected 549779)");
        idm.Done();
        sw.CloseAllDocuments(true);
    }
}
