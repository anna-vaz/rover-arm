// Reference copy of part 1 (J1_module) built by script, for the guide screenshot only.
// Saved to cad/reference/ (NOT Anna's cad/parts/). Follows the same steps as the guide.
using System;
using System.IO;
using SolidWorks.Interop.sldworks;

public static class RefJ1
{
    public static void Run(string outDir)
    {
        var sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        sw.Visible = true;
        string tmpl = sw.GetUserPreferenceStringValue(8);   // default part template
        var doc = (ModelDoc2)sw.NewDocument(tmpl, 0, 0, 0);
        var ext = doc.Extension;
        var fm = doc.FeatureManager;
        doc.SetUserPreferenceToggle(10, false);              // no Modify box

        // Step 1: flange, sketch on Top plane, circle D120, extrude 6 mm up (+Y)
        ext.SelectByID2("Top Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        doc.SketchManager.InsertSketch(true);
        doc.SketchManager.CreateCircleByRadius(0, 0, 0, 0.060);
        doc.SketchManager.InsertSketch(true);
        var f1 = fm.FeatureExtrusion2(true, false, false, 0, 0, 0.006, 0, false, false, false, false,
                                      0, 0, false, false, false, false, true, true, true, 0, 0, false);
        if (f1 != null) f1.Name = "Flange";

        // Step 2: body, sketch on Top plane, circle D88, extrude 45 mm up (merged)
        ext.SelectByID2("Top Plane", "PLANE", 0, 0, 0, false, 0, null, 0);
        doc.SketchManager.InsertSketch(true);
        doc.SketchManager.CreateCircleByRadius(0, 0, 0, 0.044);
        doc.SketchManager.InsertSketch(true);
        var f2 = fm.FeatureExtrusion2(true, false, false, 0, 0, 0.045, 0, false, false, false, false,
                                      0, 0, false, false, false, false, true, true, true, 0, 0, false);
        if (f2 != null) f2.Name = "Body";
        doc.ClearSelection2(true);

        // Step 3: mass override 1.030 kg
        var mp = (MassProperty)ext.CreateMassProperty();
        Console.WriteLine("mass before override [kg]: " + mp.Mass);
        mp.OverrideMass = true;
        bool ok = mp.SetOverrideMassValue(1.030, 2, null);
        mp.UserAssigned = true;
        var mp2 = (MassProperty)ext.CreateMassProperty();
        double[] c = (double[])mp2.CenterOfMass;
        Console.WriteLine("override ok " + ok + "; mass now [kg]: " + mp2.Mass +
                          "; CoM mm " + c[0]*1e3 + ", " + c[1]*1e3 + ", " + c[2]*1e3);
        var part = (PartDoc)doc;
        double[] box = (double[])part.GetPartBox(true);
        Console.WriteLine(string.Format("box mm: x {0:F1}..{1:F1} y {2:F1}..{3:F1} z {4:F1}..{5:F1}",
            box[0]*1e3, box[3]*1e3, box[1]*1e3, box[4]*1e3, box[2]*1e3, box[5]*1e3));

        string dir = @"D:\Projects\rover-arm\cad\reference";
        Directory.CreateDirectory(dir);
        int e = 0, w = 0;
        ext.SaveAs(Path.Combine(dir, "J1_module_ref.SLDPRT"), 0, 1, null, ref e, ref w);
        doc.SetUserPreferenceToggle(196, false);   // hide planes
        doc.ShowNamedView2("*Isometric", 7);
        doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "J1_iso.bmp"), 1600, 1200);
        doc.ShowNamedView2("*Front", 1);
        doc.ViewZoomtofit2();
        doc.SaveBMP(Path.Combine(dir, "J1_front.bmp"), 1600, 1200);
        Console.WriteLine("saved; err " + e + " warn " + w);
    }
}
