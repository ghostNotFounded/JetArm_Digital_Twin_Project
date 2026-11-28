using UnityEditor;
using System.Linq;
public class Builder {
    public static void Build() {
        var scenes = EditorBuildSettings.scenes.Where(s => s.enabled).Select(s => s.path).ToArray();
        BuildPipeline.BuildPlayer(scenes, "Builds/JetArm.x86_64", BuildTarget.StandaloneLinux64, BuildOptions.None);
    }
}
