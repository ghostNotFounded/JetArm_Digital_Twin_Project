using UnityEditor;
using UnityEngine;
using Unity.MLAgents.Policies;
using System.IO;

[InitializeOnLoad]
public class RunTestHelper
{
    static double enterPlayTime;

    static RunTestHelper()
    {
        EditorApplication.playModeStateChanged += OnPlayModeChanged;
        EditorApplication.update += UpdateLoop;
    }

    private static void UpdateLoop()
    {
        if (EditorApplication.isPlaying && EditorApplication.timeSinceStartup - enterPlayTime > 60.0)
        {
            File.AppendAllText("table_height_history.txt", "TIMEOUT: Test took too long.\n");
            EditorApplication.Exit(1);
        }
    }

    private static void OnPlayModeChanged(PlayModeStateChange state)
    {
        if (state == PlayModeStateChange.EnteredPlayMode)
        {
            enterPlayTime = EditorApplication.timeSinceStartup;
            Application.logMessageReceived += LogCallback;
            var agent = Object.FindAnyObjectByType<ReachAgent>();
            if (agent != null)
            {
                agent.heuristicRandom = EditorPrefs.GetBool("HeuristicRandomTest", false);
                agent.verboseLogs = true;
                var bp = agent.GetComponent<BehaviorParameters>();
                if (bp != null) bp.BehaviorType = BehaviorType.HeuristicOnly;
            }
        }
    }

    private static void LogCallback(string condition, string stackTrace, LogType type)
    {
        if (condition.Contains("[TABLE_HEIGHT history]") || condition.Contains("[TABLE_HEIGHT]"))
        {
            File.AppendAllText("table_height_history.txt", condition + "\n\n");
            
            var testCount = EditorPrefs.GetInt("TestRunCount", 0);
            if (testCount > 0)
            {
                EditorPrefs.SetInt("TestRunCount", testCount - 1);
                EditorApplication.isPlaying = false;
                EditorApplication.update += StartPlayNextFrame;
            }
            else
            {
                EditorApplication.isPlaying = false;
                EditorApplication.Exit(0);
            }
        }
    }
    
    private static void StartPlayNextFrame()
    {
        EditorApplication.update -= StartPlayNextFrame;
        EditorApplication.isPlaying = true;
    }

    public static void RunAllStopTest()
    {
        if (File.Exists("table_height_history.txt")) File.Delete("table_height_history.txt");
        EditorPrefs.SetBool("HeuristicRandomTest", false);
        EditorPrefs.SetInt("TestRunCount", 0);
        EditorApplication.isPlaying = true;
    }

    public static void RunRandomTest()
    {
        if (File.Exists("table_height_history.txt")) File.Delete("table_height_history.txt");
        EditorPrefs.SetBool("HeuristicRandomTest", true);
        EditorPrefs.SetInt("TestRunCount", 2); // 3 tests total
        EditorApplication.isPlaying = true;
    }
}
