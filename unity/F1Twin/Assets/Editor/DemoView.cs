using UnityEditor;

// F1_DEMO=1 : vue Game agrandie en mode Play (prises de vue de démo), sans le reste de l'éditeur.
[InitializeOnLoad]
static class DemoView
{
    static DemoView()
    {
        if (System.Environment.GetEnvironmentVariable("F1_DEMO") != "1") return;
        EditorApplication.playModeStateChanged += s =>
        {
            if (s != PlayModeStateChange.EnteredPlayMode) return;
            var t = typeof(EditorWindow).Assembly.GetType("UnityEditor.GameView");
            var w = EditorWindow.GetWindow(t);
            w.maximized = true;
            w.Focus();
        };
    }
}
