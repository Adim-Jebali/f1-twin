using UnityEditor;

// Lance automatiquement le mode Play une fois par session d'éditeur (démo du jumeau).
[InitializeOnLoad]
static class AutoPlay
{
    static AutoPlay()
    {
        if (SessionState.GetBool("F1Twin.AutoPlayed", false) || EditorApplication.isPlayingOrWillChangePlaymode) return;
        SessionState.SetBool("F1Twin.AutoPlayed", true);
        EditorApplication.delayCall += () => EditorApplication.isPlaying = true;
    }
}
