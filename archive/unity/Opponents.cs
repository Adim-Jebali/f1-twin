using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

// Voitures adverses (cibles de détection YOLO) : copies de la monoplace qui roulent sur la trajectoire de course,
// placées devant la voiture ego à une distance et un décalage latéral qui varient lentement.
// Activé par la variable d'environnement F1_OPPONENTS=N (0 par défaut : jumeau inchangé).
public class Opponents : MonoBehaviour
{
    public Transform ego;
    readonly List<Transform> cars = new List<Transform>();
    readonly List<Vector3> pts = new List<Vector3>();
    readonly List<float> sArr = new List<float>();
    float length;
    int egoIdx;

    public static void Spawn(Transform parent, Transform ego)
    {
        int n = 0;
        int.TryParse(System.Environment.GetEnvironmentVariable("F1_OPPONENTS") ?? "0", out n);
        if (n <= 0) return;
        var o = new GameObject("Adversaires").AddComponent<Opponents>();
        o.transform.SetParent(parent, false);
        o.ego = ego;
        o.Load();
        var tints = new[] { new Color(0.8f, 0.05f, 0.05f), new Color(0.1f, 0.5f, 0.9f), new Color(1f, 0.5f, 0f),
                            new Color(0.05f, 0.45f, 0.3f), new Color(0.9f, 0.9f, 0.9f) };
        for (int k = 0; k < n; k++)
        {
            var c = F1CarBuilder.Build(o.transform);
            c.name = "Adversaire " + k;
            var mpb = new MaterialPropertyBlock();
            foreach (var mr in c.GetComponentsInChildren<MeshRenderer>())
                if (mr.name.Contains("Carrosserie") || mr.name.Contains("Aileron")) { mpb.SetColor("_BaseColor", tints[k % tints.Length]); mpb.SetColor("_Color", tints[k % tints.Length]); mr.SetPropertyBlock(mpb); }
            o.cars.Add(c.transform);
        }
    }

    void Load()
    {
        var path = Path.Combine(Application.streamingAssetsPath, "raceline.csv");
        foreach (var line in File.ReadAllLines(path))
        {
            var f = line.Split(',');
            if (f.Length < 3 || !float.TryParse(f[0], NumberStyles.Float, CultureInfo.InvariantCulture, out var s)) continue;
            sArr.Add(s);
            pts.Add(TwinBootstrap.RosToUnity(double.Parse(f[1], CultureInfo.InvariantCulture), double.Parse(f[2], CultureInfo.InvariantCulture)));
        }
        length = sArr[sArr.Count - 1] + (sArr[1] - sArr[0]);
    }

    int Nearest(Vector3 p)
    {
        int best = egoIdx; float bd = float.MaxValue;
        for (int d = -200; d <= 200; d++)
        {
            int i = ((egoIdx + d) % pts.Count + pts.Count) % pts.Count;
            float dd = (pts[i] - p).sqrMagnitude;
            if (dd < bd) { bd = dd; best = i; }
        }
        if (bd > 400f)   // perdu : recherche globale
            for (int i = 0; i < pts.Count; i++) { float dd = (pts[i] - p).sqrMagnitude; if (dd < bd) { bd = dd; best = i; } }
        return best;
    }

    Vector3 At(float s, out Vector3 tangent)
    {
        s = Mathf.Repeat(s, length);
        float ds = length / pts.Count;
        int i = Mathf.Clamp((int)(s / ds), 0, pts.Count - 1), j = (i + 1) % pts.Count;
        tangent = (pts[j] - pts[i]).normalized;
        return Vector3.Lerp(pts[i], pts[j], (s - i * ds) / ds);
    }

    void Update()
    {
        if (ego == null || pts.Count == 0) return;
        egoIdx = Nearest(ego.position);
        float sEgo = sArr[egoIdx], t = Time.time;
        for (int k = 0; k < cars.Count; k++)
        {
            float gap = 12f + 70f * (0.5f + 0.5f * Mathf.Sin(0.11f * t * (1 + 0.37f * k) + 2.1f * k)) + 25f * k;
            float lat = 3.5f * Mathf.Sin(0.07f * t * (1 + 0.5f * k) + k);
            var p = At(sEgo + gap, out var tan);
            var nrm = Vector3.Cross(Vector3.up, tan);
            cars[k].SetPositionAndRotation(p + nrm * lat, Quaternion.LookRotation(tan, Vector3.up));
        }
    }
}
