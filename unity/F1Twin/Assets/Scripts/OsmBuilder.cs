// Environnement réel de Monza à partir d'OpenStreetMap (© contributeurs OpenStreetMap, ODbL).
// Lit StreamingAssets/monza_osm.txt (généré par scripts/build_osm_scene.py, déjà recalé sur la piste) :
// bâtiments extrudés (dont les vraies tribunes), bois du Parco di Monza, prairies, eau,
// routes et anciennes pistes (anneau de vitesse avec virages relevés).
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

public static class OsmBuilder
{
    static string FilePath => Path.Combine(Application.streamingAssetsPath, "monza_osm.txt");
    public static bool Available => File.Exists(FilePath);

    class MB  // accumulateur de maillage par matériau
    {
        public readonly List<Vector3> v = new List<Vector3>();
        public readonly List<int> t = new List<int>();
        public void Tri(Vector3 a, Vector3 b, Vector3 c, bool faceUp)
        {
            if (faceUp && Vector3.Cross(b - a, c - a).y < 0) (b, c) = (c, b);
            int k = v.Count; v.Add(a); v.Add(b); v.Add(c); t.Add(k); t.Add(k + 1); t.Add(k + 2);
        }
        public void Quad2(Vector3 a, Vector3 b, Vector3 c, Vector3 d)  // double face
        {
            // sommets dupliqués par face : sinon les normales des deux faces s'annulent (murs noirs)
            int k = v.Count; v.Add(a); v.Add(b); v.Add(c); v.Add(d); v.Add(a); v.Add(b); v.Add(c); v.Add(d);
            t.AddRange(new[] { k, k + 1, k + 2, k, k + 2, k + 3, k + 4, k + 6, k + 5, k + 4, k + 7, k + 6 });
        }
        public void Emit(string name, Material m, Transform parent, bool shadows = true)
        {
            if (v.Count == 0) return;
            var mesh = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
            mesh.SetVertices(v); mesh.SetTriangles(t, 0);
            mesh.RecalculateNormals(); mesh.RecalculateBounds();
            var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
            go.transform.SetParent(parent);
            go.GetComponent<MeshFilter>().mesh = mesh;
            var r = go.GetComponent<MeshRenderer>();
            r.sharedMaterial = m;
            r.shadowCastingMode = shadows ? UnityEngine.Rendering.ShadowCastingMode.On : UnityEngine.Rendering.ShadowCastingMode.Off;
        }
    }

    public static void Build(Transform parent)
    {
        if (!Available) return;
        var root = new GameObject("Monza OSM").transform;
        root.SetParent(parent);
        var inv = CultureInfo.InvariantCulture;
        Random.InitState(11);

        var walls = new Dictionary<string, MB>();
        var roofs = new Dictionary<string, MB>();
        MB grass = new MB(), water = new MB(), roads = new MB(), trunks = new MB();
        var crowns = new[] { new MB(), new MB(), new MB() };

        foreach (var line in File.ReadAllLines(FilePath))
        {
            if (line.Length < 3) continue;
            var f = line.Split(' ');
            char kind = f[0][0];
            int start = kind == 'B' ? 3 : kind == 'R' ? 3 : 1;
            if (kind == 'T')
            {
                Tree(trunks, crowns[Random.Range(0, 3)], Pt(f[1], f[2], inv), float.Parse(f[3], inv), float.Parse(f[4], inv));
                continue;
            }
            var poly = new List<Vector3>();
            for (int i = start; i + 1 < f.Length; i += 2) poly.Add(Pt(f[i], f[i + 1], inv));
            switch (kind)
            {
                case 'B':
                {
                    float h = float.Parse(f[1], inv);
                    string cat = Category(f[2]);
                    if (!walls.ContainsKey(cat)) { walls[cat] = new MB(); roofs[cat] = new MB(); }
                    for (int i = 0; i < poly.Count; i++)
                    {
                        var a = poly[i]; var b = poly[(i + 1) % poly.Count];
                        walls[cat].Quad2(a, b, b + Vector3.up * h, a + Vector3.up * h);
                    }
                    Fill(roofs[cat], poly, h);
                    break;
                }
                case 'G': Fill(grass, poly, 0.02f); break;
                case 'W': Fill(water, poly, 0.03f); break;
                case 'R': Ribbon(roads, poly, float.Parse(f[1], inv), float.Parse(f[2], inv)); break;
            }
        }

        var colors = new Dictionary<string, (Color wall, Color roof)>
        {
            ["tribune"] = (new Color(0.70f, 0.71f, 0.72f), new Color(0.80f, 0.82f, 0.85f)),
            ["habitat"] = (new Color(0.86f, 0.78f, 0.64f), new Color(0.62f, 0.30f, 0.20f)),   // crépis + tuiles lombardes
            ["industrie"] = (new Color(0.62f, 0.62f, 0.60f), new Color(0.45f, 0.46f, 0.47f)),
            ["annexe"] = (new Color(0.72f, 0.70f, 0.66f), new Color(0.40f, 0.38f, 0.36f)),
        };
        foreach (var kv in walls)
        {
            var c = colors[kv.Key];
            kv.Value.Emit("Murs " + kv.Key, Mat(c.wall, 0.1f), root);
            roofs[kv.Key].Emit("Toits " + kv.Key, Mat(c.roof, 0.15f), root);
        }
        grass.Emit("Prairies", Mat(new Color(0.26f, 0.44f, 0.18f), 0.05f), root, false);
        water.Emit("Eau", Mat(new Color(0.12f, 0.22f, 0.28f), 0.95f), root, false);
        roads.Emit("Routes et anneau", Mat(new Color(0.20f, 0.20f, 0.21f), 0.2f), root);
        trunks.Emit("Troncs", Mat(new Color(0.28f, 0.21f, 0.15f), 0.05f), root);
        Color[] leaf = { new Color(0.15f, 0.30f, 0.11f), new Color(0.20f, 0.36f, 0.13f), new Color(0.12f, 0.25f, 0.10f) };
        for (int i = 0; i < 3; i++) crowns[i].Emit("Feuillages " + i, Mat(leaf[i], 0.05f), root);
    }

    static string Category(string b)
    {
        switch (b)
        {
            case "grandstand": return "tribune";
            case "industrial": case "commercial": case "service": return "industrie";
            case "garage": case "garages": case "shed": case "roof": case "farm": return "annexe";
            default: return "habitat";
        }
    }

    static Vector3 Pt(string x, string y, CultureInfo inv) =>
        TwinBootstrap.RosToUnity(double.Parse(x, inv), double.Parse(y, inv));

    // Arbre basse définition : tronc hexagonal + houppier icosaédrique (2 matériaux, maillage combiné)
    static readonly Vector3[] Ico = BuildIco();
    static readonly int[] IcoT = { 0,11,5, 0,5,1, 0,1,7, 0,7,10, 0,10,11, 1,5,9, 5,11,4, 11,10,2, 10,7,6, 7,1,8,
                                   3,9,4, 3,4,2, 3,2,6, 3,6,8, 3,8,9, 4,9,5, 2,4,11, 6,2,10, 8,6,7, 9,8,1 };
    static Vector3[] BuildIco()
    {
        float t = (1f + Mathf.Sqrt(5f)) / 2f;
        var v = new[] { new Vector3(-1, t, 0), new Vector3(1, t, 0), new Vector3(-1, -t, 0), new Vector3(1, -t, 0),
                        new Vector3(0, -1, t), new Vector3(0, 1, t), new Vector3(0, -1, -t), new Vector3(0, 1, -t),
                        new Vector3(t, 0, -1), new Vector3(t, 0, 1), new Vector3(-t, 0, -1), new Vector3(-t, 0, 1) };
        for (int i = 0; i < v.Length; i++) v[i] = v[i].normalized;
        return v;
    }

    static void Tree(MB trunk, MB crown, Vector3 p, float h, float r)
    {
        float tr = 0.18f + 0.02f * h, th = h * 0.55f;
        for (int k = 0; k < 6; k++)
        {
            float a0 = k * Mathf.PI / 3f, a1 = (k + 1) * Mathf.PI / 3f;
            Vector3 d0 = new Vector3(Mathf.Cos(a0), 0, Mathf.Sin(a0)) * tr, d1 = new Vector3(Mathf.Cos(a1), 0, Mathf.Sin(a1)) * tr;
            trunk.Quad2(p + d0, p + d1, p + d1 + Vector3.up * th, p + d0 + Vector3.up * th);
        }
        // houppier légèrement aplati, orienté au hasard ; centre aux 2/3 de la hauteur
        var rot = Quaternion.Euler(Random.Range(0, 30f), Random.Range(0, 360f), 0);
        var scale = new Vector3(r, Mathf.Min(r * 1.25f, h * 0.45f), r);
        Vector3 c = p + Vector3.up * (h - scale.y);
        int k0 = crown.v.Count;
        foreach (var q in Ico) crown.v.Add(c + rot * Vector3.Scale(q, scale) * (0.85f + 0.3f * Random.value));
        foreach (int i in IcoT) crown.t.Add(k0 + i);
    }

    // Polygone plat (triangulation par oreilles), normales vers le haut
    static void Fill(MB mb, List<Vector3> poly, float y)
    {
        int n = poly.Count;
        if (n < 3) return;
        var idx = new List<int>();
        float area = 0;
        for (int i = 0; i < n; i++) { var a = poly[i]; var b = poly[(i + 1) % n]; area += a.x * b.z - b.x * a.z; }
        for (int i = 0; i < n; i++) idx.Add(area > 0 ? i : n - 1 - i);
        int guard = 0;
        while (idx.Count > 3 && guard++ < 4 * n)
        {
            bool cut = false;
            for (int i = 0; i < idx.Count; i++)
            {
                int ia = idx[(i - 1 + idx.Count) % idx.Count], ib = idx[i], ic = idx[(i + 1) % idx.Count];
                Vector2 a = XZ(poly[ia]), b = XZ(poly[ib]), c = XZ(poly[ic]);
                if (Cross(b - a, c - b) <= 0) continue;  // sommet réflexe
                bool inside = false;
                foreach (int j in idx)
                    if (j != ia && j != ib && j != ic && InTri(XZ(poly[j]), a, b, c)) { inside = true; break; }
                if (inside) continue;
                mb.Tri(poly[ia] + Vector3.up * y, poly[ib] + Vector3.up * y, poly[ic] + Vector3.up * y, true);
                idx.RemoveAt(i);
                cut = true;
                break;
            }
            if (!cut) break;  // polygone dégénéré : on s'arrête
        }
        if (idx.Count == 3) mb.Tri(poly[idx[0]] + Vector3.up * y, poly[idx[1]] + Vector3.up * y, poly[idx[2]] + Vector3.up * y, true);
    }

    // Ruban le long d'une polyligne ; bank > 0 relève le bord extérieur des virages (anneau de vitesse)
    static void Ribbon(MB mb, List<Vector3> p, float width, float bank)
    {
        int n = p.Count;
        if (n < 2) return;
        var L = new Vector3[n]; var R = new Vector3[n];
        for (int i = 0; i < n; i++)
        {
            Vector3 t = (p[Mathf.Min(i + 1, n - 1)] - p[Mathf.Max(i - 1, 0)]); t.y = 0; t.Normalize();
            Vector3 left = Vector3.Cross(t, Vector3.up) * (0.5f * width);
            float hl = 0, hr = 0;
            if (bank > 0 && i > 0 && i < n - 1)
            {
                Vector3 a = p[i] - p[i - 1], b = p[i + 1] - p[i];
                float turn = Vector3.SignedAngle(a, b, Vector3.up) / Mathf.Max(0.5f * (a.magnitude + b.magnitude), 1f);  // deg/m
                float k = Mathf.Clamp01(Mathf.Abs(turn) * 12f);
                if (turn > 0) hl = bank * k; else hr = bank * k;  // bord extérieur relevé
            }
            L[i] = p[i] + left + Vector3.up * (0.04f + hl);
            R[i] = p[i] - left + Vector3.up * (0.04f + hr);
        }
        for (int i = 0; i < n - 1; i++)
        {
            mb.Tri(L[i], R[i], L[i + 1], true);
            mb.Tri(R[i], R[i + 1], L[i + 1], true);
        }
    }

    static Vector2 XZ(Vector3 v) => new Vector2(v.x, v.z);
    static float Cross(Vector2 a, Vector2 b) => a.x * b.y - a.y * b.x;
    static bool InTri(Vector2 p, Vector2 a, Vector2 b, Vector2 c) =>
        Cross(b - a, p - a) >= 0 && Cross(c - b, p - b) >= 0 && Cross(a - c, p - c) >= 0;

    static Material Mat(Color c, float smooth)
    {
        var m = new Material(Shader.Find("Standard")) { color = c };
        m.SetFloat("_Glossiness", smooth);
        return m;
    }
}
