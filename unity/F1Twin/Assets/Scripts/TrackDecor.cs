// Décor procédural de Monza : asphalte/herbe texturés, lignes blanches, vibreurs rouge-blanc,
// dégagements, rails, arbres du parc, tribunes de la ligne droite, portique, ciel et brume.
// Tout est généré au lancement à partir de monza.csv (aucun asset externe).
using System.Collections.Generic;
using UnityEngine;

public static class TrackDecor
{
    static readonly Vector3 Up = Vector3.up;

    public static void Build(Transform parent, Light sun)
    {
        Random.InitState(42);
        var C = TrackBuilder.Center;
        var L = TrackBuilder.Left;
        var R = TrackBuilder.Right;
        int n = C.Length;

        // Remplace la piste unie de TrackBuilder
        foreach (Transform t in parent)
            if (t.name.StartsWith("Asphalte") || t.name.StartsWith("Vibreur")) Object.Destroy(t.gameObject);

        // Ciel, brume, lumière
        var skyShader = Shader.Find("Skybox/Procedural");
        if (skyShader != null)
        {
            var sky = new Material(skyShader);
            sky.SetFloat("_AtmosphereThickness", 0.85f);
            sky.SetFloat("_Exposure", 1.25f);
            sky.SetFloat("_SunSize", 0.035f);
            RenderSettings.skybox = sky;
        }
        RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Trilight;
        RenderSettings.ambientSkyColor = new Color(0.48f, 0.54f, 0.64f);
        RenderSettings.ambientEquatorColor = new Color(0.38f, 0.40f, 0.38f);
        RenderSettings.ambientGroundColor = new Color(0.22f, 0.24f, 0.18f);
        RenderSettings.fog = true;
        RenderSettings.fogMode = FogMode.ExponentialSquared;
        RenderSettings.fogDensity = 0.0008f;
        RenderSettings.fogColor = new Color(0.74f, 0.80f, 0.86f);
        sun.color = new Color(1f, 0.96f, 0.88f);
        sun.intensity = 1.05f;
        RenderSettings.sun = sun;
        QualitySettings.shadowDistance = 180f;

        // Textures procédurales
        var asphalt = Photo("asphalt", new Vector2(4f, 4f), new Color(0.38f, 0.38f, 0.40f), 0.2f)
                      ?? Mat(Color.white, NoiseTex(new Color(0.09f, 0.09f, 0.10f), new Color(0.17f, 0.17f, 0.18f), 6f, false), 0.25f);
        var runoff = Mat(Color.white, NoiseTex(new Color(0.16f, 0.22f, 0.18f), new Color(0.21f, 0.28f, 0.23f), 5f, false), 0.2f);
        var kerb = Mat(Color.white, KerbTex(), 0.3f);
        var white = Mat(new Color(0.95f, 0.95f, 0.95f), null, 0.3f);
        var steel = Mat(new Color(0.70f, 0.72f, 0.75f), null, 0.6f);
        var fence = Photo("concrete", new Vector2(1f, 0.3f), new Color(0.9f, 0.9f, 0.88f), 0.1f) ?? Mat(new Color(0.62f, 0.62f, 0.60f), NoiseTex(new Color(0.55f, 0.55f, 0.53f), new Color(0.70f, 0.70f, 0.68f), 8f, false), 0.1f);

        var grass = parent.Find("Herbe");
        if (grass != null)
        {
            var g = Photo("grass", new Vector2(1200, 1200), new Color(0.45f, 0.62f, 0.32f), 0.05f);  // ~3,3 m par motif
            if (g == null)
            {
                g = Mat(Color.white, NoiseTex(new Color(0.20f, 0.36f, 0.14f), new Color(0.32f, 0.50f, 0.20f), 10f, true), 0.05f);
                g.mainTextureScale = new Vector2(200, 200);
            }
            grass.GetComponent<Renderer>().material = g;
        }

        // Zones de virage (courbure > 1/400 m, élargies de ±30 m) : les seules à recevoir des vibreurs
        var corner = new bool[n];
        for (int i = 0; i < n; i++)
        {
            Vector3 a = C[(i + 5) % n] - C[i], b = C[i] - C[(i - 5 + n) % n];
            float ang = Vector3.Angle(a, b) * Mathf.Deg2Rad, ds = 0.5f * (a.magnitude + b.magnitude);
            if (ang / Mathf.Max(ds, 0.1f) > 1f / 400f)
                for (int d = -15; d <= 15; d++) corner[(i + d + n) % n] = true;
        }

        // Bandes à plat, du centre vers l'extérieur
        Ribbon("Asphalte", L, R, 0.00f, asphalt, parent, 1f, 12f, true);
        foreach (var side in new[] { (L, R, "G"), (R, L, "D") })
        {
            var e = side.Item1; var o = side.Item2;
            Ribbon("Ligne " + side.Item3, Out(e, o, -0.20f), e, 0.008f, white, parent, 1f, 10f, true);
            var kOut = Out(e, o, 1.2f);
            for (int i = 0; i < n; i++) if (!corner[i]) kOut[i] = e[i];   // largeur nulle hors virage
            Ribbon("Vibreur " + side.Item3, e, kOut, 0.012f, kerb, parent, 1f, 2f, true);
            Ribbon("Dégagement " + side.Item3, Out(e, o, 1.2f), Out(e, o, 7f), 0.004f, runoff, parent, 1f, 12f, true);
            // Rail Armco (2 lisses) + grillage de sécurité
            var foot = Out(e, o, 7.2f);
            for (int k = 0; k < 2; k++)
                Wall("Rail " + side.Item3 + k, foot, 0.45f + 0.35f * k, 0.28f, steel, parent);
            Wall("Muret " + side.Item3, Out(e, o, 7.6f), 0f, 1.0f, fence, parent);
        }

        // Ligne de départ + portique
        Vector3 t0 = (C[1] - C[n - 1]).normalized;
        var line = Box("Ligne départ", parent, C[0] + Up * 0.01f, Quaternion.LookRotation(t0), new Vector3((L[0] - R[0]).magnitude, 0.02f, 0.8f), white);
        var gq = Quaternion.LookRotation(t0);
        float half = (L[0] - R[0]).magnitude * 0.5f + 3f;
        Vector3 side0 = Vector3.Cross(t0, Up);
        var dark = Mat(new Color(0.12f, 0.12f, 0.14f), null, 0.4f);
        Box("Portique G", parent, C[0] + side0 * half + Up * 4f, gq, new Vector3(0.6f, 8f, 0.6f), dark);
        Box("Portique D", parent, C[0] - side0 * half + Up * 4f, gq, new Vector3(0.6f, 8f, 0.6f), dark);
        Box("Portique", parent, C[0] + Up * 8f, gq, new Vector3(2f * half + 0.6f, 1.2f, 0.8f), dark);

        // Tribunes le long de la ligne droite principale (~200 m avant / 250 m après la ligne)
        Color[] seatCols = { new Color(0.15f, 0.30f, 0.65f), new Color(0.70f, 0.12f, 0.12f), new Color(0.55f, 0.57f, 0.60f) };
        int st = 0;
        for (int k = -100; k <= 125 && !OsmBuilder.Available; k += 16)  // OSM fournit les vraies tribunes
        {
            int i = (k + n) % n;
            foreach (var side in new[] { (L, R), (R, L) })
            {
                Vector3 p = Out(side.Item1, side.Item2, 16f)[i];
                Vector3 dir = (C[i] - p); dir.y = 0; dir.Normalize();
                Stand(parent, p, Quaternion.LookRotation(dir), Mat(seatCols[st++ % 3], null, 0.2f), dark);
            }
        }

        BrakeBoards(parent, C, L, R, white, dark);

        // Arbres du parc de Monza (maillages combinés : 2 draw calls)
        var trunks = new List<CombineInstance>();
        var crowns = new List<CombineInstance>();
        Mesh cyl = PrimMesh(PrimitiveType.Cylinder), sph = PrimMesh(PrimitiveType.Sphere);
        for (int a = 0; a < 2600 && crowns.Count < 1400 && !OsmBuilder.Available; a++)
        {
            int i = Random.Range(0, n);
            Vector3 nrm = (L[i] - R[i]).normalized * (Random.value < 0.5f ? 1f : -1f);
            Vector3 p = C[i] + nrm * Random.Range(24f, 160f);
            bool ok = true;
            for (int j = 0; j < n && ok; j += 4) ok = (C[j] - p).sqrMagnitude > 22f * 22f;
            if (!ok) continue;
            float h = Random.Range(5f, 11f), r = Random.Range(2.2f, 4.2f);
            trunks.Add(new CombineInstance { mesh = cyl, transform = Matrix4x4.TRS(p + Up * h * 0.5f, Quaternion.identity, new Vector3(0.45f, h * 0.5f, 0.45f)) });
            crowns.Add(new CombineInstance { mesh = sph, transform = Matrix4x4.TRS(p + Up * (h + r * 0.4f), Quaternion.Euler(0, Random.Range(0, 360f), 0), new Vector3(r * 2f, r * 1.7f, r * 2f)) });
        }
        if (trunks.Count > 0) Combined("Troncs", trunks, Mat(new Color(0.30f, 0.22f, 0.15f), null, 0.1f), parent);
        if (crowns.Count > 0) Combined("Feuillages", crowns, Mat(new Color(0.16f, 0.32f, 0.12f), NoiseTex(new Color(0.12f, 0.26f, 0.09f), new Color(0.26f, 0.44f, 0.16f), 14f, false), 0.05f), parent);
    }

    // Panneaux 150 / 100 / 50 m avant chaque zone de freinage forte de la trajectoire (raceline.csv : s,x,y,psi,kappa,v,ax)
    static void BrakeBoards(Transform parent, Vector3[] C, Vector3[] L, Vector3[] R, Material white, Material dark)
    {
        var path = System.IO.Path.Combine(Application.streamingAssetsPath, "raceline.csv");
        if (!System.IO.File.Exists(path)) return;
        var S = new List<float>(); var P = new List<Vector3>(); var AX = new List<float>(); var V = new List<float>();
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        foreach (var line in System.IO.File.ReadAllLines(path))
        {
            if (line.Length == 0 || !(char.IsDigit(line[0]) || line[0] == '-')) continue;
            var c = line.Split(',');
            S.Add(float.Parse(c[0], inv));
            P.Add(TwinBootstrap.RosToUnity(double.Parse(c[1], inv), double.Parse(c[2], inv)));
            V.Add(float.Parse(c[5], inv)); AX.Add(float.Parse(c[6], inv));
        }
        int m = S.Count;
        var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        for (int i = 1; i < m; i++)
        {
            if (!(AX[i] < -15f && AX[i - 1] >= -15f)) continue;       // début d'une zone de freinage
            int e = i; while (e < m - 1 && AX[e] < -5f) e++;            // fin du freinage ≈ point de corde d'entrée
            if (V[i] - V[e] < 25f) continue;                            // ignore les freinages légers
            foreach (int d in new[] { 150, 100, 50 })
            {
                int k = e; while (k > 0 && S[k] > S[e] - d) k--;
                int ci = Nearest(C, P[k]);
                Vector3 nrm = (L[ci] - R[ci]).normalized;
                Vector3 pos = L[ci] + nrm * 8.5f;
                Vector3 t = (C[(ci + 1) % C.Length] - C[ci]).normalized;
                var rot = Quaternion.LookRotation(-t);  // face au pilote
                Box("Poteau panneau", parent, pos + Vector3.up * 0.6f, rot, new Vector3(0.12f, 1.2f, 0.12f), dark);
                Box("Panneau " + d, parent, pos + Vector3.up * 1.7f, rot, new Vector3(1.4f, 1.0f, 0.06f), white);
                var txt = new GameObject("Texte " + d).AddComponent<TextMesh>();
                txt.transform.SetParent(parent);
                txt.font = font; txt.GetComponent<MeshRenderer>().sharedMaterial = font.material;
                txt.text = d.ToString(); txt.fontSize = 64; txt.characterSize = 0.09f;
                txt.anchor = TextAnchor.MiddleCenter; txt.color = Color.black;
                txt.transform.SetPositionAndRotation(pos + Vector3.up * 1.7f - t * 0.04f, Quaternion.LookRotation(t));
            }
        }
    }

    static int Nearest(Vector3[] C, Vector3 p)
    {
        int best = 0; float bd = float.MaxValue;
        for (int j = 0; j < C.Length; j++) { float d = (C[j] - p).sqrMagnitude; if (d < bd) { bd = d; best = j; } }
        return best;
    }

    // ---------- géométrie ----------
    static Vector3[] Out(Vector3[] edge, Vector3[] other, float d)
    {
        var o = new Vector3[edge.Length];
        for (int i = 0; i < edge.Length; i++) o[i] = edge[i] + (edge[i] - other[i]).normalized * d;
        return o;
    }

    // Bande fermée entre a et b, UV : u en travers, v = distance / vMeters. faceUp : normale vers le haut.
    static GameObject Ribbon(string name, Vector3[] a, Vector3[] b, float h, Material mat, Transform parent, float uScale, float vMeters, bool faceUp)
    {
        int n = a.Length;
        var v = new Vector3[2 * (n + 1)];
        var uv = new Vector2[2 * (n + 1)];
        float dist = 0f;
        for (int i = 0; i <= n; i++)
        {
            int k = i % n;
            if (i > 0) dist += ((a[k] + b[k]) - (a[i - 1] + b[i - 1])).magnitude * 0.5f;
            v[2 * i] = a[k] + Up * h; v[2 * i + 1] = b[k] + Up * h;
            uv[2 * i] = new Vector2(0, dist / vMeters); uv[2 * i + 1] = new Vector2(uScale, dist / vMeters);
        }
        bool flip = faceUp && Vector3.Cross(v[1] - v[0], v[2] - v[0]).y < 0;
        var tris = new int[6 * n];
        for (int i = 0; i < n; i++)
        {
            int A = 2 * i, B = A + 1, A2 = A + 2, B2 = A + 3;
            if (!flip) { tris[6 * i] = A; tris[6 * i + 1] = B; tris[6 * i + 2] = A2; tris[6 * i + 3] = B; tris[6 * i + 4] = B2; tris[6 * i + 5] = A2; }
            else { tris[6 * i] = A; tris[6 * i + 1] = A2; tris[6 * i + 2] = B; tris[6 * i + 3] = B; tris[6 * i + 4] = A2; tris[6 * i + 5] = B2; }
        }
        var mesh = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32, vertices = v, uv = uv, triangles = tris };
        mesh.RecalculateNormals(); mesh.RecalculateBounds();
        var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
        go.transform.SetParent(parent);
        go.GetComponent<MeshFilter>().mesh = mesh;
        go.GetComponent<MeshRenderer>().sharedMaterial = mat;
        return go;
    }

    // Paroi verticale double face entre y0 et y0+height le long de 'foot'
    static void Wall(string name, Vector3[] foot, float y0, float height, Material mat, Transform parent)
    {
        var lo = new Vector3[foot.Length]; var hi = new Vector3[foot.Length];
        for (int i = 0; i < foot.Length; i++) { lo[i] = foot[i] + Up * y0; hi[i] = lo[i] + Up * height; }
        Ribbon(name, lo, hi, 0f, mat, parent, 1f, 4f, false);
        Ribbon(name + " (dos)", hi, lo, 0f, mat, parent, 1f, 4f, false);
    }

    static GameObject Box(string name, Transform parent, Vector3 pos, Quaternion rot, Vector3 size, Material mat)
    {
        var g = GameObject.CreatePrimitive(PrimitiveType.Cube);
        g.name = name;
        Object.Destroy(g.GetComponent<Collider>());
        g.transform.SetParent(parent);
        g.transform.SetPositionAndRotation(pos, rot);
        g.transform.localScale = size;
        g.GetComponent<Renderer>().sharedMaterial = mat;
        return g;
    }

    // Tribune : 6 gradins qui reculent depuis la piste + toit
    static void Stand(Transform parent, Vector3 p, Quaternion rot, Material seats, Material frame)
    {
        Vector3 back = rot * Vector3.back;
        for (int k = 0; k < 6; k++)
        {
            float hk = 0.8f * (k + 1);
            Box("Tribune", parent, p + back * (1.6f * k) + Up * hk * 0.5f, rot, new Vector3(30f, hk, 1.6f), k % 2 == 0 ? seats : frame);
        }
        Box("Toit tribune", parent, p + back * 4f + Up * 8.5f, rot, new Vector3(31f, 0.3f, 11f), frame);
        Box("Poteau", parent, p + back * 8.6f + Up * 4.25f, rot, new Vector3(30f, 8.5f, 0.3f), frame);
    }

    static void Combined(string name, List<CombineInstance> parts, Material mat, Transform parent)
    {
        var mesh = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
        mesh.CombineMeshes(parts.ToArray(), true, true);
        var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
        go.transform.SetParent(parent);
        go.GetComponent<MeshFilter>().mesh = mesh;
        go.GetComponent<MeshRenderer>().sharedMaterial = mat;
    }

    static Mesh PrimMesh(PrimitiveType t)
    {
        var g = GameObject.CreatePrimitive(t);
        var m = g.GetComponent<MeshFilter>().sharedMesh;
        Object.Destroy(g);
        return m;
    }

    // ---------- matériaux / textures ----------
    static Material Mat(Color c, Texture2D tex, float smooth)
    {
        var m = new Material(Shader.Find("Standard")) { color = c, enableInstancing = true };
        if (tex != null) m.mainTexture = tex;
        m.SetFloat("_Glossiness", smooth);
        return m;
    }

    // Texture photo CC0 (ambientCG) depuis StreamingAssets/textures : <nom>_color.jpg + <nom>_normal.jpg (OpenGL)
    static Material Photo(string name, Vector2 tiling, Color tint, float smooth)
    {
        string dir = System.IO.Path.Combine(Application.streamingAssetsPath, "textures");
        string cp = System.IO.Path.Combine(dir, name + "_color.jpg"), np = System.IO.Path.Combine(dir, name + "_normal.jpg");
        if (!System.IO.File.Exists(cp)) return null;
        var col = new Texture2D(2, 2, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Repeat, anisoLevel = 8 };
        col.LoadImage(System.IO.File.ReadAllBytes(cp));
        var m = Mat(tint, col, smooth);
        m.mainTextureScale = tiling;
        if (System.IO.File.Exists(np))
        {
            var nrm = new Texture2D(2, 2, TextureFormat.RGBA32, true, true) { wrapMode = TextureWrapMode.Repeat, anisoLevel = 8 };
            nrm.LoadImage(System.IO.File.ReadAllBytes(np));
            m.SetTexture("_BumpMap", nrm);
            m.SetFloat("_BumpScale", 1f);
            m.EnableKeyword("_NORMALMAP");
        }
        return m;
    }

    static Texture2D NoiseTex(Color a, Color b, float freq, bool mowStripes)
    {
        const int S = 256;
        var t = new Texture2D(S, S, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Repeat, anisoLevel = 8 };
        var px = new Color[S * S];
        for (int y = 0; y < S; y++)
            for (int x = 0; x < S; x++)
            {
                // bruit périodique (somme de sinus + grain) pour un motif sans couture
                float u = x * 2f * Mathf.PI / S, w = y * 2f * Mathf.PI / S;
                float n = 0.5f + 0.18f * Mathf.Sin(u * freq * 0.5f + Mathf.Sin(w * 3f)) * Mathf.Sin(w * freq * 0.5f + Mathf.Cos(u * 2f))
                          + 0.32f * (Random.value - 0.5f);
                var c = Color.Lerp(a, b, Mathf.Clamp01(n));
                if (mowStripes && (y / (S / 2)) % 2 == 0) c *= 0.9f;
                c.a = 1f;
                px[y * S + x] = c;
            }
        t.SetPixels(px); t.Apply(true);
        return t;
    }

    // Vibreur : blocs rouge / blanc d'1 m le long de la piste (v), légère bordure en travers (u)
    static Texture2D KerbTex()
    {
        var t = new Texture2D(8, 32, TextureFormat.RGBA32, false) { wrapMode = TextureWrapMode.Repeat, filterMode = FilterMode.Bilinear };
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 8; x++)
            {
                Color c = y < 16 ? new Color(0.82f, 0.08f, 0.08f) : new Color(0.95f, 0.95f, 0.95f);
                if (x == 0 || x == 7) c *= 0.8f;
                t.SetPixel(x, y, c);
            }
        t.Apply();
        return t;
    }
}
