// Monoplace F1 générique 2025 (sans marque ni livrée réelle), géométrie compatible avec
// src/f1_bringup/urdf/f1_car.urdf.xacro et f1_dynamics : lf = 1,98 m, lr = 1,62 m (empattement 3,60 m),
// longueur ~5,6 m, largeur 2,0 m, pneus 18" (Ø 0,72 m ; 305 mm AV, 405 mm AR).
// Carrosserie « lissée » par lofts de sections super-elliptiques (monocoque, nez, capot, pontons),
// ailerons multi-éléments, halo, suspensions push/pull, jantes, pilote.
// Pivot = centre de gravité au sol ; avant = +z Unity.
using System.Collections.Generic;
using UnityEngine;

public static class F1CarBuilder
{
    const float Lf = 1.98f, Lr = 1.62f, Rw = 0.36f;

    public static GameObject Build(Transform parent)
    {
        var root = new GameObject("F1");
        root.transform.SetParent(parent);
        var body = Mat(new Color(0.07f, 0.09f, 0.16f), 0.85f);
        var accent = Mat(new Color(0.85f, 0.12f, 0.10f), 0.8f);
        var carbon = Mat(new Color(0.06f, 0.06f, 0.065f), 0.55f);
        var tyre = Mat(new Color(0.035f, 0.035f, 0.035f), 0.15f);
        var rim = Mat(new Color(0.22f, 0.22f, 0.24f), 0.8f, 0.8f);
        var stripe = Mat(new Color(0.95f, 0.80f, 0.10f), 0.3f);   // bande de flanc (gomme « medium »)
        var helmet = Mat(new Color(0.95f, 0.95f, 0.97f), 0.9f);
        var visor = Mat(new Color(0.02f, 0.02f, 0.03f), 0.95f);

        // Monocoque + nez + capot moteur : (x, largeur, z bas, z haut, rondeur)
        Loft(root, "Châssis", body, 0f, new[]
        {
            S(3.20f, 0.16f, 0.17f, 0.27f, 2.4f),
            S(2.70f, 0.28f, 0.15f, 0.36f, 2.6f),
            S(2.10f, 0.42f, 0.13f, 0.48f, 3.0f),
            S(1.40f, 0.62f, 0.11f, 0.62f, 3.6f),
            S(0.75f, 0.78f, 0.10f, 0.66f, 4.0f),
            S(0.10f, 0.80f, 0.10f, 0.70f, 4.0f),
            S(-0.30f, 0.74f, 0.10f, 0.95f, 3.2f),   // arceau / boîte à air
            S(-0.90f, 0.56f, 0.12f, 0.82f, 3.0f),
            S(-1.45f, 0.36f, 0.16f, 0.62f, 2.8f),
            S(-1.95f, 0.22f, 0.20f, 0.45f, 2.4f),   // boîte de vitesses / feu
        });
        // Pontons (undercut marqué, forme « downwash » 2025)
        foreach (float sy in new[] { 1f, -1f })
        {
            Loft(root, "Ponton", body, sy * 0.52f, new[]
            {
                S(0.70f, 0.30f, 0.28f, 0.60f, 4.5f),
                S(0.45f, 0.46f, 0.20f, 0.64f, 4.0f),
                S(-0.10f, 0.44f, 0.16f, 0.58f, 3.0f),
                S(-0.70f, 0.32f, 0.15f, 0.46f, 2.6f),
                S(-1.25f, 0.14f, 0.15f, 0.30f, 2.2f),
            });
            Box(root, "Entrée ponton", 0.71f, sy * 0.52f, 0.44f, 0.02f, 0.28f, 0.30f, carbon);
            Box(root, "Rétroviseur", 0.95f, sy * 0.48f, 0.78f, 0.08f, 0.16f, 0.07f, body);
            Box(root, "Bras rétro", 0.97f, sy * 0.40f, 0.72f, 0.03f, 0.03f, 0.10f, carbon);
            Box(root, "Bord de fond", -0.2f, sy * 0.80f, 0.08f, 3.2f, 0.06f, 0.05f, carbon);
        }
        Box(root, "Boîte à air", -0.12f, 0, 1.00f, 0.30f, 0.26f, 0.22f, carbon);
        Box(root, "Aileron de requin", -1.05f, 0, 0.92f, 0.90f, 0.015f, 0.20f, body);
        Box(root, "Fond plat", -0.10f, 0, 0.055f, 3.60f, 1.58f, 0.025f, carbon);
        Box(root, "Planche", -0.10f, 0, 0.035f, 3.40f, 0.30f, 0.01f, Mat(new Color(0.45f, 0.35f, 0.22f), 0.1f));
        Box(root, "Diffuseur", -1.95f, 0, 0.17f, 0.55f, 1.05f, 0.02f, carbon, -14f);
        Box(root, "Cockpit", 0.30f, 0, 0.66f, 0.85f, 0.50f, 0.04f, carbon);
        Box(root, "Caméra T", -0.30f, 0, 1.13f, 0.10f, 0.12f, 0.05f, stripe);

        // Pilote
        Sphere(root, "Casque", 0.28f, 0, 0.80f, 0.27f, 0.25f, 0.29f, helmet);
        Box(root, "Visière", 0.39f, 0, 0.82f, 0.06f, 0.20f, 0.06f, visor);

        // Halo (titane) : 2 branches latérales + pilier central
        foreach (float sy in new[] { 1f, -1f })
            Bar(root, "Halo", V(0.05f, sy * 0.26f, 0.72f), V(0.55f, sy * 0.20f, 0.90f), 0.035f, carbon);
        Bar(root, "Halo", V(0.55f, 0.20f, 0.90f), V(0.55f, -0.20f, 0.90f), 0.035f, carbon);
        Bar(root, "Halo pilier", V(0.55f, 0f, 0.90f), V(0.95f, 0f, 0.68f), 0.04f, carbon);

        // Aileron avant : 4 éléments étagés + dérives
        for (int k = 0; k < 4; k++)
        {
            float x = 3.25f - 0.13f * k, z = 0.08f + 0.045f * k, chord = 0.26f - 0.04f * k;
            Box(root, "Aileron AV " + k, x - 0.05f, 0, z, chord, 1.96f - 0.12f * k, 0.018f, k == 3 ? accent : carbon, 8f + 7f * k);
        }
        foreach (float sy in new[] { 1f, -1f })
            Box(root, "Dérive AV", 3.05f, sy * 0.99f, 0.17f, 0.62f, 0.015f, 0.22f, carbon);
        Box(root, "Pylône nez", 2.95f, 0, 0.18f, 0.25f, 0.06f, 0.10f, body);

        // Aileron arrière : plan principal + volet (DRS) + beam wing + dérives
        Box(root, "Aileron AR", -2.25f, 0, 0.88f, 0.34f, 1.00f, 0.025f, carbon, 10f);
        Box(root, "Volet AR (DRS)", -2.08f, 0, 0.99f, 0.20f, 1.00f, 0.02f, accent, 28f);
        Box(root, "Beam wing", -2.20f, 0, 0.40f, 0.22f, 0.80f, 0.02f, carbon, 6f);
        foreach (float sy in new[] { 1f, -1f })
            Box(root, "Dérive AR", -2.18f, sy * 0.51f, 0.74f, 0.70f, 0.015f, 0.62f, body);
        Box(root, "Mât aileron", -2.10f, 0, 0.62f, 0.18f, 0.04f, 0.50f, carbon);
        Box(root, "Feu pluie", -2.05f, 0, 0.30f, 0.02f, 0.10f, 0.12f, Mat(new Color(0.9f, 0.05f, 0.05f), 0.9f));

        // Roues (enfants nommés : TwinBootstrap braque « Roue AV G/D ») + suspensions
        Wheel(root, "Roue AV G", Lf, 0.80f, 0.305f, tyre, rim, stripe);
        Wheel(root, "Roue AV D", Lf, -0.80f, 0.305f, tyre, rim, stripe);
        Wheel(root, "Roue AR G", -Lr, 0.775f, 0.405f, tyre, rim, stripe);
        Wheel(root, "Roue AR D", -Lr, -0.775f, 0.405f, tyre, rim, stripe);
        foreach (float sy in new[] { 1f, -1f })
        {
            // triangles supérieur / inférieur + biellette de direction, avant et arrière
            Bar(root, "Triangle sup AV", V(Lf + 0.25f, sy * 0.22f, 0.45f), V(Lf, sy * 0.62f, 0.50f), 0.018f, carbon);
            Bar(root, "Triangle sup AV", V(Lf - 0.35f, sy * 0.28f, 0.45f), V(Lf, sy * 0.62f, 0.50f), 0.018f, carbon);
            Bar(root, "Triangle inf AV", V(Lf + 0.30f, sy * 0.18f, 0.22f), V(Lf, sy * 0.64f, 0.22f), 0.018f, carbon);
            Bar(root, "Triangle inf AV", V(Lf - 0.40f, sy * 0.25f, 0.20f), V(Lf, sy * 0.64f, 0.22f), 0.018f, carbon);
            Bar(root, "Biellette", V(Lf - 0.05f, sy * 0.25f, 0.32f), V(Lf - 0.08f, sy * 0.63f, 0.33f), 0.014f, carbon);
            Bar(root, "Triangle sup AR", V(-Lr + 0.35f, sy * 0.24f, 0.50f), V(-Lr, sy * 0.55f, 0.52f), 0.018f, carbon);
            Bar(root, "Triangle sup AR", V(-Lr - 0.25f, sy * 0.20f, 0.48f), V(-Lr, sy * 0.55f, 0.52f), 0.018f, carbon);
            Bar(root, "Triangle inf AR", V(-Lr + 0.40f, sy * 0.25f, 0.20f), V(-Lr, sy * 0.56f, 0.20f), 0.018f, carbon);
            Bar(root, "Triangle inf AR", V(-Lr - 0.30f, sy * 0.20f, 0.20f), V(-Lr, sy * 0.56f, 0.20f), 0.018f, carbon);
        }
        return root;
    }

    // ---------- outils ----------
    struct Sec { public float x, w, z0, z1, p; }
    static Sec S(float x, float w, float z0, float z1, float p) => new Sec { x = x, w = w, z0 = z0, z1 = z1, p = p };

    // Repère véhicule ROS (x avant, y gauche, z haut) -> local Unity (x droite, y haut, z avant)
    static Vector3 V(float x, float y, float z) => new Vector3(-y, z, x);

    static Material Mat(Color c, float gloss, float metal = 0f)
    {
        var m = new Material(Shader.Find("Standard")) { color = c };
        m.SetFloat("_Glossiness", gloss);
        m.SetFloat("_Metallic", metal);
        return m;
    }

    // Loft fermé de sections super-elliptiques le long de x (rondeur p : 2 = ellipse, grand = carré arrondi)
    static void Loft(GameObject root, string name, Material m, float yc, Sec[] secs)
    {
        const int K = 24;
        int ns = secs.Length;
        var v = new List<Vector3>();
        var t = new List<int>();
        for (int i = 0; i < ns; i++)
        {
            var s = secs[i];
            float zc = 0.5f * (s.z0 + s.z1), hz = 0.5f * (s.z1 - s.z0), hy = 0.5f * s.w;
            for (int j = 0; j < K; j++)
            {
                float a = 2f * Mathf.PI * j / K, c = Mathf.Cos(a), sn = Mathf.Sin(a);
                float y = hy * Mathf.Sign(c) * Mathf.Pow(Mathf.Abs(c), 2f / s.p);
                float z = hz * Mathf.Sign(sn) * Mathf.Pow(Mathf.Abs(sn), 2f / s.p);
                v.Add(V(s.x, yc + y, zc + z));
            }
        }
        for (int i = 0; i < ns - 1; i++)
            for (int j = 0; j < K; j++)
            {
                int a = i * K + j, b = i * K + (j + 1) % K, c = a + K, d = b + K;
                t.AddRange(new[] { a, c, b, b, c, d });
            }
        // bouchons avant / arrière
        foreach (int i in new[] { 0, ns - 1 })
        {
            var s = secs[i];
            int ci = v.Count;
            v.Add(V(s.x, yc, 0.5f * (s.z0 + s.z1)));
            for (int j = 0; j < K; j++)
            {
                int a = i * K + j, b = i * K + (j + 1) % K;
                if (i == 0) t.AddRange(new[] { ci, b, a }); else t.AddRange(new[] { ci, a, b });
            }
        }
        var mesh = new Mesh { vertices = v.ToArray(), triangles = t.ToArray() };
        mesh.RecalculateNormals();
        // orientation : normale sortante (le premier sommet de la 2e section doit pointer hors de l'axe)
        Vector3 axis = V(secs[1].x, yc, 0.5f * (secs[1].z0 + secs[1].z1));
        if (Vector3.Dot(mesh.normals[K], v[K] - axis) < 0)
        {
            var tr = mesh.triangles;
            for (int k = 0; k < tr.Length; k += 3) (tr[k + 1], tr[k + 2]) = (tr[k + 2], tr[k + 1]);
            mesh.triangles = tr;
            mesh.RecalculateNormals();
        }
        mesh.RecalculateBounds();
        var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
        go.transform.SetParent(root.transform, false);
        go.GetComponent<MeshFilter>().mesh = mesh;
        go.GetComponent<MeshRenderer>().sharedMaterial = m;
    }

    static GameObject Prim(PrimitiveType p, GameObject root, string name, Material m)
    {
        var go = GameObject.CreatePrimitive(p);
        go.name = name;
        Object.Destroy(go.GetComponent<Collider>());
        go.transform.SetParent(root.transform, false);
        go.GetComponent<Renderer>().sharedMaterial = m;
        return go;
    }

    // pitch : incidence (degrés, bord d'attaque vers le haut) pour les ailerons
    static void Box(GameObject root, string name, float x, float y, float z, float lx, float ly, float lz, Material m, float pitch = 0f)
    {
        var go = Prim(PrimitiveType.Cube, root, name, m);
        go.transform.localPosition = V(x, y, z);
        go.transform.localRotation = Quaternion.Euler(-pitch, 0, 0);
        go.transform.localScale = new Vector3(ly, lz, lx);
    }

    static void Sphere(GameObject root, string name, float x, float y, float z, float lx, float ly, float lz, Material m)
    {
        var go = Prim(PrimitiveType.Sphere, root, name, m);
        go.transform.localPosition = V(x, y, z);
        go.transform.localScale = new Vector3(ly, lz, lx);
    }

    static void Bar(GameObject root, string name, Vector3 a, Vector3 b, float r, Material m)
    {
        var go = Prim(PrimitiveType.Cylinder, root, name, m);
        go.transform.localPosition = 0.5f * (a + b);
        go.transform.localRotation = Quaternion.FromToRotation(Vector3.up, b - a);
        go.transform.localScale = new Vector3(2 * r, 0.5f * (b - a).magnitude, 2 * r);
    }

    static void Wheel(GameObject root, string name, float x, float y, float width, Material tyre, Material rim, Material stripe)
    {
        var go = Prim(PrimitiveType.Cylinder, root, name, tyre);  // axe y, hauteur 2 par défaut
        go.transform.localPosition = V(x, y, Rw);
        go.transform.localRotation = Quaternion.Euler(0, 0, 90);   // axe de roue latéral
        go.transform.localScale = new Vector3(2 * Rw, width / 2f, 2 * Rw);
        // jante 18" (Ø 0,46 m) + enjoliveur, et bande de flanc colorée, en enfants (suivent le braquage)
        float sx = 1f / (2 * Rw), sy = 2f / width;
        var rimGo = Prim(PrimitiveType.Cylinder, go, "Jante", rim);
        rimGo.transform.localScale = new Vector3(0.46f * sx, 1.02f, 0.46f * sx);
        var band = Prim(PrimitiveType.Cylinder, go, "Bande pneu", stripe);
        band.transform.localScale = new Vector3(0.60f * sx, 1.01f, 0.60f * sx);
        var inner = Prim(PrimitiveType.Cylinder, go, "Flanc", tyre);
        inner.transform.localScale = new Vector3(0.56f * sx, 1.015f, 0.56f * sx);
        _ = sy;
    }
}
