// Monoplace F1 générique (sans marque), même géométrie que src/f1_bringup/urdf/f1_car.urdf.xacro.
// Pivot = centre de gravité au sol ; avant = +z Unity ; lf = 1,98 m, lr = 1,62 m (comme f1_dynamics).
// Pour une apparence plus fine : remplacer par un modèle .fbx libre de droits (CC0) en enfant de "F1".
using UnityEngine;

public static class F1CarBuilder
{
    const float Lf = 1.98f, Lr = 1.62f, Rw = 0.36f;

    public static GameObject Build(Transform parent)
    {
        var root = new GameObject("F1");
        root.transform.SetParent(parent);
        var livery = Mat(new Color(0.05f, 0.10f, 0.35f), 0.7f);
        var accent = Mat(new Color(0.95f, 0.10f, 0.10f), 0.6f);
        var carbon = Mat(new Color(0.08f, 0.08f, 0.08f), 0.4f);
        var tyre = Mat(new Color(0.03f, 0.03f, 0.03f), 0.1f);

        // (nom, centre x avant / y gauche / z haut en repère véhicule ROS, taille longueur/largeur/hauteur, matériau)
        Box(root, "Monocoque", 0.35f, 0, 0.38f, 2.6f, 0.80f, 0.42f, livery);
        Box(root, "Nez", 2.15f, 0, 0.30f, 1.3f, 0.36f, 0.22f, livery);
        Box(root, "Pontons", -0.15f, 0, 0.34f, 1.6f, 1.45f, 0.40f, livery);
        Box(root, "Capot moteur", -0.75f, 0, 0.66f, 1.5f, 0.45f, 0.38f, livery);
        Box(root, "Prise d'air", 0.05f, 0, 0.92f, 0.45f, 0.30f, 0.30f, accent);
        Box(root, "Halo", 0.55f, 0, 0.86f, 0.60f, 0.08f, 0.06f, carbon);
        Box(root, "Fond plat", 0.0f, 0, 0.08f, 4.0f, 1.55f, 0.03f, carbon);
        Box(root, "Aileron avant", Lf + 0.75f, 0, 0.12f, 0.45f, 1.95f, 0.04f, accent);
        Box(root, "Volet avant", Lf + 0.60f, 0, 0.20f, 0.30f, 1.90f, 0.03f, livery);
        Box(root, "Dérive AV G", Lf + 0.70f, 0.97f, 0.16f, 0.55f, 0.02f, 0.16f, carbon);
        Box(root, "Dérive AV D", Lf + 0.70f, -0.97f, 0.16f, 0.55f, 0.02f, 0.16f, carbon);
        Box(root, "Aileron arrière", -Lr - 0.45f, 0, 0.92f, 0.30f, 1.00f, 0.04f, accent);
        Box(root, "Volet arrière (DRS)", -Lr - 0.32f, 0, 1.00f, 0.15f, 1.00f, 0.03f, livery);
        Box(root, "Dérive AR G", -Lr - 0.42f, 0.51f, 0.80f, 0.55f, 0.02f, 0.45f, carbon);
        Box(root, "Dérive AR D", -Lr - 0.42f, -0.51f, 0.80f, 0.55f, 0.02f, 0.45f, carbon);
        Box(root, "Mât", -Lr - 0.30f, 0, 0.65f, 0.15f, 0.05f, 0.50f, carbon);
        Wheel(root, "Roue AV G", Lf, 0.80f, 0.305f, tyre);
        Wheel(root, "Roue AV D", Lf, -0.80f, 0.305f, tyre);
        Wheel(root, "Roue AR G", -Lr, 0.775f, 0.405f, tyre);
        Wheel(root, "Roue AR D", -Lr, -0.775f, 0.405f, tyre);
        return root;
    }

    static Material Mat(Color c, float gloss)
    {
        var m = new Material(Shader.Find("Standard")) { color = c };
        m.SetFloat("_Glossiness", gloss);
        return m;
    }

    // Repère véhicule ROS (x avant, y gauche, z haut) -> local Unity (x droite, y haut, z avant)
    static Vector3 V(float x, float y, float z) => new Vector3(-y, z, x);

    static void Box(GameObject root, string name, float x, float y, float z, float lx, float ly, float lz, Material m)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
        go.name = name;
        Object.Destroy(go.GetComponent<Collider>());
        go.transform.SetParent(root.transform, false);
        go.transform.localPosition = V(x, y, z);
        go.transform.localScale = new Vector3(ly, lz, lx);
        go.GetComponent<Renderer>().sharedMaterial = m;
    }

    static void Wheel(GameObject root, string name, float x, float y, float width, Material m)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Cylinder);  // axe y, hauteur 2 par défaut
        go.name = name;
        Object.Destroy(go.GetComponent<Collider>());
        go.transform.SetParent(root.transform, false);
        go.transform.localPosition = V(x, y, Rw);
        go.transform.localRotation = Quaternion.Euler(0, 0, 90);   // axe de roue latéral
        go.transform.localScale = new Vector3(2 * Rw, width / 2f, 2 * Rw);
        go.GetComponent<Renderer>().sharedMaterial = m;
    }
}
