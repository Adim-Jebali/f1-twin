// Monte toute la scène au lancement (aucun fichier de scène à configurer) :
// piste de Monza générée depuis StreamingAssets/monza.csv, monoplace F1 générique, caméra de poursuite,
// abonnement ROS 2 à /odom (publié par le nœud C++ f1_dynamics, seule source de vérité de la physique).
//
// Repères : ROS (x avant, y gauche, z haut, main droite) -> Unity (x droite, y haut, z avant, main gauche).
// Pour une piste plate : Unity (x, y, z) = (-y_ros, h, x_ros) et lacet Unity = -psi_ros (en degrés),
// ce qui correspond à la conversion FLU du ROS-TCP-Connector.
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using RosMessageTypes.Nav;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

public class TwinBootstrap : MonoBehaviour
{
    // Locale fr/ar : la virgule décimale casse le JSON envoyé au ROS-TCP-Endpoint.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ForceInvariantCulture()
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (FindObjectOfType<TwinBootstrap>() == null)
            new GameObject("F1Twin").AddComponent<TwinBootstrap>();
    }

    public string odomTopic = "/odom";
    Transform car;
    Vector3 targetPos;
    Quaternion targetRot = Quaternion.identity;
    bool hasPose;
    Transform wheelFL, wheelFR;
    float targetSteer, steer;

    public static Vector3 RosToUnity(double x, double y, double z = 0) =>
        new Vector3((float)-y, (float)z, (float)x);

    void Start()
    {
        Application.runInBackground = true;   // capteurs (LiDAR, caméra) à cadence normale même fenêtre réduite
        QualitySettings.vSyncCount = 1;
        RenderSettings.ambientLight = new Color(0.55f, 0.58f, 0.62f);
        Camera.main?.gameObject.SetActive(false);

        var sun = new GameObject("Soleil").AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.intensity = 1.1f;
        sun.shadows = LightShadows.Soft;
        sun.transform.rotation = Quaternion.Euler(50, -30, 0);

        TrackBuilder.Build(Path.Combine(Application.streamingAssetsPath, "monza.csv"), transform);
        TrackDecor.Build(transform, sun);
        OsmBuilder.Build(transform);   // bâtiments, tribunes, bois, routes réels (OpenStreetMap)
        car = F1CarBuilder.Build(transform).transform;
        var first = TrackBuilder.FirstPose;
        car.SetPositionAndRotation(first.Item1, first.Item2);
        wheelFL = car.Find("Roue AV G"); wheelFR = car.Find("Roue AV D");
        car.gameObject.AddComponent<SensorSuite>();   // LiDAR 3D, caméra RGB, segmentation -> ROS 2

        var cam = new GameObject("Camera poursuite").AddComponent<Camera>();
        cam.farClipPlane = 4000f;
        cam.fieldOfView = 60f;
        cam.gameObject.AddComponent<ChaseCamera>().target = car;

        var ros = ROSConnection.GetOrCreateInstance();  // IP/port : menu Robotics > ROS Settings (défaut 127.0.0.1:10000)
        if (System.Environment.GetEnvironmentVariable("F1_DEMO") == "1") ros.ShowHud = false;   // démo : image sans le bandeau ROS
        ros.Subscribe<OdometryMsg>(odomTopic, OnOdom);
    }

    void OnOdom(OdometryMsg m)
    {
        var p = m.pose.pose.position;
        var q = m.pose.pose.orientation;
        double psi = System.Math.Atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        targetPos = RosToUnity(p.x, p.y);
        targetRot = Quaternion.Euler(0f, (float)(-psi * Mathf.Rad2Deg), 0f);
        // braquage cinématique estimé : delta = atan(r L / v), empattement 3.6 m
        double v = m.twist.twist.linear.x, r = m.twist.twist.angular.z;
        if (System.Math.Abs(v) > 2.0) targetSteer = (float)(-System.Math.Atan(r * 3.6 / v) * Mathf.Rad2Deg);
        hasPose = true;
        // tampon horodaté (temps de simulation) : l'affichage interpole entre deux poses au lieu de suivre
        // des messages qui arrivent par paquets via TCP (cause des à-coups à haute vitesse)
        double ts = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec;
        if (snaps.Count == 0 || ts > snaps[snaps.Count - 1].t) snaps.Add((ts, targetPos, targetRot));
        if (snaps.Count > 64) snaps.RemoveRange(0, snaps.Count - 64);
        // pose exacte + horodatage de la simulation : les capteurs Unity sont générés à cette pose, pas à la pose lissée
        ExactPos = targetPos; ExactRot = targetRot; ExactStamp = m.header.stamp; HasExact = true;
    }

    public static Vector3 ExactPos;
    public static Quaternion ExactRot;
    public static RosMessageTypes.BuiltinInterfaces.TimeMsg ExactStamp;
    public static bool HasExact;

    readonly System.Collections.Generic.List<(double t, Vector3 p, Quaternion q)> snaps = new();
    double renderT = -1;
    const double Delay = 0.04;   // l'affichage a 40 ms de retard sur la simulation : toujours deux poses autour

    void Update()
    {
        if (!hasPose || car == null || snaps.Count == 0) return;
        double latest = snaps[snaps.Count - 1].t;
        // horloge d'affichage : avance au rythme des images, recalée doucement sur (dernière pose - Delay)
        if (renderT < 0 || System.Math.Abs(latest - Delay - renderT) > 0.5) renderT = latest - Delay;
        renderT += Time.deltaTime + 0.1 * (latest - Delay - renderT) * Time.deltaTime * 10.0;
        int i = snaps.FindLastIndex(x => x.t <= renderT);
        if (i < 0) { car.position = snaps[0].p; car.rotation = snaps[0].q; }
        else if (i >= snaps.Count - 1) { car.position = snaps[i].p; car.rotation = snaps[i].q; }
        else
        {
            var a0 = snaps[i]; var a1 = snaps[i + 1];
            float u = (float)((renderT - a0.t) / (a1.t - a0.t));
            car.position = Vector3.LerpUnclamped(a0.p, a1.p, u);
            car.rotation = Quaternion.Slerp(a0.q, a1.q, u);
        }
        // roues : braquage estimé lissé (le lacet mesuré est bruité, le facteur visuel x6 l'amplifiait)
        steer = Mathf.Lerp(steer, Mathf.Clamp(targetSteer * 6f, -25f, 25f), 1f - Mathf.Exp(-8f * Time.deltaTime));  // x6 : rapport visuel roue (braquage réel faible à haute vitesse)
        if (wheelFL != null) wheelFL.localRotation = Quaternion.Euler(0, steer, 90);
        if (wheelFR != null) wheelFR.localRotation = Quaternion.Euler(0, steer, 90);
    }
}

public static class TrackBuilder
{
    public static (Vector3, Quaternion) FirstPose;
    public static Vector3[] Center, Left, Right;

    public static void Build(string csvPath, Transform parent)
    {
        var pts = new List<Vector3>();
        var wl = new List<float>();
        var wr = new List<float>();
        foreach (var line in File.ReadAllLines(csvPath))
        {
            if (line.Length == 0 || !char.IsDigit(line[0]) && line[0] != '-') continue;  // saute l'en-tête
            var c = line.Split(',');
            double x = double.Parse(c[1], CultureInfo.InvariantCulture);
            double y = double.Parse(c[2], CultureInfo.InvariantCulture);
            pts.Add(TwinBootstrap.RosToUnity(x, y));
            wl.Add(float.Parse(c[3], CultureInfo.InvariantCulture));
            wr.Add(float.Parse(c[4], CultureInfo.InvariantCulture));
        }
        int n = pts.Count;
        var left = new Vector3[n];
        var right = new Vector3[n];
        for (int i = 0; i < n; i++)
        {
            Vector3 t = (pts[(i + 1) % n] - pts[(i - 1 + n) % n]).normalized;
            Vector3 lft = Vector3.Cross(t, Vector3.up);  // gauche (repère main gauche : avant x haut = gauche)
            left[i] = pts[i] + lft * wl[i];
            right[i] = pts[i] - lft * wr[i];
        }
        FirstPose = (pts[0], Quaternion.LookRotation(pts[1] - pts[0], Vector3.up));
        Center = pts.ToArray(); Left = left; Right = right;

        Strip("Asphalte", left, right, 0.0f, new Color(0.18f, 0.18f, 0.2f), parent);
        // vibreurs rouge et blanc d'1 m de chaque côté, herbe autour
        Strip("Vibreur gauche", Offset(left, right, -1f), left, 0.01f, new Color(0.8f, 0.1f, 0.1f), parent);
        Strip("Vibreur droit", right, Offset(right, left, -1f), 0.01f, new Color(0.8f, 0.1f, 0.1f), parent);
        var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
        ground.name = "Herbe";
        ground.transform.SetParent(parent);
        Vector3 c0 = Vector3.zero;
        foreach (var p in pts) c0 += p / n;
        ground.transform.position = c0 + Vector3.down * 0.05f;
        ground.transform.localScale = new Vector3(400, 1, 400);
        ground.GetComponent<Renderer>().material.color = new Color(0.22f, 0.42f, 0.18f);
    }

    static Vector3[] Offset(Vector3[] edge, Vector3[] other, float d)
    {
        var o = new Vector3[edge.Length];
        for (int i = 0; i < edge.Length; i++) o[i] = edge[i] + (edge[i] - other[i]).normalized * -d;
        return o;
    }

    static void Strip(string name, Vector3[] a, Vector3[] b, float h, Color col, Transform parent)
    {
        int n = a.Length;
        var v = new Vector3[2 * n];
        var tris = new List<int>(6 * n);
        for (int i = 0; i < n; i++)
        {
            v[2 * i] = a[i] + Vector3.up * h;
            v[2 * i + 1] = b[i] + Vector3.up * h;
            int j = (i + 1) % n;
            tris.AddRange(new[] { 2 * i, 2 * j, 2 * i + 1, 2 * i + 1, 2 * j, 2 * j + 1 });
        }
        var mesh = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32, vertices = v };
        mesh.SetTriangles(tris, 0);
        mesh.RecalculateNormals();
        var go = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
        go.transform.SetParent(parent);
        go.GetComponent<MeshFilter>().mesh = mesh;
        var mat = new Material(Shader.Find("Standard")) { color = col };
        mat.SetFloat("_Glossiness", 0.15f);
        go.GetComponent<MeshRenderer>().material = mat;
        // double face : les deux sens d'enroulement selon le côté
        var back = Object.Instantiate(go, parent);
        var m2 = Object.Instantiate(mesh);
        var t2 = m2.triangles;
        for (int k = 0; k < t2.Length; k += 3) (t2[k + 1], t2[k + 2]) = (t2[k + 2], t2[k + 1]);
        m2.triangles = t2;
        m2.RecalculateNormals();
        back.GetComponent<MeshFilter>().mesh = m2;
    }
}

public class ChaseCamera : MonoBehaviour
{
    public Transform target;
    public float distance = 6.2f, height = 1.8f;

    void LateUpdate()
    {
        if (target == null) return;
        Vector3 want = target.position - target.forward * distance + Vector3.up * height;
        transform.position = want;  // caméra rigide : la voiture est déjà lissée, un second filtre la faisait « vibrer » à l'écran
        transform.LookAt(target.position + target.forward * 3f + Vector3.up * 0.7f);
    }
}
