// Capteurs extéroceptifs de la monoplace, publiés vers ROS 2 via ROS-TCP-Connector :
//  - LiDAR 3D 32 canaux x 1024 pas, 10 Hz, portée 200 m (RaycastCommand, jobs) -> /sensors/lidar/points (PointCloud2)
//  - Caméra RGB 640x360, 10 Hz, FOV 70°                                       -> /sensors/camera/image_raw (rgb8)
//  - Caméra de segmentation sémantique (même pose, couleurs de classe)         -> /sensors/segmentation/image_raw
// Les capteurs proprioceptifs (IMU, GNSS, roue) sont simulés côté ROS (f1_sensors, C++).
// Repères : capteurs en ROS (x avant, y gauche, z haut) ; Unity (x droite, y haut, z avant).
using System;
using System.Collections.Generic;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Collections;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

public class SensorSuite : MonoBehaviour
{
    public float rate = 10f;
    public int lidarChannels = 32, lidarColumns = 1024;
    public float lidarMinElev = -15f, lidarMaxElev = 5f, lidarRange = 200f;
    public int camWidth = 640, camHeight = 360;
    public float camFov = 70f;

    // classes de segmentation (couleurs type Cityscapes) ; l'ordre sert d'identifiant
    public static readonly (string cls, Color32 col, string[] prefixes)[] Classes =
    {
        ("piste", new Color32(128, 64, 128, 255), new[] { "Asphalte" }),
        ("ligne", new Color32(255, 255, 255, 255), new[] { "Ligne" }),
        ("vibreur", new Color32(255, 0, 0, 255), new[] { "Vibreur" }),
        ("degagement", new Color32(0, 255, 128, 255), new[] { "Dégagement" }),
        ("herbe", new Color32(152, 251, 152, 255), new[] { "Herbe", "Prairies" }),
        ("barriere", new Color32(190, 153, 153, 255), new[] { "Rail", "Muret" }),
        ("batiment", new Color32(70, 70, 70, 255), new[] { "Murs", "Toits", "Tribune", "Toit", "Poteau", "Portique" }),
        ("vegetation", new Color32(107, 142, 35, 255), new[] { "Feuillages", "Troncs" }),
        ("route", new Color32(244, 35, 232, 255), new[] { "Routes" }),
        ("eau", new Color32(0, 0, 230, 255), new[] { "Eau" }),
        ("panneau", new Color32(220, 220, 0, 255), new[] { "Panneau" }),
        ("voiture", new Color32(0, 0, 142, 255), new string[0]),
    };

    ROSConnection ros;
    Camera rgbCam, segCam;
    RenderTexture rgbRT, segRT;
    Texture2D readTex;
    float next;
    Transform lidar;
    byte[] cloud;
    NativeArray<RaycastCommand> cmds;
    NativeArray<RaycastHit> hits;
    Vector3[] dirs;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PointCloud2Msg>("/sensors/lidar/points");
        ros.RegisterPublisher<ImageMsg>("/sensors/camera/image_raw");
        ros.RegisterPublisher<ImageMsg>("/sensors/segmentation/image_raw");

        // Colliders sur l'environnement (pas sur la voiture) pour le LiDAR ; couleurs de classe pour la segmentation
        var root = transform.parent;
        var mpb = new MaterialPropertyBlock();
        foreach (var mr in root.GetComponentsInChildren<MeshRenderer>(true))
        {
            bool isCar = mr.transform.IsChildOf(transform) || mr.GetComponentInParent<Opponents>() != null;
            if (!isCar && mr.GetComponent<Collider>() == null && mr.GetComponent<MeshFilter>() != null)
                mr.gameObject.AddComponent<MeshCollider>();
            mpb.SetColor("_SegColor", isCar ? (Color)Classes[Classes.Length - 1].col : ClassColor(mr.name));
            mr.SetPropertyBlock(mpb);
        }

        // Caméras montées sur la boîte à air (T-cam), rendues à la demande
        rgbCam = MakeCam("Caméra RGB", out rgbRT);
        segCam = MakeCam("Caméra segmentation", out segRT);
        segCam.clearFlags = CameraClearFlags.SolidColor;
        segCam.backgroundColor = Color.black;
        segCam.allowMSAA = false;
        segCam.SetReplacementShader(Shader.Find("Hidden/F1Seg"), "RenderType");
        readTex = new Texture2D(camWidth, camHeight, TextureFormat.RGB24, false);

        // LiDAR au sommet de l'arceau
        lidar = new GameObject("LiDAR").transform;
        lidar.SetParent(transform, false);
        lidar.localPosition = new Vector3(0f, 1.25f, -0.25f);
        int n = lidarChannels * lidarColumns;
        dirs = new Vector3[n];
        for (int c = 0; c < lidarChannels; c++)
        {
            float el = Mathf.Lerp(lidarMinElev, lidarMaxElev, c / (float)(lidarChannels - 1)) * Mathf.Deg2Rad;
            for (int k = 0; k < lidarColumns; k++)
            {
                float az = 2f * Mathf.PI * k / lidarColumns;
                dirs[c * lidarColumns + k] = new Vector3(Mathf.Sin(az) * Mathf.Cos(el), Mathf.Sin(el), Mathf.Cos(az) * Mathf.Cos(el));
            }
        }
        cmds = new NativeArray<RaycastCommand>(n, Allocator.Persistent);
        hits = new NativeArray<RaycastHit>(n, Allocator.Persistent);
        cloud = new byte[n * 16];
    }

    static Color ClassColor(string objName)
    {
        foreach (var c in Classes)
            foreach (var p in c.prefixes)
                if (objName.StartsWith(p, StringComparison.Ordinal)) return c.col;
        return Color.black;  // non étiqueté
    }

    Camera MakeCam(string name, out RenderTexture rt)
    {
        var go = new GameObject(name);
        go.transform.SetParent(transform, false);
        go.transform.localPosition = new Vector3(0f, 1.18f, -0.30f);
        var cam = go.AddComponent<Camera>();
        cam.fieldOfView = camFov * camHeight / camWidth * 1.3f;  // FOV horizontal ~70°
        cam.nearClipPlane = 0.3f;
        cam.farClipPlane = 600f;
        rt = new RenderTexture(camWidth, camHeight, 24, RenderTextureFormat.ARGB32);
        cam.targetTexture = rt;
        cam.enabled = false;
        return cam;
    }

    void OnDestroy()
    {
        if (cmds.IsCreated) cmds.Dispose();
        if (hits.IsCreated) hits.Dispose();
    }

    void LateUpdate()
    {
        if (Time.time < next) return;
        if (!TwinBootstrap.HasExact) return;
        next = Time.time + 1f / rate;
        // Les capteurs sont générés à la pose exacte de la dernière odométrie, horodatés avec son temps de simulation :
        // sinon le lissage d'affichage et la latence TCP décalent les mesures de plusieurs mètres à 300 km/h.
        var shownPos = transform.position;
        var shownRot = transform.rotation;
        transform.SetPositionAndRotation(TwinBootstrap.ExactPos, TwinBootstrap.ExactRot);
        var header = new HeaderMsg { stamp = TwinBootstrap.ExactStamp };
        PublishLidar(header);
        PublishImage(rgbCam, rgbRT, "/sensors/camera/image_raw", header, "camera_link");
        PublishImage(segCam, segRT, "/sensors/segmentation/image_raw", header, "camera_link");
        transform.SetPositionAndRotation(shownPos, shownRot);
    }

    static HeaderMsg Header()
    {
        var now = DateTimeOffset.UtcNow;
        long ns = (now.ToUnixTimeMilliseconds() % 1000) * 1000000;
        return new HeaderMsg { stamp = new TimeMsg((int)now.ToUnixTimeSeconds(), (uint)ns) };
    }

    void PublishLidar(HeaderMsg h)
    {
        Vector3 o = lidar.position;
        Quaternion q = lidar.rotation;
        var qp = QueryParameters.Default;
        for (int i = 0; i < dirs.Length; i++) cmds[i] = new RaycastCommand(o, q * dirs[i], qp, lidarRange);
        RaycastCommand.ScheduleBatch(cmds, hits, 256, 1).Complete();
        int count = 0;
        Quaternion inv = Quaternion.Inverse(q);
        for (int i = 0; i < hits.Length; i++)
        {
            if (hits[i].colliderInstanceID == 0) continue;
            Vector3 p = inv * (hits[i].point - o);                // repère LiDAR (Unity)
            float x = p.z, y = -p.x, z = p.y, intensity = 1f - hits[i].distance / lidarRange;
            int b = count * 16;
            Buffer.BlockCopy(BitConverter.GetBytes(x), 0, cloud, b, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(y), 0, cloud, b + 4, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(z), 0, cloud, b + 8, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(intensity), 0, cloud, b + 12, 4);
            count++;
        }
        var data = new byte[count * 16];
        Buffer.BlockCopy(cloud, 0, data, 0, data.Length);
        h.frame_id = "lidar_link";
        var fields = new[]
        {
            new PointFieldMsg("x", 0, PointFieldMsg.FLOAT32, 1), new PointFieldMsg("y", 4, PointFieldMsg.FLOAT32, 1),
            new PointFieldMsg("z", 8, PointFieldMsg.FLOAT32, 1), new PointFieldMsg("intensity", 12, PointFieldMsg.FLOAT32, 1),
        };
        ros.Publish("/sensors/lidar/points", new PointCloud2Msg(h, 1, (uint)count, fields, false, 16, (uint)data.Length, data, true));
    }

    void PublishImage(Camera cam, RenderTexture rt, string topic, HeaderMsg h, string frame)
    {
        cam.Render();
        var prev = RenderTexture.active;
        RenderTexture.active = rt;
        readTex.ReadPixels(new Rect(0, 0, camWidth, camHeight), 0, 0, false);
        RenderTexture.active = prev;
        var raw = readTex.GetRawTextureData();
        // Unity : origine en bas à gauche ; ROS : en haut à gauche -> retournement vertical
        var data = new byte[raw.Length];
        int row = camWidth * 3;
        for (int y = 0; y < camHeight; y++) Buffer.BlockCopy(raw, y * row, data, (camHeight - 1 - y) * row, row);
        var hdr = new HeaderMsg { stamp = h.stamp, frame_id = frame };
        ros.Publish(topic, new ImageMsg(hdr, (uint)camHeight, (uint)camWidth, "rgb8", 0, (uint)row, data));
    }
}
