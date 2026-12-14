using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public static class SetupTrack1
{
    [MenuItem("AutoDRIVE/Setup Track 1 Scene")]
    public static void Run()
    {
        const string baseScenePath = "Assets/Scenes/F1TENTH.unity";
        const string targetScenePath = "Assets/Scenes/F1TENTH_Track1.unity";
        const string trackFbxPath = "Assets/My Maps/Track1_F1Tenth.fbx";

        Scene scene = EditorSceneManager.OpenScene(baseScenePath, OpenSceneMode.Single);
        if (!scene.IsValid())
        {
            Debug.LogError("Could not open base scene: " + baseScenePath);
            return;
        }

        // Save immediately as F1TENTH_Track1 so the original scene stays untouched
        EditorSceneManager.SaveScene(scene, targetScenePath);
        scene = EditorSceneManager.OpenScene(targetScenePath, OpenSceneMode.Single);

        GameObject infra = GameObject.Find("Infrastructure");
        if (infra != null)
        {
            infra.SetActive(false);
        }

        GameObject floor = GameObject.Find("Floor");
        if (floor != null)
        {
            floor.SetActive(true);
        }

        GameObject existingTrack = GameObject.Find("Track1_F1Tenth");
        if (existingTrack != null)
        {
            Object.DestroyImmediate(existingTrack);
        }

        GameObject trackPrefab = AssetDatabase.LoadAssetAtPath<GameObject>(trackFbxPath);
        if (trackPrefab == null)
        {
            AssetDatabase.ImportAsset(trackFbxPath, ImportAssetOptions.ForceUpdate);
            trackPrefab = AssetDatabase.LoadAssetAtPath<GameObject>(trackFbxPath);
        }
        if (trackPrefab == null)
        {
            Debug.LogError("Track1 FBX not found at: " + trackFbxPath);
            return;
        }

        GameObject trackObj = (GameObject)PrefabUtility.InstantiatePrefab(trackPrefab);
        trackObj.name = "Track1_F1Tenth";
        trackObj.transform.position = Vector3.zero;
        trackObj.transform.rotation = Quaternion.identity;

        Renderer finishRenderer = null;
        Bounds trackBounds = new Bounds(Vector3.zero, Vector3.zero);
        bool hasBounds = false;

        foreach (Transform child in trackObj.GetComponentsInChildren<Transform>(true))
        {
            string cname = child.name;
            if (cname == "Barreras_Collider" || cname.Contains("Collider"))
            {
                child.gameObject.layer = 0; // Default layer so LIDAR hits it
                MeshFilter mf = child.GetComponent<MeshFilter>();
                if (mf != null && mf.sharedMesh != null)
                {
                    MeshCollider mc = child.GetComponent<MeshCollider>();
                    if (mc == null) mc = child.gameObject.AddComponent<MeshCollider>();
                    mc.sharedMesh = mf.sharedMesh;
                }
                MeshRenderer mr = child.GetComponent<MeshRenderer>();
                if (mr != null) mr.enabled = false;
            }
            else if (cname == "Linea_Meta")
            {
                MeshCollider oldMc = child.GetComponent<MeshCollider>();
                if (oldMc != null) Object.DestroyImmediate(oldMc);

                BoxCollider bc = child.GetComponent<BoxCollider>();
                if (bc == null) bc = child.gameObject.AddComponent<BoxCollider>();
                bc.isTrigger = true;
                float scaleY = Mathf.Max(0.01f, Mathf.Abs(child.lossyScale.y));
                bc.size = new Vector3(bc.size.x, Mathf.Max(bc.size.y, 0.8f / scaleY), bc.size.z);
                bc.center = new Vector3(bc.center.x, 0.3f / scaleY, bc.center.z);

                try { child.gameObject.tag = "Finish Line A"; } catch { }
                int finishLayer = LayerMask.NameToLayer("Finish Line A");
                if (finishLayer >= 0) child.gameObject.layer = finishLayer;

                finishRenderer = child.GetComponent<Renderer>();
            }
            else
            {
                child.gameObject.layer = 0;
            }

            Renderer r = child.GetComponent<Renderer>();
            if (r != null && cname != "Barreras_Collider")
            {
                if (!hasBounds)
                {
                    trackBounds = r.bounds;
                    hasBounds = true;
                }
                else
                {
                    trackBounds.Encapsulate(r.bounds);
                }
            }
        }

        float floorTopY = 0.0f;
        if (floor != null && hasBounds)
        {
            Collider floorCol = floor.GetComponent<Collider>();
            if (floorCol != null)
            {
                floorTopY = floorCol.bounds.max.y;
                float neededX = Mathf.Max(floorCol.bounds.size.x, trackBounds.size.x + 20f);
                float neededZ = Mathf.Max(floorCol.bounds.size.z, trackBounds.size.z + 20f);
                Vector3 ls = floor.transform.localScale;
                float ratioX = neededX / Mathf.Max(0.1f, floorCol.bounds.size.x);
                float ratioZ = neededZ / Mathf.Max(0.1f, floorCol.bounds.size.z);
                floor.transform.localScale = new Vector3(ls.x * ratioX, ls.y, ls.z * ratioZ);
                floor.transform.position = new Vector3(trackBounds.center.x, floor.transform.position.y, trackBounds.center.z);
            }
        }

        if (hasBounds)
        {
            foreach (FollowTarget ft in Resources.FindObjectsOfTypeAll<FollowTarget>())
            {
                if (ft.gameObject.scene != scene) continue;
                if (ft.Target != null)
                {
                    ft.Target.transform.position = new Vector3(trackBounds.center.x, ft.Target.transform.position.y, trackBounds.center.z);
                }
                float span = Mathf.Max(trackBounds.size.x, trackBounds.size.z);
                ft.ZoomOutLimit = Mathf.Max(30f, span * 1.4f);
                ft.ZoomingStep = 0.5f;
                ft.transform.position = new Vector3(trackBounds.center.x, Mathf.Min(ft.ZoomOutLimit, span * 0.9f), trackBounds.center.z);
            }
        }

        GameObject car = null;
        foreach (Socket sock in Resources.FindObjectsOfTypeAll<Socket>())
        {
            if (sock.gameObject.scene != scene) continue;
            if (sock.VehicleControllers != null && sock.VehicleControllers.Length > 0 && sock.VehicleControllers[0] != null)
            {
                car = sock.VehicleControllers[0].transform.root.gameObject;
                break;
            }
        }
        if (car == null) car = GameObject.Find("F1TENTH");

        if (car != null && finishRenderer != null)
        {
            Bounds fb = finishRenderer.bounds;
            // Track 1 Linea_Meta hangs slightly outside bottom wall; Unity X = -ROS_Y => +6.525f puts ROS_Y = -6.525 (centerline!)
            Vector3 spawnPos = new Vector3(6.525f, Mathf.Max(floorTopY + 0.06f, fb.max.y + 0.05f), -1.20f);
            car.transform.position = spawnPos;

            Vector3 fwd = Vector3.forward;
            car.transform.rotation = Quaternion.LookRotation(fwd, Vector3.up);

            Selection.activeGameObject = car;
            if (SceneView.lastActiveSceneView != null)
            {
                SceneView.lastActiveSceneView.FrameSelected();
            }
        }

        foreach (LapTimer lt in Resources.FindObjectsOfTypeAll<LapTimer>())
        {
            if (lt.gameObject.scene != scene) continue;
            if (lt.Checkpoints == null || lt.Checkpoints.Length == 0)
            {
                lt.RacetrackName = "";
            }
        }

        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene, targetScenePath);
        Debug.Log("Track 1 scene setup complete! Saved: " + targetScenePath);
    }
}
