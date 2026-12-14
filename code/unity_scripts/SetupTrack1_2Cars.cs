using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public static class SetupTrack1_2Cars
{
    [MenuItem("AutoDRIVE/Setup Track 1 (2 Cars)")]
    public static void Run()
    {
        const string singleScenePath = "Assets/Scenes/F1TENTH_Track1.unity";
        const string twoCarScenePath = "Assets/Scenes/F1TENTH_Track1_2Cars.unity";

        // Always rebuild F1TENTH_Track1 cleanly so Car 1 spawn matches latest SetupTrack1
        SetupTrack1.Run();

        Scene scene = EditorSceneManager.OpenScene(singleScenePath, OpenSceneMode.Single);
        if (!scene.IsValid())
        {
            Debug.LogError("Could not open Track 1 scene: " + singleScenePath);
            return;
        }

        EditorSceneManager.SaveScene(scene, twoCarScenePath);
        scene = EditorSceneManager.OpenScene(twoCarScenePath, OpenSceneMode.Single);

        Socket sock = null;
        foreach (Socket s in Resources.FindObjectsOfTypeAll<Socket>())
        {
            if (s.gameObject.scene == scene)
            {
                sock = s;
                break;
            }
        }
        if (sock == null || sock.VehicleControllers == null || sock.VehicleControllers.Length == 0 || sock.VehicleControllers[0] == null)
        {
            Debug.LogError("Could not find Socket with VehicleControllers[0] in scene.");
            return;
        }

        GameObject car1 = sock.VehicleControllers[0].transform.root.gameObject;

        GameObject oldCar2 = GameObject.Find("F1TENTH_2");
        if (oldCar2 != null)
        {
            Object.DestroyImmediate(oldCar2);
        }

        // Place Car 2 1.45m behind Car 1 on Track 1 straight at verified 0.80m clearance: ROS (-2.65, -6.60) => Unity (+6.60, -2.65)
        GameObject car2 = Object.Instantiate(car1);
        car2.name = "F1TENTH_2";
        car2.transform.position = new Vector3(6.60f, car1.transform.position.y, -2.65f);
        car2.transform.rotation = car1.transform.rotation;

        // Tint Car 2 body cyan so both cars stand out clearly in Trackcam
        foreach (MeshRenderer mr in car2.GetComponentsInChildren<MeshRenderer>(true))
        {
            string n = mr.gameObject.name.ToLower();
            if (n.Contains("wheel") || n.Contains("tire")) continue;
            if (mr.sharedMaterial != null)
            {
                Material matCopy = new Material(mr.sharedMaterial);
                matCopy.color = new Color(0.15f, 0.85f, 1.0f, 1.0f);
                mr.sharedMaterial = matCopy;
            }
        }

        VehicleController ctrl1 = sock.VehicleControllers[0];
        VehicleController ctrl2 = car2.GetComponentInChildren<VehicleController>(true);

        WheelEncoder left1 = (sock.LeftWheelEncoders != null && sock.LeftWheelEncoders.Length > 0) ? sock.LeftWheelEncoders[0] : null;
        WheelEncoder right1 = (sock.RightWheelEncoders != null && sock.RightWheelEncoders.Length > 0) ? sock.RightWheelEncoders[0] : null;
        WheelEncoder left2 = null, right2 = null;
        foreach (WheelEncoder we in car2.GetComponentsInChildren<WheelEncoder>(true))
        {
            if (left1 != null && we.gameObject.name == left1.gameObject.name) left2 = we;
            if (right1 != null && we.gameObject.name == right1.gameObject.name) right2 = we;
        }

        GPS gps1 = (sock.PositioningSystems != null && sock.PositioningSystems.Length > 0) ? sock.PositioningSystems[0] : car1.GetComponentInChildren<GPS>(true);
        GPS gps2 = car2.GetComponentInChildren<GPS>(true);

        IMU imu1 = (sock.InertialMeasurementUnits != null && sock.InertialMeasurementUnits.Length > 0) ? sock.InertialMeasurementUnits[0] : car1.GetComponentInChildren<IMU>(true);
        IMU imu2 = car2.GetComponentInChildren<IMU>(true);

        LIDAR lidar1 = (sock.LIDARUnits != null && sock.LIDARUnits.Length > 0) ? sock.LIDARUnits[0] : car1.GetComponentInChildren<LIDAR>(true);
        LIDAR lidar2 = car2.GetComponentInChildren<LIDAR>(true);

        sock.VehicleControllers = new VehicleController[] { ctrl1, ctrl2 };
        if (sock.VehicleRigidBodies != null && sock.VehicleRigidBodies.Length > 0)
        {
            sock.VehicleRigidBodies = new Rigidbody[] {
                car1.GetComponentInChildren<Rigidbody>(true),
                car2.GetComponentInChildren<Rigidbody>(true)
            };
        }
        if (left1 != null && left2 != null) sock.LeftWheelEncoders = new WheelEncoder[] { left1, left2 };
        if (right1 != null && right2 != null) sock.RightWheelEncoders = new WheelEncoder[] { right1, right2 };
        if (gps1 != null && gps2 != null) sock.PositioningSystems = new GPS[] { gps1, gps2 };
        if (imu1 != null && imu2 != null) sock.InertialMeasurementUnits = new IMU[] { imu1, imu2 };
        if (lidar1 != null && lidar2 != null) sock.LIDARUnits = new LIDAR[] { lidar1, lidar2 };
        sock.FrontCameras = new Camera[0];
        sock.RearCameras = new Camera[0];

        foreach (DrivingMode dm in Resources.FindObjectsOfTypeAll<DrivingMode>())
        {
            if (dm.gameObject.scene != scene) continue;
            dm.VehicleControllers = new VehicleController[] { ctrl1, ctrl2 };
        }

        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene, twoCarScenePath);
        Debug.Log("Track 1 (2 Cars) scene created & saved: " + twoCarScenePath + ". Switch to Trackcam and press Play!");
    }
}
