"""MuJoCo viewer 的跟随视角与机体固定视角。"""

import mujoco


def set_camera(camera, model, body_id: int, mode: str) -> None:
    if mode == "follow":
        camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        camera.trackbodyid = body_id
    elif mode == "fpv":
        camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "vehicle/fpv")
        if camera_id < 0 or model.cam_bodyid[camera_id] != body_id:
            raise ValueError("机型没有安装在机体上的 fpv 相机")
        camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
        camera.fixedcamid = camera_id
    else:
        raise ValueError(f"未知视角: {mode}")
