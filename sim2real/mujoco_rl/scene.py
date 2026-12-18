"""Versioned geometry snapshots from MuJoCo; no invented motion or rendering GL."""
import json
import mujoco
from pathlib import Path

def write_json(path, value):
    path = Path(path)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, allow_nan=False), encoding="utf-8")
    temporary.replace(path)

def capture_scene(env, source, success=False):
    model, data = env.model, env.data
    types = {int(mujoco.mjtGeom.mjGEOM_BOX): "box",
             int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}
    solids = []
    for i in range(model.ngeom):
        kind = types.get(int(model.geom_type[i]))
        if kind is None:
            continue  # The field plane is represented separately by its grid.
        solids.append({"id": i, "kind": kind,
                       "size": model.geom_size[i].tolist(),
                       "rgba": model.geom_rgba[i].tolist(),
                       "pos": data.geom_xpos[i].tolist(),
                       "mat": data.geom_xmat[i].tolist()})
    return {"version": 1, "source": source, "step": env.steps,
            "time": float(data.time), "solids": solids,
            "base": data.body("base").xpos.tolist(),
            "hand": data.site("grasp_center").xpos.tolist(),
            "cube": data.body("cube").xpos.tolist(),
            "jaws": [float(data.qpos[env.q[n]]) for n in ("jaw_l", "jaw_r")],
            "latched": env.latched(), "success": bool(success)}
