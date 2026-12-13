"""Standalone ONNX CPU verifier/inference. No SB3, MuJoCo, ROS or motor I/O."""
import argparse
import hashlib
import json
from pathlib import Path
import time
from policy_contract import vector, commands

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser()
    p.add_argument("bundle",type=Path)
    p.add_argument("--observation",help="JSON array of 19 simulation values; optional")
    a=p.parse_args()
    import numpy as np
    import onnxruntime as ort
    root=a.bundle.resolve()
    manifest=json.loads((root/"manifest.json").read_text())
    if manifest["status"]!="VERIFIED_OFFLINE_ONLY":
        raise ValueError("Unverified bundle")
    for name,digest in manifest["files"].items():
        if name not in ("policy.onnx","vectors.json","contract.json","offline_infer.py","policy_contract.py"):
            raise ValueError("Unexpected bundle entry")
        if sha(root/name)!=digest:
            raise ValueError("Digest mismatch: "+name)
    options=ort.SessionOptions()
    options.intra_op_num_threads=1
    session=ort.InferenceSession(str(root/"policy.onnx"),sess_options=options,providers=["CPUExecutionProvider"])
    if session.get_inputs()[0].shape!=[1,19] or session.get_outputs()[0].shape!=[1,5]:
        raise ValueError("Unexpected model shape")
    def predict(obs):
        y=session.run(["action"],{"observation":np.asarray(vector(obs,19),dtype=np.float32)[None,:]})[0]
        if y.shape!=(1,5) or not np.isfinite(y).all() or np.max(np.abs(y))>1.000001:
            raise ValueError("Invalid output")
        return y[0]
    cases=json.loads((root/"vectors.json").read_text())
    errors=[]
    for row in cases:
        errors.append(float(np.max(np.abs(predict(row["observation"])-np.asarray(row["expected"])))))
    if not errors or max(errors)>manifest["atol"]:
        raise ValueError("Parity verification failed")
    timings=[]
    for _ in range(200):
        start=time.perf_counter_ns()
        predict(cases[0]["observation"])
        timings.append((time.perf_counter_ns()-start)/1e6)
    result={"scope":"OFFLINE_ONLY","vectors":len(errors),"max_abs_error":max(errors),
            "latency_ms_p50":float(np.percentile(timings,50)),"latency_ms_p95":float(np.percentile(timings,95)),
            "runtime":ort.__version__}
    if a.observation:
        action=predict(json.loads(a.observation)).tolist()
        result.update(action=action,simulation_targets=commands(action))
    print(json.dumps(result,indent=2,allow_nan=False))

if __name__=="__main__":
    main()
