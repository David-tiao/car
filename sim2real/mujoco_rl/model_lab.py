"""Local policy inspection, deterministic inference and verified ONNX bundle."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import shutil
import sys
import time
from policy_contract import vector, commands, schema, EXAMPLE

HERE=Path(__file__).resolve().parent

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def write_json(path,data):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data,allow_nan=False,indent=2),encoding="utf-8")
    tmp.replace(path)

def load(path):
    import numpy as np
    from stable_baselines3 import PPO
    agent=PPO.load(path,device="cpu")
    if (agent.observation_space.shape!=(19,) or agent.action_space.shape!=(5,)
        or not np.all(agent.action_space.low==-1) or not np.all(agent.action_space.high==1)
        or agent.policy.squash_output):
        raise ValueError("Unsupported policy contract")
    agent.policy.set_training_mode(False)
    return agent

def inspect_model(agent):
    import numpy as np
    rows=[]
    for name,p in agent.policy.named_parameters():
        a=p.detach().cpu().numpy()
        if a.size>100000 or not np.isfinite(a).all():
            raise ValueError("Unsupported parameter size or invalid weight")
        group=("actor" if name.startswith(("mlp_extractor.policy_net","action_net")) else
               "critic" if name.startswith(("mlp_extractor.value_net","value_net")) else "other")
        rows.append({"name":name,"group":group,"shape":list(a.shape),"count":int(a.size),
                     "mean":float(a.mean()),"std":float(a.std()),"min":float(a.min()),
                     "max":float(a.max()),"values":a.tolist()})
    return {"parameters":rows,"total":sum(r["count"] for r in rows),
            "actor":sum(r["count"] for r in rows if r["group"]=="actor"),
            "critic":sum(r["count"] for r in rows if r["group"]=="critic"),
            "architecture":str(agent.policy)}

def infer(agent, obs):
    import numpy as np
    x=np.asarray(vector(obs,19),dtype=np.float32)
    a=agent.predict(x,deterministic=True)[0].tolist()
    return {"observation":x.tolist(),"action":a,"simulation_targets":commands(a)}

def export(agent,path,output):
    import numpy as np
    import torch
    import onnx
    import onnxruntime as ort
    import stable_baselines3 as sb3
    from env import CarPickEnv
    class Actor(torch.nn.Module):
        def __init__(self,policy):
            super().__init__()
            self.policy=policy
        def forward(self,x):
            action,_,_=self.policy(x,deterministic=True)
            return torch.clamp(action,-1.,1.)
    # Fixed batch-one interface; explicit clipping matches SB3 predict.
    bundle=output/"bundle"
    bundle.mkdir(exist_ok=False,mode=0o700)
    model=bundle/"policy.onnx"
    actor=Actor(agent.policy).eval()
    opts={"opset_version":17,"input_names":["observation"],"output_names":["action"]}
    if "dynamo" in inspect.signature(torch.onnx.export).parameters:
        opts["dynamo"]=False
    torch.onnx.export(actor,torch.zeros((1,19),dtype=torch.float32),str(model),**opts)
    graph=onnx.load(str(model),load_external_data=False)
    if any(t.data_location==onnx.TensorProto.EXTERNAL for t in graph.graph.initializer):
        raise ValueError("External weights are not allowed")
    onnx.checker.check_model(graph)
    so=ort.SessionOptions()
    so.intra_op_num_threads=1
    session=ort.InferenceSession(str(model),sess_options=so,providers=["CPUExecutionProvider"])
    if session.get_inputs()[0].shape!=[1,19] or session.get_outputs()[0].shape!=[1,5]:
        raise ValueError("Unexpected exported shape")
    # Nominal observations collected from actual MuJoCo rollouts.
    env=CarPickEnv()
    observations=[]
    try:
        for seed in range(91000,91008):
            obs,_=env.reset(seed=seed)
            for _ in range(32):
                observations.append(("mujoco",obs.copy()))
                obs,_,done,truncated,_=env.step(agent.predict(obs,deterministic=True)[0])
                if done or truncated:
                    break
    finally:
        env.close()
    rng=np.random.default_rng(991)
    observations.extend(("synthetic",x) for x in rng.uniform(-1,1,(64,19)).astype(np.float32))
    cases=[]
    errors=[]
    for source,obs in observations:
        expected=agent.predict(obs,deterministic=True)[0]
        actual=session.run(["action"],{"observation":obs[None,:].astype(np.float32)})[0][0]
        if (expected.shape!=(5,) or actual.shape!=(5,) or not np.isfinite(expected).all()
            or not np.isfinite(actual).all() or np.max(np.abs(actual))>1.000001):
            raise ValueError("Invalid exported action")
        errors.append(float(np.max(np.abs(actual-expected))))
        cases.append({"source":source,"observation":obs.tolist(),"expected":expected.tolist()})
    atol=1e-5
    if not errors or not np.isfinite(errors).all() or max(errors)>atol:
        raise ValueError(f"ONNX parity failed: {max(errors)}")
    timings=[]
    for _ in range(200):
        t=time.perf_counter_ns()
        session.run(["action"],{"observation":observations[0][1][None,:].astype(np.float32)})
        timings.append((time.perf_counter_ns()-t)/1e6)
    write_json(bundle/"vectors.json",cases)
    write_json(bundle/"contract.json",schema())
    for name in ("offline_infer.py","policy_contract.py"):
        shutil.copyfile(HERE/name,bundle/name)
    manifest={"status":"VERIFIED_OFFLINE_ONLY","policy_sha256":sha(path),
              "model_xml_sha256":sha(HERE/"model.xml"),"env_sha256":sha(HERE/"env.py"),
              "atol":atol,"max_abs_error":max(errors),"samples":len(errors),
              "mujoco_samples":sum(x[0]=="mujoco" for x in observations),
              "synthetic_samples":64,"opset":17,
              "latency_ms_p50":float(np.percentile(timings,50)),
              "latency_ms_p95":float(np.percentile(timings,95)),
              "versions":{"torch":torch.__version__,"sb3":sb3.__version__,"onnx":onnx.__version__,
                          "onnxruntime":ort.__version__},
              "files":{n:sha(bundle/n) for n in ("policy.onnx","vectors.json","contract.json","offline_infer.py","policy_contract.py")}}
    write_json(bundle/"manifest.json",manifest)
    return {**manifest,"directory":str(bundle)}

def main():
    p=argparse.ArgumentParser()
    p.add_argument("mode",choices=["inspect","infer","export"])
    p.add_argument("--model",type=Path,required=True)
    p.add_argument("--directory",type=Path,required=True)
    p.add_argument("--observation",default=json.dumps(EXAMPLE))
    a=p.parse_args()
    if not a.directory.is_dir():
        p.error("Output directory must already exist")
    agent=load(a.model)
    result={"mode":a.mode,"policy_run":a.model.parent.name,"policy_sha256":sha(a.model),
            "scope":"OFFLINE_ONLY"}
    if a.mode=="inspect":
        result.update(inspect_model(agent))
    elif a.mode=="infer":
        result.update(infer(agent,json.loads(a.observation)))
    else:
        result.update(export(agent,a.model,a.directory))
    write_json(a.directory/"model_report.json",result)
    print("Model task complete:",a.mode,flush=True)

if __name__=="__main__":
    main()
