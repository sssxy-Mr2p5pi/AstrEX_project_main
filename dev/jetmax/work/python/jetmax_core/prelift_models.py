"""Explicit optional inference adapters. No simulator, truth, or command access."""
from __future__ import annotations

import base64
import hashlib
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

from .prelift_vision import QWEN_PROMPT
from .contour_candidates import predict_options


SHAPES = ("box", "cylinder", "cup", "bottle", "carton")
GRIPPER_LABELS = frozenset({"gripper_left", "gripper_right"})


class SingleMaskAdapter:
    """Compatibility entry point for frame consumers that do not have calibrated ROIs."""
    def __call__(self, rgb, shape, *, target_hint_xy=None, target_classes=None):
        candidates = self.candidates(rgb,shape,target_classes=target_classes)
        if len(candidates) > 1:
            from .contour_candidates import dedup_overlapping_masks
            candidates = dedup_overlapping_masks(candidates)
        if len(candidates)>1 and target_hint_xy is not None:
            x,y=map(int,target_hint_xy)
            candidates=[c for c in candidates if 0<=y<rgb.shape[0] and 0<=x<rgb.shape[1] and c["mask"][y,x]]
        if len(candidates)!=1:
            if self.last.get("count",0)>1:
                self.last.update(reason="ambiguous_detections")
            return None
        selected=candidates[0]
        self.last.update(reason="detected",label=selected["label"],confidence=selected["confidence"])
        return {**selected,"detector":{**self.identity,**self.last}}


class YoloSegDetector(SingleMaskAdapter):
    def __init__(self, weights, *, supported_shapes=SHAPES, device="cpu", general_weights=None, input_profile=None, gripper_weights=None):
        from ultralytics import YOLO
        path=Path(weights).resolve(strict=True)
        if input_profile not in (None, "general", "task"):
            raise ValueError("unknown contour input profile")
        self.input_profile = input_profile
        self.model=YOLO(str(path))
        self.general=self.model
        self.gripper=self.model
        self.identity=dict(weights=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                           supported_shapes=list(supported_shapes),device=device,input_profile=input_profile,
                           preprocessing={h:predict_options(h) for h in ("task","general")})
        if general_weights:
            general_path=Path(general_weights).resolve(strict=True)
            self.general=YOLO(str(general_path))
            self.identity["general_sha256"]=hashlib.sha256(general_path.read_bytes()).hexdigest()
        if gripper_weights:
            gripper_path=Path(gripper_weights).resolve(strict=True)
            self.gripper=YOLO(str(gripper_path))
            self.identity["gripper_weights"]=str(gripper_path)
            self.identity["gripper_sha256"]=hashlib.sha256(gripper_path.read_bytes()).hexdigest()
        self.device=device
        self.supported_shapes=set(supported_shapes)
        self.last={}

    def warmup(self, cpu_threads=None):
        # Ultralytics resets the Torch thread count when it creates a CPU predictor.
        # Initialize each route first, then restore the budget set by the simulator launcher.
        sample = np.zeros((240, 320, 3), dtype=np.uint8)
        self.candidates(sample, 'box')
        self.candidates(sample, 'cup', target_classes=['cup'])
        if self.gripper is not self.model:
            self.candidates(sample, 'cup', target_classes=['gripper_left', 'gripper_right'])
        if self.device == 'cpu':
            import torch
            if cpu_threads is not None:
                torch.set_num_threads(int(cpu_threads))
            self.identity['cpu_inference_threads'] = torch.get_num_threads()

    def candidates(self,rgb,shape,*,target_classes=None,size=None):
        start=time.monotonic()
        self.last=dict(reason="unsupported_shape",count=0,elapsed_s=0.)
        if shape not in self.supported_shapes:
            return []
        office={"cup":"office_cup","bottle":"office_bottle","carton":"small_carton"}
        labels=set(target_classes or {"box":("sim_block","cube"),"cylinder":("sim_cylinder","cup","bottle"),
                                     "carton":("small_carton",)}.get(shape,(shape,)))
        is_gripper_query = bool(target_classes and labels.issubset(GRIPPER_LABELS))
        # The old task head has COCO names too, but did not retain their recall.
        task_office=office.get(shape) in self.model.names.values()
        if task_office and target_classes is None:
            labels={office[shape]}
        if shape=='carton' and not task_office and target_classes is None:
            labels={'sim_block','cube'}
        use_general=(not is_gripper_query) and ((shape in ('cup','bottle') and not task_office) or bool(target_classes and
            not labels.intersection({"sim_block","sim_cylinder","cube",*office.values(),*GRIPPER_LABELS})))
        if is_gripper_query:
            head="gripper" if self.gripper is not self.model else "task"
            model=self.gripper
            opt_head="task"
        else:
            head="general" if use_general else "task"
            model=self.general if use_general else self.model
            opt_head=head
        # Default to class-agnostic detection so close-range/unseen shapes (e.g. cup->bottle) are retained by contour.
        classes = None
        if target_classes is not None:
            classes = [i for i, name in model.names.items() if name in labels]
            if not classes:
                self.last.update(reason="unsupported_class", head=head, elapsed_s=time.monotonic() - start)
                return []
        options=predict_options(self.input_profile or opt_head,size=size)
        pred=model.predict(source=np.ascontiguousarray(rgb[:,:,::-1]),classes=classes,device=self.device,
                           verbose=False,save=False,**options)[0]
        candidates=[]
        if pred.masks is not None:
            masks=pred.masks.data.detach().cpu().numpy()
            if masks.shape[1:]!=rgb.shape[:2] or len(masks)!=len(pred.boxes):
                raise ValueError("mask is not registered to source RGB")
            for mask,box in zip(masks,pred.boxes,strict=True):
                label=pred.names[int(box.cls.item())]
                if target_classes is None and label in GRIPPER_LABELS:
                    continue
                candidates.append(dict(mask=mask>.5,label=label,
                    confidence=float(box.conf.item()),bbox_xyxy=box.xyxy[0].tolist()))
        self.last=dict(reason="detected" if candidates else "no_detection",count=len(candidates),
                       head=head,imgsz=options["imgsz"],preprocessing=options,elapsed_s=time.monotonic()-start)
        return candidates


class SiliconFlowQwen:
    """Image-only arbitration at the existing provider; secrets never enter evidence."""
    def __init__(self, *, key_file=None, model='Qwen/Qwen3-VL-8B-Instruct', annotated=True):
        self.key_file = Path(key_file) if key_file else None
        self.model = model
        self.annotated = annotated
        self.last = None

    def __call__(self, mosaic_rgb, timeout_s):
        import requests
        key = self.key_file.read_text().strip() if self.key_file else os.environ.get('SILICONFLOW_API_KEY', '')
        if not key or any(c.isspace() for c in key):
            raise ValueError('missing_credential')
        ok, jpeg = cv2.imencode('.jpg', cv2.cvtColor(mosaic_rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY,88])
        if not ok:
            raise ValueError('jpeg_encode_failed')
        image_bytes = jpeg.tobytes()
        prompt = QWEN_PROMPT if self.annotated else QWEN_PROMPT.replace('Red dashed lines mark the same original top edge; white lines mark original table contact.', 'This is an unannotated comparison, with the same crop and scale for each camera pair.')
        body = dict(model=self.model, temperature=0, max_tokens=256, stream=False,
            response_format={'type':'json_object'}, messages=[dict(role='system',content=prompt),
                dict(role='user',content=[dict(type='image_url',image_url={'url':'data:image/jpeg;base64,'+base64.b64encode(image_bytes).decode()})])])
        start = time.monotonic()
        self.last = dict(model=self.model, image_sha256=hashlib.sha256(image_bytes).hexdigest(),
            prompt_sha256=hashlib.sha256(prompt.encode()).hexdigest(), image_bytes=len(image_bytes),
            timeout_s=timeout_s, state='pending')
        try:
            response = requests.post('https://api.siliconflow.cn/v1/chat/completions', json=body,
                headers={'Authorization':'Bearer '+key}, timeout=(min(.8,timeout_s), timeout_s), allow_redirects=False)
            self.last.update(http_status=response.status_code, elapsed_s=time.monotonic()-start)
            if response.status_code != 200:
                raise ValueError('provider_http_error')
            envelope = response.json()
            if envelope.get('model') != self.model or len(envelope.get('choices',[])) != 1 or envelope['choices'][0].get('finish_reason') != 'stop':
                raise ValueError('provider_incomplete_response')
            content = envelope['choices'][0]['message']['content']
            if not isinstance(content,str):
                raise ValueError('provider_content_type')
            self.last.update(state='complete', usage=envelope.get('usage'), response_sha256=hashlib.sha256(content.encode()).hexdigest())
            return content
        except Exception as exc:
            self.last.update(state='error', error=type(exc).__name__, elapsed_s=time.monotonic()-start)
            raise


class YoloSubprocessDetector(SingleMaskAdapter):
    """Keep ROS Python separate from the existing Torch/Ultralytics environment.

    One owned process warms before motion. An inference timeout kills that
    process; it cannot later publish a result into a newer request.
    """
    def __init__(self, weights, *, worker_python, runtime_path, device='cpu', timeout_s=.5,
                 startup_timeout_s=20., supported_shapes=SHAPES, general_weights=None, cpu_threads=None, input_profile=None, gripper_weights=None):
        import queue
        import subprocess
        import tempfile
        import threading
        import sys
        self._queue = queue.Queue()
        self.timeout_s = timeout_s
        self.sequence = 0
        self.last = None
        self.supported_shapes = set(supported_shapes)
        path = Path(weights).resolve(strict=True)
        self.identity = dict(weights=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            supported_shapes=list(supported_shapes),device=device,execution='isolated_persistent_process')
        env = dict(os.environ)
        for name in ('PYTHONHOME','PYTHONPATH','LD_LIBRARY_PATH','LD_PRELOAD','AMENT_PREFIX_PATH',
                     'COLCON_PREFIX_PATH','CMAKE_PREFIX_PATH','VIRTUAL_ENV','CONDA_PREFIX',
                     'CONDA_DEFAULT_ENV','CONDA_PROMPT_MODIFIER','CONDA_SHLVL'):
            env.pop(name,None)
        env.update(PYTHONDONTWRITEBYTECODE='1',PYTHONPATH=str(Path(runtime_path).resolve())+os.pathsep+str(Path(__file__).resolve().parents[1]),
            YOLO_CONFIG_DIR=tempfile.mkdtemp(prefix='jetmax-prelift-yolo-'))
        argv = [str(worker_python),'-B','-m','jetmax_core.prelift_models','--worker',str(path),device,str(general_weights or '')]
        if cpu_threads is not None:
            if type(cpu_threads) is not int or cpu_threads < 1:
                raise ValueError('a positive integer is required for YOLO CPU threads')
        if input_profile not in (None, "general", "task"):
            raise ValueError("unknown contour input profile")
        if cpu_threads is not None or input_profile or gripper_weights:
            argv.append(str(cpu_threads) if cpu_threads is not None else '')
        if input_profile or gripper_weights:
            argv.append(input_profile or '')
        if gripper_weights:
            argv.append(str(Path(gripper_weights).resolve(strict=True)))
        self.process = subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
            text=True,bufsize=1,env=env)
        def reader():
            for line in self.process.stdout:
                try:self._queue.put(json.loads(line))
                except ValueError:self._queue.put({'error':'worker_invalid_json'})
        threading.Thread(target=reader,daemon=True,name='prelift-yolo-reader').start()
        try:ready=self._queue.get(timeout=startup_timeout_s)
        except queue.Empty:
            self.close()
            raise RuntimeError('yolo_startup_timeout')
        if ready.get('state')!='ready':
            self.close()
            raise RuntimeError('yolo_startup_failed')
        self.identity['worker_model']=ready['identity']

    def candidates(self, rgb, shape, *, target_classes=None):
        import queue
        if shape not in self.supported_shapes:
            self.last=dict(reason='unsupported_shape',shape=shape,elapsed_s=0.)
            return []
        if self.process.poll() is not None:
            self.last=dict(reason='worker_unavailable',elapsed_s=0.)
            return []
        start=time.monotonic();self.sequence+=1
        request=dict(sequence=self.sequence,shape=shape,target_classes=target_classes,image_shape=list(rgb.shape),
            rgb=base64.b64encode(np.ascontiguousarray(rgb).tobytes()).decode())
        try:
            self.process.stdin.write(json.dumps(request,separators=(',',':'))+'\n')
            self.process.stdin.flush()
            response=self._queue.get(timeout=self.timeout_s)
        except (queue.Empty,BrokenPipeError,OSError):
            self.close()
            self.last=dict(reason='worker_timeout_or_pipe_failure',elapsed_s=time.monotonic()-start)
            return []
        if response.get('sequence')!=self.sequence or 'error' in response:
            self.close()
            self.last=dict(reason='worker_invalid_response',elapsed_s=time.monotonic()-start)
            return []
        self.last={**response['diagnostic'],'elapsed_s':time.monotonic()-start}
        for item in response['candidates']:
            bits=np.frombuffer(base64.b64decode(item.pop('packed_mask'),validate=True),dtype=np.uint8)
            item['mask']=np.unpackbits(bits,count=rgb.shape[0]*rgb.shape[1]).reshape(rgb.shape[:2]).astype(bool)
        return response['candidates']

    def close(self):
        if getattr(self,'process',None) is not None and self.process.poll() is None:
            self.process.terminate()
            try:self.process.wait(timeout=1.)
            except Exception:self.process.kill()


def _worker(weights,device,general_weights=None,cpu_threads=None,input_profile=None,gripper_weights=None):
    import contextlib
    import sys
    output=sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
        detector=YoloSegDetector(
            weights,
            device=device,
            general_weights=general_weights or None,
            input_profile=input_profile or None,
            gripper_weights=gripper_weights or None,
        )
        detector.warmup(cpu_threads or None)
    print(json.dumps(dict(state='ready',identity=detector.identity)),file=output,flush=True)
    for line in sys.stdin:
        request=json.loads(line)
        try:
            rgb=np.frombuffer(base64.b64decode(request['rgb']),dtype=np.uint8).reshape(request['image_shape'])
            with contextlib.redirect_stdout(sys.stderr):
                candidates=detector.candidates(rgb,request['shape'],target_classes=request.get('target_classes'))
            for item in candidates:
                mask=item.pop('mask')
                item['packed_mask']=base64.b64encode(np.packbits(mask).tobytes()).decode()
            response=dict(sequence=request['sequence'],candidates=candidates,diagnostic=detector.last)
        except Exception as exc:
            response=dict(sequence=request.get('sequence'),error=type(exc).__name__)
        print(json.dumps(response,separators=(',',':')),file=output,flush=True)


if __name__=='__main__':
    import sys
    if len(sys.argv) in (4,5,6,7,8) and sys.argv[1]=='--worker':_worker(*sys.argv[2:])
    else:raise SystemExit('worker arguments required')



