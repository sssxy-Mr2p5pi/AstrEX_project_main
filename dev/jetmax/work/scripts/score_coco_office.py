"""Independent COCO val2017 segmentation AP/recall for each of the two exported general heads."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import cv2
import numpy as np
from pycocotools import mask as rle
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval
from ultralytics import YOLO

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from jetmax_core.contour_candidates import predict_options


def score(model,archive,truth,folder,device):
    net=YOLO(model)
    names={row['name']:i for i,row in truth.cats.items()}
    if set(net.names.values())!=set(names) or len(names)!=80:
        raise ValueError('all 80 original categories are required')
    detections=[]
    with zipfile.ZipFile(archive) as images:
        for idx,img in enumerate(sorted(truth.imgs.values(),key=lambda v:v['id'])):
            data=images.read('val2017/'+img['file_name'])
            bgr=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
            # Report the operating point actually exposed to the control consumers.
            pred=net.predict(bgr,**predict_options('general'),device=device,verbose=False,save=False)[0]
            if pred.masks is not None:
                for box,mask in zip(pred.boxes,pred.masks.data.cpu().numpy(),strict=True):
                    if mask.shape!=bgr.shape[:2]:raise ValueError('COCO mask registration mismatch')
                    enc=rle.encode(np.asfortranarray(mask.astype(np.uint8)))
                    enc['counts']=enc['counts'].decode('ascii')
                    detections.append(dict(image_id=img['id'],category_id=names[net.names[int(box.cls.item())]],
                                           score=float(box.conf.item()),segmentation=enc))
            if idx%500==0: print(model.name,idx,flush=True)
    if len(truth.imgs)!=5000 or not detections:raise ValueError("incomplete COCO validation")
    pred_file=folder/'predictions.json'
    pred_file.write_text(json.dumps(detections,separators=(',',':')))
    ev=COCOeval(truth,truth.loadRes(str(pred_file)),'segm')
    ev.evaluate()
    ev.accumulate()
    ev.summarize()
    precision,recall=ev.eval['precision'],ev.eval['recall']
    def mean(values):
        values=values[values>=0]
        return None if not len(values) else float(values.mean())
    rows={truth.cats[cat]['name']:dict(mask_AP=mean(precision[:,:,i,0,-1]),mask_AP50=mean(precision[0,:,i,0,-1]),
              recall=mean(recall[:,i,0,-1]),recall50=mean(recall[0,i,0,-1]),annotations=len(truth.catToImgs[cat]))
          for i,cat in enumerate(ev.params.catIds)}
    (folder/'metrics.json').write_text(json.dumps(dict(images=len(truth.imgs),classes=rows,score=ev.stats.tolist(),
        preprocessing=predict_options('general'),weight_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        predictions_sha256=hashlib.sha256(pred_file.read_bytes()).hexdigest()),indent=2))
    return rows


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('annotations','images','original','candidate','output'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--device',default='0')
    parser.add_argument('--only-original',action='store_true',help='Measure the reference while the task head is still pending')
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True)
    annot=args.output/'instances_val2017.json'
    if not annot.exists():
        with zipfile.ZipFile(args.annotations) as ar:annot.write_bytes(ar.read('annotations/instances_val2017.json'))
    truth=COCO(str(annot))
    heads=[('original',args.original)]
    if not args.only_original:
        heads.append(('candidate',args.candidate))
    for key,model in heads:
        folder=args.output/key
        folder.mkdir(exist_ok=True)
        if (folder/'metrics.json').exists():
            metrics=json.loads((folder/'metrics.json').read_text())
            if (metrics['weight_sha256']!=hashlib.sha256(model.read_bytes()).hexdigest()
                    or metrics['preprocessing']!=predict_options('general')
                    or metrics['predictions_sha256']!=hashlib.sha256((folder/'predictions.json').read_bytes()).hexdigest()
                    or len(metrics['classes'])!=80 or metrics['images']!=5000):
                raise ValueError(f'COCO evidence mismatch for {key}')
        else:
            score(model,args.images,truth,folder,args.device)

