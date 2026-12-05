"""Train an independent office segment head and verify both exported inference routes."""
import argparse
from copy import deepcopy
import hashlib
from importlib.metadata import version
from pathlib import Path
import shutil
import sys

import torch
from ultralytics import YOLO
from train_yolo_contour_seg import ContourInputTrainer
from run_fixed_wrist_campaign import atomic_json

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from jetmax_core.contour_candidates import predict_options

NAMES=["sim_block","sim_cylinder","office_cup","office_bottle","small_carton"]
PARENTS=[73,39,41,39,73]
COCO="a7cd8f929e1903d78a12a48efecab430209f18dc46cb96c3599a5980c63c423c"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def frozen_state(net):
    if len(net.model)!=23:
        raise ValueError("expected YOLOv8n-seg head at layer 22")
    return net.model[:22].state_dict()


def verify_frozen(original,trained):
    got=frozen_state(trained)
    if original.keys()!=got.keys():
        raise ValueError("export changed frozen feature layout")
    for name,tensor in original.items():
        if not torch.equal(tensor.detach().cpu(), got[name].detach().to(device='cpu',dtype=tensor.dtype)):
            raise ValueError("changed parameter or running statistic: "+name)


class TaskTrainer(ContourInputTrainer):
    def get_model(self,cfg=None,weights=None,verbose=True):
        if weights is None or len(weights.names)!=80 or list(self.data['names'].values())!=NAMES:
            raise ValueError("expected original COCO and five task classes")
        net=deepcopy(weights).float()
        head=net.model[-1]
        for branch in head.cv3:
            old=branch[-1]
            new=torch.nn.Conv2d(old.in_channels,len(NAMES),1)
            with torch.no_grad():
                new.weight.copy_(old.weight[PARENTS])
                new.bias.copy_(old.bias[PARENTS])
            branch[-1]=new
        head.nc=len(NAMES)
        head.no=head.nc+4*head.reg_max
        net.nc=net.yaml['nc']=head.nc
        net.names=dict(enumerate(NAMES))
        return net

    def _model_train(self):
        super()._model_train()
        for layer in self.model.model[:22]:
            layer.eval()
            if any(p.requires_grad for p in layer.parameters()):
                raise RuntimeError("trainable parameter in frozen backbone/neck")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("original",type=Path)
    p.add_argument("data",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--device",default="0")
    p.add_argument("--epochs",type=int,default=30)
    args=p.parse_args()
    if sha(args.original)!=COCO or args.output.exists():
        raise ValueError("expected original COCO checkpoint and new output directory")
    original=YOLO(args.original)
    reference={k:v.detach().cpu().clone() for k,v in frozen_state(original.model).items()}
    # EMA float arithmetic need not preserve a constant tensor bit for bit.
    # Copy only the verified constant features before EMA validation and serialization.
    def preserve(trainer):
        verify_frozen(reference,trainer.model)
        trainer.ema.ema.model[:22].load_state_dict(reference)
    original.add_callback('on_train_epoch_end',preserve)
    prep=predict_options('task')
    original.train(trainer=TaskTrainer,data=str(args.data.resolve()),project=str(args.output.resolve()),
                   name="fit",**prep,freeze=22,epochs=args.epochs,batch=12,
                   lr0=.0005,optimizer='AdamW',weight_decay=.0001,mosaic=0,amp=False,workers=0,
                   device=args.device,seed=20261203,plots=False,verbose=False)
    best=Path(original.trainer.best)
    verify_frozen(reference,original.trainer.model)
    verify_frozen(reference,YOLO(best).model)
    general=best.parent/"general-coco.pt"
    shutil.copyfile(args.original,general)
    if sha(general)!=COCO:
        raise RuntimeError("general segmentation head export mismatch")
    manifest = args.data.parent/'manifest.json'
    atomic_json(args.output/"heads.json",dict(original_sha256=COCO,candidate_sha256=sha(best),
        route_general="original",general_checkpoint=str(general.resolve()),task_checkpoint=str(best.resolve()),
        class_names=NAMES,frozen_layers=list(range(22)),verified_state_tensors=len(reference),
        verified_bn_buffers=sum(k.endswith(("running_mean","running_var","num_batches_tracked")) for k in reference),
        general_file_identical=True,preprocessing=prep,epochs=args.epochs,data_yaml_sha256=sha(args.data),
        dataset_manifest_sha256=sha(manifest) if manifest.is_file() else None,
        ultralytics_version=version('ultralytics'),torch_version=str(torch.__version__)))


if __name__=="__main__":
    main()
