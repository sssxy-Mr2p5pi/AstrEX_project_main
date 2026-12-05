"""Grow only the three COCO classifier outputs; preserve their original rows throughout training."""
import argparse
from copy import copy, deepcopy
import hashlib
import json
from pathlib import Path

import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from jetmax_core.contour_candidates import predict_options

import torch
from ultralytics import YOLO
from ultralytics.data.dataset import YOLODataset
from ultralytics.models.yolo.segment.train import SegmentationTrainer
from ultralytics.models.yolo.segment.val import SegmentationValidator
from ultralytics.utils import ops
from ultralytics.utils.torch_utils import unwrap_model

COCO_SHA = "a7cd8f929e1903d78a12a48efecab430209f18dc46cb96c3599a5980c63c423c"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def protect_rows(grad):
    result = grad.clone()
    result[:80].zero_()
    return result


def validation_dataset(args, path, batch, data, stride):
    # The stock validation loader adds half a stride before rounding. Use the
    # same minimum stride rectangle as the RGB predictor and training loader.
    return YOLODataset(img_path=path, imgsz=args.imgsz, batch_size=batch, data=data,
                       task=args.task, hyp=args, rect=args.rect, stride=stride, pad=0.0,
                       augment=False, cache=args.cache or None, single_cls=args.single_cls,
                       classes=args.classes, prefix='val: ')


class ContourValidator(SegmentationValidator):
    def build_dataset(self, img_path, mode='val', batch=None):
        return validation_dataset(self.args, img_path, batch, self.data, self.stride)

    def init_metrics(self, model):
        super().init_metrics(model)
        if self.args.retina_masks:
            self.process = ops.process_mask_native


class ContourInputTrainer(SegmentationTrainer):
    """Train and score segment masks with the controller input geometry."""

    def build_dataset(self, img_path, mode='train', batch=None):
        if mode == 'val':
            stride = max(int(unwrap_model(self.model).stride.max()), 32)
            return validation_dataset(self.args, img_path, batch, self.data, stride)
        return super().build_dataset(img_path, mode, batch)

    def get_validator(self):
        self.loss_names = ('box_loss', 'seg_loss', 'cls_loss', 'dfl_loss')
        return ContourValidator(self.test_loader, save_dir=self.save_dir, args=copy(self.args),
                               _callbacks=self.callbacks)


class ContourTrainer(ContourInputTrainer):
    def get_model(self, cfg=None, weights=None, verbose=True):
        if weights is None or len(weights.names) != 80 or len(self.data["names"]) != 82:
            raise ValueError("requires COCO-80 to simulation-82 transfer")
        net = deepcopy(weights).float()
        head = net.model[-1]
        for branch in head.cv3:
            old = branch[-1]
            new = torch.nn.Conv2d(old.in_channels, 82, 1)
            with torch.no_grad():
                new.weight[:80].copy_(old.weight)
                new.bias[:80].copy_(old.bias)
                # Initialize the two new outputs from existing book and bottle features.
                for idx, parent in ((80,73),(81,39)):
                    new.weight[idx].copy_(old.weight[parent])
                    new.bias[idx].copy_(old.bias[parent])
            branch[-1] = new
            new.weight.register_hook(protect_rows)
            new.bias.register_hook(protect_rows)
        head.nc, head.no = 82, 82 + 4*head.reg_max
        net.nc = net.yaml["nc"] = 82
        net.names = self.data["names"]
        return net

    def _model_train(self):
        super()._model_train()
        for layer in self.model.model[:10]:
            for mod in layer.modules():
                if isinstance(mod, torch.nn.modules.batchnorm._BatchNorm):
                    mod.eval()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("weights", type=Path)
    p.add_argument("data", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--device", default="0")
    args = p.parse_args()
    if sha(args.weights) != COCO_SHA:
        raise ValueError("unexpected pretrained weights")
    yolo = YOLO(args.weights)
    originals = [(b[-1].weight.detach().float().cpu().clone(), b[-1].bias.detach().float().cpu().clone())
                 for b in yolo.model.model[-1].cv3]
    # Zero decay prevents optimizer updates to the protected rows even with zero gradients.
    yolo.train(trainer=ContourTrainer,data=str(args.data.resolve()),project=str(args.output.resolve()),name="fit",
               **predict_options('task'),batch=12,epochs=15,freeze=10,lr0=.0002,optimizer="AdamW",weight_decay=0.,
               mosaic=.05,close_mosaic=2,amp=False,workers=0,nbs=12,warmup_epochs=.5,
               device=args.device,seed=20261203,plots=False,verbose=False)
    net = yolo.trainer.model
    for (w,b), branch in zip(originals,net.model[-1].cv3):
        if not torch.equal(w,branch[-1].weight[:80].detach().cpu()) or not torch.equal(b,branch[-1].bias[:80].detach().cpu()):
            raise RuntimeError("protected COCO rows changed during optimization")
    best = yolo.trainer.best
    (best.parents[1]/"transfer.json").write_text(json.dumps(dict(coco_sha256=COCO_SHA,best_sha256=sha(best),
        coco_rows_equal_at_last_step=True,classes=yolo.names,epochs=15,backbone_batchnorm="frozen"),indent=2))


if __name__ == "__main__":
    main()


