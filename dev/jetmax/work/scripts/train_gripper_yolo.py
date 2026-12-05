"""Train 7-class anti-forgetting YOLO-seg head with explicit left/right gripper masks.

Warm-starts layer 22 from the 5-class office head, appends 2 new classifier
channels (gripper_left, gripper_right), keeps layers 0..21 + all 135 BN
running stats bit-for-bit identical to original COCO yolov8n-seg.pt, and
explicitly sets fliplr=0.0 so left/right finger classes are never mirrored.
"""
from __future__ import annotations

import argparse
from copy import deepcopy
import hashlib
from importlib.metadata import version
from pathlib import Path
import shutil
import sys

import torch
from ultralytics import YOLO

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))

from jetmax_core.contour_candidates import predict_options
from run_fixed_wrist_campaign import atomic_json
from train_office_heads import COCO, frozen_state, sha, verify_frozen
from train_yolo_contour_seg import ContourInputTrainer

NAMES = [
    'sim_block',
    'sim_cylinder',
    'office_cup',
    'office_bottle',
    'small_carton',
    'gripper_left',
    'gripper_right',
]


def build_warmstart_7cls(original_coco: Path, warm5_best: Path, reference: dict[str, torch.Tensor]):
    """Clone warm5 model, assert frozen backbone equality, and expand cv3 from 5 -> 7 classes."""
    warm5 = YOLO(str(warm5_best))
    verify_frozen(reference, warm5.model)
    net = deepcopy(warm5.model).float()
    head = net.model[-1]
    gen = torch.Generator().manual_seed(20261205)
    for branch in head.cv3:
        old = branch[-1]
        if old.out_channels != 5:
            raise ValueError(f'expected 5-class warmstart conv, got {old.out_channels}')
        new = torch.nn.Conv2d(old.in_channels, len(NAMES), 1)
        with torch.no_grad():
            new.weight[:5].copy_(old.weight)
            new.bias[:5].copy_(old.bias)
            mean_w = old.weight.mean(dim=0, keepdim=True)
            mean_b = old.bias.mean(dim=0, keepdim=True)
            new.weight[5:].copy_(mean_w.repeat(2, 1, 1, 1) + torch.randn((2, *old.weight.shape[1:]), generator=gen) * 1e-3)
            new.bias[5:].copy_(mean_b.repeat(2) + torch.randn((2,), generator=gen) * 1e-3)
        branch[-1] = new
    head.nc = len(NAMES)
    if hasattr(head, 'no') and hasattr(head, 'reg_max'):
        head.no = head.nc + 4 * head.reg_max
    net.nc = head.nc
    if hasattr(net, 'yaml') and isinstance(net.yaml, dict):
        net.yaml['nc'] = head.nc
    net.names = dict(enumerate(NAMES))
    # Persist reference tensors as fp32 for pre-step0 warm-start verification inside trainer.
    warm5_cv3 = [(b[-1].weight.detach().float().cpu().clone(), b[-1].bias.detach().float().cpu().clone()) for b in warm5.model.model[-1].cv3]
    return net, warm5_cv3


def make_trainer_class(warm7_net, reference: dict[str, torch.Tensor]):
    class GripperTaskTrainer(ContourInputTrainer):
        def get_model(self, cfg=None, weights=None, verbose=True):
            if list(self.data['names'].values()) != NAMES:
                raise ValueError(f'dataset names mismatch: {self.data["names"]} vs {NAMES}')
            return deepcopy(warm7_net).float()

        def _model_train(self):
            super()._model_train()
            for layer in self.model.model[:22]:
                layer.eval()
                if any(p.requires_grad for p in layer.parameters()):
                    raise RuntimeError('trainable parameter in frozen backbone/neck')

    return GripperTaskTrainer


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('original', type=Path, help='Original COCO yolov8n-seg.pt')
    p.add_argument('warm5', type=Path, help='Warm-start 5-class office best.pt')
    p.add_argument('data', type=Path, help='7-class dataset.yaml')
    p.add_argument('output', type=Path, help='Output training directory')
    p.add_argument('--device', default='0')
    p.add_argument('--epochs', type=int, default=40)
    p.add_argument('--batch', type=int, default=8)
    p.add_argument('--lr0', type=float, default=0.0003)
    args = p.parse_args()

    if sha(args.original) != COCO:
        raise ValueError(f'unexpected original COCO SHA-256: {sha(args.original)} != {COCO}')
    if args.output.exists():
        raise FileExistsError(f'output directory already exists: {args.output}')

    original = YOLO(str(args.original))
    reference = {k: v.detach().cpu().clone() for k, v in frozen_state(original.model).items()}
    warm7_net, warm5_cv3 = build_warmstart_7cls(args.original, args.warm5, reference)

    args.output.mkdir(parents=True, exist_ok=True)
    warmstart_ckpt = args.output / 'warmstart-7cls.pt'
    torch.save({'model': deepcopy(warm7_net).half()}, warmstart_ckpt)

    TrainerCls = make_trainer_class(warm7_net, reference)
    runner = YOLO(str(args.original))

    def verify_warmstart_before_step(trainer):
        verify_frozen(reference, trainer.model)
        for (w5, b5), branch in zip(warm5_cv3, trainer.model.model[-1].cv3):
            w7 = branch[-1].weight[:5].detach().float().cpu()
            b7 = branch[-1].bias[:5].detach().float().cpu()
            if not torch.equal(w5, w7) or not torch.equal(b5, b7):
                raise RuntimeError('setup_model overwrote warm-start cv3[:5] weights')

    def preserve(trainer):
        verify_frozen(reference, trainer.model)
        trainer.ema.ema.model[:22].load_state_dict(reference)

    runner.add_callback('on_train_start', verify_warmstart_before_step)
    runner.add_callback('on_train_epoch_end', preserve)

    prep = predict_options('task')  # imgsz=416, conf=0.25, iou=0.45, rect=True, retina_masks=True
    runner.train(
        trainer=TrainerCls,
        data=str(args.data.resolve()),
        project=str(args.output.resolve()),
        name='fit',
        **prep,
        freeze=22,
        epochs=args.epochs,
        batch=args.batch,
        lr0=args.lr0,
        optimizer='AdamW',
        weight_decay=0.0001,
        mosaic=0.0,
        fliplr=0.0,
        flipud=0.0,
        degrees=0.0,
        amp=False,
        workers=0,
        device=args.device,
        seed=20261205,
        plots=True,
        verbose=True,
    )

    best = Path(runner.trainer.best)
    verify_frozen(reference, runner.trainer.model)
    reloaded = YOLO(str(best))
    verify_frozen(reference, reloaded.model)
    if list(reloaded.names.values()) != NAMES:
        raise RuntimeError(f'reloaded names mismatch: {reloaded.names}')

    general = best.parent / 'general-coco.pt'
    shutil.copyfile(args.original, general)
    if sha(general) != COCO:
        raise RuntimeError('general-coco.pt SHA-256 mismatch')

    office5 = best.parent / 'office-5cls.pt'
    shutil.copyfile(args.warm5, office5)
    verify_frozen(reference, YOLO(str(office5)).model)

    manifest = args.data.parent / 'manifest.json'
    heads = dict(
        original_sha256=COCO,
        warmstart_5cls=str(args.warm5.resolve()),
        warmstart_5cls_sha256=sha(args.warm5),
        candidate_sha256=sha(office5),
        route_general='original',
        route_gripper='dedicated_7cls',
        general_checkpoint=str(general.resolve()),
        task_checkpoint=str(office5.resolve()),
        gripper_checkpoint=str(best.resolve()),
        gripper_sha256=sha(best),
        shared_backbone_verified_heads=['general', 'task', 'gripper'],
        single_head_7cls_checkpoint=str(best.resolve()),
        class_names=NAMES,
        frozen_layers=list(range(22)),
        verified_state_tensors=len(reference),
        verified_bn_buffers=sum(k.endswith(('running_mean', 'running_var', 'num_batches_tracked')) for k in reference),
        general_file_identical=True,
        fliplr=0.0,
        preprocessing=prep,
        epochs=args.epochs,
        batch=args.batch,
        lr0=args.lr0,
        data_yaml_sha256=sha(args.data),
        dataset_manifest_sha256=sha(manifest) if manifest.is_file() else None,
        ultralytics_version=version('ultralytics'),
        torch_version=str(torch.__version__),
    )
    atomic_json(args.output / 'heads.json', heads)
    print(f'TRAINING COMPLETE: best={best} sha={heads["candidate_sha256"][:12]} verified_tensors={heads["verified_state_tensors"]} bn={heads["verified_bn_buffers"]}')


if __name__ == '__main__':
    main()
