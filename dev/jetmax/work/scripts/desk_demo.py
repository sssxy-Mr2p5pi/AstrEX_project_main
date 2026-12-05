"""Record an isolated desk approach; replay the measured trajectory with rotor cameras."""
import argparse
from datetime import datetime, timezone
import os
from pathlib import Path
from desk_scene import program, validate_model
from occlusion_session import isaac, run_control
from static_session import ARTIFACTS, CHECKOUT, WORK, save

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("step",choices=("motion","render"))
    ap.add_argument("run",nargs="?",type=Path)
    args=ap.parse_args()
    if Path.cwd()!=CHECKOUT or ARTIFACTS!=WORK.parent/"evidence/static-vision":
        raise ValueError("Use the simulation worktree with JETMAX_STATIC_WORKTREE_OUTPUT=1")
    if args.step=="motion":
        if args.run: ap.error("motion creates a fresh run")
        validate_model()
        run=ARTIFACTS/(datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")+"-office-mug-moveit")
        run.mkdir()
        save(run/"program.json",program())
        run_control(run,"desk-motion")
        return
    if not args.run: ap.error("render needs an existing motion run")
    run=args.run.resolve(strict=True)
    if run.parent!=ARTIFACTS or not (run/"completed.json").exists():
        raise ValueError("Expected a completed desk motion")
    proc=isaac("desk-rotor",run,os.environ.copy())
    if proc.wait() or not (run/"desk-rotor/frames.json").exists():
        raise RuntimeError("See desk-rotor.log for the failed render")

if __name__=="__main__":
    main()

