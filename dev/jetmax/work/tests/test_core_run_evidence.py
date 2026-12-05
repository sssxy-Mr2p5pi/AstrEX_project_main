"""Run core regressions and retain every attempt as structured JSON evidence."""
from datetime import datetime,timezone
import hashlib
import json
from pathlib import Path
import sys
import time
import unittest

ROOT=Path(__file__).resolve().parents[4]


class EvidenceResult(unittest.TextTestResult):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.records=[]
    def startTest(self,test):
        self.started=time.monotonic();super().startTest(test)
    def _record(self,test,status,detail=None):
        item={"test":test.id(),"status":status,"elapsed_s":time.monotonic()-self.started}
        if detail:item["detail"]=detail
        self.records.append(item)
    def addSuccess(self,test):
        super().addSuccess(test);self._record(test,"PASS")
    def addFailure(self,test,err):
        super().addFailure(test,err);self._record(test,"FAIL",self._exc_info_to_string(err,test))
    def addError(self,test,err):
        super().addError(test,err);self._record(test,"ERROR",self._exc_info_to_string(err,test))
    def addSkip(self,test,reason):
        super().addSkip(test,reason);self._record(test,"SKIP",reason)


def main():
    assert Path.cwd()==ROOT
    assert str(ROOT)=="/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac"
    tests=unittest.defaultTestLoader.discover(str(Path(__file__).parent),pattern="test_core_*.py")
    result=unittest.TextTestRunner(verbosity=2,resultclass=EvidenceResult).run(tests)
    stamp=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    files=list((ROOT/"dev/jetmax/work/python/jetmax_core").glob("*.py"))+list(Path(__file__).parent.glob("test_core*.py"))
    record={"created_at":stamp,"status":"PASS" if result.wasSuccessful() else "FAIL",
       "scope":"offline pure logic and transport substitutes; no physical/ROS/Isaac claim",
       "frozen_tolerances":{"numerical_absolute":1e-10,"arm_position_m":1e-10,"software_deadline_ceiling_s":.25,"gripper_geometry_absolute_m":1e-12,"gripper_joint_angle_absolute_rad":1e-12},
       "python":sys.version,"tests_run":result.testsRun,"failures":len(result.failures),"errors":len(result.errors),
       "results":result.records,"source_sha256":{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}}
    out=ROOT/"dev/jetmax/evidence/s1";out.mkdir(parents=True,exist_ok=True)
    path=out/("core-tests-"+stamp+".json")
    path.write_text(json.dumps(record,ensure_ascii=False,indent=2)+"\n")
    print(path)
    return 0 if result.wasSuccessful() else 1


if __name__=="__main__":raise SystemExit(main())
