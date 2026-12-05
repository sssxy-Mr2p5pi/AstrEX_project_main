"""Replay scoring does not count missing labels as successful slip detections."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

SCRIPT=Path(__file__).resolve().parents[1]/'scripts/prelift_eval.py'
spec=importlib.util.spec_from_file_location('prelift_eval',SCRIPT)
eval_module=importlib.util.module_from_spec(spec);spec.loader.exec_module(eval_module)


class ReplayTests(unittest.TestCase):
    def test_confusion_and_denominators(self):
        def row(status,accepted):
            return dict(noise='clean',truth={'status':status},strategies={'fusion':{'accepted':accepted,'elapsed_s':.1}})
        rows=[row('stable',False),row('stable',True),row('partial_or_tilted',True),
              row('slip_or_empty',False),row('unscored',True),row('invalid_probe',True)]
        result=eval_module.summarize_scores(rows)['fusion']['clean']
        self.assertEqual(result['n'],4)
        self.assertEqual(result['slip_false_negative_rate'],.5)
        self.assertEqual(result['stable_false_positive_rate'],.5)
        self.assertAlmostEqual(result['hold_budget_fraction_p95'],.1/15)

    def test_empty_cell_has_no_fabricated_accuracy(self):
        result=eval_module.summarize_scores([])['qwen_raw']['stress']
        self.assertEqual(result['n'],0)
        self.assertIsNone(result['slip_false_negative_rate'])
        self.assertIsNone(result['p95_ms'])

    def test_truth_requires_matching_time(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'physical.jsonl'
            path.write_text(json.dumps({'source_stamp':0.})+'\n')
            observation={'frames':{'base':[{'sim_time':10.}]}}
            with self.assertRaisesRegex(ValueError,'truth_not_time_aligned'):
                eval_module.independent_truth(path,observation,observation,.015)

    def test_run_manifest_refuses_incomplete_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            (path/'result.json').write_text(json.dumps({'prelift':{'t0':{}}}))
            (path/'controller.json').write_text(json.dumps({'shape':'box'}))
            with self.assertRaisesRegex(ValueError,'no_complete_t0_t1'):
                eval_module.manifest_from_run(path,path)


if __name__=='__main__':unittest.main()
