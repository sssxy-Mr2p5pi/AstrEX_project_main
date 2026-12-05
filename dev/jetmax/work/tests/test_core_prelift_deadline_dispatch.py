"""Do not dispatch an arbiter after image preparation exhausts its budget."""
from unittest.mock import patch
import numpy as np
import pytest
from jetmax_core.prelift_vision import verify_prelift


def test_expired_during_mosaic_does_not_dispatch_provider():
    clock = [10.]
    decision = dict(accepted=False, tier='gray_zone', metrics={}, reason='PRELIFT_UNCERTAIN')
    def mosaic(*args):
        clock[0] += 3.
        return np.zeros((8, 8, 3), np.uint8)
    with patch('jetmax_core.prelift_vision.compare_observations', return_value=decision), \
         patch('jetmax_core.prelift_vision.build_mosaic', side_effect=mosaic), \
         patch('jetmax_core.prelift_vision.threading.Thread') as thread:
        result = verify_prelift({}, {}, .015, {'qwen_verify_mode': 'gray_zone'}, qwen=lambda *_: pytest.fail('provider dispatched'), clock=lambda: clock[0])
    assert result['accepted'] is False and result['qwen_called'] is False
    assert result['reason'] == 'PRELIFT_QWEN_TIMEOUT'
    thread.assert_not_called()


def test_cancelled_during_mosaic_does_not_dispatch_provider():
    cancelled = [False]
    decision = dict(accepted=False, tier='gray_zone', metrics={}, reason='PRELIFT_UNCERTAIN')
    def mosaic(*args):
        cancelled[0] = True
        return np.zeros((8, 8, 3), np.uint8)
    with patch('jetmax_core.prelift_vision.compare_observations', return_value=decision), \
         patch('jetmax_core.prelift_vision.build_mosaic', side_effect=mosaic):
        result = verify_prelift({}, {}, .015, {'qwen_verify_mode': 'gray_zone'}, qwen=lambda *_: pytest.fail('provider dispatched'), cancelled=lambda: cancelled[0])
    assert result['accepted'] is False and result['qwen_called'] is False
    assert result['reason'] == 'PRELIFT_CANCELLED'
