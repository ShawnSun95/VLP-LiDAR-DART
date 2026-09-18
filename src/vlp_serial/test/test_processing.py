from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'script'))
from utils import SampleParser, load_vlp_config, process_window, Lambert3, solve_position


def test_fragmented_stream_and_overlapping_windows():
    parser = SampleParser()
    for chunk in (b'99,12', b'3,4', b'56,789,10', b'00,2000,'):
        parser.feed(chunk)
    np.testing.assert_equal(parser.pop_window(3, 2), [123, 456, 789])
    np.testing.assert_equal(parser.pop_window(3, 2), [789, 1000, 2000])
    assert parser.pop_window(3, 2) is None


def test_corruption_and_reconnect_reset():
    parser = SampleParser()
    parser.feed(b',1,2,bad,3,4,')
    assert parser.invalid_tokens == 1
    np.testing.assert_equal(parser.pop_window(2), [3, 4])
    parser.feed(b'7' * 100)
    assert not parser.synced and not parser.tail
    parser.reset()
    parser.feed(b'partial,9,10,')
    np.testing.assert_equal(parser.pop_window(2), [9, 10])


def test_fft_peaks_and_configuration():
    cfg = load_vlp_config(ROOT / 'config/VLP_parameter.yaml')
    assert cfg['window_size'] == 2000 and cfg['hop_size'] == 200
    t = np.arange(2000) / cfg['Receive_freq']
    amplitudes = np.arange(1, 7) * 10.0
    samples = 1000 + np.sum([
        a * np.sin(2 * np.pi * f * t)
        for a, f in zip(amplitudes, cfg['Send_freq'])], axis=0)
    mag, rss, mean = process_window(samples, cfg)
    assert len(mag) == 1001
    assert mean == pytest.approx(1000)
    np.testing.assert_allclose(rss, amplitudes, rtol=0.002)


def test_position_recovers_synthetic_measurement():
    cfg = load_vlp_config(ROOT / 'config/VLP_parameter.yaml')
    expected = np.array([5.5, 2.0, 1.0])
    rss = Lambert3(expected, cfg['LED'], cfg['a'], cfg['M'], np.zeros(6), np.ones(6))
    result = solve_position(rss, cfg, [4.5604, 0.7996, 1.0], [0, 0, 0], [10, 8, 3])
    assert result.success
    np.testing.assert_allclose(result.x, expected, atol=1e-5)
