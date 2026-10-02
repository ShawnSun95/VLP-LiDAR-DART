from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'script'))
from utils import (SampleParser, load_vlp_config, calculate_rss, process_window,
                   Lambert3, solve_position)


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


@pytest.mark.parametrize('use_hamming', [True, False])
def test_fft_amplitudes_and_configuration(use_hamming):
    cfg = load_vlp_config(ROOT / 'config/VLP_parameter.yaml')
    assert cfg['window_size'] == 2000 and cfg['hop_size'] == 200
    t = np.arange(2000) / cfg['Receive_freq']
    amplitudes = np.arange(1, 7) * 10.0
    samples = 1000 + np.sum([
        a * np.sin(2 * np.pi * f * t)
        for a, f in zip(amplitudes, cfg['Send_freq'])], axis=0)
    mag, rss, mean = process_window(samples, cfg, use_hamming=use_hamming)
    assert len(mag) == 1001
    assert mean == pytest.approx(1000)
    np.testing.assert_allclose(rss, amplitudes / 1.27, rtol=0.002)


def test_fft_without_window_matches_full_fft_on_noninteger_tones():
    cfg = load_vlp_config(ROOT / 'config/VLP_parameter.yaml')
    n = cfg['window_size']
    t = np.arange(n) / cfg['Receive_freq']
    samples = 1000 + 30 * np.sin(2 * np.pi * 215.3 * t)
    mag, rss, mean = process_window(samples, cfg, use_hamming=False)
    reference = np.abs(np.fft.fft(samples))[:n // 2 + 1] * 2 / n
    np.testing.assert_allclose(mag, reference, rtol=1e-12, atol=1e-12)
    bins = np.floor(cfg['Send_freq'] * n / cfg['Receive_freq'] + 0.5).astype(int)
    np.testing.assert_allclose(rss, reference[bins] / 1.27, rtol=1e-12, atol=1e-12)
    assert mean == pytest.approx(np.mean(samples))
    default_mag, default_rss, _ = process_window(samples, cfg)
    hamming_mag, hamming_rss, _ = process_window(samples, cfg, use_hamming=True)
    np.testing.assert_array_equal(default_mag, hamming_mag)
    np.testing.assert_array_equal(default_rss, hamming_rss)
    assert not np.allclose(mag, default_mag)


@pytest.mark.parametrize('frequency, expected_bin', [
    (215.0, 215), (215.49, 215), (215.5, 216), (216.5, 217),
])
def test_rss_selects_matlab_bin_without_neighbor_search(frequency, expected_bin):
    mag = np.zeros(1001)
    mag[expected_bin] = 3.0
    mag[expected_bin + 2] = 100.0
    rss = calculate_rss(1, [frequency], 2000, 2000, mag, np.zeros((1, 1)))
    assert rss[0, 0] == pytest.approx(3.0 / 1.27)


def test_rss_matches_matlab_full_fft_with_strong_neighbor():
    cfg = load_vlp_config(ROOT / 'config/VLP_parameter.yaml')
    n = cfg['window_size']
    t = np.arange(n) / cfg['Receive_freq']
    samples = 1000 + np.sum([
        (i + 1) * 10 * np.sin(2 * np.pi * f * t)
        for i, f in enumerate(cfg['Send_freq'])], axis=0)
    samples += 500 * np.sin(2 * np.pi * (cfg['Send_freq'][0] + 3) * t)
    mag, rss, _ = process_window(samples, cfg)

    # Independent full-FFT reference for VLP_preprocess_highfreq_ham.m.
    window = 0.54 - 0.46 * np.cos(2 * np.pi * np.arange(n) / (n - 1))
    matlab_mag = np.abs(np.fft.fft(samples * window, n)) * 2 / n * 1.852
    bins = np.floor(cfg['Send_freq'] * n / cfg['Receive_freq'] + 0.5).astype(int)
    matlab_rss = matlab_mag[bins] / 1.27
    np.testing.assert_allclose(rss, matlab_rss, rtol=1e-12, atol=1e-12)
    assert mag[bins[0] + 3] > 10 * rss[0]


def test_position_recovers_synthetic_measurement():
    cfg = load_vlp_config(ROOT / 'config/VLP_parameter.yaml')
    expected = np.array([5.5, 2.0, 1.0])
    rss = Lambert3(expected, cfg['LED'], cfg['a'], cfg['M'], np.zeros(6), np.ones(6))
    result = solve_position(rss, cfg, [4.5604, 0.7996, 1.0], [0, 0, 0], [10, 8, 3])
    assert result.success
    np.testing.assert_allclose(result.x, expected, atol=1e-5)
