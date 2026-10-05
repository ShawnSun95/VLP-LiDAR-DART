"""VLP signal processing and incremental comma-delimited ADC parsing."""
from collections import deque
import numpy as np
import yaml
from scipy.optimize import least_squares


class SampleParser:
    """Synchronise on a comma after connect; retain unfinished tokens across reads."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.tail = b''
        self.synced = False
        self.samples = deque()
        self.invalid_tokens = 0

    def feed(self, data):
        tokens = (self.tail + data).split(b',')
        self.tail = tokens.pop()
        for token in tokens:
            if not self.synced:
                self.synced = True
                continue
            try:
                value = int(token.strip())
                if not -(2**31) <= value < 2**31:
                    raise ValueError('ADC out of range')
                self.samples.append(value)
            except ValueError:
                self.invalid_tokens += 1
                self.samples.clear()
        if len(self.tail) > 64:
            self.tail = b''
            self.synced = False
            self.samples.clear()
            self.invalid_tokens += 1

    def pop_window(self, size, hop=None):
        if len(self.samples) < size:
            return None
        from itertools import islice
        window = np.fromiter(islice(self.samples, size), dtype=float, count=size)
        for _ in range(size if hop is None else hop):
            self.samples.popleft()
        return window


def Lambert3(x, LED, a, M, Rss, std):
    los = LED - x
    distance = np.maximum(np.linalg.norm(los, axis=1), 1e-12)
    cosine = np.maximum(los[:, 2] / distance, 0.0)
    return (a * cosine ** (M + 1) / distance**2 - Rss) / std


def load_vlp_config(yaml_path):
    with open(yaml_path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    fs = float(config['fft']['fs'])
    duration = float(config['fft']['window_duration'])
    nled = int(config['nLED'])
    freq = np.asarray(config['fhz'], dtype=float)
    if not np.isfinite([fs, duration]).all() or fs <= 0 or duration <= 0:
        raise ValueError('fs and window_duration must be positive and finite')
    size = round(fs * duration)
    if size < 2 or not np.isclose(size, fs * duration):
        raise ValueError('fs * window_duration must be an integer >= 2')
    rate = float(config['fft'].get('rss_sampling_rate', 1.0 / duration))
    if not np.isfinite(rate) or rate <= 0:
        raise ValueError('rss_sampling_rate must be positive and finite')
    hop = round(fs / rate)
    if hop < 1 or hop > size or not np.isclose(hop, fs / rate):
        raise ValueError('fs / rss_sampling_rate must be an integer in [1, window_size]')
    if nled < 1 or freq.shape != (nled,) or not np.isfinite(freq).all():
        raise ValueError('fhz must contain nLED finite frequencies')
    if np.any(freq <= 0) or np.any(freq >= fs / 2):
        raise ValueError('LED frequencies must lie between 0 and fs/2')
    result = dict(Send_freq=freq, Nled=nled, Receive_freq=fs,
                  FFT_dt=duration, window_size=size, hop_size=hop)
    if 'LED' in config and 'calibration' in config:
        result.update(LED=np.asarray(config['LED'], dtype=float),
                      a=np.asarray(config['calibration']['dynamic']['a'], dtype=float),
                      M=np.asarray(config['calibration']['dynamic']['M'], dtype=float))
        for name, shape in [('LED', (nled, 3)), ('a', (nled,)), ('M', (nled,))]:
            if result[name].shape != shape or not np.isfinite(result[name]).all():
                raise ValueError(f'{name} must have shape {shape} and finite values')
        if np.any(result['a'] <= 0) or np.any(result['M'] < 0):
            raise ValueError('a must be positive; M must be nonnegative')
    return result


def calculate_rss(Nled, Send_freq, DataSize, Receive_freq, mag, RSS):
    for i in range(Nled):
        # MATLAB int32 rounds positive values to nearest, with halves rounded up.
        # Its one-based mag(int32(f*N/fs)+1) maps to this zero-based bin.
        index = int(np.floor(Send_freq[i] * DataSize / Receive_freq + 0.5))
        RSS[0, i] = mag[index] / 1.27
    return RSS


def process_window(samples, config, use_hamming=True):
    # Apply Hamming amplitude correction only when the window is enabled.
    fft_samples = np.hamming(len(samples)) * samples if use_hamming else samples
    mag = np.abs(np.fft.rfft(fft_samples))
    mag *= 2.0 / len(samples) * (1.852 if use_hamming else 1.0)
    rss = np.zeros((1, config['Nled']))
    calculate_rss(config['Nled'], config['Send_freq'], len(samples),
                  config['Receive_freq'], mag, rss)
    return mag, rss[0], float(np.mean(samples))


def solve_position(rss, config, initial, lower, upper):
    return least_squares(Lambert3, initial, bounds=(lower, upper),
                         args=(config['LED'], config['a'], config['M'], rss,
                               np.ones(config['Nled'])), max_nfev=200)
