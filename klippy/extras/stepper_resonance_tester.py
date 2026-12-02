import numpy as np
import logging, math, time
#from scipy.signal import butter, filtfilt
#from scipy.fftpack import fft,ifft


CSV_DIR = "/tmp/"
#CSV_DIR = "/usr/data/logs/"  # --- IGNORE ---
BACK_VELOCITY = 300.0  # mm/s
FREQ_RESOLUTION = 3.0  # Hz

# 寻找指定频率范围内的峰值点
def find_fft_peak(fft_freqs, fft_amps, freq, range=3.0):
    # Find freq idx range
    idx0 = np.argmin(np.abs(fft_freqs - (freq-range)))
    idx1 = np.argmin(np.abs(fft_freqs - (freq+range)))

    # Find peak idx
    idx = np.argmax(fft_amps[idx0: idx1+1])
    peak_freq = fft_freqs[idx0: idx1+1][idx]
    peak_amp = fft_amps[idx0: idx1+1][idx]

    return peak_freq, peak_amp

# 三点插值找峰值（抛物线插值法）
def parabolic_interpolation(x, y):
    coeff = np.polyfit(x, y, 2)
    if np.abs(coeff[0]) < 1e-10:
        return x[1], y[1]
    x_peak = -coeff[1] / (2 * coeff[0])
    y_peak = coeff[0] * x_peak**2 + coeff[1] * x_peak + coeff[2]
    return x_peak, y_peak 

# 使用三点插值法找到峰值
def find_peak_with_interpolation(values):
    if values is None:
        return None
    if isinstance(values, np.ndarray):
        data = values
    else:
        data = np.array(values)

    # 三点插值找峰值（抛物线插值法）
    idx = np.argmax(data[:, 1])
    if 0 < idx < len(data) - 1:
        x_peak, y_peak = parabolic_interpolation(data[idx-1:idx+2, 0], data[idx-1:idx+2, 1])
    else:
        x_peak = data[idx, 0]
        y_peak = data[idx, 1]

    return x_peak, y_peak

# 一阶IIR低通滤波器
def iir_lowpass_filter(signal, fc, fs):
    alpha = 2 * np.pi * fc / fs
    filtered = np.zeros_like(signal, dtype=float)
    filtered[0] = signal[0]
    for i in range(1, len(signal)):
        filtered[i] = alpha * signal[i] + (1.0 - alpha) * filtered[i-1]
    return filtered

def harmonic_extract_using_fft(t, accel, freqs, fs):
    N = len(t)

    # Remove dc component
    accel_dc = np.mean(accel)
    accel_ac = accel - accel_dc
    if not isinstance(freqs, (list, np.ndarray)):
        freqs = [freqs]

    # Hanning 窗抑制频谱泄漏
    window = np.hanning(N)
    accel_win = accel_ac * window

    fft_result = np.fft.rfft(accel_win)
    fft_freqs = np.fft.rfftfreq(N, d=1.0/fs)
    # Hanning窗幅度校正: 单边幅值 = |X|*4/N (窗均值0.5, 单边×2)
    fft_amps = np.abs(fft_result) * 4.0 / N

    # Find peak amp and freq in the specified freq range
    peak_freqs = []
    amplitude = []
    for freq in freqs:
        # 自适应搜索范围 ±2% 或 ±3Hz 取大者
        search_range = max(3.0, freq * 0.02)
        idx_lo = np.searchsorted(fft_freqs, freq - search_range)
        idx_hi = np.searchsorted(fft_freqs, freq + search_range)
        idx_hi = min(idx_hi, len(fft_freqs) - 1)
        idx_lo = min(idx_lo, idx_hi - 1)

        peak_idx = idx_lo + np.argmax(fft_amps[idx_lo:idx_hi])

        # 抛物线插值精化频率和幅值（减少栅栏效应）
        if idx_lo < peak_idx < idx_hi - 1:
            alpha = fft_amps[peak_idx - 1]
            beta = fft_amps[peak_idx]
            gamma = fft_amps[peak_idx + 1]
            denom = alpha - 2.0 * beta + gamma
            if abs(denom) > 1e-10:
                correction = 0.5 * (alpha - gamma) / denom
                peak_freq = fft_freqs[peak_idx] + correction * (fft_freqs[1] - fft_freqs[0])
                peak_amp = beta - 0.25 * (alpha - gamma) * correction
            else:
                peak_freq = fft_freqs[peak_idx]
                peak_amp = beta
        else:
            peak_freq = fft_freqs[peak_idx]
            peak_amp = fft_amps[peak_idx]

        peak_freqs.append(peak_freq)
        amplitude.append(peak_amp)
        logging.info("FFT peak search around %.2f Hz: found peak at %.2f Hz with amplitude %.1f" % (freq, peak_freq, peak_amp))

    return amplitude, peak_freqs

def harmonic_extract(t, accel, freqs):
    """
    基于正交解调的谐波幅值提取
    参数:
        t: 时间数组
        accel: 加速度数组
        freqs: 需要提取的频率列表
    返回:
        amps: 提取的频率对应的幅值列表
        phases: 提取的频率对应的相位列表
    """
    # 谐波提取 - 加窗 I/Q 解调
    # Remove dc component
    accel_dc = np.mean(accel)
    accel_ac = accel - accel_dc
    if not isinstance(freqs, (list, np.ndarray)):
        freqs = [freqs]

    # Hanning 窗抑制非整周期截断导致的频谱泄漏（旁瓣 -31dB）
    N = len(accel_ac)
    window = np.hanning(N)
    accel_win = accel_ac * window

    amps = []
    phases = []
    for freq in freqs:
        # Hanning窗正交解调
        omega = 2.0 * np.pi * freq
        I = 2.0 * np.mean(accel_win * np.sin(omega * t))
        Q = 2.0 * np.mean(accel_win * np.cos(omega * t))
        # Hanning 窗的相干增益为 0.5，补偿回来
        I *= 2.0
        Q *= 2.0

        # 计算幅值和相位
        amp = np.sqrt(I**2 + Q**2)
        phase = np.arctan2(Q, I)
        amps.append(amp)
        phases.append(phase)

    return amps, phases

# 黄金分割法寻找最小值
def golden_section_search(f, a, b, tol=0.05, max_iter=20):
    """
    黄金分割法寻找函数极小值
    
    参数:
        f: 目标函数（单峰函数）
        a: 搜索区间左边界
        b: 搜索区间右边界
        tol: 容差，当区间宽度小于此值时停止
        max_iter: 最大迭代次数
    返回:
        x_opt: 最优点
        f_opt: 最优函数值
        history: 迭代历史 [(x, f(x)), ...]
    """
    # 黄金比例常数
    phi = (np.sqrt(5) - 1) / 2  # ≈ 0.618
    
    # 计算初始两个内部点
    x1 = b - phi * (b - a)  # 左侧内部点
    x2 = a + phi * (b - a)  # 右侧内部点

    # 计算函数值
    f1 = f(x1)
    f2 = f(x2)
    x_best = x1 if f1 < f2 else x2
    f_best = min(f1, f2)

    # 记录历史
    history = []
    iter_count = 0
    history.append(
        {'a': a,
         'b': b,
         'x1': x1,
         'x2': x2,
         'f1': f1,
         'f2': f2,
         'x_best': x_best,
         'f_best': f_best})
    # 迭代优化
    while abs(b - a) > tol and iter_count < max_iter:
        iter_count += 1
        
        # 根据函数值比较，缩小区间
        if f1 < f2:
            # 极小值在 [a, x2] 区间
            b = x2
            x2 = x1
            f2 = f1
            x1 = b - phi * (b - a)
            f1 = f(x1)
        else:
            # 极小值在 [x1, b] 区间
            a = x1
            x1 = x2
            f1 = f2
            x2 = a + phi * (b - a)
            f2 = f(x2)
        
        # 更新最优解：比较当前所有点，选择函数值最小的
        if f1 < f_best:
            x_best = x1
            f_best = f1
        if f2 < f_best:
            x_best = x2
            f_best = f2

        # 记录历史
        history.append(
            {'a': a,
             'b': b,
             'x1': x1,
             'x2': x2,
             'f1': f1,
             'f2': f2,
             'x_best': x_best,
             'f_best': f_best})
    # 直接返回已知最优点，无需额外函数调用
    x_opt = x_best
    f_opt = f_best

    return x_opt, f_opt, history

# The steady-speed part of a test move, from its known start and end times:
# skips the acceleration at each end and the ringing just after it. None when
# that leaves too little to analyse.
# The weakest test strength the phase probe shrinks to (A; the MCU's step is
# 0.001). A small ripple needs a small probe, or every phase overshoots it.
TRIAL_AMP_MIN = 0.002

CRUISE_SETTLE = 0.1   # s after reaching speed, and before slowing down
CRUISE_MIN_TIME = 0.25  # s
# A fast move has less steady time: enough cycles of its lowest ripple will
# do there, rather than the fixed minimum
CRUISE_MIN_CYCLES = 40
CRUISE_FLOOR_TIME = 0.06  # s

# The accelerometer (LIS2DW, 1600 samples/s, filtered at half that) can't see
# vibration above about this; readings for ripples above it are left out
MAX_MEASURABLE_HZ = 700.

def cruise_window(t_start, t_end, vel, accel, settle=CRUISE_SETTLE,
                  min_time=CRUISE_MIN_TIME, freq=None):
    if freq:
        min_time = min(min_time, max(CRUISE_MIN_CYCLES / freq, CRUISE_FLOOR_TIME))
    ramp = vel / accel if accel > 0. else 0.
    t0 = t_start + ramp + settle
    t1 = t_end - ramp - settle
    if t1 - t0 < min_time:
        return None
    return t0, t1

# One amplitude serves both directions (the MCU keeps a phase per direction but
# a single amplitude). Each direction's residual² is a parabola in amplitude,
# c0 + c1·A + c2·A²; the amplitude that minimises their sum keeps total
# vibration lowest. Without two usable parabolas, the mean of the two optima.
def combine_direction_amps(amps, fits):
    lo, hi = min(amps), max(amps)
    if len(fits) == len(amps) and all(f is not None and f[2] > 0. for f in fits):
        c1 = sum(f[1] for f in fits)
        c2 = sum(f[2] for f in fits)
        return float(np.clip(-c1 / (2.0 * c2), lo, hi))
    return float(sum(amps) / len(amps))

# Whether compensation is worth keeping: the summed vibration energy over the
# measured directions must drop by at least min_gain (5% by default), and no
# single direction may end up more than max_loss (10%) above its vibration
# without compensation, so one direction isn't bought with the other.
def damping_helps(bare, final, min_gain=0.05, max_loss=0.10):
    bare_e = sum(r * r for r in bare)
    final_e = sum(r * r for r in final)
    if not (bare_e > 0. and final_e <= bare_e * (1.0 - min_gain) ** 2):
        return False
    return all(f <= b * (1.0 + max_loss) for b, f in zip(bare, final))

# Accelerometer samples inside a steady-speed window, checked before they're
# analysed: they must cover most of the window, with no hole (a dropped batch
# shows up as one long step between timestamps). Returns (first, end, rate)
# for t[first:end] and its measured sample rate, or None to measure again.
SEGMENT_MIN_COVER = 0.9
SEGMENT_MAX_STEP = 3.0  # times the median step between samples
SEGMENT_MIN_SAMPLES = 64
# A harmonic is only measured below this share of the measured rate
# (the chip's own filter cuts in above it)
MAX_RATE_SHARE = 0.4

def steady_segment(t, window):
    first = int(np.searchsorted(t, window[0]))
    end = int(np.searchsorted(t, window[1]))
    if end - first < SEGMENT_MIN_SAMPLES:
        return None
    seg = t[first:end]
    span = seg[-1] - seg[0]
    if span < SEGMENT_MIN_COVER * (window[1] - window[0]):
        return None
    steps = np.diff(seg)
    if steps.max() > SEGMENT_MAX_STEP * np.median(steps):
        return None
    return first, end, (len(seg) - 1) / span

# The ripple frequency of harmonic tdx at a toolhead speed (the motor has 50
# electrical cycles per turn)
# The speeds a resonance sweep tests: each spacing (8% by default) faster than
# the last, so a narrow peak at low speed gets as many points as a wide one at
# high speed (a resonance's width grows with its frequency). spacing=0 gives
# fixed steps of step instead.
SWEEP_SPACING = 0.08

def sweep_speeds(vmin, vmax, spacing=SWEEP_SPACING, step=10.):
    if spacing > 0.:
        n = int(math.ceil(math.log(vmax / vmin) / math.log(1. + spacing))) + 1
        return [round(float(v), 2) for v in np.geomspace(vmin, vmax, n)]
    return [round(float(v), 2) for v in np.arange(vmin, vmax + step / 2., step)]

# The coarse-sweep points worth refining: the strongest local high points
# (an end counts when it's higher than its one neighbour), at most `count`
RESONANCE_CANDIDATES = 3

def resonance_candidates(amps, count=RESONANCE_CANDIDATES):
    n = len(amps)
    if n < 2:
        return []
    peaks = [i for i in range(n)
             if (i == 0 or amps[i] >= amps[i - 1])
             and (i == n - 1 or amps[i] >= amps[i + 1])]
    return sorted(peaks, key=lambda i: -amps[i])[:count]

# The strong resonances in a sweep: in each region that was fine-swept, its
# highest point, refined between its neighbours. Kept only when it's inside
# the sweep (not at either end), clearly above the rest (RESONANCE_PROMINENCE
# times the median), and at least `fraction` of the strongest kept. Strongest
# first, at most `count`. Returns [(vel, amp)].
STRONG_FRACTION = 0.5
TUNE_CANDIDATES = 2

def strong_resonances(vels, amps, regions, fraction=STRONG_FRACTION,
                      count=TUNE_CANDIDATES):
    vels = np.asarray(vels, dtype=float)
    amps = np.asarray(amps, dtype=float)
    if len(vels) < 3:
        return []
    floor = RESONANCE_PROMINENCE * float(np.median(amps))
    found = []
    for lo, hi in regions:
        idx = [i for i in range(len(vels)) if lo - 1e-6 <= vels[i] <= hi + 1e-6]
        if not idx:
            continue
        i = max(idx, key=lambda j: amps[j])
        if i == 0 or i == len(vels) - 1:
            continue
        peak_vel, peak_amp = vels[i], amps[i]
        coeff = np.polyfit(vels[i - 1:i + 2], amps[i - 1:i + 2], 2)
        if coeff[0] < 0:
            v = -coeff[1] / (2.0 * coeff[0])
            if vels[i - 1] <= v <= vels[i + 1]:
                peak_vel, peak_amp = v, float(np.polyval(coeff, v))
        if peak_amp < floor:
            continue
        # Overlapping regions can find the same peak twice
        if any(abs(peak_vel - v) < 0.05 * v for v, _ in found):
            continue
        found.append((float(peak_vel), float(peak_amp)))
    if not found:
        return []
    top = max(a for _, a in found)
    found = [f for f in found if f[1] >= fraction * top]
    return sorted(found, key=lambda f: -f[1])[:count]

# How much vibration a check sweep leaves: the sum of every ripple's
# vibration squared, over all the speeds (unmeasurable readings left out)
def sweep_score(rows):
    return float(sum(a * a for amps in rows.values() for a in amps
                     if not np.isnan(a)))

def vel_to_freq(vel, rotation_distance, vel_ratio, tdx):
    return vel / rotation_distance * vel_ratio * 50 * tdx

# The resonance from a speed sweep: the speed of the strongest vibration,
# refined between its neighbours. Trusted only when the peak is inside the
# sweep (not at either end) and clearly above the rest (1.5x the median).
# Returns (peak_vel, peak_amp, trusted, reason).
RESONANCE_PROMINENCE = 1.5

def pick_resonance(vels, amps):
    vels = np.asarray(vels, dtype=float)
    amps = np.asarray(amps, dtype=float)
    i = int(np.argmax(amps))
    peak_vel, peak_amp = vels[i], amps[i]
    if i == 0 or i == len(vels) - 1:
        return peak_vel, peak_amp, False, "strongest at the edge of the sweep"
    coeff = np.polyfit(vels[i - 1:i + 2], amps[i - 1:i + 2], 2)
    if coeff[0] < 0:
        v = -coeff[1] / (2.0 * coeff[0])
        if vels[i - 1] <= v <= vels[i + 1]:
            peak_vel, peak_amp = v, float(np.polyval(coeff, v))
    if peak_amp < RESONANCE_PROMINENCE * float(np.median(amps)):
        return peak_vel, peak_amp, False, "no peak stands out"
    return float(peak_vel), float(peak_amp), True, ""

class StepperResonanceTester:
    def __init__(self, config):
        self.printer = config.get_printer()
        # Get the range of velocity, amp and phase for curve and mesh test
        self.move_accel = config.getfloat('move_accel', 5000.0, minval=2000.0, maxval=10000.0)
        # Test moves faster than fast_move_speed accelerate harder, so a 100 mm
        # move still has some steady speed to measure
        self.fast_move_speed = config.getfloat('fast_move_speed', 150.0, above=0.)
        self.fast_move_accel = config.getfloat('fast_move_accel', 10000.0,
                                               minval=2000.0, maxval=20000.0)
        self.vel_min, self.vel_max, self.vel_step = config.getfloatlist('vel_range', count=3)
        self.sweep_spacing = config.getfloat('sweep_spacing', SWEEP_SPACING,
                                             minval=0., maxval=0.5)
        self.amp_min, self.amp_max, self.amp_step = config.getfloatlist('amp_range', count=3)
        self.phs_min, self.phs_max, self.phs_step = config.getfloatlist('phase_range', count=3)
        self.x_min, self.x_max = config.getfloatlist('x_range', count=2)
        self.y_min, self.y_max = config.getfloatlist('y_range', count=2)
        self.distance = config.getfloat('move_distance', 100.0, minval=10.0)
        self.initial_trial_amp = config.getfloat('initial_trial_amp', 0.010, minval=0.005, maxval=0.1)
        self.min_distortion_threshold = config.getfloat('min_distortion_threshold', 200.0, minval=0.0)
        self.main_tdx = 2 # 产生振幅最大的倍频 1,2,4
        if self.x_max < self.x_min or self.y_max < self.y_min:
             raise config.error('stepper resonance damping: invalid min/max points')

        self.center_xy = {'stepper_x': {}, 'stepper_y': {}}
        self.center_xy['stepper_x'] = config.getfloatlist('stepper_x_center_xy', count=2)
        self.center_xy['stepper_y'] = config.getfloatlist('stepper_y_center_xy', count=2)

        # 从[stepper_resonance_tester]读取初始中心相位和幅值（负载角扫描用，XY共用）
        self.td_amp_initial = [0.0] * 3
        self.td_phase_initial = [0.0] * 3
        for i in range(3):
            tdx = int(2**i)
            self.td_amp_initial[i] = config.getfloat('td%d_amp_initial' % tdx, 0.0, minval=0., maxval=0.1)
            self.td_phase_initial[i] = config.getfloat('td%d_phase_initial' % tdx, 0.0, minval=0., maxval=(2*np.pi))
        self.load_angle_max = config.getfloat('load_angle_max', 30.0, minval=5., maxval=60.)

        self.td_config = {'stepper_x': {}, 'stepper_y': {}}

        #获取机器结构信息
        sconfig = config.getsection('printer')
        self.kin = sconfig.get('kinematics')

        # get velocity ratio
        if self.kin == 'cartesian':
            self.td_config['stepper_x']['accel_axis'] = 0 # 0-x,1-y,2-z
            self.td_config['stepper_y']['accel_axis'] = 1 # 0-x,1-y,2-z
        elif self.kin == 'corexy':
            self.td_config['stepper_x']['accel_axis'] = 0 # 0-x,1-y,2-z
            self.td_config['stepper_y']['accel_axis'] = 0 # 0-x,1-y,2-z
        else:
            raise config.error("Not supported kinematics for stepper resonance tester: %s" % self.kin)

        # 获取步进电机共振频率
        self.td_config['stepper_x']['freq'] =  config.getfloat('stepper_x_freq', 200., above=0.)
        self.td_config['stepper_y']['freq'] =  config.getfloat('stepper_y_freq', 200., above=0.)

        # 初始化 td_amp 和 td_phase 为列表
        self.td_config['stepper_x']['td_amp'] = [0.0] * 3
        self.td_config['stepper_x']['td_phase'] = [[0.0, 0.0] for _ in range(3)]
        self.td_config['stepper_y']['td_amp'] = [0.0] * 3
        self.td_config['stepper_y']['td_phase'] = [[0.0, 0.0] for _ in range(3)]

        # 从[mclib stepper]获取幅值、相位初值
        sconfig = config.getsection('mclib stepper_x')
        for i in range(3):
            tdx = int(2**i)
            self.td_config['stepper_x']['td_amp'][i] = sconfig.getfloat('td%d_amp' % tdx, 0.010, minval=0., maxval=0.1)
            self.td_config['stepper_x']['td_phase'][i][0] = sconfig.getfloat('td%d_phase1' % tdx, np.pi, minval=0., maxval=(2*np.pi))
            self.td_config['stepper_x']['td_phase'][i][1] = sconfig.getfloat('td%d_phase2' % tdx, np.pi, minval=0., maxval=(2*np.pi))

        sconfig = config.getsection('mclib stepper_y')
        for i in range(3):
            tdx = int(2**i)
            self.td_config['stepper_y']['td_amp'][i] = sconfig.getfloat('td%d_amp' % tdx, 0.010, minval=0., maxval=0.1)
            self.td_config['stepper_y']['td_phase'][i][0] = sconfig.getfloat('td%d_phase1' % tdx, np.pi, minval=0., maxval=(2*np.pi))
            self.td_config['stepper_y']['td_phase'][i][1] = sconfig.getfloat('td%d_phase2' % tdx, np.pi, minval=0., maxval=(2*np.pi))

        # get rotation distance and dir inversion
        sconfig = config.getsection('stepper_x')
        dir_pin_desc = sconfig.get('dir_pin').strip()
        self.td_config['stepper_x']['dir_inverted'] = dir_pin_desc.startswith('!')
        self.td_config['stepper_x']['rotation_dis'] = sconfig.getfloat('rotation_distance')

        sconfig = config.getsection('stepper_y')
        dir_pin_desc = sconfig.get('dir_pin').strip()
        self.td_config['stepper_y']['dir_inverted'] = dir_pin_desc.startswith('!')
        self.td_config['stepper_y']['rotation_dis'] = sconfig.getfloat('rotation_distance')

        # get accelerometer chip names
        if not config.get('accel_chip_x', None):
            self.td_config['stepper_x']['accel_chip'] = config.get('accel_chip').strip()
            self.td_config['stepper_y']['accel_chip'] = config.get('accel_chip').strip()
        else:
            self.td_config['stepper_x']['accel_chip'] = config.get('accel_chip_x').strip()
            self.td_config['stepper_y']['accel_chip'] = config.get('accel_chip_y').strip()

        # register gcode commands
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command("STEPPER_RESONANCE_TEST",
                                    self.cmd_STEPPER_RESONANCE_TEST,
                                    desc=self.cmd_STEPPER_RESONANCE_TEST_help)
        self.gcode.register_command("STEPPER_RESONANCE_CURVE_TEST",
                                    self.cmd_STEPPER_RESONANCE_CURVE_TEST,
                                    desc=self.cmd_STEPPER_RESONANCE_CURVE_TEST_help)
        self.gcode.register_command("STEPPER_RESONANCE_MESH_TEST",
                                    self.cmd_STEPPER_RESONANCE_MESH_TEST,
                                    desc=self.cmd_STEPPER_RESONANCE_MESH_TEST_help)
        self.gcode.register_command("STEPPER_RESONANCE_AMP_CALIBRATE",
                                    self.cmd_STEPPER_RESONANCE_AMP_CALIBRATE,
                                    desc=self.cmd_STEPPER_RESONANCE_AMP_CALIBRATE_help)
        self.gcode.register_command("STEPPER_RESONANCE_PHASE_CALIBRATE",
                                    self.cmd_STEPPER_RESONANCE_PHASE_CALIBRATE,
                                    desc=self.cmd_STEPPER_RESONANCE_PHASE_CALIBRATE_help)
        self.gcode.register_command("STEPPER_RESONANCE_AUTO_CALIBRATE",
                                    self.cmd_STEPPER_RESONANCE_AUTO_CALIBRATE,
                                    desc=self.cmd_STEPPER_RESONANCE_AUTO_CALIBRATE_help)
        self.gcode.register_command("STEPPER_RESONANCE_SEARCH_CALIBRATE",
                                    self.cmd_STEPPER_RESONANCE_SEARCH_CALIBRATE,
                                    desc=self.cmd_STEPPER_RESONANCE_SEARCH_CALIBRATE_help)
        self.gcode.register_command("STEPPER_RESONANCE_REFINE_CALIBRATE",
                                    self.cmd_STEPPER_RESONANCE_REFINE_CALIBRATE,
                                    desc=self.cmd_STEPPER_RESONANCE_REFINE_CALIBRATE_help)
        self.printer.register_event_handler("klippy:connect", self.connect)

    def connect(self):
        pass

    # prepare test parameters
    def prepare_test(self, gcmd):
        # Parse parameters
        self.stepper = gcmd.get('STEPPER')
        self.dir = gcmd.get_int('DIR', 1) # 1 for forward or 0 for backward
        self.vel = gcmd.get_float('VEL', None) # velocity in mm/s
        self.count = gcmd.get_int('COUNT', 1)
        self.axis = gcmd.get('AXIS', 'A') # for curve test, specify the axis to test, e.g., AXIS=X or AXIS=Y
        self.move_params = gcmd.get('MOVE', None) # specify move parameters: MOVE=center_x,center_y,angle,distance

        # check stepper validity
        if self.stepper not in ['stepper_x', 'stepper_y']:
            raise gcmd.error("Invalid STEPPER value: %s" % self.stepper)   

        # check dir validity
        if self.dir not in [0, 1]:
            raise gcmd.error("Invalid DIR value: %s" % self.dir)

        # Parse TDX parameter: a list of integers, e.g., TDX=1,2,4
        try:
            self.tdx = [int(v.strip()) for v in gcmd.get('TDX', "1,2,4").split(',')]
            self.tdx.sort()
        except:
            raise gcmd.error("Unable to parse parameter '%s'" % ('TDX',))

        # check tdx validity
        valid_set = {1, 2, 4}
        if not (set(self.tdx).issubset(valid_set) and len(set(self.tdx)) == len(self.tdx)):
            raise gcmd.error("Invalid TDX value list: %s" % (self.tdx,))

        # Set freq and rotation distance
        self.res_freq = self.td_config[self.stepper]['freq'] # stepper resonance frequency
        self.rotation_dis = self.td_config[self.stepper]['rotation_dis']
        self.dir_inverted = self.td_config[self.stepper]['dir_inverted']

        # Get calibration td_amp and td_phase initial values
        self.td_idx = self.tdx[0] // 2 # 0 for td1, 1 for td2, 2 for td4
        self.phase_idx = int(not (self.dir ^ self.dir_inverted)) + 1 # 1 for phase1, 2 for phase2
        self.td_amp = self.td_config[self.stepper]['td_amp'][self.td_idx]
        self.td_phase = self.td_config[self.stepper]['td_phase'][self.td_idx][self.phase_idx-1]

        # Disable input shaper if enabled
        input_shaper = self.printer.lookup_object('input_shaper', None)
        if input_shaper is not None:
            input_shaper.disable_shaping()

        # Override maximum acceleration and acceleration to
        # deceleration based on the maximum test frequency; end_test puts
        # the printer's own back
        toolhead = self.printer.lookup_object('toolhead')
        status = toolhead.get_status(self.printer.get_reactor().monotonic())
        self.saved_limits = (status['max_accel'],
                             status.get('minimum_cruise_ratio'))
        self.gcode.run_script_from_command(
                "SET_VELOCITY_LIMIT ACCEL=%.3f MINIMUM_CRUISE_RATIO=%.3f" % (self.move_accel, 0.0))

    # Get move start and end position
    def update_move(self, stepper, dir):
        # get move parameters if specified
        if self.move_params is not None:
            try:
                move_parts = self.move_params.split(',')
                if len(move_parts) != 4:
                    raise ValueError
                center_x = float(move_parts[0].strip())
                center_y = float(move_parts[1].strip())
                angle = float(move_parts[2].strip())
                distance = float(move_parts[3].strip())
            except:
                raise ValueError("Invalid MOVE parameter format: %s. Expected format: center_x,center_y,angle,distance" % self.move_params)
        else: # 根据中心点、距离和角度，计算起点和终点
            distance = self.distance
            center_x = self.center_xy[self.stepper][0]
            center_y = self.center_xy[self.stepper][1]
            if self.kin == 'corexy':
                if stepper == 'stepper_x':
                    angle = 45.0 if dir == 1 else -135.0
                if stepper == 'stepper_y':
                    angle = -45.0 if dir == 1 else 135.0
            if self.kin == 'cartesian':
                if stepper == 'stepper_x':
                    angle = 0.0 if dir == 1 else 180.0
                if stepper == 'stepper_y':
                    angle = 90.0 if dir == 1 else -90.0

        # calculate move start and end points based on center, angle and distance
        half_dist = distance / 2.0
        cos_a = np.cos(np.radians(angle))
        sin_a = np.sin(np.radians(angle))
        dx = half_dist * cos_a
        dy = half_dist * sin_a
        start_x = center_x - dx
        start_y = center_y - dy
        end_x = center_x + dx
        end_y = center_y + dy

        self.move_angle = angle
        self.move = [(start_x, start_y), (end_x, end_y)]

        # 计算速度倍率: vel_ratio = |v_stepper| / v_toolhead
        # Cartesian: stepper_x → |cos(θ)|, stepper_y → |sin(θ)|
        # CoreXY:    stepper_x → |cos(θ)+sin(θ)|, stepper_y → |cos(θ)-sin(θ)|
        if self.kin == 'corexy':
            if stepper == 'stepper_x':
                self.vel_ratio = abs(cos_a + sin_a)
            else:
                self.vel_ratio = abs(cos_a - sin_a)
        if self.kin == 'cartesian':
            if stepper == 'stepper_x':
                self.vel_ratio = abs(cos_a)
            else:
                self.vel_ratio = abs(sin_a)
        # 防止除零（移动方向与电机轴正交时该电机不动）
        if self.vel_ratio < 1e-6:
            self.vel_ratio = 1e-6

    # perform operations after the end of test
    def end_test(self, gcmd):
        limits = getattr(self, 'saved_limits', None)
        if limits is not None:
            self.saved_limits = None
            cmd = "SET_VELOCITY_LIMIT ACCEL=%.3f" % (limits[0],)
            if limits[1] is not None:
                cmd += " MINIMUM_CRUISE_RATIO=%.3f" % (limits[1],)
            self.gcode.run_script_from_command(cmd)
        # Test moves bypass G-code (see do_move_and_accel_measure): let G-code
        # pick up the toolhead's position again
        self.printer.lookup_object('gcode_move').reset_last_position()
        # Restore input shaper if it was disabled for resonance testing
        input_shaper = self.printer.lookup_object('input_shaper', None)
        if input_shaper is not None:
            input_shaper.enable_shaping()
            gcmd.respond_info("Re-enabled [input_shaper]")

    def save_to_csv(self, filename, data, header=None, format_spec='%.3f'):
        """
        保存数据到CSV文件
        
        参数:
            filename: 文件路径
            data: 数据列表，每行是一个列表或元组
            header: CSV文件头（字符串或列表）
            format_spec: 数值格式化字符串，默认保留3位小数
        """
        with open(filename, 'w') as f:
            # 写入文件头
             if header is not None:
                if isinstance(header, list):
                    f.write(','.join(header) + '\n')
                else:
                    f.write(header + '\n')

            # 写入数据
             for row in data:
                if isinstance(row, (list, tuple)):
                    formatted_values = []
                    for v in row:
                        if isinstance(v, (int, float)):
                            formatted_values.append(format_spec % v)
                        else:
                            formatted_values.append(str(v))
                    f.write(','.join(formatted_values) + '\n')
                else:
                    f.write(str(row) + '\n')
        return

    # Move toolhead and perform accel measurement
    def do_move_and_accel_measure(self, move_speed):
        # Get move start and end positions
        start_x = self.move[0][0]
        start_y = self.move[0][1]
        end_x = self.move[1][0]
        end_y = self.move[1][1]
        toolhead = self.printer.lookup_object('toolhead')

        # Toolhead moves, not G1: G91, G92 offsets and an M220 speed factor
        # would move the path or change the speed every ripple frequency is
        # worked out from
        toolhead.manual_move([start_x, start_y], BACK_VELOCITY)
        toolhead.wait_moves()

        # Start accelerometer measurement
        chip_name = self.td_config[self.stepper]['accel_chip']
        chip = self.printer.lookup_object(chip_name)
        aclient = chip.start_internal_client()

        toolhead.dwell(0.2)
        # Record print_time at the start of the test move
        # (accelerometer timestamps are in the same print_time domain)
        t_move_start = toolhead.get_last_move_time()
        # Move at resonance speed to excite resonance
        toolhead.manual_move([end_x, end_y], move_speed)
        t_move_end = toolhead.get_last_move_time()
        toolhead.dwell(0.2)
        # Wait for all movements to finish
        toolhead.wait_moves()

        # After move, finish accelerometer measurement
        aclient.finish_measurements()
        samples = aclient.get_samples()
        logging.info("do_move_and_accel_measure: t_move_start=%.6f "
                     "t_move_end=%.6f move_duration=%.6f samples=%d "
                     "t_sample_first=%.6f t_sample_last=%.6f"
                     % (t_move_start, t_move_end,
                        t_move_end - t_move_start, len(samples),
                        samples[0][0] if samples else 0.,
                        samples[-1][0] if samples else 0.))

        # Write data to file
        # filename = "/tmp/%s_resonance-%s.csv" % (stepper, time.strftime("%Y%m%d_%H%M%S"))
        # aclient.write_to_file(filename)
        # gcmd.respond_info("Writing raw accelerometer data to %s file" % (filename,))

        return samples, t_move_start, t_move_end

    def calculate_resonance_frequency(self, gcmd, samples, gcode_accel):
        if samples is None:
            return None
        if isinstance(samples, np.ndarray):
            data = samples
        else:
            data = np.array(samples)
        t = data[:,0]
        accel = data[:,1]
        N = data.shape[0]
        T = t[-1] - t[0]
        fs = N / T  # 采样频率

        # Remove dc component
        accel_dc = np.mean(accel)
        accel_ac = accel - accel_dc

        # Find start and end idx of movement
        index = np.where(np.abs(accel_ac) > gcode_accel)[0]
        if len(index) == 0:
            return None
        start_idx = index[0]
        end_idx = index[-1] + 1
        gcmd.respond_info("start and end time of movement: %.6f, %.6f" % (t[start_idx], t[end_idx]))

        # Find resonance peak idx
        half_idx = start_idx + (end_idx - start_idx)//2
        peak = np.max(np.abs(accel_ac[start_idx:half_idx]))
        peak_idx = np.argmax(np.abs(accel_ac[start_idx:half_idx])) + start_idx
        gcmd.respond_info("Peak acceleration: %.3f at time %.6f sec" % (peak, t[peak_idx]))

        # Calculate resonance velocity
        time_to_peak = t[peak_idx] - t[start_idx]
        resonance_vel = gcode_accel * time_to_peak
        gcmd.respond_info("Estimated resonance velocity: %.3f mm/s" % resonance_vel)

        # Calculate resonance frequency
        N = 1024
        samples = accel_ac[peak_idx - N//2:peak_idx + N//2]
        fft_result = np.fft.fft(samples)
        freqs = np.fft.fftfreq(N, d=1/fs)
        idx = np.argmax(np.abs(fft_result))
        resonance_freq = np.abs(freqs[idx])

        return resonance_vel, resonance_freq

    def calculate_resonance_amps(self, samples, freqs, move_angle, axis='X', avg_num=1024,
                                 window=None):
        if samples is None:
            return None
        if isinstance(samples, np.ndarray):
            data = samples
        else:
            data = np.array(samples)

        if len(data) == 0:
            return None

        t = data[:, 0]
        accel_x = data[:, 1]
        accel_y = data[:, 2]
        angle_rad = np.radians(move_angle)
        accel_d = accel_x * np.cos(angle_rad) + accel_y * np.sin(angle_rad)
        accel_q = -accel_x * np.sin(angle_rad) + accel_y * np.cos(angle_rad)

        if window is not None:
            # The whole steady-speed part of the move, from its known timing,
            # once its samples check out; otherwise the move is measured again
            seg = steady_segment(t, window)
            if seg is None:
                return None
            id0, id1, fs = seg
        else:
            # 使用 accel_d 找到移动起始时间和终止时间 (aligned with move direction)
            index = np.where(np.abs(accel_d) > 0.5 * np.max(np.abs(accel_d)))[0]
            if len(index) == 0:
                return None
            start_idx = index[0]
            end_idx = index[-1] + 1
            mid_idx = (start_idx + end_idx)//2

            # 截取匀速段进行分析，避免加减速段对频谱的影响
            id0 = max(start_idx, mid_idx - avg_num//2)
            id1 = min(end_idx, mid_idx + avg_num//2)
            if id1 - id0 < 16:
                return None
            fs = len(t) / (t[-1] - t[0])  # 采样频率

        # Harmonics too close to the sample rate stay unmeasured (NaN)
        seen = [i for i, f in enumerate(freqs) if f <= MAX_RATE_SHARE * fs]
        out = {a: [float('nan')] * len(freqs) for a in 'XYDQA'}
        if not seen:
            return out[axis]
        seen_freqs = [freqs[i] for i in seen]
        # 分别提取XYDQ方向振动幅度，再计算振动矢量幅度
        t_seg = t[id0:id1]
        parts = {'X': accel_x, 'Y': accel_y, 'D': accel_d, 'Q': accel_q}
        for a, values in parts.items():
            amps, _ = harmonic_extract_using_fft(t_seg, values[id0:id1], seen_freqs, fs)
            for i, amp in zip(seen, amps):
                out[a][i] = amp
        for i in seen:
            out['A'][i] = np.sqrt(out['X'][i] ** 2 + out['Y'][i] ** 2)
        return out[axis]

    def do_resonance_vs_vel_test(self, vel):
        # Perform move and accel measurement at positive direction
        samples, _, _ = self.do_move_and_accel_measure(vel)

        # calculate the resonance amplitude at res_point freq
        freqs = [vel/self.rotation_dis*self.vel_ratio*50*v for v in self.tdx]
        peak_freqs, resonance_amps = self.calculate_resonance_amps(samples, freqs)

        return resonance_amps

    def do_resonance_vs_amp_phase_test(self, td_amp, td_phase1, td_phase2):
        # Set the resonance damping amp and phase
        cmd_str = "MCLIB_SET_RESONANCE_DAMP STEPPER=%s" %(self.stepper)
        cmd_str += " TDX=%d AMP=%.3f PHASE1=%.3f PHASE2=%.3f" % (self.tdx[0], td_amp, td_phase1, td_phase2)
        self.gcode.run_script_from_command(cmd_str)

        # calculate the resonance amplitude at res_point freq
        vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        samples, _, _ = self.do_move_and_accel_measure(vel)

        # calculate the resonance amplitude
        resonance_amps = self.calculate_resonance_amps(samples, [self.res_freq], self.move_angle, self.axis)
        resonance_amp = resonance_amps[0]

        return resonance_amp

    def do_resonance_vs_phase_test(self, td_phase):
        # Set the resonance damping amp and phase
        cmd_str = "MCLIB_SET_RESONANCE_DAMP STEPPER=%s" %(self.stepper)
        cmd_str += " TDX=%d AMP=%.3f PHASE1=%.3f PHASE2=%.3f" % (self.tdx[0], self.td_amp, td_phase, td_phase)
        self.gcode.run_script_from_command(cmd_str)

        # calculate the resonance amplitude at res_point freq
        vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        samples, _, _ = self.do_move_and_accel_measure(vel)

        # calculate the resonance amplitude
        resonance_amps = self.calculate_resonance_amps(samples, [self.res_freq], self.move_angle, self.axis)
        resonance_amp = resonance_amps[0]

        return resonance_amp
    
    def do_resonance_vs_amp_test(self, td_amp):
        # Set the resonance damping amp and phase
        cmd_str = "MCLIB_SET_RESONANCE_DAMP STEPPER=%s" %(self.stepper)
        cmd_str += " TDX=%d AMP=%.3f PHASE1=%.3f PHASE2=%.3f" % (self.tdx[0], td_amp, self.td_phase, self.td_phase)
        self.gcode.run_script_from_command(cmd_str)

        # calculate the resonance amplitude at res_point freq
        vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        samples, _, _ = self.do_move_and_accel_measure(vel)

        # calculate the resonance amplitude
        resonance_amps = self.calculate_resonance_amps(samples, [self.res_freq], self.move_angle, self.axis)
        resonance_amp = resonance_amps[0]

        return resonance_amp

    # Test the resonance amp and frequency at specified velocity
    cmd_STEPPER_RESONANCE_TEST_help = ("Test the resonance amps at specified velocity for a stepper")
    def cmd_STEPPER_RESONANCE_TEST(self, gcmd):
        # prepare test parameters        
        self.prepare_test(gcmd)

        # update move path based on move parameters or stepper/direction
        self.update_move(self.stepper, self.dir)

        # 未指定速度，使用共振频率(td1基频)计算速度
        if self.vel is None:
            self.vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        gcmd.respond_info("Testing resonance at velocity %.3f mm/s and angle %.3f degrees" % (self.vel, self.move_angle))
        count = 0
        result = []
        while count < self.count:
          count += 1
          samples, t_move_start, t_move_end = self.do_move_and_accel_measure(self.vel)
  
          # calculate the resonance amplitude at specified frequency
          freqs = [self.vel/self.rotation_dis*self.vel_ratio*50*v for v in self.tdx]
          resonance_amps = self.calculate_resonance_amps(samples, freqs, self.move_angle, self.axis)

          # Output result
          str = "Result:"
          for i in range(len(freqs)):
              str += " td%d_resonance_amp=%.3f;" % (self.tdx[i], resonance_amps[i])
          gcmd.respond_info(str)
  
          output = [count] + resonance_amps
          result.append(output)

          # Save the result to csv file
          filename = CSV_DIR + "%s_accel-%s.csv" % (self.stepper, time.strftime("%Y%m%d_%H%M%S"))
          csv_header = ["time", "accel_x", "accel_y", "accel_z"]
          self.save_to_csv(filename, samples, header=csv_header, format_spec='%.6f')
          gcmd.respond_info("Writing raw accel samples at [%.6f %.6f] to %s file" % (t_move_start, t_move_end, filename))

        # call after the end of test
        self.end_test(gcmd)

        # Save the result to csv file
        filename = CSV_DIR + "%s_resonance-%s.csv" % (self.stepper, time.strftime("%Y%m%d_%H%M%S"))
        csv_header = ["count"] + ["td%d_%s_amp" % (v, self.axis) for v in self.tdx]
        self.save_to_csv(filename, result, header=csv_header, format_spec='%.6f')
        gcmd.respond_info("Writing stepper resonance test result to %s file" % (filename,))

    def _measure_sweep(self, gcmd, speeds, rows, quiet=False):
        """Test moves at each speed along the current path, into rows
        ({speed: [vibration per harmonic]}); speeds already in rows are
        skipped."""
        for vel in speeds:
            key = round(float(vel), 2)
            if key in rows:
                continue
            rows[key] = self._measure_amps(gcmd, key, self.tdx)
            if not quiet:
                gcmd.respond_info(
                    "  %.1f mm/s: %s" % (key, ", ".join(
                        "td%d=%s" % (t, "--" if np.isnan(a) else "%.0f" % a)
                        for t, a in zip(self.tdx, rows[key]))))

    def _resonance_sweep(self, gcmd, name, checking=False):
        """Sweep the speeds, refine around the candidate peaks, and save the
        result as vfa_<stepper>_curve_<name>. Returns (rows, main harmonic,
        strong resonances as [(speed, vibration)])."""
        main = self.main_tdx if self.main_tdx in self.tdx else self.tdx[0]
        mi = self.tdx.index(main)
        rows = {}
        coarse = sweep_speeds(self.vel_min, self.vel_max,
                              self.sweep_spacing, self.vel_step)
        gcmd.respond_info(
            ("Checking %s across speeds: %.0f-%.0f mm/s" if checking
             else "Finding the %s resonance: coarse sweep %.0f-%.0f mm/s")
            % (self.stepper, self.vel_min, self.vel_max)
            + " (%d speeds)" % len(coarse))
        self._measure_sweep(gcmd, coarse, rows)
        # Only where the main ripple is within what the accelerometer sees
        seen = [v for v in coarse if not np.isnan(rows[v][mi])]
        # Refine around every candidate, not just the strongest: a narrow
        # peak sampled off its top still shows as a local high point
        regions = []
        for i in resonance_candidates([rows[v][mi] for v in seen]):
            lo = seen[max(i - 1, 0)]
            hi = seen[min(i + 1, len(seen) - 1)]
            regions.append((lo, hi))
            gcmd.respond_info("Fine sweep around %.1f mm/s" % seen[i])
            self._measure_sweep(gcmd, np.linspace(lo, hi, 9), rows)

        vels = sorted(rows)
        seen = [v for v in vels if not np.isnan(rows[v][mi])]
        strong = strong_resonances(seen, [rows[v][mi] for v in seen], regions)
        res_freq = (vel_to_freq(strong[0][0], self.rotation_dis, self.vel_ratio, main)
                    if strong else self.res_freq)

        filename = self._save_curve(rows, name)
        with open(CSV_DIR + "vfa_%s_curve_%s.info" % (self.stepper, name), 'w') as f:
            f.write("res_freq=%.1f\ntrusted=%d\nmain_tdx=%d\nconfigured_freq=%.1f\n"
                    "rotation_distance=%.4f\nvel_ratio=%.6f\n"
                    % (res_freq, bool(strong), main, self.res_freq,
                       self.rotation_dis, self.vel_ratio))
        gcmd.respond_info("Resonance sweep (%d speeds) saved to %s"
                          % (len(vels), filename))
        return rows, main, strong

    def _save_curve(self, rows, name):
        """A sweep's rows as vfa_<stepper>_curve_<name>.csv (what the graph
        reads), plus a timestamped copy. Returns the vfa_ file's path."""
        header = ["vel"] + ["td%d_amp" % t for t in self.tdx]
        result = [[v] + rows[v] for v in sorted(rows)]
        stamped = (CSV_DIR + "%s_resonance_curve-%s.csv"
                   % (self.stepper, time.strftime("%Y%m%d_%H%M%S")))
        filename = CSV_DIR + "vfa_%s_curve_%s.csv" % (self.stepper, name)
        for path in (stamped, filename):
            self.save_to_csv(path, result, header=header)
        return filename

    def _check_sweep(self, gcmd, speeds):
        """The current calibration across the speeds, in both directions.
        Returns (forward rows, score): the score adds both directions."""
        rows_by_dir = {}
        for direction in (1, 0):
            self.dir = direction
            self.update_move(self.stepper, direction)
            rows = {}
            self._measure_sweep(gcmd, speeds, rows, quiet=True)
            rows_by_dir[direction] = rows
        self.dir = 1
        self.update_move(self.stepper, 1)
        return rows_by_dir[1], sum(sweep_score(r) for r in rows_by_dir.values())

    def _after_sweep(self, gcmd):
        """The speed sweep again with the calibration applied, for the graph."""
        self.dir = 1
        self.update_move(self.stepper, 1)
        self._resonance_sweep(gcmd, 'after', checking=True)

    def _use_freq(self, freq, stage):
        """Aim calibration at freq; stage it for SAVE_CONFIG when stage."""
        self.res_freq = freq
        self.td_config[self.stepper]['freq'] = freq
        if stage:
            configfile = self.printer.lookup_object('configfile')
            configfile.set('stepper_resonance_tester',
                           '%s_freq' % self.stepper, "%.1f" % (freq,))

    def _zero_damping(self):
        for tdx in self.tdx:
            self._set_damping(tdx, 0.0, 0.0, 0.0)

    # Find the motor's resonance: the speed where its main ripple harmonic
    # shakes the toolhead hardest, as a frequency
    cmd_STEPPER_RESONANCE_CURVE_TEST_help = (
        "Sweep speeds to find a stepper's resonance frequency (APPLY=1 uses "
        "and stages it; NAME tags the CSV for graphing)")
    def cmd_STEPPER_RESONANCE_CURVE_TEST(self, gcmd):
        self.prepare_test(gcmd)
        apply = gcmd.get_int('APPLY', 0)
        name = gcmd.get('NAME', 'latest')
        try:
            self.update_move(self.stepper, self.dir)
            rows, main, strong = self._resonance_sweep(gcmd, name,
                                                       checking=not apply)
        finally:
            self.end_test(gcmd)

        if not apply:
            # A check sweep (e.g. after calibrating, for the graph): report the
            # worst that's left, without calling it a resonance or using it
            mi = self.tdx.index(main)
            seen = [(rows[v][mi], v) for v in rows if not np.isnan(rows[v][mi])]
            peak_amp, peak_vel = max(seen) if seen else (0., 0.)
            gcmd.respond_info(
                "%s: strongest remaining vibration %.0f at %.1f mm/s "
                "(nothing applied)" % (self.stepper, peak_amp, peak_vel))
            return
        if not strong:
            gcmd.respond_info(
                "No clear resonance for %s: keeping %.1f Hz"
                % (self.stepper, self.res_freq))
            return
        peak_vel, peak_amp = strong[0]
        res_freq = vel_to_freq(peak_vel, self.rotation_dis, self.vel_ratio, main)
        gcmd.respond_info(
            "%s resonance: %.1f Hz (strongest at %.1f mm/s, %.0f)"
            % (self.stepper, res_freq, peak_vel, peak_amp))
        self._use_freq(res_freq, stage=True)
        gcmd.respond_info(
            "Calibration will use %.1f Hz for %s. The SAVE_CONFIG command "
            "will keep it." % (res_freq, self.stepper))

    # Calibrate at the motor's resonance. With more than one strong resonance,
    # calibrate at each, check every result across the speeds, and keep the one
    # that leaves the least vibration: the best tuning depends on the speed it's
    # tuned at, not just on how strong the resonance is.
    cmd_STEPPER_RESONANCE_AUTO_CALIBRATE_help = (
        "Find a stepper's resonances and calibrate VFA damping at the one that "
        "leaves the least vibration across speeds")
    def cmd_STEPPER_RESONANCE_AUTO_CALIBRATE(self, gcmd):
        self.prepare_test(gcmd)
        graph = gcmd.get_int('GRAPH', 0)
        try:
            self._auto_calibrate(gcmd, graph)
        except Exception:
            self.gcode.run_script_from_command(
                "MCLIB_APPLY_CALIBRATION STEPPER=%s" % (self.stepper,))
            raise
        finally:
            self.end_test(gcmd)

    def _auto_calibrate(self, gcmd, graph=False):
        self._zero_damping()
        self.dir = 1
        self.update_move(self.stepper, self.dir)
        rows, main, strong = self._resonance_sweep(gcmd, 'before')
        freqs = [vel_to_freq(v, self.rotation_dis, self.vel_ratio, main)
                 for v, _ in strong]
        if not freqs:
            gcmd.respond_info("No clear resonance for %s: calibrating at %.1f Hz"
                              % (self.stepper, self.res_freq))
            self._search_calibrate(gcmd)
            if graph:
                self._after_sweep(gcmd)
            return
        gcmd.respond_info("%s resonances: %s" % (self.stepper, ", ".join(
            "%.1f Hz (%.1f mm/s, %.0f)" % (f, v, a)
            for f, (v, a) in zip(freqs, strong))))
        if len(freqs) == 1:
            self._use_freq(freqs[0], stage=True)
            self._search_calibrate(gcmd)
            if graph:
                self._after_sweep(gcmd)
            return

        speeds = sweep_speeds(self.vel_min, self.vel_max,
                              self.sweep_spacing, self.vel_step)
        gcmd.respond_info(
            "%s has %d strong resonances: calibrating at each and keeping the "
            "one that leaves less vibration (this takes about %d times as long)"
            % (self.stepper, len(freqs), len(freqs)))
        tried = []
        for n, freq in enumerate(freqs, 1):
            gcmd.respond_info("===== %s: calibration %d of %d, at %.1f Hz ====="
                              % (self.stepper, n, len(freqs), freq))
            self._zero_damping()
            self._use_freq(freq, stage=False)
            summary = self._search_calibrate(gcmd)
            values = dict(self.last_results)
            gcmd.respond_info("Checking the %.1f Hz calibration across speeds, "
                              "both directions" % freq)
            check, score = self._check_sweep(gcmd, speeds)
            gcmd.respond_info("  %.1f Hz calibration leaves %.0f (lower is better)"
                              % (freq, score))
            tried.append((score, freq, values, summary, check))

        score, freq, values, summary, check = min(tried, key=lambda t: t[0])
        for tdx, (amp, phase1, phase2) in sorted(values.items()):
            self._set_damping(tdx, amp, phase1, phase2)
            self._keep_result(tdx, amp, phase1, phase2)
        self._use_freq(freq, stage=True)
        self.save_to_csv(CSV_DIR + "vfa_%s_summary.csv" % self.stepper, summary,
                         header=["tdx", "dir", "vel", "freq", "before", "after",
                                 "kept", "amp", "phase"], format_spec='%.4f')
        if graph:
            # The winner's check sweep is the graph's "after": no need to
            # measure it again
            self._save_curve(check, 'after')
        others = ", ".join("%.1f Hz: %.0f" % (t[1], t[0]) for t in tried
                           if t[1] != freq)
        gcmd.respond_info(
            "%s: kept the %.1f Hz calibration (%.0f, vs %s). The SAVE_CONFIG "
            "command will keep it." % (self.stepper, freq, score, others))

    # Test the mesh data of resonance_amp and (td2_amp, td2_phase)
    cmd_STEPPER_RESONANCE_MESH_TEST_help = ("Test the resonance amp and frequency at specified velocity for a stepper")
    def cmd_STEPPER_RESONANCE_MESH_TEST(self, gcmd):
        # prepare test parameters
        self.prepare_test(gcmd)
        if len(self.tdx) != 1:
            raise gcmd.error("TDX parameter should be a single value for mesh test")

        # get move start and end position
        self.update_move(self.stepper, self.dir)

        # 未指定速度，使用共振频率(td1基频)计算速度
        if self.vel is None:
            self.vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        gcmd.respond_info("Testing resonance at velocity %.3f mm/s and angle %.3f degrees" % (self.vel, self.move_angle))

        # do test
        tdx = self.tdx[0]
        result = []
        td_amp_opt = 0.0
        td_phase_opt = 0.0
        resonance_amp_min = float('inf')
        for td_amp in np.arange(self.amp_min, self.amp_max, self.amp_step):
            for td_phase in np.arange(self.phs_min, self.phs_max, self.phs_step):
                # perform resonance test vs amp and phase
                resonance_amp = self.do_resonance_vs_amp_phase_test(td_amp, td_phase, td_phase)

                # Output result
                gcmd.respond_info("Result: td_amp=%.3f, td_phase%d=%.3f, resonance_amp=%.3f" 
                                % (td_amp, self.phase_idx, td_phase, resonance_amp))

                # save result and find optimal value
                result.append([td_amp, td_phase, resonance_amp])
                if resonance_amp_min >= resonance_amp:
                    resonance_amp_min = resonance_amp
                    td_amp_opt = td_amp
                    td_phase_opt = td_phase
        
        gcmd.respond_info("Optimized td_amp=%.3f, td_phase%d=%.3f, resonance_amp=%.3f" 
                                % (td_amp_opt, self.phase_idx, td_phase_opt, resonance_amp_min))

        # call after the end of test
        self.end_test(gcmd)

        # Save the result to csv file
        filename = CSV_DIR + "%s_resonance_mesh-%s.csv" % (self.stepper, time.strftime("%Y%m%d_%H%M%S"))
        csv_header = ["td%d_amp" % tdx, "td%d_phase%d" % (tdx, self.phase_idx), "resonance_amp"]
        self.save_to_csv(filename, result, header=csv_header)
        gcmd.respond_info("Writing stepper resonance test result to %s file" % (filename,)) 

        # save the config
        configfile = self.printer.lookup_object('configfile')
        configfile.set('mclib %s'%self.stepper, 'td%d_amp'%(tdx), "%.3f" % (td_amp_opt, ))
        configfile.set('mclib %s'%self.stepper, 'td%d_phase%d'%(tdx, self.phase_idx), "%.3f" % (td_phase_opt, ))
        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config\n"
            "file and restart the printer.")

    # calibrate stepper resonance amplitude
    cmd_STEPPER_RESONANCE_AMP_CALIBRATE_help = ("Calibrate the resonance amplitude for a specified stepper")    
    def cmd_STEPPER_RESONANCE_AMP_CALIBRATE(self, gcmd):        
        # prepare test parameters
        self.prepare_test(gcmd)
        if len(self.tdx) != 1:
            raise gcmd.error("TDX parameter should be a single value for amp calibration")

        # get move start and end position
        self.update_move(self.stepper, self.dir)

        # 未指定速度，使用共振频率(td1基频)计算速度
        if self.vel is None:
            self.vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        gcmd.respond_info("Testing resonance at velocity %.3f mm/s and angle %.3f degrees" % (self.vel, self.move_angle))

        # 设置初始搜索区间、容差和最大搜索次数
        a = max(self.td_amp - 0.005, 0.0) # amp must be non-negative
        b = max(self.td_amp + 0.005, 0.0) # amp must be non-negative
        tolerance = 0.002
        # 黄金分割搜索最优值
        gcmd.respond_info("Starting optimization search at range [%.3f, %.3f] with tolerance %.3f" % (a, b, tolerance))
        td_amp_opt, res_amp_opt, history = golden_section_search(self.do_resonance_vs_amp_test, a, b, tolerance, 10)

        gcmd.respond_info("Optimized td_amp=%.3f, resonance_amp=%.1f" % (td_amp_opt, res_amp_opt))
        # dump history
        for item in history:
            gcmd.respond_info("a=%.3f b=%.3f x1=%.3f x2=%.3f f1=%.3f f2=%.3f x_best=%.3f f_best=%.3f" 
                              % (item['a'], item['b'], item['x1'], item['x2'], item['f1'], item['f2'], item['x_best'], item['f_best']))

        # call after the end of test
        self.end_test(gcmd)

        # Save the final parameters to config file
        configfile = self.printer.lookup_object('configfile')
        configfile.set('mclib %s'%self.stepper, 'td%d_amp'%(self.tdx[0]), "%.3f" % (td_amp_opt, ))
        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config\n"
            "file and restart the printer.")

    # calibrate stepper resonance phase1 and phase2
    cmd_STEPPER_RESONANCE_PHASE_CALIBRATE_help = ("Calibrate the resonance phase for a specified stepper")
    def cmd_STEPPER_RESONANCE_PHASE_CALIBRATE(self, gcmd):
        # prepare test parameters
        self.prepare_test(gcmd)
        if len(self.tdx) != 1:
            raise gcmd.error("TDX parameter should be a single value for phase calibration")

        # get move start and end position
        self.update_move(self.stepper, self.dir)

        # 未指定速度，使用共振频率(td1基频)计算速度
        if self.vel is None:
            self.vel = self.res_freq/50/self.tdx[0]*self.rotation_dis/self.vel_ratio # resonance frequency

        # Perform move and accel measurement at positive direction
        gcmd.respond_info("Testing resonance at velocity %.3f mm/s and angle %.3f degrees" % (self.vel, self.move_angle))

        # 设置初始搜索区间、容差和最大搜索次数
        a = self.td_phase - np.pi/2 # 2.0 # 0.0
        b = self.td_phase + np.pi/2 # np.pi
        tolerance = 0.05 #0.05

        # 黄金分割搜索最优值
        gcmd.respond_info("Starting optimization search at range [%.3f, %.3f] with tolerance %.3f" % (a, b, tolerance))        
        phase_opt, res_amp_opt, history = golden_section_search(self.do_resonance_vs_phase_test, a, b, tolerance, 10)

        # 归一化phase到0~2π范围内
        phase_opt = phase_opt % (2 * np.pi)
        gcmd.respond_info("Optimized td_phase=%.3f, resonance_amp=%.1f" % (phase_opt, res_amp_opt))
        # dump history
        for item in history:
            gcmd.respond_info("a=%.3f b=%.3f x1=%.3f x2=%.3f f1=%.3f f2=%.3f x_best=%.3f f_best=%.3f" 
                              % (item['a'], item['b'], item['x1'], item['x2'], item['f1'], item['f2'], item['x_best'], item['f_best']))

        # call after the end of test
        self.end_test(gcmd)

        # Save the final parameters to config file
        configfile = self.printer.lookup_object('configfile')
        configfile.set('mclib %s'%self.stepper, 'td%d_phase%d'%(self.tdx[0], self.phase_idx), "%.3f" % (phase_opt, ))
        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config\n"
            "file and restart the printer.")

    @staticmethod
    def _parabolic_fit_3points(x_points, y_values):
        """最小值左右三点抛物线插值，返回插值极小值位置
        结果天然约束在左右邻点之间，不会跑飞
        返回: x_opt (极小值位置)，若无法插值则返回采样最小值位置"""
        min_idx = np.argmin(y_values)
        if 0 < min_idx < len(x_points) - 1:
            x = x_points[min_idx - 1:min_idx + 2]
            y = y_values[min_idx - 1:min_idx + 2]
            coeff = np.polyfit(x, y, 2)
            if coeff[0] > 1e-10:
                return np.clip(-coeff[1] / (2.0 * coeff[0]), x[0], x[2])
        return x_points[min_idx]

    @staticmethod
    def _r2_sinusoidal_fit(phases, residuals):
        """R² 正弦模型最小二乘: R²(φ) = C₀ + a·cos(φ-φc) + b·sin(φ-φc)
        φc 为相位中心（消除窄范围时 cos 列与常数列的共线性）
        返回 (phase_opt, C0, a, b)
        当拟合结果不可靠时（C0≤0 / SNR低 / 相位超出扫描范围），
        切换到最小值左右三点抛物线插值（直接用残差）"""
        R2 = residuals ** 2
        # 中心化：减去相位均值，避免窄范围时设计矩阵病态
        phase_center = np.mean(phases)
        phases_centered = phases - phase_center
        A_mat = np.column_stack(
            [np.ones(len(phases)),
             np.cos(phases_centered), np.sin(phases_centered)])
        coeffs, _, _, _ = np.linalg.lstsq(A_mat, R2, rcond=None)
        C0, a, b = coeffs
        amplitude = np.sqrt(a**2 + b**2)

        # 判断拟合是否可靠
        use_parabolic = False
        if C0 <= 0:
            # 模型物理无意义（R² 直流分量不应为负）
            use_parabolic = True
        elif amplitude / C0 < 0.1:
            # 正弦分量相对直流分量过小，LSQ相位不可靠
            use_parabolic = True
        else:
            phase_opt = (phase_center + np.arctan2(-b, -a)) % (2.0 * np.pi)
            # 检查相位是否在扫描范围内
            ph_min = phases[0] % (2.0 * np.pi)
            ph_max = phases[-1] % (2.0 * np.pi)
            if ph_min <= ph_max:
                if phase_opt < ph_min or phase_opt > ph_max:
                    use_parabolic = True

        if use_parabolic:
            phase_opt = StepperResonanceTester._parabolic_fit_3points(
                phases, residuals)
        return phase_opt, C0, a, b

    @staticmethod
    def _quadrature_estimate(quad_phases, R_quad, trial_amp):
        """4 点正交解析估计最优相位和幅值
        quad_phases: [0, π/2, π, 3π/2] 对应的相位
        R_quad: 4 个残余幅值
        trial_amp: 当前试探幅值
        返回 (phase_opt, amp_est, R0_sq, R1, check_err_rad)
            amp_est 可能为 None"""
        R2_quad = R_quad ** 2
        a_coeff = (R2_quad[0] - R2_quad[2]) / 2.0
        b_coeff = (R2_quad[1] - R2_quad[3]) / 2.0
        R0_sq = np.mean(R2_quad)
        R1 = np.sqrt(a_coeff**2 + b_coeff**2)
        phase_opt = np.arctan2(-b_coeff, -a_coeff) % (2.0 * np.pi)
        worst_phase = (phase_opt + np.pi) % (2.0 * np.pi)
        max_idx = np.argmax(R_quad)
        max_phase_actual = quad_phases[max_idx]
        check_err = abs(((max_phase_actual - worst_phase + np.pi)
                         % (2.0 * np.pi)) - np.pi)
        amp_est = None
        if R0_sq > R1 and R1 > 1e-6:
            D_abs = (np.sqrt(R0_sq + R1)
                     + np.sqrt(R0_sq - R1)) / 2.0
            GAt_abs = (np.sqrt(R0_sq + R1)
                       - np.sqrt(R0_sq - R1)) / 2.0
            if GAt_abs > 1e-6:
                amp_est = trial_amp * D_abs / GAt_abs
                amp_est = min(amp_est, 0.100)
        return phase_opt, amp_est, R0_sq, R1, check_err

    @staticmethod
    def _parabolic_fit_amplitude(amp_points, residuals):
        """R²抛物线拟合，R²(A)= c0 + c1*A + c2*A^2，返回 (amp_opt, c0, c1, c2)
        高SNR时用全点LSQ，低SNR时切换到最小值左右三点插值"""
        R2 = residuals ** 2
        # 全点 LSQ 拟合
        A_mat = np.column_stack([np.ones(len(amp_points)),
                                 amp_points, amp_points ** 2])
        coeffs, _, _, _ = np.linalg.lstsq(A_mat, R2, rcond=None)
        c0, c1, c2 = coeffs
        min_idx = np.argmin(R2)
        amp_sample_min = amp_points[min_idx]
        if c2 > 1e-6:
            amp_opt_lsq = np.clip(-c1 / (2.0 * c2), 0.0, 0.100)
            # SNR 判据：LSQ极值偏离采样最小值超过1步距时视为低SNR
            step = ((amp_points[-1] - amp_points[0])
                    / max(len(amp_points) - 1, 1))
            if abs(amp_opt_lsq - amp_sample_min) > step:
                amp_opt = StepperResonanceTester._parabolic_fit_3points(
                    amp_points, R2)
            else:
                amp_opt = amp_opt_lsq
        else:
            amp_opt = amp_sample_min
        return amp_opt, c0, c1, c2

    def _apply_comp_and_measure(self, gcmd, vel, tdx, direction, amp, phase):
        """施加补偿 (amp, phase) 并测量残余幅值（单次）"""
        phase_idx = int(not (direction ^ self.dir_inverted)) + 1
        if phase_idx == 1:
            cmd_str = ("MCLIB_SET_RESONANCE_DAMP STEPPER=%s TDX=%d "
                       "AMP=%.3f PHASE1=%.3f PHASE2=%.3f"
                       % (self.stepper, tdx, amp, phase, 0.0))
        else:
            cmd_str = ("MCLIB_SET_RESONANCE_DAMP STEPPER=%s TDX=%d "
                       "AMP=%.3f PHASE1=%.3f PHASE2=%.3f"
                       % (self.stepper, tdx, amp, 0.0, phase))
        self.gcode.run_script_from_command(cmd_str)
        # samples, t_move_start, t_move_end = self.do_move_and_accel_measure(vel)

        # # calculate the resonance amplitude
        # freqs = [vel/self.rotation_dis*self.vel_ratio*50*tdx]
        # resonance_amps = self.calculate_resonance_amps(samples, freqs, self.move_angle, self.axis)
        return self._measure_amps(gcmd, vel, [tdx])[0]

    def _measure_amps(self, gcmd, vel, tdxs):
        """One test move at vel along the current path: the vibration at each
        harmonic in tdxs, from the steady-speed part of the move."""
        freqs = [vel/self.rotation_dis*self.vel_ratio*50*tdx for tdx in tdxs]
        # Ripples above what the accelerometer can see are reported as NaN
        usable = [i for i, f in enumerate(freqs) if f <= MAX_MEASURABLE_HZ]
        result = [float('nan')] * len(freqs)
        if not usable:
            return result
        accel = self.move_accel
        if vel > self.fast_move_speed:
            limits = getattr(self, 'saved_limits', None)
            accel = self.fast_move_accel
            if limits is not None:
                accel = min(accel, max(limits[0], self.move_accel))
            self.gcode.run_script_from_command(
                "SET_VELOCITY_LIMIT ACCEL=%.3f" % (accel,))
        try:
            for retry_count in range(5):
                samples, t_move_start, t_move_end = (
                    self.do_move_and_accel_measure(vel))
                window = cruise_window(t_move_start, t_move_end, vel, accel,
                                       freq=min(freqs[i] for i in usable))
                resonance_amps = self.calculate_resonance_amps(
                    samples, [freqs[i] for i in usable], self.move_angle,
                    self.axis, window=window)
                if resonance_amps is not None:
                    for i, a in zip(usable, resonance_amps):
                        result[i] = float(a)
                    return result
                gcmd.respond_info(
                    "  No usable accelerometer data at %.1f mm/s (%d samples); "
                    "repeating the move (%d of 5)"
                    % (vel, len(samples), retry_count + 2)
                    if retry_count < 4 else
                    "  No usable accelerometer data at %.1f mm/s (%d samples)"
                    % (vel, len(samples)))
        finally:
            if accel != self.move_accel:
                self.gcode.run_script_from_command(
                    "SET_VELOCITY_LIMIT ACCEL=%.3f" % (self.move_accel,))
        raise gcmd.error(
            "No usable accelerometer data for %s at %.1f mm/s after 5 tries: "
            "check the accelerometer (%s)"
            % (self.stepper, vel, self.td_config[self.stepper]['accel_chip']))

    def search_calibrate_one_direction(self, gcmd, tdx, direction,
                                       n_phase=12, n_amp=5):
        """幅值和相位同时寻优搜索标定

        利用 R(φ) = R₀ + R₁·cos(φ - φ_opt - π) 的正弦特性：
          - 最优相位处残余最小（补偿抵消扰动）
          - 反相位处残余最大（补偿叠加扰动）

        安全优先搜索策略:
          Round 1: 4点正交扫描 — 0°/90°/180°/270°，用小幅值试探，
                   解析求解 φ_opt（仅 4 次移动，最大化安全）
          Round 2: 精细相位扫描 — 在 φ_opt ±30° 范围扫描 5 点，
                   全在"好相位"区间，抛物线精化
          Round 3: 幅值扫描 — 在最优相位扫描 n_amp 个幅值，
                   相位正确时所有幅值都在抑制振动
          Round 4: 最终精化 — 用最优幅值在精细相位 ±15° 扫 3 点

        总测量次数: 1 + 4 + 5 + n_amp + 3 + 1（默认 19 次移动）
        其中仅 1~2 次处于"坏相位"（Round 1），且使用小幅值

        返回: (optimal_amp, optimal_phase, history, amp_fit)
          history: list of [round, amp, phase, residual] 每次测量记录
          amp_fit: (c0, c1, c2) of residual² against amplitude, or None
        """
        # 设置移动参数
        self.update_move(self.stepper, direction)

        # 未指定速度，使用共振频率(td1基频)计算速度
        if self.vel is None:
            vel = self.res_freq/50/tdx*self.rotation_dis/self.vel_ratio # resonance frequency
        else:
            vel = self.vel

        td_idx = tdx // 2  # 0 for td1, 1 for td2, 2 for td4
        phase_idx = int(not (direction ^ self.dir_inverted)) + 1
        history = []  # [round, amp, phase, residual]

        # ---- Step 0: 零补偿测量，获取裸扰动幅值作为试探参考 ----
        gcmd.respond_info(
            "Search cal: Measuring bare distortion "
            "(td%d, dir=%d, vel=%.3f mm/s)"
            % (tdx, direction, vel))
        A_bare = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, 0.0, 0.0)
        history.append([0, 0.0, 0.0, A_bare])
        gcmd.respond_info("  Bare distortion: A=%.4f" % A_bare)

        if A_bare < self.min_distortion_threshold:
            gcmd.respond_info(
                "  Distortion too small (%.1f < %.1f), skipping" % (A_bare, self.min_distortion_threshold))
            return 0.0, 0.0, history, None

        # 试探幅值用小固定值，即使相位反了也只增加 ~10-15% 振动
        # 注意: A_bare 是加速度计单位(~数千)，trial_amp 是补偿电流单位(~0.005-0.050)
        # 两者量纲不同，不能直接做比值
        trial_amp = self.td_amp_initial[td_idx]
        if trial_amp < 0.001:
            trial_amp = self.initial_trial_amp

        # ==== Round 1: 4点正交扫描 — 解析求 φ_opt ====
        # R²(φ) = R₀² - R₁·cos(φ - φ_opt) 是精确的正弦关系（无近似）
        # 用 R² 而非 R 求解，消除 sqrt 展开带来的高阶谐波误差。
        # 4点解析解: a = (R²₀° - R²₁₈₀°)/2, b = (R²₉₀° - R²₂₇₀°)/2
        # φ_opt = atan2(-b, -a)
        #
        # 自适应试探幅值：如果所有 4 点残余 > A_bare，说明 trial_amp
        # 过大（即使最优相位也在过补偿），缩小后重试。
        quad_phases = [0.0, np.pi / 2, np.pi, 3 * np.pi / 2]
        quad_labels = ["0", "90", "180", "270"]
        max_retries = 3
        for retry in range(max_retries):
            gcmd.respond_info(
                "Round 1: Quadrature phase probe "
                "(4 points, amp=%.4f%s)"
                % (trial_amp,
                   ", retry %d" % retry if retry > 0 else ""))
            R_quad = np.zeros(4)
            for i, ph in enumerate(quad_phases):
                R_quad[i] = self._apply_comp_and_measure(
                    gcmd, vel, tdx, direction, trial_amp, ph)
                history.append([1, trial_amp, ph, R_quad[i]])
                gcmd.respond_info(
                    "  phase=%sdeg  residual=%.1f"
                    % (quad_labels[i], R_quad[i]))

            # 检查是否过补偿：所有残余都大于裸扰动
            if np.min(R_quad) <= A_bare * 0.8:
                break
            # Every phase made it worse: the test strength is too big for this
            # ripple. Probe again weaker, unless this was the last try or it
            # can't get any weaker; then carry on with these readings (the
            # later rounds still find the best amplitude)
            if retry == max_retries - 1:
                gcmd.respond_info(
                    "  Every phase still above the bare vibration (min=%.1f, "
                    "bare=%.1f) after %d probes; continuing with these readings"
                    % (np.min(R_quad), A_bare, max_retries))
                break
            # 用最大残余与 A_bare 的比值估算缩放因子
            # R_max ≈ |D| + |GA_t|, A_bare ≈ |D|
            # 目标: |GA_t_new| ≈ |D|/5 → trial_amp_new ≈ trial_amp * A_bare / (5*(R_max - A_bare))
            R_max = np.max(R_quad)
            scale = A_bare / (5.0 * max(R_max - A_bare, A_bare * 0.1))
            scale = min(scale, 0.5)  # 确保缩小，不能放大
            trial_amp_new = max(trial_amp * scale, TRIAL_AMP_MIN)
            if trial_amp_new > trial_amp * 0.95:
                gcmd.respond_info(
                    "  Every phase above the bare vibration (min=%.1f, bare=%.1f), "
                    "but the test strength is already the smallest (%.4f); "
                    "continuing with these readings"
                    % (np.min(R_quad), A_bare, trial_amp))
                break
            gcmd.respond_info(
                "  Every phase above the bare vibration (min=%.1f > %.1f): test "
                "strength too big, probing again at %.4f (was %.4f)"
                % (np.min(R_quad), A_bare, trial_amp_new, trial_amp))
            trial_amp = trial_amp_new

        best_phase_r1, amp_est, R0_sq, R1, phase_check_err = \
            self._quadrature_estimate(quad_phases, R_quad, trial_amp)
        worst_phase = (best_phase_r1 + np.pi) % (2.0 * np.pi)
        max_idx = np.argmax(R_quad)

        gcmd.respond_info(
            "  R0²=%.4f, R1=%.4f, phase_opt=%.1fdeg, "
            "worst=%.1fdeg (max_sample=%sdeg, check_err=%.0fdeg)"
            % (R0_sq, R1, np.degrees(best_phase_r1),
               np.degrees(worst_phase), quad_labels[max_idx],
               np.degrees(phase_check_err)))
        if amp_est is not None:
            gcmd.respond_info(
                "  Amplitude estimate: A_opt_est=%.4f" % amp_est)

        if phase_check_err > np.radians(60):
            gcmd.respond_info(
                "  WARNING: Sinusoidal model poor fit "
                "(check_err=%.0fdeg > 60deg), "
                "falling back to N_PHASE=%d uniform sweep"
                % (np.degrees(phase_check_err), n_phase))
            # 回退到均匀扫描
            phase_points = np.linspace(
                0, 2.0 * np.pi, n_phase, endpoint=False)
            residuals_phase = np.zeros(n_phase)
            for i, ph in enumerate(phase_points):
                residuals_phase[i] = self._apply_comp_and_measure(
                    gcmd, vel, tdx, direction, trial_amp, ph)
                history.append([1, trial_amp, ph, residuals_phase[i]])
                gcmd.respond_info(
                    "  phase=%.1fdeg  residual=%.4f"
                    % (np.degrees(ph), residuals_phase[i]))
            best_phase_r1, C0_fb, a_fb, b_fb = \
                self._r2_sinusoidal_fit(phase_points, residuals_phase)
            gcmd.respond_info(
                "  Fallback R2 LSQ: C0=%.0f, a=%.0f, b=%.0f, "
                "phase_opt=%.1fdeg"
                % (C0_fb, a_fb, b_fb, np.degrees(best_phase_r1)))

        # ==== Round 2: 精细相位扫描（全在好相位区间）====
        n_fine_phase = 5
        delta_ph = np.radians(30.0)
        fine_phases = np.linspace(best_phase_r1 - delta_ph,
                                  best_phase_r1 + delta_ph, n_fine_phase)

        gcmd.respond_info(
            "Round 2: Fine phase sweep (%d points, amp=%.4f, "
            "center=%.1fdeg ±30deg)"
            % (n_fine_phase, trial_amp, np.degrees(best_phase_r1)))
        residuals_fine_ph = np.zeros(n_fine_phase)
        for i, ph in enumerate(fine_phases):
            ph_wrapped = ph % (2.0 * np.pi)
            residuals_fine_ph[i] = self._apply_comp_and_measure(
                gcmd, vel, tdx, direction, trial_amp, ph_wrapped)
            history.append([2, trial_amp, ph_wrapped, residuals_fine_ph[i]])
            gcmd.respond_info(
                "  phase=%.1fdeg  residual=%.4f"
                % (np.degrees(ph_wrapped), residuals_fine_ph[i]))

        # R² 正弦模型最小二乘精化相位
        best_phase_r2, C0_r2, a_r2, b_r2 = self._r2_sinusoidal_fit(
            fine_phases, residuals_fine_ph)

        gcmd.respond_info(
            "  R2 sinusoidal LSQ: C0=%.0f, a=%.0f, b=%.0f, "
            "phase_opt=%.1fdeg (from %.1fdeg)"
            % (C0_r2, a_r2, b_r2,
               np.degrees(best_phase_r2),
               np.degrees(best_phase_r1)))

        # ==== Round 3: 幅值寻优（3点抛物线插值逐步缩小区间）====
        if amp_est is not None and amp_est > 0.001:
            amp_center = amp_est
        else:
            amp_center = trial_amp
        a = max(amp_center * 0.5, 0.001)
        b = min(amp_center * 1.5, 0.100)
        mid = (a + b) / 2.0

        # 初始3点测量
        R_a = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, a, best_phase_r2)
        R_mid = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, mid, best_phase_r2)
        R_b = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, b, best_phase_r2)
        history.append([3, a, best_phase_r2, R_a])
        history.append([3, mid, best_phase_r2, R_mid])
        history.append([3, b, best_phase_r2, R_b])
        gcmd.respond_info(
            "Round 3: Amplitude optimization (phase=%.1fdeg)"
            % np.degrees(best_phase_r2))
        gcmd.respond_info(
            "  Init [%.4f,%.4f,%.4f] R=[%.1f,%.1f,%.1f]"
            % (a, mid, b, R_a, R_mid, R_b))

        # 迭代优化（最多 n_amp-3 次额外测量）
        # 若最小值在边界：向该方向扩展；否则：抛物线内插精化
        for it in range(n_amp - 3):
            if R_mid <= R_a and R_mid <= R_b:
                # 有效bracket，抛物线内插
                pts = np.array([a, mid, b])
                res = np.array([R_a, R_mid, R_b])
                x_opt, _, _, _ = self._parabolic_fit_amplitude(pts, res)
                x_opt = np.clip(x_opt, a, b)
                tol = (b - a) * 0.1
                if min(abs(x_opt - a), abs(x_opt - mid),
                       abs(x_opt - b)) < tol:
                    break
                R_new = self._apply_comp_and_measure(
                    gcmd, vel, tdx, direction, x_opt, best_phase_r2)
                history.append([3, x_opt, best_phase_r2, R_new])
                gcmd.respond_info(
                    "  iter%d: amp=%.4f  residual=%.1f"
                    % (it, x_opt, R_new))
                # 4点中剔除最大residual，保留最优3点bracket
                all_pts = np.array([a, mid, b, x_opt])
                all_res = np.array([R_a, R_mid, R_b, R_new])
                order = np.argsort(all_pts)
                all_pts = all_pts[order]
                all_res = all_res[order]
                min_i = np.argmin(all_res)
                if min_i == 0:
                    keep = [0, 1, 2]
                elif min_i == 3:
                    keep = [1, 2, 3]
                else:
                    keep = [min_i - 1, min_i, min_i + 1]
                a, mid, b = all_pts[keep]
                R_a, R_mid, R_b = all_res[keep]
            elif R_a < R_mid:
                # 极值在左侧，向左扩展
                span = b - mid
                b, R_b = mid, R_mid
                mid, R_mid = a, R_a
                a = max(mid - span, 0.001)
                if a >= mid:
                    break  # 已到物理下限
                R_a = self._apply_comp_and_measure(
                    gcmd, vel, tdx, direction, a, best_phase_r2)
                history.append([3, a, best_phase_r2, R_a])
                gcmd.respond_info(
                    "  iter%d expand left: amp=%.4f  residual=%.1f"
                    % (it, a, R_a))
            else:
                # 极值在右侧，向右扩展
                span = mid - a
                a, R_a = mid, R_mid
                mid, R_mid = b, R_b
                b = min(mid + span, 0.100)
                if b <= mid:
                    break  # 已到物理上限
                R_b = self._apply_comp_and_measure(
                    gcmd, vel, tdx, direction, b, best_phase_r2)
                history.append([3, b, best_phase_r2, R_b])
                gcmd.respond_info(
                    "  iter%d expand right: amp=%.4f  residual=%.1f"
                    % (it, b, R_b))

        # 最终抛物线拟合
        amp_points = np.array([a, mid, b])
        residuals_amp = np.array([R_a, R_mid, R_b])
        best_amp, c0, c1, c2 = self._parabolic_fit_amplitude(
            amp_points, residuals_amp)
        gcmd.respond_info(
            "  Result: amp_opt=%.4f  bracket=[%.4f,%.4f]"
            % (best_amp, a, b))

        # ==== Round 4: 最终相位精化（用最优幅值）====
        # 之前的相位搜索用的是 trial_amp，最优幅值可能不同，
        # 传递函数的非线性可能导致最优相位微调
        # 使用 5 点 + R² 正弦 LSQ（与 Round 2 一致）
        n_final = 5
        delta_final = np.radians(15.0)
        final_phases = np.linspace(best_phase_r2 - delta_final,
                                   best_phase_r2 + delta_final, n_final)

        gcmd.respond_info(
            "Round 4: Final phase refinement "
            "(%d points, amp=%.4f, ±15deg)"
            % (n_final, best_amp))
        residuals_final = np.zeros(n_final)
        for i, ph in enumerate(final_phases):
            ph_wrapped = ph % (2.0 * np.pi)
            residuals_final[i] = self._apply_comp_and_measure(
                gcmd, vel, tdx, direction, best_amp, ph_wrapped)
            history.append([4, best_amp, ph_wrapped, residuals_final[i]])
            gcmd.respond_info(
                "  phase=%.1fdeg  residual=%.4f"
                % (np.degrees(ph_wrapped), residuals_final[i]))

        # R² 正弦模型最小二乘精化相位
        best_phase, C0_r4, a_r4, b_r4 = self._r2_sinusoidal_fit(
            final_phases, residuals_final)
        best_phase = best_phase % (2.0 * np.pi)

        gcmd.respond_info(
            "  R2 sinusoidal LSQ: C0=%.0f, a=%.0f, b=%.0f, "
            "phase_opt=%.1fdeg (from %.1fdeg)"
            % (C0_r4, a_r4, b_r4,
               np.degrees(best_phase),
               np.degrees(best_phase_r2)))

        # 最终验证
        A_final = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, best_amp, best_phase)
        history.append([5, best_amp, best_phase, A_final])

        gcmd.respond_info(
            "Search result: amp=%.4f, phase=%.3f rad (%.1fdeg), "
            "residual=%.4f (bare=%.4f, reduction=%.1f%%)"
            % (best_amp, best_phase, np.degrees(best_phase),
               A_final, A_bare,
               (1.0 - A_final / A_bare) * 100.0 if A_bare > 1e-6 else 0.0))

        return best_amp, best_phase, history, (c0, c1, c2)

    cmd_STEPPER_RESONANCE_SEARCH_CALIBRATE_help = (
        "Search-based calibration: sweep phase then amplitude "
        "to find optimal resonance damping parameters")
    def cmd_STEPPER_RESONANCE_SEARCH_CALIBRATE(self, gcmd):
        """幅值-相位同时寻优搜索标定

        用法:
          STEPPER_RESONANCE_SEARCH_CALIBRATE STEPPER=stepper_x TDX=2
          STEPPER_RESONANCE_SEARCH_CALIBRATE STEPPER=stepper_x TDX=1,2,4
          STEPPER_RESONANCE_SEARCH_CALIBRATE STEPPER=stepper_x N_PHASE=16

        参数:
          STEPPER: stepper_x 或 stepper_y
          TDX: 谐波阶数，1,2,4 的组合（默认 1,2,4）
          DIR: 0=反向, 1=正向, 不指定则双向
          N_PHASE: 粗相位扫描点数（默认12）
          N_AMP: 幅值扫描点数（默认5）
        """
        self.prepare_test(gcmd)
        try:
            self._search_calibrate(gcmd)
        except Exception:
            # Leave the motors on their saved damping, not half-calibrated
            self.gcode.run_script_from_command(
                "MCLIB_APPLY_CALIBRATION STEPPER=%s" % (self.stepper,))
            raise
        finally:
            self.end_test(gcmd)

    def _set_damping(self, tdx, amp, phase1, phase2):
        self.gcode.run_script_from_command(
            "MCLIB_SET_RESONANCE_DAMP STEPPER=%s TDX=%d "
            "AMP=%.3f PHASE1=%.3f PHASE2=%.3f"
            % (self.stepper, tdx, amp, phase1, phase2))

    def _keep_result(self, tdx, amp, phase1, phase2):
        """Stage a harmonic's result for SAVE_CONFIG, and make it the one
        MCLIB_APPLY_CALIBRATION restores until then (print start uses it)."""
        configfile = self.printer.lookup_object('configfile')
        section = 'mclib %s' % self.stepper
        configfile.set(section, 'td%d_amp' % tdx, "%.4f" % amp)
        configfile.set(section, 'td%d_phase1' % tdx, "%.3f" % phase1)
        configfile.set(section, 'td%d_phase2' % tdx, "%.3f" % phase2)
        mclib = self.printer.lookup_object(section, None)
        if mclib is not None and hasattr(mclib, 'calibrated_damping'):
            mclib.calibrated_damping[tdx] = (
                int(amp * 1000), int(phase1 * 1000), int(phase2 * 1000))

    def _finish_harmonic(self, gcmd, tdx, directions, amp_by_dir, phase_by_dir,
                         fit_by_dir, bare_by_dir, results, fallback):
        """One amplitude for the measured directions, tried as it will run
        and kept only if damping_helps; otherwise fallback (amp, phase1,
        phase2). Applies and stages the outcome. Returns (amp, phase1,
        phase2, {direction: vibration with it} for a kept result, else {})."""
        # Phases per motor direction: phase1 is the motor's forward
        phase1 = phase2 = 0.0
        for direction in directions:
            if int(not (direction ^ self.dir_inverted)) + 1 == 1:
                phase1 = phase_by_dir[direction]
            else:
                phase2 = phase_by_dir[direction]
        used = [d for d in directions if amp_by_dir[d] > 0.]
        amp = 0.0
        if len(used) == 1:
            amp = amp_by_dir[used[0]]
        elif used:
            amp = combine_direction_amps(
                [amp_by_dir[d] for d in used],
                [fit_by_dir.get(d) for d in used])
            gcmd.respond_info(
                "td%d amplitude for both directions: %.4f "
                "(forward %.4f, backward %.4f)"
                % (tdx, amp, amp_by_dir.get(1, 0.0), amp_by_dir.get(0, 0.0)))

        final_by_dir = {}
        if amp > 0.:
            self._set_damping(tdx, amp, phase1, phase2)
            for direction in used:
                self.update_move(self.stepper, direction)
                vel = (self.vel if self.vel is not None else
                       self.res_freq/50/tdx*self.rotation_dis/self.vel_ratio)
                phase = phase_by_dir[direction]
                res = self._apply_comp_and_measure(
                    gcmd, vel, tdx, direction, amp, phase)
                results.append([tdx, direction, 6, amp, phase, res])
                final_by_dir[direction] = res
            bare = [bare_by_dir[d] for d in used]
            final = [final_by_dir[d] for d in used]
            change = "%s -> %s" % (", ".join("%.0f" % r for r in bare),
                                   ", ".join("%.0f" % r for r in final))
            if damping_helps(bare, final):
                gcmd.respond_info("td%d: vibration %s" % (tdx, change))
            else:
                gcmd.respond_info(
                    "td%d: not kept, vibration %s (it has to drop overall and "
                    "in neither direction rise by more than 10%%)"
                    % (tdx, change))
                final_by_dir = {}

        if final_by_dir:
            if len(directions) == 1:
                # Only one direction measured: keep the other's saved phase
                other = 1 - int(not (directions[0] ^ self.dir_inverted))
                saved = self.td_config[self.stepper]['td_phase'][tdx // 2]
                if other == 0:
                    phase1 = saved[0]
                else:
                    phase2 = saved[1]
        else:
            amp, phase1, phase2 = fallback
        self._set_damping(tdx, amp, phase1, phase2)
        self._keep_result(tdx, amp, phase1, phase2)
        gcmd.respond_info("td%d result: amp=%.4f, phase1=%.3f, phase2=%.3f"
                          % (tdx, amp, phase1, phase2))
        return amp, phase1, phase2, final_by_dir

    def _search_calibrate(self, gcmd):
        cal_dir = gcmd.get('DIR', None)
        if cal_dir is not None:
            directions = [int(cal_dir)]
        else:
            directions = [1, 0]

        n_phase = gcmd.get_int('N_PHASE', 12)
        n_amp = gcmd.get_int('N_AMP', 5)
        n_phase = max(6, min(n_phase, 36))
        n_amp = max(3, min(n_amp, 10))

        total_moves = (1 + n_phase + n_amp + 5 + 1) * len(directions)
        gcmd.respond_info(
            "Search calibration: N_PHASE=%d, N_AMP=%d "
            "(~%d moves per harmonic per direction, "
            "~%d total per harmonic)"
            % (n_phase, n_amp, 1 + n_phase + n_amp + 5 + 1, total_moves))

        results = []
        summary = []
        self.last_results = {}
        for tdx in self.tdx:
            gcmd.respond_info(
                "===== Search calibrating td%d for %s ====="
                % (tdx, self.stepper))

            amp_by_dir = {}
            phase_by_dir = {}
            fit_by_dir = {}
            bare_by_dir = {}
            for direction in directions:
                dir_name = "Forward" if direction == 1 else "Backward"
                gcmd.respond_info(
                    "--- Direction: %s (dir=%d) ---"
                    % (dir_name, direction))

                opt_amp, opt_phase, meas_history, amp_fit = \
                    self.search_calibrate_one_direction(
                        gcmd, tdx, direction,
                        n_phase=n_phase, n_amp=n_amp)
                amp_by_dir[direction] = opt_amp
                phase_by_dir[direction] = opt_phase
                fit_by_dir[direction] = amp_fit
                bare_by_dir[direction] = meas_history[0][3]

                for h in meas_history:
                    results.append([tdx, direction] + h)

            final_amp, phase1, phase2, final_by_dir = self._finish_harmonic(
                gcmd, tdx, directions, amp_by_dir, phase_by_dir, fit_by_dir,
                bare_by_dir, results, fallback=(0.0, 0.0, 0.0))

            vel_tdx = (self.vel if self.vel is not None else
                       self.res_freq/50/tdx*self.rotation_dis/self.vel_ratio)
            for direction in directions:
                kept = direction in final_by_dir
                summary.append([
                    tdx, direction, vel_tdx,
                    vel_to_freq(vel_tdx, self.rotation_dis, self.vel_ratio, tdx),
                    bare_by_dir[direction],
                    final_by_dir[direction] if kept else bare_by_dir[direction],
                    int(kept), final_amp, phase_by_dir[direction] if kept else 0.])
            self.last_results[tdx] = (final_amp, phase1, phase2)

        filename = (CSV_DIR + "%s_search_calibrate-%s.csv"
                    % (self.stepper, time.strftime("%Y%m%d_%H%M%S")))
        csv_header = ["tdx", "dir", "round", "amp", "phase", "residual"]
        self.save_to_csv(filename, results, header=csv_header,
                         format_spec='%.4f')
        self.save_to_csv(CSV_DIR + "vfa_%s_summary.csv" % self.stepper, summary,
                         header=["tdx", "dir", "vel", "freq", "before", "after",
                                 "kept", "amp", "phase"], format_spec='%.4f')
        gcmd.respond_info(
            "Search calibration history (%d measurements) saved to %s"
            % (len(results), filename))

        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config\n"
            "file and restart the printer.")
        return summary

    def refine_calibrate_one_direction(self, gcmd, tdx, direction,
                                       init_amp, init_phase,
                                       half_spread=None, n_amp=5):
        """基于已有校准结果的快速精化搜索

        init_phase: 正反向相位的平均值（= φ_cog - ∠G，方向无关）
        half_spread: 正反向相位差的一半（= n·δ），用于偏移搜索中心
                     若为 None 则直接以 init_phase 为中心搜索

        搜索策略（利用负载角关系）：
          φ_fwd = init_phase + half_spread
          φ_rev = init_phase - half_spread
          搜索中心 = init_phase ± half_spread（根据方向）
          搜索范围 = ±15°（覆盖 δ 的不确定性）

          Round 1: 精细相位扫描 — search_center ±15°，5 点
          Round 2: 幅值扫描 — init_amp ±40%，n_amp 点
          Round 3: 最终相位精化 — 用最优幅值在 ±10° 扫 3 点
          验证: 1 次

        总测量次数: 5 + n_amp + 3 + 1 = 14（默认）

        返回: (optimal_amp, optimal_phase, history)
        """
        self.update_move(self.stepper, direction)

        # 未指定速度，使用共振频率(td1基频)计算速度
        if self.vel is None:
            vel = self.res_freq/50/tdx*self.rotation_dis/self.vel_ratio # resonance frequency
        else:
            vel = self.vel

        # Perform move and accel measurement at positive direction
        gcmd.respond_info("Testing resonance at velocity %.3f mm/s and angle %.3f degrees" % (vel, self.move_angle))

        history = []

        # ==== Round 0: 零补偿测量，获取裸扰动幅值作为试探参考 ====
        gcmd.respond_info(
            "Refine cal: Measuring bare distortion "
            "(td%d, dir=%d, vel=%.3f mm/s)"
            % (tdx, direction, vel))
        A_bare = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, 0.0, 0.0)
        history.append([0, 0.0, 0.0, A_bare])
        gcmd.respond_info("  Bare distortion: A=%.4f" % A_bare)

        if A_bare < self.min_distortion_threshold:
            gcmd.respond_info(
                "  Distortion too small (%.1f < %.1f), skipping" % (A_bare, self.min_distortion_threshold))
            return 0.0, 0.0, history

        # 根据方向从中点偏移搜索中心
        # phase1 对应 dir=1(正向) 或 dir=0(反向) 取决于 dir_inverted
        # phase_idx=1 → phase1, phase_idx=2 → phase2
        # 约定: 正向转子滞后，相位减小
        #   phase1(正向) = midpoint - half_spread
        #   phase2(反向) = midpoint + half_spread
        phase_idx = int(not (direction ^ self.dir_inverted)) + 1
        if half_spread is not None:
            if phase_idx == 1:
                search_center = (init_phase - half_spread) % (2.0 * np.pi)
            else:
                search_center = (init_phase + half_spread) % (2.0 * np.pi)
        else:
            search_center = init_phase

        gcmd.respond_info(
            "  Midpoint=%.1fdeg, half_spread=%s, "
            "search_center=%.1fdeg (phase%d)"
            % (np.degrees(init_phase),
               "%.1fdeg" % np.degrees(half_spread)
               if half_spread is not None else "None",
               np.degrees(search_center), phase_idx))

        # ==== Round 1: 精细相位扫描 ====
        n_fine_phase = 5
        # 使用 half_spread 作为扫描半径，使得负载角扫描范围 = [0, 2*half_spread]
        delta_ph = half_spread if half_spread is not None else np.radians(15.0)
        fine_phases = np.linspace(search_center - delta_ph,
                                  search_center + delta_ph, n_fine_phase)

        gcmd.respond_info(
            "Refine Round 1: Fine phase sweep (%d points, amp=%.4f, "
            "center=%.1fdeg ±%.1fdeg)"
            % (n_fine_phase, init_amp, np.degrees(search_center),
               np.degrees(delta_ph)))
        residuals_fine_ph = np.zeros(n_fine_phase)
        for i, ph in enumerate(fine_phases):
            ph_wrapped = ph % (2.0 * np.pi)
            residuals_fine_ph[i] = self._apply_comp_and_measure(
                gcmd, vel, tdx, direction, init_amp, ph_wrapped)
            history.append([1, init_amp, ph_wrapped, residuals_fine_ph[i]])
            gcmd.respond_info(
                "  phase=%.1fdeg  residual=%.4f"
                % (np.degrees(ph_wrapped), residuals_fine_ph[i]))

        best_phase_r1, C0_r1, a_r1, b_r1 = self._r2_sinusoidal_fit(
            fine_phases, residuals_fine_ph)

        gcmd.respond_info(
            "  Phase fit: C0=%.0f, a=%.0f, b=%.0f, "
            "phase_opt=%.1fdeg (center=%.1fdeg)"
            % (C0_r1, a_r1, b_r1,
               np.degrees(best_phase_r1),
               np.degrees(search_center)))

        # ==== Round 2: 幅值扫描 ====
        amp_lo = max(init_amp * 0.6, 0.001)
        amp_hi = min(init_amp * 1.4, 0.100)
        amp_points = np.linspace(amp_lo, amp_hi, n_amp)

        gcmd.respond_info(
            "Refine Round 2: Amplitude sweep (%d points, "
            "phase=%.1fdeg, range=[%.4f, %.4f])"
            % (n_amp, np.degrees(best_phase_r1), amp_lo, amp_hi))
        residuals_amp = np.zeros(n_amp)
        for i, am in enumerate(amp_points):
            residuals_amp[i] = self._apply_comp_and_measure(
                gcmd, vel, tdx, direction, am, best_phase_r1)
            history.append([2, am, best_phase_r1, residuals_amp[i]])
            gcmd.respond_info(
                "  amp=%.4f  residual=%.4f" % (am, residuals_amp[i]))

        best_amp, c0, c1, c2 = self._parabolic_fit_amplitude(
            amp_points, residuals_amp)

        gcmd.respond_info(
            "  Fit: c0=%.4f, c1=%.4f, c2=%.4f -> amp_opt=%.4f "
            "(min_sample=%.4f)"
            % (c0, c1, c2, best_amp,
               amp_points[np.argmin(residuals_amp)]))

        # ==== Round 3: 最终相位精化（用最优幅值）====
        n_final = 3
        delta_final = np.radians(10.0)
        final_phases = np.linspace(best_phase_r1 - delta_final,
                                   best_phase_r1 + delta_final, n_final)

        gcmd.respond_info(
            "Refine Round 3: Final phase refinement "
            "(%d points, amp=%.4f, ±10deg)"
            % (n_final, best_amp))
        residuals_final = np.zeros(n_final)
        for i, ph in enumerate(final_phases):
            ph_wrapped = ph % (2.0 * np.pi)
            residuals_final[i] = self._apply_comp_and_measure(
                gcmd, vel, tdx, direction, best_amp, ph_wrapped)
            history.append([3, best_amp, ph_wrapped, residuals_final[i]])
            gcmd.respond_info(
                "  phase=%.1fdeg  residual=%.4f"
                % (np.degrees(ph_wrapped), residuals_final[i]))

        best_phase, C0_r3, a_r3, b_r3 = self._r2_sinusoidal_fit(
            final_phases, residuals_final)

        gcmd.respond_info(
            "  R2 sinusoidal LSQ: C0=%.0f, a=%.0f, b=%.0f, "
            "phase_opt=%.1fdeg (from %.1fdeg)"
            % (C0_r3, a_r3, b_r3,
               np.degrees(best_phase),
               np.degrees(best_phase_r1)))

        # 最终验证
        A_final = self._apply_comp_and_measure(
            gcmd, vel, tdx, direction, best_amp, best_phase)
        history.append([4, best_amp, best_phase, A_final])

        gcmd.respond_info(
            "Refine result: amp=%.4f, phase=%.3f rad (%.1fdeg), "
            "residual=%.4f (bare=%.4f, reduction=%.1f%%)"
            % (best_amp, best_phase, np.degrees(best_phase),
               A_final, A_bare,
               (1.0 - A_final / A_bare) * 100.0 if A_bare > 1e-6 else 0.0))

        return best_amp, best_phase, history

    cmd_STEPPER_RESONANCE_REFINE_CALIBRATE_help = (
        "Quick refinement calibration using existing parameters "
        "as initial values (~14 moves per direction)")
    def cmd_STEPPER_RESONANCE_REFINE_CALIBRATE(self, gcmd):
        """基于已有参数的快速精化搜索标定

        用法:
          STEPPER_RESONANCE_REFINE_CALIBRATE STEPPER=stepper_x TDX=2
          STEPPER_RESONANCE_REFINE_CALIBRATE STEPPER=stepper_x TDX=1,2,4
          STEPPER_RESONANCE_REFINE_CALIBRATE STEPPER=stepper_x TDX=2 DIR=1
          STEPPER_RESONANCE_REFINE_CALIBRATE STEPPER=stepper_x LOAD_ANGLE_MAX=30

        参数:
          STEPPER: stepper_x 或 stepper_y
          TDX: 谐波阶数，1,2,4 的组合（默认 1,2,4）
          DIR: 0=反向, 1=正向, 不指定则双向
          N_AMP: 幅值扫描点数（默认5）
          LOAD_ANGLE_MAX: 负载角扫描最大值（度，默认30）

        模式:
          1) 若配置了 tdX_phase_initial / tdX_amp_initial:
             以 phase_initial 为中心相位，沿负载角 δ∈[0, LOAD_ANGLE_MAX]
             方向搜索（forward: +δ, backward: -δ）
          2) 否则回退到已有 td_phase1/td_phase2 计算中点和半扩展
        """
        self.prepare_test(gcmd)
        try:
            self._refine_calibrate(gcmd)
        except Exception:
            self.gcode.run_script_from_command(
                "MCLIB_APPLY_CALIBRATION STEPPER=%s" % (self.stepper,))
            raise
        finally:
            self.end_test(gcmd)

    def _refine_calibrate(self, gcmd):
        cal_dir = gcmd.get('DIR', None)
        if cal_dir is not None:
            directions = [int(cal_dir)]
        else:
            directions = [1, 0]

        n_amp = gcmd.get_int('N_AMP', 5)
        n_amp = max(3, min(n_amp, 10))

        load_angle_max = gcmd.get_float('LOAD_ANGLE_MAX',
                                        self.load_angle_max,
                                        minval=5.0, maxval=60.0)

        moves_per_dir = 5 + n_amp + 3 + 1
        total_moves = moves_per_dir * len(directions)
        gcmd.respond_info(
            "Refine calibration: N_AMP=%d, LOAD_ANGLE_MAX=%.1fdeg "
            "(~%d moves per harmonic per direction, "
            "~%d total per harmonic)"
            % (n_amp, load_angle_max, moves_per_dir, total_moves))

        results = []

        for tdx in self.tdx:
            td_idx = tdx // 2  # 0, 1, 2
            gcmd.respond_info(
                "===== Refine calibrating td%d for %s ====="
                % (tdx, self.stepper))

            # 优先使用 tdX_phase_initial / tdX_amp_initial 配置参数
            init_phase_cfg = self.td_phase_initial[td_idx]
            init_amp_cfg = self.td_amp_initial[td_idx]

            if init_amp_cfg > 0.001:
                # 模式1: 使用配置的初始中心相位，沿负载角方向扫描
                init_phase_mid = init_phase_cfg
                init_amp = init_amp_cfg
                # n次谐波的相位偏移 = n * δ，扫描范围 = n * load_angle_max
                # half_spread = n * load_angle_max / 2
                half_spread = np.radians(load_angle_max / 2.0) * tdx

                gcmd.respond_info(
                    "  Mode: initial config (phase_initial=%.1fdeg, "
                    "amp_initial=%.4f, load_angle_max=%.1fdeg)"
                    % (np.degrees(init_phase_mid), init_amp,
                       load_angle_max))
            else:
                # 模式2: 回退到已有 phase1/phase2 计算中点
                init_amp = self.td_config[self.stepper]['td_amp'][td_idx]
                init_phases = self.td_config[self.stepper][
                    'td_phase'][td_idx]

                if init_amp < 0.001:
                    gcmd.respond_info(
                        "  WARNING: td%d_amp=%.4f too small, "
                        "run SEARCH_CALIBRATE first" % (tdx, init_amp))
                    continue

                # 用最短弧计算正反相位平均和差
                ph1, ph2 = init_phases[0], init_phases[1]
                diff = ((ph1 - ph2 + np.pi) % (2.0 * np.pi)) - np.pi
                init_phase_mid = (ph2 + diff / 2.0) % (2.0 * np.pi)
                half_spread = abs(diff) / 2.0

                gcmd.respond_info(
                    "  Mode: midpoint from phase1/phase2 "
                    "(mid=%.1fdeg, half_spread=%.1fdeg, "
                    "phase1=%.1fdeg, phase2=%.1fdeg)"
                    % (np.degrees(init_phase_mid),
                       np.degrees(half_spread),
                       np.degrees(ph1), np.degrees(ph2)))

            amp_by_dir = {}
            phase_by_dir = {}
            bare_by_dir = {}
            for direction in directions:
                dir_name = "Forward" if direction == 1 else "Backward"

                gcmd.respond_info(
                    "--- Direction: %s (dir=%d) ---"
                    % (dir_name, direction))

                opt_amp, opt_phase, meas_history = \
                    self.refine_calibrate_one_direction(
                        gcmd, tdx, direction,
                        init_amp, init_phase_mid,
                        half_spread=half_spread, n_amp=n_amp)
                amp_by_dir[direction] = opt_amp
                phase_by_dir[direction] = opt_phase
                bare_by_dir[direction] = meas_history[0][3]

                for h in meas_history:
                    results.append([tdx, direction] + h)

            # Refining starts from the saved values, so a result that isn't
            # worth keeping leaves them in place
            saved = self.td_config[self.stepper]
            self._finish_harmonic(
                gcmd, tdx, directions, amp_by_dir, phase_by_dir, {},
                bare_by_dir, results,
                fallback=(saved['td_amp'][td_idx], saved['td_phase'][td_idx][0],
                          saved['td_phase'][td_idx][1]))

        filename = (CSV_DIR + "%s_refine_calibrate-%s.csv"
                    % (self.stepper, time.strftime("%Y%m%d_%H%M%S")))
        csv_header = ["tdx", "dir", "round", "amp", "phase", "residual"]
        self.save_to_csv(filename, results, header=csv_header,
                         format_spec='%.4f')
        gcmd.respond_info(
            "Refine calibration history (%d measurements) saved to %s"
            % (len(results), filename))

        gcmd.respond_info(
            "The SAVE_CONFIG command will update the printer config\n"
            "file and restart the printer.")

def load_config(config):
    return StepperResonanceTester(config)
