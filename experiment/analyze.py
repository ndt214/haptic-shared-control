#!/usr/bin/env python3
"""Tong hop ket qua thi nghiem -> bang + bieu do cho bao cao.

  python3 analyze.py                       # doc ~/haptic_results
  python3 analyze.py --results ~/haptic_results --map ~/haptic_ws/src/haptic_teleop/maps/haptic_map.yaml

Xuat vao <results>/report/:
  metrics.csv           chi so tung luot
  summary_by_mode.csv   trung binh ± do lech chuan theo che do
  summary_table.md      bang dan thang vao bao cao (Markdown)
  fig_metrics.png       6 chi so so sanh 3 che do
  fig_trajectories.png  quy dao xe tren ban do, moi che do mot o
  fig_alpha.png         alpha va khoang cach toi vat can theo thoi gian (che do shared)
"""
import argparse
import csv
import math
import os
import warnings

import numpy as np

warnings.filterwarnings('ignore')
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    HAVE_PLT = True
except Exception as e:
    HAVE_PLT = False
    PLT_ERR = e

MODES = ['manual', 'auto', 'shared']
LABEL = {'manual': 'Người lái', 'auto': 'Robot tự lái', 'shared': 'Chia sẻ'}
COLOR = {'manual': '#257de0', 'auto': '#f47230', 'shared': '#00b894'}
INK, INK2, GRID = '#1f1f1f', '#6b6b6b', '#e6e6e6'
COLLIDE = 0.02
NEAR = 0.15

RC = ({
    'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.edgecolor': GRID,
    'axes.labelcolor': INK2, 'xtick.color': INK2, 'ytick.color': INK2,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
    'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
    'figure.dpi': 150, 'savefig.bbox': 'tight',
})
if HAVE_PLT:
    for k, v in RC.items():
        try:
            plt.rcParams[k] = v
        except Exception:
            pass


def read_trial(path):
    """Doc CSV mot luot -> dict {cot: np.array float}."""
    with open(path, newline='') as f:
        rows = list(csv.reader(f))
    head, body = rows[0], rows[1:]
    out = {}
    for j, name in enumerate(head):
        col = []
        for r in body:
            try:
                col.append(float(r[j]))
            except (ValueError, IndexError):
                col.append(float('nan'))
        out[name] = np.array(col, dtype=float)
    return out


def trial_metrics(df):
    t = df['t']
    dt = np.concatenate([[0.0], np.diff(t)])
    path = float(np.sum(np.hypot(np.diff(df['x']), np.diff(df['y'])))) if len(t) > 1 else 0.0
    clear = df['clearance'].copy()
    clear[~np.isfinite(clear)] = np.nan
    with np.errstate(invalid='ignore'):
        hit = np.nan_to_num(clear, nan=1e9) < COLLIDE
        near = np.nan_to_num(clear, nan=1e9) < NEAR
    collisions = int(np.sum(hit[1:] & ~hit[:-1]) + (1 if len(hit) and hit[0] else 0))
    near_pct = float(np.sum(dt[near]) / max(t[-1] - t[0], 1e-6) * 100)

    alpha = df['alpha']
    a_ok = alpha[np.isfinite(alpha)]
    mean_alpha = float(np.mean(a_ok)) if len(a_ok) else float('nan')
    interventions, on, t_on = 0, False, 0.0
    ta = t[np.isfinite(alpha)]
    for ti, ai in zip(ta, a_ok):
        if not on and ai > 0.6:
            on, t_on, counted = True, ti, False
        elif on and ai < 0.3:
            on = False
        if on and not counted and ti - t_on >= 0.3:
            interventions += 1
            counted = True
    human_time = float(np.sum(dt[np.isfinite(alpha)][a_ok > 0.5])) if len(a_ok) else float('nan')

    v = np.hypot(df['vx_cmd'], df['vy_cmd'])
    acc = np.abs(np.diff(v)) / np.maximum(np.diff(t), 1e-3)
    smooth = float(np.mean(acc)) if len(acc) else float('nan')

    h = np.column_stack([df['hx'], df['hy'], df['hz']])
    h = h[np.all(np.isfinite(h), axis=1)]
    if len(h) > 5:
        rest = np.median(h[:max(5, len(h) // 20)], axis=0)
        effort = float(np.mean(np.linalg.norm(h - rest, axis=1)) * 100)
    else:
        effort = float('nan')

    return {
        'time_s': float(t[-1] - t[0]) if len(t) else float('nan'),
        'path_m': path,
        'min_clear_cm': float(np.nanmin(clear)) * 100 if np.isfinite(clear).any() else float('nan'),
        'collisions': collisions,
        'near_pct': near_pct,
        'mean_alpha': mean_alpha,
        'interventions': interventions,
        'human_time_s': human_time,
        'cmd_jerk': smooth,
        'handle_cm': effort,
        'final_err_cm': float(df['dist_goal'][-1]) * 100 if len(t) else float('nan'),
    }


METRIC_INFO = [
    ('time_s', 'Thời gian hoàn thành', 's', True),
    ('path_m', 'Quãng đường', 'm', True),
    ('min_clear_cm', 'Khoảng cách nhỏ nhất tới vật cản', 'cm', False),
    ('collisions', 'Số lần va chạm', 'lần', True),
    ('handle_cm', 'Độ lệch tay cầm trung bình', 'cm', True),
    ('cmd_jerk', 'Độ giật lệnh vận tốc', 'm/s²', True),
]


def plot_metrics(m, out):
    fig, axes = plt.subplots(2, 3, figsize=(11, 6.2))
    modes = [k for k in MODES if any(r['mode'] == k for r in m)]
    for ax, (col, title, unit, lower) in zip(axes.flat, METRIC_INFO):
        for i, mode in enumerate(modes):
            vals = np.array([r[col] for r in m if r['mode'] == mode], dtype=float)
            vals = vals[np.isfinite(vals)]
            if not len(vals):
                continue
            mean, sd = vals.mean(), vals.std(ddof=1) if len(vals) > 1 else 0.0
            ax.bar(i, mean, width=0.55, color=COLOR[mode], edgecolor='white', linewidth=2, zorder=2)
            ax.errorbar(i, mean, yerr=sd, color=INK, capsize=4, lw=1.2, zorder=3)
            jitter = (np.arange(len(vals)) - (len(vals) - 1) / 2) * 0.07
            ax.scatter(i + jitter, vals, s=16, facecolor='white', edgecolor=INK, lw=0.9, zorder=4)
            txt = (f'{mean:.1f}' if col == 'collisions' else
                   f'{mean:.2f}' if mean < 10 else f'{mean:.1f}')
            ax.annotate(txt, (i, mean + sd),
                        xytext=(0, 4), textcoords='offset points', ha='center', fontsize=9, color=INK)
        ax.set_xticks(range(len(modes)))
        ax.set_xticklabels([LABEL[k] for k in modes], color=INK)
        ax.set_title(f'{title} ({unit})' + ('  ↓ tốt' if lower else '  ↑ tốt'),
                     fontsize=10, color=INK, loc='left')
        ax.grid(axis='x', visible=False)
        ax.set_ylim(bottom=0)
        if col == 'collisions':
            try:
                ax.yaxis.get_major_locator().set_params(integer=True)
            except Exception:
                pass
            ax.set_ylim(0, max(1, ax.get_ylim()[1]))
    fig.suptitle('So sánh 3 chế độ điều khiển (cột: trung bình, vạch: độ lệch chuẩn, chấm: từng lượt)',
                 fontsize=11, color=INK, x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(out, 'fig_metrics.png'))
    plt.close(fig)


def load_map(map_yaml):
    if not map_yaml or not os.path.exists(map_yaml):
        return None
    meta = {}
    for line in open(map_yaml):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    img_path = os.path.join(os.path.dirname(map_yaml), meta['image'])
    with open(img_path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    return img, (ox, ox + w * res, oy, oy + h * res)


def unmapped_boxes(world):
    """Cac khoi hop ten 'unmapped_*' trong file .world: (cx, cy, sx, sy)."""
    if not world or not os.path.exists(world):
        return []
    import xml.etree.ElementTree as ET
    boxes = []
    for mdl in ET.parse(world).getroot().iter('model'):
        if not mdl.get('name', '').startswith('unmapped_'):
            continue
        pose = [float(v) for v in mdl.find('pose').text.split()]
        size = mdl.find('.//collision/geometry/box/size')
        if size is not None:
            sx, sy, _ = (float(v) for v in size.text.split())
            boxes.append((pose[0], pose[1], sx, sy))
    return boxes


def plot_trajectories(m, data, trials, map_info, out, extra=()):
    modes = [k for k in MODES if any(r['mode'] == k for r in m)]
    fig, axes = plt.subplots(1, len(modes), figsize=(4.2 * len(modes), 4.4), squeeze=False)
    gx, gy = float(trials[0]['goal_x']), float(trials[0]['goal_y'])
    all_xy = np.vstack([np.column_stack([d['x'], d['y']]) for d in data.values()])
    lo = all_xy.min(axis=0) - 1.0
    hi = all_xy.max(axis=0) + 1.0
    lo = np.minimum(lo, [gx - 1, gy - 1])
    hi = np.maximum(hi, [gx + 1, gy + 1])
    for ax, mode in zip(axes[0], modes):
        if map_info is not None:
            img, ext = map_info
            ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=ext, origin='upper', alpha=0.55, zorder=0)
        for k, (cx, cy, sx, sy) in enumerate(extra):
            ax.add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fill=False, lw=1.5,
                                       ls='--', edgecolor=INK, zorder=1))
            if k == 0:
                ax.annotate('vật cản\nngoài bản đồ', (cx + sx / 2, cy), xytext=(4, 0),
                            textcoords='offset points', fontsize=8, color=INK2, va='center')
        ax.grid(False)
        for name in [r['file'] for r in m if r['mode'] == mode]:
            d = data[name]
            ax.plot(d['x'], d['y'], color=COLOR[mode], lw=2, alpha=0.85, zorder=2)
        ax.plot(0, 0, marker='o', ms=8, color=INK, zorder=3)
        ax.annotate('Xuất phát', (0, 0), xytext=(6, -12), textcoords='offset points', fontsize=9, color=INK)
        ax.plot(gx, gy, marker='*', ms=14, color=INK, zorder=3)
        ax.annotate('Đích', (gx, gy), xytext=(8, 4), textcoords='offset points', fontsize=9, color=INK)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect('equal')
        ax.set_title(f'{LABEL[mode]} ({sum(r["mode"] == mode for r in m)} lượt)', color=INK, fontsize=10, loc='left')
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
    fig.suptitle('Quỹ đạo của xe (khối xám: vật cản trong bản đồ; khung nét đứt: vật cản ngoài bản đồ)', fontsize=11,
                 color=INK, x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(os.path.join(out, 'fig_trajectories.png'))
    plt.close(fig)


def plot_alpha(m, data, out):
    names = [r['file'] for r in m if r['mode'] == 'shared']
    if not names:
        return False
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 5.2), sharex=True)
    for name in names:
        d = data[name]
        a1.plot(d['t'], d['alpha'], color=COLOR['shared'], lw=1.6, alpha=0.8)
        a2.plot(d['t'], d['clearance'] * 100, color=INK2, lw=1.4, alpha=0.8)
    a1.set_ylim(-0.05, 1.05)
    a1.set_ylabel('α')
    a1.set_title('Trọng số quyền điều khiển của người α (0 = robot lái, 1 = người lái) – chế độ chia sẻ',
                 fontsize=10, color=INK, loc='left')
    a2.axhline(NEAR * 100, color=INK2, lw=1, ls='--')
    a2.annotate(f'ngưỡng sát vật cản {NEAR * 100:.0f} cm', (0, NEAR * 100), xytext=(4, 4),
                textcoords='offset points', fontsize=8, color=INK2, xycoords=('axes fraction', 'data'))
    a2.set_ylabel('khoảng cách (cm)')
    a2.set_xlabel('thời gian (s)')
    a2.set_title('Khoảng cách nhỏ nhất từ thân xe tới vật cản', fontsize=10, color=INK, loc='left')
    a2.set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'fig_alpha.png'))
    plt.close(fig)
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--results', default=os.path.expanduser('~/haptic_results'))
    ap.add_argument('--map', default=os.path.expanduser(
        '~/haptic_ws/src/haptic_teleop/maps/haptic_map.yaml'))
    ap.add_argument('--world', default=os.path.expanduser(
        '~/haptic_ws/src/haptic_teleop/worlds/haptic_world.world'))
    ap.add_argument('--only-success', action='store_true', help='chi tinh cac luot thanh cong')
    a = ap.parse_args()

    with open(os.path.join(a.results, 'trials.csv'), newline='') as f:
        all_trials = list(csv.DictReader(f))
    latest = {}
    for r in all_trials:
        latest[r['file']] = r
    trials = list(latest.values())
    if a.only_success:
        trials = [r for r in trials if r['result'] == 'success']
    m, data = [], {}
    for r in trials:
        p = os.path.join(a.results, r['file'])
        if not os.path.exists(p):
            print('Bo qua (khong thay file):', r['file'])
            continue
        d = read_trial(p)
        if len(d.get('t', [])) < 5:
            print('Bo qua (qua it mau):', r['file'])
            continue
        data[r['file']] = d
        m.append({'file': r['file'], 'participant': r['participant'], 'mode': r['mode'],
                  'trial': r['trial'], 'result': r['result'], **trial_metrics(d)})
    if not m:
        print('Chua co luot nao de phan tich.')
        return
    out = os.path.join(a.results, 'report')
    os.makedirs(out, exist_ok=True)

    cols = ['time_s', 'path_m', 'min_clear_cm', 'collisions', 'near_pct',
            'mean_alpha', 'interventions', 'human_time_s', 'handle_cm', 'cmd_jerk', 'final_err_cm']
    with open(os.path.join(out, 'metrics.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['file', 'participant', 'mode', 'trial', 'result'] + cols)
        w.writeheader()
        for r in m:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})

    modes = [k for k in MODES if any(r['mode'] == k for r in m)]
    agg = {}
    for k in modes:
        rs = [r for r in m if r['mode'] == k]
        agg[k] = {'n': len(rs), 'success_pct': 100.0 * sum(r['result'] == 'success' for r in rs) / len(rs)}
        for c in cols:
            v = np.array([r[c] for r in rs], dtype=float)
            v = v[np.isfinite(v)]
            agg[k][c] = (float(v.mean()) if len(v) else float('nan'),
                         float(v.std(ddof=1)) if len(v) > 1 else float('nan'))
    with open(os.path.join(out, 'summary_by_mode.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['mode', 'n', 'success_pct'] + [f'{c}_{s}' for c in cols for s in ('mean', 'std')])
        for k in modes:
            w.writerow([k, agg[k]['n'], round(agg[k]['success_pct'], 1)] +
                       [round(x, 4) for c in cols for x in agg[k][c]])

    names = {'time_s': 'Thời gian (s)', 'path_m': 'Quãng đường (m)',
             'min_clear_cm': 'Khoảng cách nhỏ nhất (cm)', 'collisions': 'Số va chạm',
             'near_pct': 'Thời gian sát vật cản (%)', 'mean_alpha': 'α trung bình',
             'interventions': 'Số lần người can thiệp', 'human_time_s': 'Thời gian người lái (α>0.5, s)',
             'handle_cm': 'Độ lệch tay cầm (cm)',
             'cmd_jerk': 'Độ giật lệnh (m/s²)', 'final_err_cm': 'Sai số vị trí cuối (cm)'}
    lines = ['| Chỉ số | ' + ' | '.join(LABEL[k] for k in modes) + ' |',
             '|---|' + '---|' * len(modes),
             '| Số lượt | ' + ' | '.join(str(agg[k]['n']) for k in modes) + ' |',
             '| Tỉ lệ thành công (%) | ' + ' | '.join('%.0f' % agg[k]['success_pct'] for k in modes) + ' |']
    for c in cols:
        cells = []
        for k in modes:
            mu, sd = agg[k][c]
            sd = 0 if math.isnan(sd) else sd
            fmt = '%.1f ± %.1f' if c in ('collisions', 'interventions', 'near_pct') else '%.2f ± %.2f'
            cells.append(fmt % (mu, sd) if not math.isnan(mu) else '–')
        lines.append(f'| {names[c]} | ' + ' | '.join(cells) + ' |')
    table = '\n'.join(lines)
    with open(os.path.join(out, 'summary_table.md'), 'w') as f:
        f.write('Bảng: Kết quả so sánh 3 chế độ (trung bình ± độ lệch chuẩn)\n\n' + table + '\n')
    print(table)
    files = ['metrics.csv', 'summary_by_mode.csv', 'summary_table.md']

    if not HAVE_PLT:
        print('\nKHONG ve duoc bieu do (matplotlib loi: %s). Bang so lieu van day du.' % PLT_ERR)
        print('Da xuat vao:', out)
        return
    for fn, args in [(plot_metrics, (m, out)),
                     (plot_trajectories, (m, data, trials, load_map(a.map), out,
                                          unmapped_boxes(a.world))),
                     (plot_alpha, (m, data, out))]:
        try:
            r = fn(*args)
            files.append({'plot_metrics': 'fig_metrics.png',
                          'plot_trajectories': 'fig_trajectories.png',
                          'plot_alpha': 'fig_alpha.png'}[fn.__name__] if r is not False else None)
        except Exception as e:
            print('Loi khi ve %s: %s' % (fn.__name__, e))
    print('\nDa xuat vao:', out)
    for f in files:
        if f:
            print('  -', f)


if __name__ == '__main__':
    main()
