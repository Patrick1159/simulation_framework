"""pytest for harness/realbag: argument flow of realbag_run.sh (dry run), the frozen baseline configs vs the Arena values, the scorer
(synthetic GT, sha check, manual windows) and the two converters. Run: python3 -m pytest harness/realbag -q"""
import csv, gzip, hashlib, json, os, re, subprocess, xml.etree.ElementTree as ET

import pytest
import yaml

H = os.path.dirname(os.path.abspath(__file__))
SF = os.path.normpath(os.path.join(H, '..', '..'))
BF = os.path.join(SF, 'src', 'bf_baselines')
import sys
sys.path.insert(0, H)
import rb_score  # noqa: E402


def dry(*args, rc=0):
    p = subprocess.run(['bash', os.path.join(H, 'realbag_run.sh'), '--dry-run', '--out', '/tmp/rb_dry', *args],
                       env=dict(os.environ, SF=SF, RB_BAGS='/bags_t'), capture_output=True, text=True)
    assert p.returncode == rc, (p.stdout, p.stderr)
    return dict(l.split('=', 1) for l in p.stdout.splitlines() if '=' in l)


def y(p):
    return yaml.safe_load(open(p))


# ---------------- argument flow (omen env / file -> realbag_run.sh -> replay env) ----------------

def test_scot_defaults():
    d = dry('--arm', 'scot', '--bag', 'multi_3_occlusion')
    assert d['rate'] == '0.04' and d['frame'] == 'legacy' and d['params'] == '' and d['scot_args'] == ''
    assert d['env'] == 'RATE=0.04 EXTRA_LARGS='
    assert d['bag_file'] == '/bags_t/multi_3_occlusion.bag' and d['gt_dir'] == '/bags_t/gt'
    assert d['replay'].endswith('scot_replay.sh /bags_t/multi_3_occlusion.bag /tmp/rb_dry')
    assert 'scot_legacy.csv legacy' in d['score']


def test_scot_params_and_args_in_order():
    d = dry('--arm', 'scot', '--bag', 'multi_3_occlusion', '--params', 'config/scot_vmin3_omen.yaml',
            '--params', 'config/scot_tune_20261202/lp16.yaml', '--scot-arg', 'velocity_window:=0.2', '--scot-arg', 'crop_mode:=bbox', '--rate', '0.1')
    p = d['params'].split()
    assert p == [os.path.join(H, 'config/scot_vmin3_omen.yaml'), os.path.join(H, 'config/scot_tune_20261202/lp16.yaml')]
    assert d['replay'].split()[-2:] == p   # loaded in the given order
    assert d['env'] == 'RATE=0.1 EXTRA_LARGS=velocity_window:=0.2 crop_mode:=bbox'


@pytest.mark.parametrize('arm,extra,csvname', [('dodt', 'config/dodt.yaml', 'dodt.csv'), ('dodtl', 'config/dodtl.yaml', 'dodtl.csv')])
def test_dodt_defaults(arm, extra, csvname):
    d = dry('--arm', arm, '--bag', 'occlusion')
    env = d['env'].split()
    assert f'BF_PASSES={arm}' in env and 'BF_RATE=0.25' in env and 'BF_NOFIX=0' in env and 'BF_OVERLAY=/scot_ws' in env
    assert f'BF_DODT_EXTRA={os.path.join(H, extra)}' in env
    assert not any(e.startswith(('BF_MAP_EXTRA', 'BF_PCGEN_EXTRA', 'BF_YOLO')) for e in env)
    assert d['frame'] == 'world' and f'scorer/{csvname} world' in d['score']


def test_fapp_defaults_and_overrides():
    env = dry('--arm', 'fapp', '--bag', 'multi_2')['env'].split()
    assert f'BF_MAP_EXTRA={H}/config/fapp_map.yaml' in env and f'BF_PCGEN_EXTRA={H}/config/fapp_pcgen.yaml' in env
    env = dry('--arm', 'fapp', '--bag', 'multi_2', '--extra', 'none', '--pcgen-extra', '/abs/p.yaml', '--nofix', '--rate', '0.5', rc=2)
    # /abs/p.yaml does not exist -> refused; with an existing file:
    env = dry('--arm', 'fapp', '--bag', 'multi_2', '--extra', 'none', '--pcgen-extra', 'config/fapp_pcgen.yaml', '--nofix', '--rate', '0.5')['env'].split()
    assert f'BF_MAP_EXTRA={BF}/config/bf_extra_none.yaml' in env and 'BF_NOFIX=1' in env and 'BF_RATE=0.5' in env


def test_dodtl_yolo():
    env = dry('--arm', 'dodtl', '--bag', 'multi_2', '--yolo-conf', '0.5', '--yolo-device', 'cuda')['env'].split()
    assert 'BF_YOLO_CONF=0.5' in env and 'BF_YOLO_DEVICE=cuda' in env


@pytest.mark.parametrize('args', [
    ['--arm', 'scot', '--bag', 'b', '--extra', 'none'],          # baseline option on SCOT
    ['--arm', 'dodt', '--bag', 'b', '--scot-arg', 'a:=b'],        # SCOT option on a baseline
    ['--arm', 'dodt', '--bag', 'b', '--pcgen-extra', 'none'],    # fapp option on dodt
    ['--arm', 'fapp', '--bag', 'b', '--yolo-conf', '0.5'],       # dodtl option on fapp
    ['--arm', 'scot', '--bag', 'b', '--scot-arg', 'nokv'],        # malformed launch arg
    ['--arm', 'x', '--bag', 'b'], ['--arm', 'scot'], ['--arm', 'scot', '--bag', 'b', '--bogus'],
])
def test_refused(args):
    dry(*args, rc=2)


def test_bv_list_lines_parse():
    for line in open(os.path.join(H, 'sweeps', 'bv_proofs.list')):
        if line.strip() and not line.lstrip().startswith('#'):
            dry(*line.split()[1:])


# ---------------- frozen baseline configs = the Arena frozen values (one tuning, two sensors) ----------------

def test_dodt_realbag_equals_arena_frozen_plus_ground():
    for rb, arena in (('dodt.yaml', 'dodt_tuned.yaml'), ('dodtl.yaml', 'dodtl_tuned.yaml')):
        assert y(os.path.join(H, 'config', rb)) == dict(y(os.path.join(BF, 'config', arena)), ground_height=0.30), rb


def launch_defaults(name):
    return {a.get('name'): a.get('default') for a in ET.parse(os.path.join(BF, 'launch', name)).getroot().iter('arg')}


def test_fapp_realbag_equals_live_defaults():
    live = launch_defaults('fapp_live.launch')
    m = y(os.path.join(H, 'config', 'fapp_map.yaml'))
    assert m == {'detection': {'thresh_dist': float(live['thresh_dist']), 'thresh_var': 3.0}}
    assert y(os.path.join(BF, 'config', 'fapp_mapping_arena.yaml'))['detection']['thresh_var'] == 3.0   # f2 restates the base value
    p, base = y(os.path.join(H, 'config', 'fapp_pcgen.yaml')), y(os.path.join(BF, 'config', 'pcgen_realbag.yaml'))
    assert p['camera']['eud_range'] == float(live['eud_range']) and p['camera']['eud_min_points_num'] == int(live['eud_min_points'])
    assert p['pointcloud_generate']['static_ground_z_max'] == 0.0 + float(live['ground_offset'])   # mocap floor z = 0
    changed = {(s, k) for s in base for k in base[s] if p[s][k] != base[s][k]}
    assert changed == {('camera', 'eud_range'), ('camera', 'eud_min_points_num'), ('pointcloud_generate', 'static_ground_z_max')}


def test_scot_tune_cfgs_are_param_dicts():
    d = os.path.join(H, 'config', 'scot_tune_20261202')
    for f in os.listdir(d):
        c = y(os.path.join(d, f))
        assert isinstance(c, dict) and set(c) <= {'segfirst_node', 'rematch_node'}, f


# ---------------- scorer ----------------

def make_gt(tmp, bag='occlusion', n=50, window=None):
    """GT dir + calib + sha file for a synthetic bag: identity camera rotation (optical z = world y), one person at world (x(t), 2, 0)."""
    t0 = 1000.0
    ts = [t0 + i / 30 for i in range(n)]
    with open(tmp / f'{bag}_depth_rec_t.csv', 'w') as f:
        f.write('rec_t\n' + ''.join(f'{t:.6f}\n' for t in ts))
    with open(tmp / f'{bag}_h.csv', 'w') as f:
        f.write('topic,rec_t,stamp,x,y,z,qx,qy,qz,qw\n')
        for i, t in enumerate(ts):
            f.write(f'/human_pose_1,{t:.6f},{t:.6f},{-0.5 + i * 0.02:.4f},2.0,0.0,0,0,0,1\n')
            f.write(f'/camera/current_pose,{t:.6f},{t:.6f},0,0,0,0,0,0,1\n')
    names = [f'{bag}_h.csv', f'{bag}_depth_rec_t.csv']
    if window is not None:
        json.dump({'appear_timezone': [f'{window[0]}-{window[1]}']}, open(tmp / 'occlusion_obstacles.json', 'w'))
        names.append('occlusion_obstacles.json')
    yaml.safe_dump({bag: {'q_static': [0, 0, 0, 1], 't_static': [0, 0, 0]}}, open(tmp / 'calib.yaml', 'w'))
    sha = {n_: hashlib.sha256(open(tmp / n_, 'rb').read()).hexdigest() for n_ in names}
    return ts, sha


def write_trk(path, rows):
    with open(path, 'w') as f:
        f.write('time,tracker_id,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z\n')
        for r in rows:
            f.write('%.6f,%d,%.4f,%.4f,0,0,0,0\n' % r)


def run_score(tmp, sha, trk, frame='world', manual=False, bag='occlusion'):
    return rb_score.score(bag, str(trk), frame, manual, str(tmp), str(tmp / 'calib.yaml'), sha)


def test_perfect_tracker(tmp_path):
    ts, sha = make_gt(tmp_path)
    write_trk(tmp_path / 't.csv', [(t, 7, -0.5 + i * 0.02, 2.0) for i, t in enumerate(ts)])
    d = run_score(tmp_path, sha, tmp_path / 't.csv')
    assert (d['n_gt'], d['n_hyp'], d['idf1'], d['recall'], d['prec'], d['idsw'], d['mota'], d['ids']) == (50, 50, 1.0, 1.0, 1.0, 0, 1.0, 1)


def test_id_switch_and_legacy_frame(tmp_path):
    ts, sha = make_gt(tmp_path)
    # legacy frame: legacy (x, y, z) = (opt z, -opt x, -opt y); with identity pose opt = (wx, -wz, wy) -> legacy = (wy, -wx, wz)
    write_trk(tmp_path / 't.csv', [(t, 1 if i < 20 else 2, 2.0, -(-0.5 + i * 0.02)) for i, t in enumerate(ts)])
    d = run_score(tmp_path, sha, tmp_path / 't.csv', frame='legacy')
    assert d['idsw'] == 1 and d['recall'] == 1.0 and d['ids'] == 2 and d['idf1'] == round(2 * 30 / 100, 4)


def test_manual_window(tmp_path):
    ts, sha = make_gt(tmp_path, window=(1000.0, 1000.5))
    write_trk(tmp_path / 't.csv', [(t, 7, -0.5 + i * 0.02, 2.0) for i, t in enumerate(ts)])
    assert run_score(tmp_path, sha, tmp_path / 't.csv')['n_gt'] == 50
    assert run_score(tmp_path, sha, tmp_path / 't.csv', manual=True)['n_gt'] == sum(1000.0 <= t <= 1000.5 for t in ts)


def test_sha_mismatch_refused(tmp_path):
    ts, sha = make_gt(tmp_path)
    write_trk(tmp_path / 't.csv', [(ts[0], 1, 0, 2)])
    with pytest.raises(SystemExit, match='sha256'):
        run_score(tmp_path, dict(sha, **{'occlusion_h.csv': '0' * 64}), tmp_path / 't.csv')


def test_sha_file_lists_every_gt_file():
    sha = rb_score.load_sha()
    for b in ('multi_3_occlusion', 'multi_2', 'occlusion', 'pure_transverse_1'):
        assert {f'{b}_h.csv', f'{b}_depth_rec_t.csv'} <= set(sha)
    assert {f for m in rb_score.MANUAL.values() for f in m.values()} <= set(sha)
    assert set(y(rb_score.CALIB_DEFAULT)) == {'multi_3_occlusion', 'multi_2', 'occlusion', 'pure_transverse_1'}


# ---------------- converters ----------------

def test_scot_converter(tmp_path):
    os.makedirs(tmp_path / 'kf_log')
    with gzip.open(tmp_path / 'kf_log' / 'fine_tracks.csv.gz', 'wt') as f:
        f.write('stamp,track_id,x,y,z,vx,vy,vz,published\n1.5,3,1,2,3,4,5,6,1\n1.6,3,1,2,3,4,5,6,0\n')
    subprocess.run([sys.executable, os.path.join(H, 'scot_realbag_to_scorer.py'), str(tmp_path)], check=True, capture_output=True)
    rows = list(csv.reader(open(tmp_path / 'scorer' / 'scot_legacy.csv')))
    assert rows == [['time', 'tracker_id', 'pos_x', 'pos_y', 'pos_z', 'vel_x', 'vel_y', 'vel_z'],
                    ['1.5', '3', '3.0', '-1.0', '-2.0', '6.0', '-4.0', '-5.0']]   # legacy = (z, -x, -y), published rows only


def test_bf_converter(tmp_path):
    with open(tmp_path / 'fapp_native.csv', 'w') as f:
        f.write('t,track_id,x,y,vx,vy,matched,age,update_num,erased\n1.0,4,1,2,3,4,1,0,0,0\n1.1,5,1,2,3,4,0,0,0,0\n')
    with open(tmp_path / 'dodt_native.csv', 'w') as f:
        f.write('t,track_id,x,y,vx,vy,wx,wy\n2.0,9,1,2,3,4,0.5,0.5\n')
    subprocess.run([sys.executable, os.path.join(H, 'bf_realbag_to_scorer.py'), str(tmp_path)], check=True, capture_output=True)
    assert open(tmp_path / 'scorer' / 'fapp.csv').read().splitlines()[1:] == ['1.0,4,1,2,0,3,4,0']   # matched rows only
    assert open(tmp_path / 'scorer' / 'dodt.csv').read().splitlines()[1:] == ['2.0,9,1,2,0,3,4,0']
