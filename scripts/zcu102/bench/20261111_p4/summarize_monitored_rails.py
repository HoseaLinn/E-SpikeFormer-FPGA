"""Revalidate V3 measurements and report explicit 17/18-rail boundaries."""
from pathlib import Path
import argparse, hashlib, json, re, statistics
from summarize_steady import analyze, fields

p = Path(__file__).resolve().parent
audit_path = p.parent / '20261111_binary_time/power_rails_audit/rail_audit.json'
SCOPE = ('P_18rails is the sum of 18 monitored PS/PL-associated rails, including some board loads. '
         'It excludes the PS DDR DIMM main supply, other unmonitored loads and regulator losses. '
         'P_17rails additionally excludes VCC3V3. Neither is complete SoC/board input power.')

def summarize(raw):
    base = analyze(raw)
    if base['status'] != 'PASS':
        raise ValueError(base['errors'])
    text = raw.decode('ascii', errors='replace').rstrip('\0')
    audit = json.loads(audit_path.read_text())
    expected = [x['rail'] for x in audit['rails']]
    rail_rows = [fields(line) | dict(re.findall(r'(name|domain)=([^\s]+)', line))
                 for line in text.splitlines() if line.startswith('SRAIL ')]
    rounds = []
    for old in base['rounds']:
        rs = sorted((x for x in rail_rows if x['r'] == old['round']), key=lambda x: x['i'])
        assert [x['name'] for x in rs] == expected, 'Unexpected rail mapping'
        p18 = sum(x['mean_uw'] for x in rs) / 1e6
        p17 = sum(x['mean_uw'] for x in rs if x['name'] != 'VCC3V3') / 1e6
        assert abs(p17 - old['pspl_w']) < 1e-9
        gops = old['dense_equivalent_gops']
        fps = old['steady_fps']
        rounds.append({'round': old['round'], 'steady_fps': fps, 'dense_equivalent_gops': gops,
                       'P_17rails_W': p17, 'P_18rails_W': p18,
                       'GOPS_W_17rails': gops / p17, 'GOPS_W_18rails': gops / p18,
                       'mJ_image_17rails': 1000 * p17 / fps,
                       'mJ_image_18rails': 1000 * p18 / fps,
                       'rail_mean_uW': {x['name']: x['mean_uw'] for x in rs}})
    aggregate = {key: {'mean': statistics.mean(r[key] for r in rounds),
                       'sample_stddev': statistics.stdev(r[key] for r in rounds)}
                 for key in rounds[0] if key not in ('round', 'rail_mean_uW')}
    cpu = re.findall(r'^CPU_DIVIDER_(?:BEGIN|RESTORED).*$', text, re.M)
    if 'CPUDIV' in base['protocol']:
        assert len(cpu) == 2 and 'errors=0' in cpu[1]
        assert 'old=03000100' in cpu[0] and 'after=03000100' in cpu[1]
        divider = int(re.search(r'divider=(\d+)', cpu[0])[1])
        expected_reg = f'{0x03000000 | divider << 8:08x}'
        assert f'new={expected_reg}' in cpu[0] and f'readback={expected_reg}' in cpu[0]
        assert f'before={expected_reg}' in cpu[1]
        assert all('pl0=01010f00' in line and 'cntfrq=99990005' in line for line in cpu)
    return {'status': 'VALIDATED_STEADY_EXPLICIT_RAIL_BOUNDARIES',
            'protocol': base['protocol'], 'build_id': base['build_id'],
            'gop_per_image': base['gop_per_image'], 'frequency_hz_nominal': 300000000,
            'scope': SCOPE, 'rounds': rounds, 'aggregate': aggregate,
            'cpu_divider_observations': cpu, 'dataset': base['dataset'],
            'limitations': base['limitations'] + ['Schematic mapping checked against Rev1.0 documents, not a new physical shunt calibration.'],
            'rail_mapping_audit': {'path': str(audit_path), 'sha256': hashlib.sha256(audit_path.read_bytes()).hexdigest()}}

if __name__ == '__main__':
    a = argparse.ArgumentParser()
    a.add_argument('report', type=Path)
    a.add_argument('--out', required=True, type=Path)
    args = a.parse_args()
    if args.out.exists():
        raise SystemExit('Existing evidence; no overwrite')
    raw = args.report.read_bytes()
    result = summarize(raw)
    result['raw_report'] = {'path': str(args.report.resolve()), 'sha256': hashlib.sha256(raw).hexdigest()}
    with args.out.open('x') as f:
        json.dump(result, f, indent=2)
    print(result['status'])
    print(json.dumps(result['aggregate'], indent=2))
