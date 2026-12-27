"""Validate measured windows before computing steady-state throughput/efficiency."""
from pathlib import Path
import argparse, hashlib, json, re, statistics
GOP=3.823092736

def fields(line):
    return {k:int(v) for k,v in re.findall(r'(\w+)=([0-9]+)(?=\s|$)',line)}

def analyze(raw):
    text=raw.decode('ascii',errors='replace').rstrip('\0')
    errors=[]
    def check(ok,message):
        if not ok: errors.append(message)
    head=re.search(r'STEADY_PROTOCOL_(\S+) BUILD=([0-9a-fA-F]+) PL0=([0-9a-fA-F]+) CNTFRQ=(\d+)',text)
    check(head is not None,'missing protocol header')
    if not head:return {'status':'FAIL','errors':errors}
    protocol,build,pl0,cntfrq=head.groups();cntfrq=int(cntfrq)
    check(int(pl0,16)==0x01010f00,'unexpected clock')
    configs=re.findall(r'INA_CFG i=(\d+) value=([0-9a-fA-F]+)',text)
    check(len(configs)==18 and sorted(int(i)for i,v in configs)==list(range(18)) and all(int(v,16)==0x4327 for i,v in configs),'INA configuration mismatch')
    check('STEADY_COMPLETE errors=0' in text,'program reported failure or incomplete')
    for tag in ('STEADY_INIT','STEADY_FINAL'):
        check(f'VERIFY10[{tag}]: PASS got=10/10 top1=10/10 top5=50/50 fault=0x00000000' in text,'golden check failed '+tag)
    windows=[fields(x) for x in text.splitlines() if x.startswith('SWIN ')]
    summaries=[fields(x) for x in text.splitlines() if x.startswith('STEADY_SUMMARY ')]
    rails=[fields(x)|dict(re.findall(r'(name|domain)=([^\s]+)',x)) for x in text.splitlines() if x.startswith('SRAIL ')]
    check(len(summaries)==3 and sorted(x['r']for x in summaries)==[1,2,3],'expected three repetitions')
    expected_n=192 if protocol.startswith('V3_') else 180
    rounds=[]
    for summary in summaries:
        r=summary['r'];ws=[x for x in windows if x['r']==r];rs=[x for x in rails if x['r']==r]
        check(len(ws)==expected_n and sorted(x['c']for x in ws)==list(range(expected_n)),f'round {r}: missing or duplicate windows')
        for w in ws:
            prefix=f'round {r} window {w["c"]}'
            check(w['ok']==1 and w['fault']==0 and w['bp']==0,prefix+': invalid, fault or result backpressure')
            check(w['cyc']>0 and w['h1']<w['a']<w['b']<w['h13'],prefix+': nonmonotonic timestamps')
            check((w['a']-w['h1'])*1000>=cntfrq*20,prefix+': too close to leading transient/conversion age')
            check((w['h13']-w['b'])*1000>=cntfrq*2,prefix+': too close to trailing transient')
        check(summary['accepted']==expected_n and summary['rejected']==summary['errors']==0,f'round {r}: rejected windows or errors')
        check(summary['intervals'] in (expected_n*12, expected_n*28) and summary['cycles']==sum(w['cyc']for w in ws),f'round {r}: cycle/count mismatch')
        check(summary['sample_ticks']==sum(w['b']-w['a']for w in ws),f'round {r}: sample time mismatch')
        check(summary['cntfrq']==cntfrq,f'round {r}: timebase mismatch')
        check(len(rs)==18 and sorted(x['i']for x in rs)==list(range(18)),f'round {r}: missing/duplicate rails')
        check(all(x['n']==expected_n and x['err']==0 for x in rs),f'round {r}: rail read errors/count mismatch')
        watts=sum(x['mean_uw']for x in rs if x['domain']in('PS','PL'))/1e6
        check(abs(watts-summary['pspl_uw']/1e6)<=20e-6,f'round {r}: rail power sum mismatch')
        fps=300e6*summary['intervals']/summary['cycles'] if summary['cycles'] else 0
        gops=GOP*fps;eff=gops/watts if watts else 0
        check(abs(fps-summary['fps_u']/1e6)<=1e-6,f'round {r}: FPS arithmetic mismatch')
        check(abs(gops-summary['gops_u']/1e6)<=1e-6,f'round {r}: GOPS arithmetic mismatch')
        check(abs(eff-summary['eff_u']/1e6)<=.0003,f'round {r}: efficiency arithmetic mismatch')
        rounds.append({'round':r,'steady_fps':fps,'dense_equivalent_gops':gops,'pspl_w':watts,'gops_per_w':eff,'mj_per_image':1000*watts/fps if fps else None,'sample_seconds':summary['sample_ticks']/cntfrq,'windows':len(ws),'minimum_leading_guard_ms':min((w['a']-w['h1'])*1000/cntfrq for w in ws) if ws else None,'minimum_trailing_guard_ms':min((w['h13']-w['b'])*1000/cntfrq for w in ws) if ws else None})
    if protocol.startswith('V3_'):
        match=re.search(r'REPRESENTATIVE_EXACT checks=(\d+) mismatch=(\d+)',text)
        check(match is not None and int(match.groups()[1])==0 and int(match.groups()[0]) in (15360, 30720),'64-class exact output verification failed')
    aggregated={}
    if len(rounds)==3:
        for key in ('steady_fps','dense_equivalent_gops','pspl_w','gops_per_w','mj_per_image'):
            vals=[x[key]for x in rounds]
            aggregated[key]={'mean':statistics.mean(vals),'sample_stddev':statistics.stdev(vals)}
    return {'status':'FAIL'if errors else 'PASS','errors':errors,'protocol':protocol,'build_id':'0x'+build,'frequency_hz_nominal':300000000,'gop_per_image':GOP,'rounds':rounds,'aggregate':aggregated,'scope':'Rail samples wholly inside settled campaign interior, summed PS10+PL7. Cycle-domain steady retirement intervals. Not SD throughput, wall-plug power, or integrated per-image energy.','dataset':'64 classes, one preselected image/class, cyclic overlapping windows'if protocol.startswith('V3_')else'10 golden images plus 6 repeats','limitations':['Three repetitions quantify repeatability, not INA226/shunt systematic uncertainty.','Power is sampled rather than simultaneous on all rails.','P3 full50k accuracy is separate evidence; this test verifies selected outputs.']}

def main():
    a=argparse.ArgumentParser();a.add_argument('report',type=Path);a.add_argument('--out',type=Path,required=True);args=a.parse_args()
    if args.out.exists():raise SystemExit('Refusing overwrite')
    raw=args.report.read_bytes();result=analyze(raw)
    result['report']={'path':str(args.report.resolve()),'sha256':hashlib.sha256(raw).hexdigest()}
    args.out.write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
    if result['status']!='PASS':raise SystemExit(1)
if __name__=='__main__':main()
