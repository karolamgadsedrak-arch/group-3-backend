#!/usr/bin/env python3
"""Build in a space-free mirror; save real simulation evidence in results/."""
import argparse, hashlib, json, shutil, subprocess, sys, tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results'
TMP = Path(tempfile.gettempdir())
if ' ' in str(TMP): TMP = Path('/tmp')
STAGE = TMP / ('ece180-backend3-' + hashlib.sha256(str(ROOT).encode()).hexdigest()[:12])
FILES = ['common/rv32_ooo_pkg.sv', 'common/accelerator_pkg.sv', 'rtl/backend_pkg.sv',
         'common/frontend_backend_if.sv', 'common/backend_memory_if.sv', 'common/csr_accelerator_if.sv',
         'rtl/backend_prf.sv', 'rtl/backend_live_table.sv', 'rtl/backend_iq.sv', 'rtl/backend_alu.sv',
         'rtl/backend_branch_unit.sv', 'rtl/backend_csr_unit.sv', 'rtl/backend_completion.sv', 'rtl/backend_top.sv']
FLAGS = ['--assert', '-Wall', '-Wno-UNUSEDPARAM', '-Wno-UNUSEDSIGNAL', '-Wno-SYNCASYNCNET',
         '+define+ENABLE_PROTOCOL_ASSERTIONS']
# Behavioral testbench assignments and inherited common-package timescales only.
# Width, latch, combinational-loop and multiple-driver warnings remain fatal.
TB_FLAGS = ['-Wno-BLKSEQ', '-Wno-PROCASSINIT', '-Wno-TIMESCALEMOD']

def run(args, log):
    p = subprocess.run(args, cwd=STAGE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    (RESULTS/log).write_text(p.stdout)
    if p.returncode:
        print(p.stdout[-14000:]); raise RuntimeError('Failed; see results/' + log)
    return p.stdout

def build(top, jobs):
    files = FILES + ['tb/' + top + '.sv']
    flags = ['--binary', '--timing', '--trace', '-j', str(jobs), '--top-module', top,
             '--Mdir', 'obj_'+top] + FLAGS + TB_FLAGS
    h = hashlib.sha256((' '.join(flags)+subprocess.check_output(['verilator','--version'],text=True)).encode())
    for f in files: h.update((STAGE/f).read_bytes())
    stamp, binary = STAGE/(top+'.sha256'), STAGE/('obj_'+top)/('V'+top)
    if not binary.exists() or not stamp.exists() or stamp.read_text()!=h.hexdigest():
        print('Building '+top+'...',flush=True)
        run(['verilator']+flags+files,'build_'+top+'.log'); stamp.write_text(h.hexdigest())
    return binary

def main():
    p=argparse.ArgumentParser()
    p.add_argument('action',choices=['sim','regress','directed','test','lint','clean'])
    p.add_argument('--n',type=int,default=5000);p.add_argument('--seed',type=int,default=1)
    p.add_argument('--seeds',default='1,2,3,4,5');p.add_argument('--jobs',type=int,default=2)
    p.add_argument('--trace',action='store_true');a=p.parse_args()
    if a.action=='clean':
        if STAGE.exists():shutil.rmtree(STAGE)
        print('Temporary build removed; results retained.');return
    if not shutil.which('verilator'):raise RuntimeError('Verilator 5.x must be on PATH')
    if a.n<1 or a.jobs<1:raise RuntimeError('--n and --jobs must be positive')
    STAGE.mkdir(parents=True,exist_ok=True);RESULTS.mkdir(exist_ok=True)
    for folder in ['common','rtl','tb']:
        for src in (ROOT/folder).glob('*.sv'):
            dst=STAGE/folder/src.name;dst.parent.mkdir(exist_ok=True)
            if not dst.exists() or dst.read_bytes()!=src.read_bytes():shutil.copy2(src,dst)
    if a.action=='lint':
        run(['verilator','--lint-only','--top-module','backend_lint_top']+FLAGS+FILES+
            ['tb/backend_lint_top.sv'],'lint.log')
        print('RTL LINT PASSED.');return
    evidence=[]
    if a.action in ['directed','test']:
        out=run([str(build('tb_backend_directed',a.jobs))],'directed.log');print(out)
        if 'DIRECTED TESTS PASSED' not in out:raise RuntimeError('Missing directed pass marker')
        evidence.append({'suite':'directed','passed':True,'log':'directed.log'})
    if a.action in ['sim','regress','test']:
        binary=build('tb_backend',a.jobs)
        seeds=[a.seed] if a.action=='sim' else [int(s) for s in a.seeds.split(',')]
        for seed in seeds:
            args=[str(binary),'+N='+str(a.n),'+verilator+seed+'+str(seed)]
            if a.trace:args.append('+TRACE='+str(RESULTS/('wave_seed_'+str(seed)+'.vcd')))
            log='random_seed_'+str(seed)+'.log';out=run(args,log);print(out)
            if '[tb] TEST PASSED' not in out:raise RuntimeError('Missing random pass marker')
            evidence.append({'suite':'random','seed':seed,'requested_instructions':a.n,'passed':True,'log':log})
    (RESULTS/('summary_'+a.action+'.json')).write_text(json.dumps({
        'tool':subprocess.check_output(['verilator','--version'],text=True).strip(), 'runs':evidence,
        'scope':'Backend with FE, LSU and accelerator models; not full-system or FPGA validation.'},indent=2)+'\n')

if __name__=='__main__':
    try:main()
    except (RuntimeError,OSError,subprocess.SubprocessError) as e:
        print('ERROR:',e,file=sys.stderr);sys.exit(1)
