import sys, re; import pathlib; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import plpdec as P, numpy as np
src=open(pathlib.Path(__file__).resolve().parents[3] / 'src/l1dec/tables_ldpc.rs').read()
def arr(name):
    m=re.search(r'pub static '+name+r': \[\w+; \d+\] = \[(.*?)\];', src, re.S)
    return np.array([int(x) for x in re.findall(r'\d+', m.group(1))])
cp=arr('CHECK_PTR'); cv=arr('CHECK_VAR')
fw=set()
for r in range(len(cp)-1):
    for v in cv[cp[r]:cp[r+1]]: fw.add((r,int(v)))
chk,var,M=P.ldpc_H(16200,3)
mine=set(zip(chk.tolist(),var.tolist()))
print('fw edges',len(fw),'mine',len(mine),'common',len(fw&mine))
only_fw=sorted(fw-mine)[:10]; only_mine=sorted(mine-fw)[:10]
print('only fw',only_fw); print('only mine',only_mine)
