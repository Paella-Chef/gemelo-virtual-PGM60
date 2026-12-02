import json,re
t=open('template.html').read()
rap=open('../../rapid/MainModule_robot_real.mod',encoding='utf-8').read().replace('\r\n','\n').rstrip()+'\n'
assert '</' not in rap
kin=open('kin.js').read()
par=open('params.json').read().strip()
t=t.replace('%%RAPID%%','\n'+rap).replace('%%KIN%%',kin).replace('%%PARAMS%%',par)
open('../../gemelo/gemelo_PGM60_cdn.html','w').write(t)
print(len(t))
