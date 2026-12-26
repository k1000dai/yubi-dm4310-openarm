"""Write src/recipe.json (ops with stepwise reference volumes) and src/REF_new_parts_offline.step. The other src/*.step inputs are unchanged."""
import sys, json
sys.path.insert(0, '/home/claude/scripts')
import cadlib as C, recipe as RC, build_ocp as B, verify as V
DST = '/mnt/user-data/outputs/yubi_dm4310_openarm/src'
rec = RC.build_recipe()
sh = {'CASE_DM4310': B.run_ops(rec['CASE_DM4310'], base=B.yubiD('NAUO4')), 'MOTOR HUB_DM4310': B.run_ops(rec['MOTOR HUB_DM4310']), 'LINK_J7': B.run_ops(rec['LINK_J7'])}
out = {'params': RC.P, 'parts': rec, 'A2D': RC.A2D, 'stator_bolts': RC.stator_bolts(),
       'ref_volumes_mm3': {k: round(C.volume(v), 2) for k, v in sh.items()},
       'ref_bbox_mm': {k: [round(float(x), 3) for x in C.bbox(v)] for k, v in sh.items()}}
json.dump(out, open(DST + '/recipe.json', 'w'), indent=1)
parts = V.load_parts()
C.write_step_assembly([(p['name'] + '_REF', p['shape'], None) for p in parts if p['group'] == 'new'], DST + '/REF_new_parts_offline.step', 'REF_new_parts_offline')
print(out['ref_volumes_mm3'], out['ref_bbox_mm']['LINK_J7'], len(rec['LINK_J7']))
for o in rec['LINK_J7'][:3]: print(o)
