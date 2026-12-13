from hidden import run,SPEC
import csv
with open('autonomous.csv','w') as output:
    fields='family profile rotation status coverage moves turns flights cost checks priced hits path_refs peak_KiB'.split()
    writer=csv.DictWriter(output,fieldnames=fields,extrasaction='ignore')
    writer.writeheader()
    for family in SPEC['held_out']:
        for turns in (True,False):
            r=run('held_out',family,'I',.5,rotation_enabled=turns)
            assert not r['flights'] and not r['transitions'] and r['status']!='COMPLETE'
            writer.writerow(dict(r,rotation=turns))
            output.flush()
