#!/usr/bin/env python3
"""Generate reproducible simulator-only collision evidence without editing routes."""
import hashlib
import json
from pathlib import Path
import tempfile
import time
from runner import HERE,ROOT,execute

def summary(run,elapsed):
    return {'complete':run['complete'],'generationSeconds':round(elapsed,3),
            'simulatedSeconds':run['frames'][-1]['t']/1000,
            'sourceSha256':run['sourceSha256'],'buildHash':run['buildHash'],'collisionHash':run['collisionHash'],
            'maxPenetrationIn':max(f.get('maxPenetrationIn',0) for f in run['frames']),
            'contacts':sorted({e['obstacleId'] for e in run['events'] if e['type']=='collision'}),
            'faults':[e for e in run['events'] if e['type']=='error'],
            'motions':[{'line':m['line'],'kind':m['kind'],'exit':m['exit'],'elapsedMs':m['end']-m['start'],
                        'contacts':m.get('contactObstacles',[])} for m in run['motions']]}

def main():
    output=HERE/'runs/collision-validation';output.mkdir(parents=True,exist_ok=True)
    source=ROOT/'src/autons.cpp';original=source.read_bytes();results={}
    # One frozen source snapshot across modes, even while another editor is open.
    with tempfile.TemporaryDirectory() as folder:
        snapshot=Path(folder)/'autons.cpp';snapshot.write_bytes(original)
        for routine in ['purePursuitBenchmark','progSkills','fourPinStack']:
            for mode in ['off','fixed']:
                settings={'robotCollisions':mode,'preset':'match' if routine=='purePursuitBenchmark' else 'skills'}
                start=time.perf_counter();run=execute(snapshot,routine,settings)
                key=routine+'-'+mode;results[key]=summary(run,time.perf_counter()-start)
                (output/(key+'.json')).write_text(json.dumps(run,separators=(',',':')))
                print(key,json.dumps(results[key]),flush=True)
        start=time.perf_counter()
        run=execute(HERE/'examples/collision_checks.cpp','sixtySecondCollisionRun',
                    {'robotCollisions':'fixed','preset':'sandbox','routeOffsetY':0,'maxSeconds':65})
        results['60-second-stress']=summary(run,time.perf_counter()-start)
        (output/'60-second-stress.json').write_text(json.dumps(run,separators=(',',':')))
        print('60-second-stress',json.dumps(results['60-second-stress']),flush=True)
    results['sourceChangedDuringValidation']=source.read_bytes()!=original
    results['sourceSnapshotSha256']=hashlib.sha256(original).hexdigest()
    (output/'summary.json').write_text(json.dumps(results,indent=2))
    print('Saved evidence:',output,flush=True)

if __name__=='__main__':main()
