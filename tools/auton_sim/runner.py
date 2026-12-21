"""Build selected local C++ routes against a host-only API, never PROS devices."""
from __future__ import annotations
import hashlib
import json
import math
import re
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
ALIASES = {"progskills": "progSkills", "awp": "soloAWP", "elim": "elims", "fourpinstack": "fourPinStack"}
HELPERS = {"startPose", "waitAuton", "routeReady", "wallReset"}
ROUTE_CONSTANTS = {
    "SOLO_AWP_REQUIRE_TOGGLE": ("bool", r"true|false"),
    "SOLO_AWP_TOGGLE_TIMEOUT_MS": ("uint32_t", r"[0-9]+[uU]?"),
}


def masked(text):
    """Preserve offsets/newlines while hiding comments and string contents."""
    pattern = r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\''
    return re.sub(pattern, lambda m: ''.join('\n' if c == '\n' else ' ' for c in m[0]), text)


def functions(text):
    clean = masked(text)
    result = {}
    for match in re.finditer(r'\b(?:void|bool|int)\s+(\w+)\s*\([^;{}]*\)\s*\{', clean):
        depth, end = 1, match.end()
        while depth and end < len(clean):
            depth += (clean[end] == '{') - (clean[end] == '}')
            end += 1
        if depth:
            raise ValueError(f"Unclosed function {match[1]}")
        result[match[1]] = (match.start(), end)
    return result


def _routines(text, found):
    return [n for n, (a, b) in found.items() if n not in HELPERS | {'cancelRoutine'} and
            re.match(r'void\s+\w+\s*\(\s*\)', text[a:b])]


def routines(source):
    text = source.read_text(encoding='utf-8')
    found = functions(text)
    return _routines(text, found)


def routine_options(routine, options=None):
    options = dict(options or {})
    if routine in ('purePursuitBenchmark', 'purePursuitReverseBenchmark'):
        # This export is already field-centered, unlike the shifted Skills route.
        for key, value in {'routeOffsetY': 0, 'matchloaderDock': False,
                           'preset': 'match', 'fieldRotationDeg': 0}.items():
            options.setdefault(key, value)
    return options


def path_assets(text, selected_text):
    """Resolve referenced PROS ASSET(name_txt) exports from this repo's static/.

    Embed exact bytes in the host executable; no USB, hardware linker, or guessed
    geometry. Missing/ambiguous files fail explicitly. Unused assets stay unused.
    """
    root = (ROOT / 'static').resolve()
    assets = {}
    for name in re.findall(r'\bASSET\s*\(\s*([A-Za-z_]\w*)\s*\)', masked(text)):
        if name in assets or not re.search(r'\b' + re.escape(name) + r'\b', selected_text):
            continue
        matches = [p for p in root.glob('*.txt') if re.sub(r'\W', '_', p.name) == name]
        if len(matches) != 1:
            raise ValueError(f'Path asset {name}: expected one matching .txt file in {root}')
        path = matches[0].resolve()
        if path.parent != root:
            raise ValueError(f'Path asset {name} must stay inside static/')
        if not 0 < path.stat().st_size <= 1024 * 1024:
            raise ValueError(f'Path asset {name} must contain 1 byte to 1 MiB')
        assets[name] = (path, path.read_bytes())
    return assets


def generate(source, routine, *, asset_snapshot=None, source_text=None):
    text = source.read_text(encoding='utf-8') if source_text is None else source_text
    clean = masked(text)
    found = functions(text)
    routine = ALIASES.get(routine.lower(), routine)
    if routine not in found or routine not in _routines(text, found):
        raise ValueError(f"Unknown no-argument autonomous function: {routine}")
    selected, pending = set(), [routine]
    while pending:
        name = pending.pop()
        if name in selected or name in HELPERS:
            continue
        selected.add(name)
        a, b = found[name]
        pending += [c for c in re.findall(r'\b(\w+)\s*\(', clean[a:b])
                    if c in found and c not in selected and c != name and c not in HELPERS]
    blocks, declarations = [], []
    selected_text = '\n'.join(clean[found[name][0]:found[name][1]] for name in selected)
    # Import small, explicitly supported declarations from the same snapshot
    # as the route. Do not copy arbitrary globals or initialize robot devices.
    constants = []
    for name, (kind, literal) in ROUTE_CONSTANTS.items():
        if not re.search(r'\b' + name + r'\b', selected_text):
            continue
        decl = re.search(rf'^[ \t]*constexpr\s+{kind}\s+{name}\s*=\s*(?:{literal})\s*;', clean, re.M)
        if not decl:
            raise ValueError(f"Expected a literal constexpr {kind} for route setting {name}")
        line = text.count('\n', 0, decl.start()) + 1
        constants.append(f'#line {line} {json.dumps(str(source))}\n{decl[0]}')
    assets = path_assets(text, selected_text)
    if asset_snapshot is not None:
        asset_snapshot.update(assets)
    asset_code = []
    for name, (_, data) in assets.items():
        asset_code.append('static uint8_t sim_bytes_' + name + '[] = {' +
                          ','.join(str(b) for b in data) + '};\n' +
                          f'static asset {name} = {{sim_bytes_{name}, sizeof(sim_bytes_{name})}};')
    call_pattern = re.compile(r'\b(?:chassis\.\w+|manualClaw\.\w+|togglePistons\.\w+|'
                              r'(?:superstructure\.claw\(\)|claw)\.(?:intakeOverride|intake|outtake|stop)|'
                              r'superstructure\.activeToggle\(\)\.alignToAlliance|'
                              r'distanceOdom\.\w+|cascade_bringup::\w+|pros::delay|'
                              r'startPose|waitAuton|wallReset|attemptMatchload|motiontest::(?:whenWithin|chainNextMotion))\s*\(')
    for name in sorted(selected, key=lambda n: found[n][0]):
        a, b = found[name]
        block, mask = text[a:b], clean[a:b]
        declarations.append(block[:mask.index('{')].strip() + ';')
        # Reject preprocessing inside extracted code: this isn't a hardware build.
        if re.search(r'^\s*#', mask, re.M):
            raise ValueError(f"Preprocessor directive inside {name} isn't supported")
        insertions = []
        # The pickup subroutine stays attributed to each of the six route callsites.
        calls = () if name == 'attemptMatchload' else call_pattern.finditer(mask, mask.index('{') + 1)
        for match in calls:
            depth, end = 1, match.end()
            while depth and end < len(mask):
                depth += (mask[end] == '(') - (mask[end] == ')')
                end += 1
            line = text.count('\n', 0, a + match.start()) + 1
            insertions += [(match.start(), f'sim::invoke({line}, [&]() {{ return '), (end, '; })')]
        for offset, addition in sorted(insertions, reverse=True):
            block = block[:offset] + addition + block[offset:]
        block = block.replace('pros::delay(', 'sim::delay(')
        blocks.append(f'#line {text.count(chr(10), 0, a)+1} {json.dumps(str(source))}\n{block}\n')
    return '#include "runtime.hpp"\n' + '\n'.join(asset_code + constants + declarations + blocks) + f'''
#line 1 "auton_sim_generated_main"
int main(int argc, char** argv) {{
    if(argc!=10 && argc!=13) return 2;
    if(argc==13 && std::string(argv[10])=="fixed") sim::enableCollisionPhysics(std::stod(argv[11]),std::stod(argv[12]));
    sim::initialize(std::stod(argv[1]),std::stod(argv[2]),std::stod(argv[3]),std::stoul(argv[4]),std::stod(argv[5]),
                    std::stoi(argv[6])!=0,std::stod(argv[7]),std::stod(argv[8]),argv[9]);
    try {{ {routine}(); sim::finishRun(); }}
    catch(const std::exception& e) {{
        sim::cancelMotion();
        motiontest::stopOutput(); cascade_bringup::stop();
        sim::event("error",e.what(),"STOPPED"); sim::frame(); return 3;
    }}
}}
'''


def validate(options):
    # Full-power, engaged travel (in/s), from the December ruler/P6 motion fit.
    defaults = {"driveScale": 1.0, "driveResponseMs": 80.0, "liftUpIps": 47.3, "liftDownIps": 75.9,
                "maxSeconds": 120, "robotCollisions": "off", "routeOffsetY": -48.0, "gripOffsetZ": -2.75,
                "fitStart": False, "gripOffsetMeasured": False, "captureRadius": 2.0, "captureHalfHeight": 2.0,
                "preset": "match", "preload": "none", "interactionMode": "nearest-combo", "scoreRadius": 6.0,
                "firstGoalId": "R-W", "firstGoalStartingPins": 0 if options.get('preset') == 'skills' else 4,
                "fieldRotationDeg": 90 if options.get('preset') == 'skills' else 0, "perimeter": "metal",
                "matchloaderDock": options.get('preset') == 'skills', "dockX": 58.8, "dockY": -11.3,
                "opticalToggle": "match"}
    unknown = set(options) - set(defaults)
    if unknown:
        raise ValueError(f"Unknown settings: {sorted(unknown)}")
    defaults.update(options)
    bounds = {"driveScale": (.1, 2), "driveResponseMs": (0, 500), "liftUpIps": (1, 100), "liftDownIps": (1, 100),
              "maxSeconds": (1, 180), "routeOffsetY": (-144, 144), "gripOffsetZ": (-24, 24),
              "captureRadius": (.1, 6), "captureHalfHeight": (.1, 6), "scoreRadius": (.1, 24),
              "dockX": (-144,144), "dockY": (-144,144)}
    for key, (lo, hi) in bounds.items():
        v = defaults[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError(f"{key} must be between {lo} and {hi}")
    if defaults['preset'] not in ('match', 'skills', 'sandbox') or defaults['preload'] not in ('pin', 'cup', 'none'):
        raise ValueError("Invalid preset/preload")
    if type(defaults['fieldRotationDeg']) is not int or defaults['fieldRotationDeg'] not in (0,90,180,270):
        raise ValueError('fieldRotationDeg must be 0, 90, 180, or 270 (counterclockwise)')
    if defaults['perimeter'] not in ('metal','portable'):
        raise ValueError('Invalid perimeter')
    if not isinstance(defaults['gripOffsetMeasured'], bool):
        raise ValueError('gripOffsetMeasured must be boolean')
    if not isinstance(defaults['matchloaderDock'], bool):
        raise ValueError('matchloaderDock must be boolean')
    if not isinstance(defaults['fitStart'], bool):
        raise ValueError('fitStart must be boolean')
    if defaults['robotCollisions'] not in ('fixed', 'off'):
        raise ValueError('robotCollisions must be fixed or off')
    if defaults['robotCollisions'] == 'fixed':
        defaults['matchloaderDock'] = False # Never combine physical contact with artificial snapping.
    if defaults['interactionMode'] not in ('nearest-combo', 'physics'):
        raise ValueError('Invalid interactionMode')
    if defaults['opticalToggle'] not in ('match', 'timeout', 'sensor-fault'):
        raise ValueError('Invalid opticalToggle scenario')
    if defaults['firstGoalId'] not in ('R-S','R-W','B-N','B-E','N-S','N-E','N-N','N-W','CENTER','SANDBOX'):
        raise ValueError('Invalid firstGoalId')
    count=defaults['firstGoalStartingPins']
    if type(count) is not int or not 0 <= count <= 10:
        raise ValueError('firstGoalStartingPins must be an integer between 0 and 10')
    return defaults


MOTION_SOURCES = ['chassis/motions/'+n+'.cpp' for n in
                  ('moveToPoint', 'moveToPose', 'turnToHeading', 'turnToPoint', 'swingToHeading', 'pursuit')]
MOTION_SOURCES += ['pid.cpp', 'util.cpp', 'pose.cpp', 'exitcondition.cpp', 'timer.cpp']


def execute(source, routine, options=None, *, trace_only=False, preview=False,
            cached_run=None, progress=lambda phase: None):
    source = Path(source).resolve()
    initial_source = source.read_bytes()
    source_text = initial_source.decode('utf-8')
    source_hash = hashlib.sha256(initial_source).hexdigest()
    requested = validate(routine_options(routine, options))
    options = ({**requested, 'robotCollisions': 'off', 'fitStart': False, 'matchloaderDock': False}
               if preview else requested)
    routine = ALIASES.get(routine.lower(), routine)
    progress('Compiling saved route')
    cache = HERE / '.cache'
    cache.mkdir(exist_ok=True)
    assets = {}
    generated = generate(source, routine, asset_snapshot=assets, source_text=source_text)
    # Cache by all local headers/compiled sources: changes never reuse stale gains.
    inputs = [HERE/'host/runtime.cpp', *[ROOT/'src/lemlib'/p for p in MOTION_SOURCES],
              *sorted((HERE/'host').rglob('*.hpp')), *sorted((HERE/'host').rglob('*.h')),
              *sorted((ROOT/'include').rglob('*.hpp'))]
    digest = hashlib.sha256(generated.encode())
    for path in inputs:
        digest.update(path.read_bytes())
    key = digest.hexdigest()[:20]
    collision_inputs = ['collision-runner.mjs','collision-world.mjs','robot-geometry.mjs','physics.mjs',
                        'field.mjs','web/field-geometry.mjs','web/assets/robot-collision.json','package-lock.json']
    physics_inputs = [*collision_inputs,'interactions.mjs','stacks.mjs','web/mechanism-pose.mjs']
    def fingerprint():
        digest = hashlib.sha256()
        for p in physics_inputs:
            digest.update((HERE/p).read_bytes())
        return digest.hexdigest()
    model_hash = fingerprint()
    run_hash = hashlib.sha256(json.dumps(
        [str(source),routine,source_hash,key,requested,model_hash,preview],sort_keys=True).encode()).hexdigest()

    def check_snapshot():
        if source.read_bytes() != initial_source:
            raise RuntimeError('Auton source was saved again during the build. Click Simulate to use the latest saved code.')
        if any(path.read_bytes() != data for path, data in assets.values()):
            raise RuntimeError('Path asset changed while building; simulate again to use the latest path')

    if not trace_only and cached_run and cached_run.get('simulationHash') == run_hash and cached_run.get('complete'):
        check_snapshot()
        return cached_run
    binary, generated_path = cache/key, cache/(key+'.cpp')
    if not binary.exists():
        generated_path.write_text(generated)
        compiler = shutil.which('clang++') or shutil.which('g++')
        if not compiler:
            raise RuntimeError('Install a C++20 compiler (macOS: xcode-select --install)')
        command = [compiler, '-std=c++20', '-O2', '-pthread', '-Wno-reorder-init-list',
                   '-I', str(HERE/'host/include'), '-I', str(HERE/'host'),
                   '-I', str(ROOT/'include'), '-I', str(ROOT/'include/lemlib'),
                   str(generated_path), str(HERE/'host/runtime.cpp'),
                   *[str(ROOT/'src/lemlib'/p) for p in MOTION_SOURCES], '-o', str(binary)]
        result = subprocess.run(command, capture_output=True, text=True, timeout=60)
        if result.returncode:
            raise RuntimeError('Host route compile failed; robot code is unchanged.\n'+result.stderr[-10000:])
    host_args = [str(options['driveScale']), str(options['liftUpIps']), str(options['liftDownIps']),
                 str(int(options['maxSeconds']*1000)),str(options['driveResponseMs']),
                 str(int(options['matchloaderDock'])),str(options['dockX']),str(options['dockY']),options['opticalToggle']]
    collision_hash = None
    progress('Running route with fixed-field collisions' if options['robotCollisions'] == 'fixed'
             else 'Running drivetrain and mechanisms')
    if options['robotCollisions'] == 'fixed':
        node = shutil.which('node')
        if not node or not (HERE/'node_modules/@dimforge/rapier3d-compat').exists():
            raise RuntimeError('Collision physics needs Node and the installed simulator dependencies')
        collision_hash = hashlib.sha256(json.dumps(options,sort_keys=True).encode()+
                                        b''.join((HERE/p).read_bytes() for p in collision_inputs)).hexdigest()
        command = [node,str(HERE/'collision-runner.mjs'),str(binary),json.dumps(options),*host_args,'fixed']
        result = subprocess.run(command,capture_output=True,text=True,cwd=HERE,
                                timeout=max(45,options['maxSeconds']*2+25))
    else:
        result = subprocess.run([str(binary),*host_args],capture_output=True,text=True,timeout=30)
    if result.returncode not in (0, 3):
        raise RuntimeError('Host route execution failed: '+result.stderr[-2000:])
    records = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
    check_snapshot()
    trace = {'schema': 1, 'routine': routine, 'sourceName': str(source), 'source': source_text,
             'sourceSha256': source_hash, 'buildHash': key, 'simulationHash': run_hash,
             'collisionHash': collision_hash,
             'pathAssets': [{'symbol': name, 'file': str(path.relative_to(ROOT)),
                             'sha256': hashlib.sha256(data).hexdigest(), 'bytes': len(data)}
                            for name, (path, data) in assets.items()],
             'settings': options, 'complete': result.returncode == 0,
             'frames': [], 'events': [], 'motions': []}
    for record in records:
        kind = record.pop('record')
        if kind == 'frame':
            # Startup can set pose several times at t=0; last sample is authoritative.
            if trace['frames'] and trace['frames'][-1]['t'] == record['t']:
                trace['frames'][-1] = record
            else:
                trace['frames'].append(record)
        elif kind == 'config':
            trace['config'] = record
        else:
            trace['events' if kind == 'event' else 'motions'].append(record)
    if not trace['frames']:
        raise RuntimeError('Routine produced no pose/time samples; add an explicit starting pose')
    if trace_only:
        return trace
    if preview:
        trace.update(preview=True, requestedSettings=requested)
    node = shutil.which('node')
    if not node or not (HERE/'node_modules/@dimforge/rapier3d-compat').exists():
        raise RuntimeError('Node/dependencies missing. Run npm ci --ignore-scripts in tools/auton_sim')
    # Physics is fed a trace, not source or hardware access. Save provenance with results.
    progress('Preparing quick playback' if preview else 'Simulating field pieces and scoring')
    physics = subprocess.run([node, str(HERE/'physics.mjs')], input=json.dumps(trace),
                             capture_output=True, text=True, timeout=90, cwd=HERE)
    if physics.returncode:
        raise RuntimeError('Object physics failed: '+physics.stderr[-4000:])
    run = json.loads(physics.stdout)
    progress('Saving playback')
    check_snapshot()
    if fingerprint() != model_hash:
        raise RuntimeError('Simulator model changed while building; simulate again to use the latest model')
    if not preview:
        run_dir = HERE/'runs'
        run_dir.mkdir(exist_ok=True)
        (run_dir/'latest.json').write_text(json.dumps(run, separators=(',', ':')))
    return run
