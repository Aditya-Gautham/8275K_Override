// Simulator defaults only; never transform the autonomous source coordinates.
export const defaultFieldRotation = preset => preset === 'skills' ? 90 : 0;
export const defaultStartingPins = preset => preset === 'skills' ? 0 : 4;

export function routineFieldPreset(routine) {
  if (['progSkills', 'skills'].includes(routine)) return 'skills';
  if (['elims', 'soloAWP', 'fourPinStack', 'leftQual', 'rightQual', 'purePursuitBenchmark'].includes(routine)) return 'match';
  return null; // Diagnostics/custom routes retain the operator's selected field.
}

export function routineFrameSettings(routine) {
  if (routine === 'purePursuitBenchmark') return {routeOffsetY: 0, matchloaderDock: false};
  // Restore the existing route frame when returning from the field-centered test.
  if (routineFieldPreset(routine)) return {routeOffsetY: -48};
  return {};
}

export const routineLabel = routine => routine === 'purePursuitBenchmark' ? 'Pure Pursuit Benchmark' : routine;

export const rotationToggleState = degrees => ({
  checked: degrees === 90,
  indeterminate: degrees !== 0 && degrees !== 90,
});
