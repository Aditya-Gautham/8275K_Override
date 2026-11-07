// Simulator defaults only; never transform the autonomous source coordinates.
export const defaultFieldRotation = preset => preset === 'skills' ? 90 : 0;

export function routineFieldPreset(routine) {
  if (['progSkills', 'skills'].includes(routine)) return 'skills';
  if (['elims', 'soloAWP', 'leftQual', 'rightQual'].includes(routine)) return 'match';
  return null; // Diagnostics/custom routes retain the operator's selected field.
}

export const rotationToggleState = degrees => ({
  checked: degrees === 90,
  indeterminate: degrees !== 0 && degrees !== 90,
});
