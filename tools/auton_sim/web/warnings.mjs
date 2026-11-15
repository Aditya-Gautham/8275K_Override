// Filter the display only; preserve the full warning list in exported runs.
export function timeoutWarnings(warnings) {
  return warnings.filter(warning => warning.code === 'CONTACT_TIMEOUT' ||
    (warning.code === 'MOTION' && /\bTIMEOUT\b/.test(warning.text)) ||
    (warning.code === 'SOURCE' && /\btimed[ -]out\b/i.test(warning.text)))
    .sort((a, b) => a.t - b.t);
}
