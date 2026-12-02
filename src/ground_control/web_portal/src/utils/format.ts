export function fmtNum(
  value: number | null | undefined,
  digits = 2,
  suffix = ''
): string {
  if (value === null || value === undefined || !Number.isFinite(value)) {
    return 'NA';
  }
  return `${value.toFixed(digits)}${suffix}`;
}
