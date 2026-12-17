import {compareSeries, type Point} from './labStats';

export type ConditionAxis = 'x' | 'y';
export type ReferenceKind = 'external' | 'device';
export type DataKind = 'measured' | 'synthetic' | 'unclassified';

export type ThreePointWindow = {
  beforeStart: number;
  beforeDuration: number;
  afterDuration: number;
  minimumCoverage: number;
};

export type ThreePointTrialInput = {
  id: string;
  label: string;
  study: string;
  model: string;
  device: string;
  purpose: string;
  channel: string;
  unit: string;
  x: string;
  y: string;
  referenceKind: ReferenceKind;
  dataKind?: DataKind;
  bound: number | null;
  delay: number;
  tolerance: number;
  deviceDelay: number;
  prediction: Point[];
  reference: Point[];
  devicePoints?: Point[];
};

export type ThreePointStudyInput = {
  trials: [ThreePointTrialInput, ThreePointTrialInput, ThreePointTrialInput];
  axis: ConditionAxis;
  window: ThreePointWindow;
};

export type WindowCoverage = {
  start: number;
  end: number;
  referenceCount: number;
  pairedCount: number;
  coverage: number;
};

export type ThreePointTrialResult = {
  id: string;
  label: string;
  position: number;
  positionText: string;
  fixedCondition: string;
  before: number;
  final: number;
  change: number;
  beforeWindow: WindowCoverage;
  afterWindow: WindowCoverage;
  effectiveCoverage: number;
  referenceKind: ReferenceKind;
  dataKind: DataKind;
};

export type BoundedValue = {
  value: number;
  lower: number | null;
  upper: number | null;
};

export type DifferenceMetric = {
  before: BoundedValue;
  change: BoundedValue;
  final: BoundedValue;
  cancellation: number | null;
  cancellationLabel: string;
  cancellationConfirmed: boolean;
};

export type RmsMetric = {
  before: BoundedValue;
  change: BoundedValue;
  final: BoundedValue;
};

export type ThreePointStudyResult = {
  study: string;
  model: string;
  device: string;
  purpose: string;
  channel: string;
  unit: string;
  axis: ConditionAxis;
  dataKind: DataKind;
  referenceKind: ReferenceKind;
  bound: number | null;
  window: ThreePointWindow;
  positions: [number, number, number];
  trials: [ThreePointTrialResult, ThreePointTrialResult, ThreePointTrialResult];
  mean: DifferenceMetric;
  antisymmetric: DifferenceMetric;
  curvature: DifferenceMetric;
  rms: RmsMetric;
  minimumCoverage: number;
  coveragePassed: boolean;
};

type ParsedCondition = {value: number; unit: string};
type Values = [number, number, number];

const EPSILON = 1e-12;

export function parseCondition(text: string): ParsedCondition | null {
  const trimmed = String(text).trim();
  const match = trimmed.match(/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?/);
  if (!match) return null;
  const value = Number(match[0]);
  return Number.isFinite(value) ? {value, unit: trimmed.slice(match[0].length).trim()} : null;
}

export function parseConditionValue(text: string): number | null {
  return parseCondition(text)?.value ?? null;
}

function mean(values: number[]) {
  if (!values.length) throw new Error('没有可用于计算均值的配对帧。');
  return values.reduce((sum, value) => sum + value, 0) / values.length;
}

function rms(values: Values) {
  return Math.sqrt(mean(values.map(value => value * value)));
}

function sameNumber(left: number, right: number) {
  return Math.abs(left - right) <= 1e-9 * Math.max(1, Math.abs(left), Math.abs(right));
}

function sameBound(left: number | null, right: number | null) {
  return left === null || right === null ? left === right : sameNumber(left, right);
}

function sameCondition(left: string, right: string) {
  const leftParsed = parseCondition(left);
  const rightParsed = parseCondition(right);
  if (leftParsed && rightParsed) {
    return leftParsed.unit.toLowerCase() === rightParsed.unit.toLowerCase() &&
      sameNumber(leftParsed.value, rightParsed.value);
  }
  return left.trim() === right.trim();
}

function validateWindow(window: ThreePointWindow) {
  const {beforeStart, beforeDuration, afterDuration, minimumCoverage} = window;
  if (!Number.isFinite(beforeStart) || beforeStart < 0) throw new Error('前窗起点必须为非负秒数。');
  if (!Number.isFinite(beforeDuration) || beforeDuration <= 0) throw new Error('前窗时长必须大于零。');
  if (!Number.isFinite(afterDuration) || afterDuration <= 0) throw new Error('末窗时长必须大于零。');
  if (!Number.isFinite(minimumCoverage) || minimumCoverage < 0 || minimumCoverage > 1) {
    throw new Error('覆盖率下限必须在 0% 到 100% 之间。');
  }
}

function validateTrials(trials: ThreePointTrialInput[], axis: ConditionAxis) {
  if (trials.length !== 3) throw new Error('三点分析必须选择三个试次。');
  if (new Set(trials.map(trial => trial.id)).size !== 3) throw new Error('三个位置必须选择不同试次。');

  const first = trials[0];
  for (const trial of trials.slice(1)) {
    for (const [name, left, right] of [
      ['研究名称', first.study, trial.study],
      ['模型版本', first.model, trial.model],
      ['设备', first.device, trial.device],
      ['数据用途', first.purpose, trial.purpose],
      ['通道名称', first.channel, trial.channel],
      ['通道单位', first.unit, trial.unit],
      ['参考类型', first.referenceKind, trial.referenceKind],
      ['数据属性', first.dataKind ?? 'unclassified', trial.dataKind ?? 'unclassified'],
    ] as const) {
      if (left !== right) throw new Error(`三个试次的${name}必须一致。`);
    }
    if (!sameNumber(first.delay, trial.delay) || !sameNumber(first.tolerance, trial.tolerance) ||
        !sameNumber(first.deviceDelay, trial.deviceDelay) || !sameBound(first.bound, trial.bound)) {
      throw new Error('三个试次的时间延后、配对容差和参考误差界必须一致。');
    }
  }

  for (const trial of trials) {
    if (trial.bound !== null && (!Number.isFinite(trial.bound) || trial.bound < 0)) {
      throw new Error('参考误差界必须为未声明或非负数值。');
    }
  }

  const fixedAxis = axis === 'x' ? 'y' : 'x';
  if (!trials.every(trial => sameCondition(trial[fixedAxis], first[fixedAxis]))) {
    throw new Error(`三个试次的条件 ${fixedAxis.toUpperCase()} 必须保持一致。`);
  }

  const dataKinds = new Set(trials.map(trial => trial.dataKind ?? 'unclassified'));
  if (dataKinds.has('measured') && dataKinds.has('synthetic')) {
    throw new Error('实测与合成试次不能混在同一三点分析中。');
  }

  const ordered = trials.map(trial => {
    const condition = parseCondition(trial[axis]);
    if (!condition) throw new Error(`试次“${trial.label}”的条件 ${axis.toUpperCase()} 不是可排序数值。`);
    return {trial, position: condition.value, unit: condition.unit};
  }).sort((left, right) => left.position - right.position);
  if (new Set(ordered.map(item => item.unit.toLowerCase())).size !== 1) {
    throw new Error(`条件 ${axis.toUpperCase()} 的数值单位不一致，不能直接计算等距位置。`);
  }

  const [left, middle, right] = ordered;
  const spacingLeft = middle.position - left.position;
  const spacingRight = right.position - middle.position;
  if (spacingLeft <= 0 || spacingRight <= 0) throw new Error('三个位置必须互不相同并严格递增。');
  const spacingTolerance = 1e-6 * Math.max(1, Math.abs(spacingLeft), Math.abs(spacingRight));
  if (Math.abs(spacingLeft - spacingRight) > spacingTolerance) {
    throw new Error('三个位置不等距，无法按三点差分分析。');
  }
  return ordered as [
    {trial: ThreePointTrialInput; position: number; unit: string},
    {trial: ThreePointTrialInput; position: number; unit: string},
    {trial: ThreePointTrialInput; position: number; unit: string},
  ];
}

function windowStats(
  start: number,
  end: number,
  referencePoints: Point[],
  pairs: ReturnType<typeof compareSeries>['pairs'],
  includeStart = true,
) {
  const inWindow = (time: number) =>
    (includeStart ? time >= start - EPSILON : time > start + EPSILON) && time <= end + EPSILON;
  const referenceCount = referencePoints.filter(point =>
    Number.isFinite(point.time) && inWindow(point.time)
  ).length;
  const selected = pairs.filter(point => inWindow(point.time));
  if (selected.length < 2) throw new Error(`时间窗 ${start.toFixed(3)}–${end.toFixed(3)} s 内有效配对帧少于 2。`);
  return {
    value: mean(selected.map(point => point.predicted - point.observed)),
    coverage: {
      start,
      end,
      referenceCount,
      pairedCount: selected.length,
      coverage: referenceCount ? Math.min(1, selected.length / referenceCount) : 0,
    },
  };
}

function analyzeTrace(trial: ThreePointTrialInput, window: ThreePointWindow) {
  const comparison = compareSeries(
    trial.prediction,
    trial.reference,
    trial.delay,
    trial.tolerance,
    trial.devicePoints,
    trial.deviceDelay,
    trial.bound ?? 0,
  );
  if (!comparison.pairs.length) throw new Error(`试次“${trial.label}”没有预测与参考的有效配对帧。`);

  let seriesStart = Infinity;
  let seriesEnd = -Infinity;
  for (const point of trial.reference) {
    if (!Number.isFinite(point.time)) continue;
    seriesStart = Math.min(seriesStart, point.time);
    seriesEnd = Math.max(seriesEnd, point.time);
  }
  if (!Number.isFinite(seriesStart) || !Number.isFinite(seriesEnd)) {
    throw new Error(`试次“${trial.label}”缺少有效参考时间。`);
  }
  const beforeStart = seriesStart + window.beforeStart;
  const beforeEnd = beforeStart + window.beforeDuration;
  const afterEnd = seriesEnd;
  const afterStart = afterEnd - window.afterDuration;
  if (beforeStart < seriesStart || beforeEnd > seriesEnd) {
    throw new Error(`试次“${trial.label}”的前窗超出参考数据范围。`);
  }
  if (afterStart < seriesStart) {
    throw new Error(`试次“${trial.label}”的数据不足以覆盖末窗时长。`);
  }
  if (beforeEnd > afterStart) {
    throw new Error(`试次“${trial.label}”的前窗 ${beforeStart.toFixed(3)}–${beforeEnd.toFixed(3)} s ` +
      `与末窗 ${afterStart.toFixed(3)}–${afterEnd.toFixed(3)} s 重叠。`);
  }

  const before = windowStats(beforeStart, beforeEnd, trial.reference, comparison.pairs, true);
  const sharedBoundary = Math.abs(afterStart - beforeEnd) <= EPSILON;
  const after = windowStats(afterStart, afterEnd, trial.reference, comparison.pairs, !sharedBoundary);
  return {
    before: before.coverage,
    after: after.coverage,
    values: {
      before: before.value,
      final: after.value,
      change: after.value - before.value,
    },
  };
}

function boundedValue(value: number, uncertainty: number | null): BoundedValue {
  const snap = (item: number) => Math.abs(item) <= EPSILON ? 0 : item;
  return {
    value,
    lower: uncertainty === null ? null : snap(value - uncertainty),
    upper: uncertainty === null ? null : snap(value + uncertainty),
  };
}

function rmsValue(values: Values, uncertainty: number | null): BoundedValue {
  const value = rms(values);
  if (uncertainty === null) return {value, lower: null, upper: null};
  const lower = Math.sqrt(mean(values.map(item => Math.max(0, Math.abs(item) - uncertainty) ** 2)));
  const upper = Math.sqrt(mean(values.map(item => (Math.abs(item) + uncertainty) ** 2)));
  return {
    value,
    lower: Math.abs(lower) <= EPSILON ? 0 : lower,
    upper: Math.abs(upper) <= EPSILON ? 0 : upper,
  };
}

function differenceMetric(
  beforeValue: number,
  changeValue: number,
  finalValue: number,
  beforeUncertainty: number | null,
  changeUncertainty: number | null,
  finalUncertainty: number | null,
  coveragePassed: boolean,
): DifferenceMetric {
  const before = boundedValue(beforeValue, beforeUncertainty);
  const change = boundedValue(changeValue, changeUncertainty);
  const final = boundedValue(finalValue, finalUncertainty);
  const denominator = Math.abs(beforeValue) + Math.abs(changeValue);
  const rawCancellation = denominator <= EPSILON ? null : 1 - Math.abs(finalValue) / denominator;
  const cancellation = rawCancellation === null ? null : Math.min(1, Math.max(0, rawCancellation));
  const strictlyOpposite = beforeUncertainty !== null && changeUncertainty !== null &&
    ((before.upper! < 0 && change.lower! > 0) || (before.lower! > 0 && change.upper! < 0));
  const cancellationConfirmed = cancellation !== null && coveragePassed && strictlyOpposite;
  const ratioText = cancellation === null ? '两项一致' : `${(cancellation * 100).toFixed(2)}%`;
  const suffix = cancellation === null ? '' :
    beforeUncertainty === null ? ' · 误差界未声明' :
    !coveragePassed ? ' · 覆盖不足' :
    !strictlyOpposite ? ' · 方向未确认' : ' · 方向已确认';
  return {
    before,
    change,
    final,
    cancellation,
    cancellationLabel: `${ratioText}${suffix}`,
    cancellationConfirmed,
  };
}

function meanValue(values: Values) {
  return mean(values);
}

function endpointHalfDifference(values: Values) {
  return (values[2] - values[0]) / 2;
}

function midpointDeviation(values: Values) {
  return values[1] - (values[0] + values[2]) / 2;
}

export function analyzeThreePointStudy(input: ThreePointStudyInput): ThreePointStudyResult {
  validateWindow(input.window);
  const ordered = validateTrials(input.trials, input.axis);
  const traces = ordered.map(({trial, position}) => {
    const trace = analyzeTrace(trial, input.window);
    return {
      id: trial.id,
      label: trial.label,
      position,
      positionText: trial[input.axis],
      fixedCondition: trial[input.axis === 'x' ? 'y' : 'x'],
      before: trace.values.before,
      final: trace.values.final,
      change: trace.values.change,
      beforeWindow: trace.before,
      afterWindow: trace.after,
      effectiveCoverage: Math.min(trace.before.coverage, trace.after.coverage),
      referenceKind: trial.referenceKind,
      dataKind: trial.dataKind ?? 'unclassified',
    } satisfies ThreePointTrialResult;
  }) as [ThreePointTrialResult, ThreePointTrialResult, ThreePointTrialResult];

  const beforeValues: Values = [traces[0].before, traces[1].before, traces[2].before];
  const changeValues: Values = [traces[0].change, traces[1].change, traces[2].change];
  const finalValues: Values = [traces[0].final, traces[1].final, traces[2].final];
  const minimumCoverage = Math.min(...traces.map(trace => trace.effectiveCoverage));
  const coveragePassed = minimumCoverage >= input.window.minimumCoverage;
  const referenceBound = ordered[0].trial.bound;
  const bBound = referenceBound;
  const rBound = referenceBound === null ? null : 2 * referenceBound;
  const fBound = referenceBound;

  const difference = (
    aggregate: (values: Values) => number,
    bUncertainty: number | null,
    rUncertainty: number | null,
    fUncertainty: number | null,
  ) => differenceMetric(
    aggregate(beforeValues),
    aggregate(changeValues),
    aggregate(finalValues),
    bUncertainty,
    rUncertainty,
    fUncertainty,
    coveragePassed,
  );

  const meanMetric = difference(meanValue, bBound, rBound, fBound);
  const antisymmetricMetric = difference(
    endpointHalfDifference,
    bBound,
    rBound,
    fBound,
  );
  const curvatureMetric = difference(
    midpointDeviation,
    bBound === null ? null : 2 * bBound,
    rBound === null ? null : 2 * rBound,
    fBound === null ? null : 2 * fBound,
  );
  const dataKinds = new Set(ordered.map(({trial}) => trial.dataKind ?? 'unclassified'));
  const dataKind: DataKind = dataKinds.size === 1 ? [...dataKinds][0] : 'unclassified';

  return {
    study: ordered[0].trial.study,
    model: ordered[0].trial.model,
    device: ordered[0].trial.device,
    purpose: ordered[0].trial.purpose,
    channel: ordered[0].trial.channel,
    unit: ordered[0].trial.unit,
    axis: input.axis,
    dataKind,
    referenceKind: ordered[0].trial.referenceKind,
    bound: referenceBound,
    window: input.window,
    positions: ordered.map(({position}) => position) as Values,
    trials: traces,
    mean: meanMetric,
    antisymmetric: antisymmetricMetric,
    curvature: curvatureMetric,
    rms: {
      before: rmsValue(beforeValues, bBound),
      change: rmsValue(changeValues, rBound),
      final: rmsValue(finalValues, fBound),
    },
    minimumCoverage,
    coveragePassed,
  };
}

function csvField(value: string | number | null) {
  const text = value === null ? '' : String(value);
  return /[",\r\n]/.test(text) ? `"${text.replaceAll('"', '""')}"` : text;
}

function boundedCsv(value: BoundedValue) {
  return [value.value, value.lower, value.upper];
}

export function threePointCsv(result: ThreePointStudyResult) {
  const header = [
    'record_type', 'study', 'model', 'device', 'purpose', 'channel', 'unit', 'axis',
    'data_kind', 'reference_kind', 'position', 'label', 'b_value', 'b_lower', 'b_upper',
    'r_value', 'r_lower', 'r_upper', 'f_value', 'f_lower', 'f_upper',
    'before_pairs', 'before_reference', 'before_coverage', 'after_pairs', 'after_reference',
    'after_coverage', 'metric', 'cancellation', 'cancellation_confirmed',
  ];
  const metadata = [
    result.study, result.model, result.device, result.purpose, result.channel, result.unit,
    result.axis, result.dataKind, result.referenceKind,
  ];
  const rows = [header, ...result.trials.map(trial => [
    'trial', ...metadata, trial.position, trial.label,
    ...boundedCsv({value: trial.before, lower: null, upper: null}),
    ...boundedCsv({value: trial.change, lower: null, upper: null}),
    ...boundedCsv({value: trial.final, lower: null, upper: null}),
    trial.beforeWindow.pairedCount, trial.beforeWindow.referenceCount, trial.beforeWindow.coverage,
    trial.afterWindow.pairedCount, trial.afterWindow.referenceCount, trial.afterWindow.coverage,
    '', '', '',
  ])];
  for (const [name, metric] of [
    ['mean', result.mean],
    ['antisymmetric_endpoint_half_difference', result.antisymmetric],
    ['midpoint_deviation', result.curvature],
  ] as const) {
    rows.push([
      'difference', ...metadata, '', '', ...boundedCsv(metric.before), ...boundedCsv(metric.change),
      ...boundedCsv(metric.final), '', '', '', '', '', '', name,
      metric.cancellation, metric.cancellationConfirmed ? 'yes' : 'no',
    ]);
  }
  rows.push([
    'rms', ...metadata, '', '', ...boundedCsv(result.rms.before), ...boundedCsv(result.rms.change),
    ...boundedCsv(result.rms.final), '', '', '', '', '', '', 'rms', '', '',
  ]);
  return rows.map(row => row.map(csvField).join(',')).join('\r\n') + '\r\n';
}
