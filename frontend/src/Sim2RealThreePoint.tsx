import {useEffect, useMemo, useState} from 'react';
import {Download, FolderOpen, RefreshCw} from 'lucide-react';
import {archive, download, unpack, type Trial} from './labData';
import type {Point} from './labStats';
import {
  analyzeThreePointStudy,
  parseCondition,
  parseConditionValue,
  threePointCsv,
  type ConditionAxis,
  type DataKind,
  type BoundedValue,
  type ReferenceKind,
  type ThreePointStudyResult,
  type ThreePointTrialInput,
  type ThreePointWindow,
} from './sim2realAnalysis';

type Candidate = {
  trial: Trial;
  prediction: Point[];
  reference: Point[];
  devicePoints?: Point[];
  referenceKind: ReferenceKind;
  dataKind: DataKind;
  referenceLabel: string;
};

type CandidateGroup = {
  key: string;
  candidates: Candidate[];
  label: string;
};

type Props = {
  records: number;
  openTrial: (id: string) => void;
};

const message = (reason: unknown) => reason instanceof Error ? reason.message : String(reason);
const number = (value: number, digits = 4) =>
  Math.abs(value) <= 1e-12 ? 0 : Number(value.toPrecision(digits));
const percent = (value: number) => `${(value * 100).toFixed(1)}%`;

function channelOf(loaded: Awaited<ReturnType<typeof unpack>>, channel: string, unit: string) {
  const matches = (point: {name: string; unit: string}) => point.name === channel && point.unit === unit;
  return loaded.a.series.find(matches);
}

async function loadCandidates() {
  const trials = await archive(store => store.getAll()) as Trial[];
  const results: Candidate[] = [];
  const failures: string[] = [];
  for (const trial of trials) {
    try {
      const loaded = await unpack(trial);
      const prediction = channelOf(loaded, trial.channel, trial.unit);
      const referenceSeries = loaded.c?.series.find(item => item.name === trial.channel && item.unit === trial.unit);
      const deviceSeries = loaded.b.series.find(item => item.name === trial.channel && item.unit === trial.unit);
      if (!prediction) throw new Error(`缺少预测通道 ${trial.channel}[${trial.unit}]`);
      if (loaded.c && !referenceSeries) throw new Error(`缺少外部参考通道 ${trial.channel}[${trial.unit}]`);
      if (!deviceSeries) throw new Error(`缺少设备通道 ${trial.channel}[${trial.unit}]`);
      results.push({
        trial,
        prediction: prediction.points,
        reference: loaded.c ? referenceSeries!.points : deviceSeries.points,
        devicePoints: loaded.c ? deviceSeries.points : undefined,
        referenceKind: loaded.c ? 'external' : 'device',
        dataKind: trial.dataKind ?? 'unclassified',
        referenceLabel: loaded.c ? `外部参考${trial.standard ? ` · ${trial.standard}` : ''}` : `设备参考 · ${trial.device || '未命名设备'}`,
      });
    } catch (reason) {
      failures.push(`${trial.study} / ${trial.trial}: ${message(reason)}`);
    }
  }
  return {candidates: results, failures};
}

function groupCandidates(candidates: Candidate[]): CandidateGroup[] {
  const groups = new Map<string, Candidate[]>();
  for (const candidate of candidates) {
    const trial = candidate.trial;
    const key = JSON.stringify([
      trial.study, trial.model, trial.channel, trial.unit, candidate.referenceKind,
      trial.device, trial.purpose, trial.standard, trial.delay, trial.tolerance, trial.deviceDelay, trial.bound,
      candidate.dataKind,
    ]);
    groups.set(key, [...(groups.get(key) ?? []), candidate]);
  }
  return [...groups].filter(([, items]) => items.length >= 3).map(([key, items]) => {
    const trial = items[0].trial;
    return {
      key,
      candidates: items.sort((left, right) =>
        left.trial.created.localeCompare(right.trial.created) || left.trial.id.localeCompare(right.trial.id)),
      label: `${trial.study} · ${trial.model} · ${trial.device} · ${trial.purpose} · ${trial.channel}[${trial.unit}] · ${items[0].referenceLabel}`,
    };
  }).sort((left, right) => left.label.localeCompare(right.label, 'zh-CN'));
}

function position(candidate: Candidate, axis: ConditionAxis) {
  return parseConditionValue(candidate.trial[axis]);
}

function fixedCondition(candidate: Candidate, axis: ConditionAxis) {
  return candidate.trial[axis === 'x' ? 'y' : 'x'].trim();
}

function likelyUnsigned(channel: string) {
  return /总|模长|范数|幅度|norm|magnitude/i.test(channel);
}

function bestTriplet(group: CandidateGroup | undefined, axis: ConditionAxis) {
  if (!group) return [];
  const items = group.candidates
    .filter(candidate => position(candidate, axis) !== null)
    .sort((left, right) => position(left, axis)! - position(right, axis)!);
  for (let left = 0; left < items.length - 2; left++) {
    for (let middle = left + 1; middle < items.length - 1; middle++) {
      for (let right = middle + 1; right < items.length; right++) {
        const a = position(items[left], axis)!;
        const b = position(items[middle], axis)!;
        const c = position(items[right], axis)!;
        const units = [items[left], items[middle], items[right]]
          .map(item => parseCondition(item.trial[axis])?.unit.toLowerCase());
        if (new Set(units).size !== 1) continue;
        const equal = Math.abs((b - a) - (c - b)) <= 1e-6 * Math.max(1, Math.abs(c - a));
        if (!equal) continue;
        const fixed = fixedCondition(items[left], axis);
        if ([items[middle], items[right]].every(item => fixedCondition(item, axis) === fixed)) {
          return [items[left], items[middle], items[right]];
        }
      }
    }
  }
  return [];
}

function chooseAxis(group: CandidateGroup | undefined): ConditionAxis {
  const distinct = (axis: ConditionAxis) => new Set(group?.candidates
    .map(candidate => position(candidate, axis))
    .filter((value): value is number => value !== null)).size;
  return distinct('x') >= distinct('y') ? 'x' : 'y';
}

function trialInput(candidate: Candidate): ThreePointTrialInput {
  const trial = candidate.trial;
  return {
    id: trial.id,
    label: `${trial.trial} · ${new Date(trial.created).toLocaleString()}`,
    study: trial.study,
    model: trial.model,
    device: trial.device,
    purpose: trial.purpose,
    channel: trial.channel,
    unit: trial.unit,
    x: trial.x,
    y: trial.y,
    referenceKind: candidate.referenceKind,
    dataKind: candidate.dataKind,
    bound: trial.bound,
    delay: trial.delay,
    tolerance: trial.tolerance,
    deviceDelay: trial.deviceDelay,
    prediction: candidate.prediction,
    reference: candidate.reference,
    devicePoints: candidate.devicePoints,
  };
}

function evidenceLabel(kind: DataKind) {
  if (kind === 'synthetic') return '合成样例 · 仅验证统计流程';
  if (kind === 'measured') return '实测数据 · 以归档来源为准';
  return '数据属性未声明 · 不得表述为成功实测';
}

function boundedText(value: BoundedValue, unit: string) {
  if (value.lower === null || value.upper === null) return '未声明误差界';
  return `[${number(value.lower)}, ${number(value.upper)}] ${unit}`;
}

export default function Sim2RealThreePoint({records, openTrial}: Props) {
  const [candidates, setCandidates] = useState<Candidate[]>([]);
  const [failures, setFailures] = useState<string[]>([]);
  const [groupKey, setGroupKey] = useState('');
  const [axis, setAxis] = useState<ConditionAxis>('x');
  const [ids, setIds] = useState<string[]>([]);
  const [beforeStart, setBeforeStart] = useState('0');
  const [beforeDuration, setBeforeDuration] = useState('2');
  const [afterDuration, setAfterDuration] = useState('3');
  const [minimumCoverage, setMinimumCoverage] = useState('90');
  const [result, setResult] = useState<ThreePointStudyResult | null>(null);
  const [busy, setBusy] = useState(true);
  const [error, setError] = useState('');

  const groups = useMemo(() => groupCandidates(candidates), [candidates]);
  const group = groups.find(item => item.key === groupKey);
  const selected = ids.map(id => group?.candidates.find(candidate => candidate.trial.id === id))
    .filter((candidate): candidate is Candidate => !!candidate);
  const channelSample = selected[0]?.trial ?? group?.candidates[0].trial;

  function selectGroup(next: CandidateGroup | undefined, nextAxis = chooseAxis(next)) {
    setGroupKey(next?.key ?? '');
    setAxis(nextAxis);
    setIds(bestTriplet(next, nextAxis).map(candidate => candidate.trial.id));
    setResult(null);
    setError('');
  }

  async function reload() {
    setBusy(true);
    setError('');
    setResult(null);
    try {
      const loaded = await loadCandidates();
      setCandidates(loaded.candidates);
      setFailures(loaded.failures);
      const nextGroups = groupCandidates(loaded.candidates);
      const current = nextGroups.find(item => item.key === groupKey) ?? nextGroups[0];
      selectGroup(current);
    } catch (reason) {
      setError(message(reason));
    } finally {
      setBusy(false);
    }
  }

  useEffect(() => {void reload();}, []);

  function setTrial(index: number, id: string) {
    setIds(old => {
      const next = [old[0] ?? '', old[1] ?? '', old[2] ?? ''];
      next[index] = id;
      return next;
    });
    setResult(null);
    setError('');
  }

  function changeAxis(next: ConditionAxis) {
    setAxis(next);
    setIds(bestTriplet(group, next).map(candidate => candidate.trial.id));
    setResult(null);
    setError('');
  }

  function analyze() {
    setError('');
    if (selected.length !== 3) {
      setError('请选择三个不同试次。');
      return;
    }
    const window: ThreePointWindow = {
      beforeStart: Number(beforeStart),
      beforeDuration: Number(beforeDuration),
      afterDuration: Number(afterDuration),
      minimumCoverage: Number(minimumCoverage) / 100,
    };
    try {
      setResult(analyzeThreePointStudy({
        trials: selected.map(trialInput) as [
          ThreePointTrialInput,
          ThreePointTrialInput,
          ThreePointTrialInput,
        ],
        axis,
        window,
      }));
    } catch (reason) {
      setResult(null);
      setError(message(reason));
    }
  }

  function changeWindow(valueSetter: (value: string) => void, value: string) {
    valueSetter(value);
    setResult(null);
    setError('');
  }

  function exportCsv() {
    if (!result) return;
    download('sim2real-three-point.csv', threePointCsv(result));
  }

  const optionLabel = (candidate: Candidate) =>
    `${candidate.trial.trial} · ${candidate.trial[axis]} · ${candidate.referenceLabel}`;

  return <div className="sim2real">
    <section className="panel lab-block">
      <div className="lab-line">
        <div>
          <h2>通用离线 Sim2Real 三点差异</h2>
          <p>当前浏览器共有 {records} 条实验档案。读取三个等距试次，在同一通道、单位和统一时间窗内计算预测与参考配对残差。</p>
        </div>
        <button className="button secondary compact" disabled={busy} onClick={() => void reload()}>
          <RefreshCw size={15}/>{busy?'读取中…':'刷新档案'}
        </button>
      </div>

      <div className="sim2real-note">
        <strong>通道语义核验</strong>
        <p>工作台“总倾角”和“模长”是无符号量，只能描述幅度，不能据此判断正负方向。方向性研究请导入首列为
          <code>time</code> 或 <code>time_ms</code>、表头采用 <code>有符号分量[°]</code> 这类同名同单位列的 CSV。
          条件轴仅来自实验档案中 X/Y 字段的数值和符号，软件不推断物理轴向。</p>
      </div>

      {!!failures.length&&<details className="sim2real-failures">
        <summary>{failures.length} 条档案暂不可分析</summary>
        {failures.map(item => <p key={item}>{item}</p>)}
      </details>}

      {error&&<p className="tuning-inline-error" role="alert">{error}</p>}
      {!busy&&!groups.length&&<div className="sim2real-empty">
        <b>当前浏览器没有可组成三点分析的档案</b>
        <p>需要至少三个同研究、同模型、同通道单位、同参考类型且位置等距的试次。可使用合成样例验证完整流程，
          导入后仍会明确标记为“合成样例”。</p>
        <a className="button secondary" href="/examples/sim2real-three-point-synthetic.json" download>
          <Download size={15}/>下载合成导入样例
        </a>
      </div>}
    </section>

    {!!groups.length&&<section className="panel lab-block">
      <label>可比组
        <select value={groupKey} onChange={event => {
          const next = groups.find(item => item.key === event.target.value);
          selectGroup(next);
        }}>
          {groups.map(item => <option key={item.key} value={item.key}>{item.label}</option>)}
        </select>
      </label>
      {channelSample&&<div className={`sim2real-channel ${likelyUnsigned(channelSample.channel)?'warning':''}`}>
        <b>所选通道：{channelSample.channel}[{channelSample.unit}]</b>
        <span>{group?.candidates[0].referenceLabel} · 数据属性：{evidenceLabel(channelSample.dataKind ?? 'unclassified')}</span>
        <p>{likelyUnsigned(channelSample.channel)
          ? '当前名称提示该通道可能为总倾角或模长。它属于无符号幅度量，只能用于幅度统计，不能判断正负方向。'
          : '通道名称未命中无符号提示。请以原始 CSV 表头、坐标定义和符号记录核对物理含义，本工具不推断轴向。'}</p>
      </div>}

      <div className="sim2real-controls">
        <fieldset>
          <legend>位置轴</legend>
          {(['x','y'] as const).map(value => <label key={value}>
            <input type="radio" name="sim2real-axis" checked={axis === value} onChange={() => changeAxis(value)}/>
            条件 {value.toUpperCase()}
          </label>)}
        </fieldset>
        {[0,1,2].map(index => <label key={index}>{(['左端','中间','右端'] as const)[index]}试次
          <select value={ids[index] ?? ''} onChange={event => setTrial(index, event.target.value)}>
            <option value="">选择试次</option>
            {group!.candidates.map(candidate => <option key={candidate.trial.id} value={candidate.trial.id}>
              {optionLabel(candidate)}
            </option>)}
          </select>
        </label>)}
      </div>

      <div className="sim2real-window">
        <label>前窗起点 / s<input type="number" min="0" step="0.1" value={beforeStart} onChange={event => changeWindow(setBeforeStart, event.target.value)}/></label>
        <label>前窗时长 / s<input type="number" min="0.01" step="0.1" value={beforeDuration} onChange={event => changeWindow(setBeforeDuration, event.target.value)}/></label>
        <label>末窗时长 / s<input type="number" min="0.01" step="0.1" value={afterDuration} onChange={event => changeWindow(setAfterDuration, event.target.value)}/></label>
        <label>有效覆盖率下限 / %<input type="number" min="0" max="100" step="1" value={minimumCoverage} onChange={event => changeWindow(setMinimumCoverage, event.target.value)}/></label>
      </div>
      <p className="field-note">统一窗口按每个试次的参考时间轴定义。前窗为 [起点, 起点+时长]，末窗为 [末帧−时长, 末帧]。
        共享边界帧只计入前窗，同一参考帧不会在两个窗口重复计数。覆盖率分母使用窗口内所有具有效时间戳的参考帧，
        缺测值帧仍保留在分母和起止范围中；每个试次两窗均须至少有两个有效配对帧。
        默认采用论文口径的前 2 s 与末 3 s。修改任一窗口或覆盖率参数会立即清除旧结果。</p>

      <div className="sim2real-actions">
        <button className="button primary" disabled={selected.length!==3} onClick={analyze}>计算三点差异</button>
        <button className="button secondary" disabled={!result} onClick={exportCsv}><Download size={15}/>导出分析 CSV</button>
        <button className="button secondary" disabled={selected.length!==3} onClick={() => {
          const id = selected[1]?.trial.id;
          if (id) openTrial(id);
        }}><FolderOpen size={15}/>打开中间试次档案</button>
      </div>
    </section>}

    {result&&<section className="panel lab-block sim2real-result">
      <div className="lab-line">
        <div>
          <h2>计算结果</h2>
          <p>{result.study} · {result.model} · {result.device} · {result.purpose} ·
            {result.channel}[{result.unit}] · 条件 {result.axis.toUpperCase()}</p>
        </div>
        <span className={`status-pill ${result.dataKind==='synthetic'?'warning':result.dataKind==='measured'?'live':'muted'}`}>
          {evidenceLabel(result.dataKind)}
        </span>
      </div>
      <div className="sim2real-summary">
        <div><span>主参考</span><b>{result.referenceKind==='external'?'外部参考':'设备参考'}</b></div>
        <div><span>参考误差界</span><b>{result.bound===null?'未声明':`±${number(result.bound)} ${result.unit}`}</b></div>
        <div><span>最低有效覆盖</span><b>{percent(result.minimumCoverage)}</b></div>
        <div><span>覆盖判定</span><b>{result.coveragePassed?'达标':'低于下限'}</b></div>
      </div>
      {likelyUnsigned(result.channel)&&<div className="sim2real-warning">
        当前通道名称包含“总倾角、模长或幅度”等无符号提示。即使完成计算，也只能用于幅度统计，
        不能解释正负方向或据此推断 X/Y 物理轴。
      </div>}

      <div className="lab-overflow">
        <table className="sim2real-table">
          <thead><tr><th>位置</th><th>b</th><th>r = e = f−b</th><th>f</th>
            <th>前窗覆盖</th><th>末窗覆盖</th></tr></thead>
          <tbody>{result.trials.map(trial => <tr key={trial.id}>
            <td><b>{trial.positionText}</b><small>{trial.label}</small></td>
            <td>{number(trial.before)} {result.unit}</td>
            <td>{number(trial.change)} {result.unit}</td>
            <td>{number(trial.final)} {result.unit}</td>
            <td>{percent(trial.beforeWindow.coverage)}<small>{trial.beforeWindow.pairedCount}/{trial.beforeWindow.referenceCount} 帧</small></td>
            <td>{percent(trial.afterWindow.coverage)}<small>{trial.afterWindow.pairedCount}/{trial.afterWindow.referenceCount} 帧</small></td>
          </tr>)}</tbody>
        </table>
      </div>

      <div className="lab-overflow">
        <table className="sim2real-table">
          <thead><tr><th>指标</th><th>b 前窗</th><th>r = f−b</th><th>f 末窗</th></tr></thead>
          <tbody>{([
            ['μ 均值', result.mean],
            ['A 端点半差', result.antisymmetric],
            ['D 中点偏离', result.curvature],
          ] as const).map(([label, metric]) => <tr key={label}>
            <td><b>{label}</b></td>
            <td>{number(metric.before.value)} {result.unit}<small>{boundedText(metric.before, result.unit)}</small></td>
            <td>{number(metric.change.value)} {result.unit}<small>{boundedText(metric.change, result.unit)}</small></td>
            <td>{number(metric.final.value)} {result.unit}<small>{boundedText(metric.final, result.unit)}</small></td>
          </tr>)}
          <tr>
            <td><b>G RMS</b></td>
            <td>{number(result.rms.before.value)} {result.unit}<small>{boundedText(result.rms.before, result.unit)}</small></td>
            <td>{number(result.rms.change.value)} {result.unit}<small>{boundedText(result.rms.change, result.unit)}</small></td>
            <td>{number(result.rms.final.value)} {result.unit}<small>{boundedText(result.rms.final, result.unit)}</small></td>
          </tr></tbody>
        </table>
      </div>

      <div className="lab-overflow">
        <table className="sim2real-table">
          <thead><tr><th>对照</th><th>Lb</th><th>Lr</th><th>Lf = Lb+Lr</th><th>抵消比例与方向</th></tr></thead>
          <tbody>{([
            ['μ 均值', result.mean],
            ['A 端点半差', result.antisymmetric],
            ['D 中点偏离', result.curvature],
          ] as const).map(([label, metric]) => <tr key={label}>
            <td><b>{label}</b></td>
            <td>{number(metric.before.value)} {result.unit}</td>
            <td>{number(metric.change.value)} {result.unit}</td>
            <td>{number(metric.final.value)} {result.unit}</td>
            <td>{metric.cancellationLabel}</td>
          </tr>)}</tbody>
        </table>
      </div>

      <p className="field-note">抵消比例按 1−|Lf|/(|Lb|+|Lr|) 计算，分母为零时显示“两项一致”。
        方向“已确认”必须同时满足 b 与 r 的误差区间严格分居零两侧、有效覆盖率达标且误差界已声明。
        主参考为外部参考时，设备观测保留在档案中但不混入 r=e。误差界的 μ/A/D 依次按
        b、f 为 U/U/2U，r 为 2U/2U/4U 传播；G 对应 b、f 使用 U，r 使用 2U。
        未声明参考误差界时不生成区间，也不确认抵消方向。</p>
    </section>}
  </div>;
}
