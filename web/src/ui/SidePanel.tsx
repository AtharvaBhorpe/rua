import { useEffect, useState } from 'react';
import { manualStore, runTool, setTorque } from '../actions.ts';
import type { ArmSummary, JointState } from '../api/types.ts';
import { app } from '../state/app.ts';
import { useStore } from '../state/store.ts';

const DEG = 180 / Math.PI;
/** `current` is in raw servo units of about 6.5 mA; the bar is full at 2 A. */
const MA_PER_UNIT = 6.5;
const FULL_SCALE_MA = 2000;
const WARM_C = 55;
const HOT_C = 65;
const JOG_STEPS_DEG = [2, 5, 15];

/** Feetech status byte, as in the SCServo SDK. */
const FAULT_BITS: [number, string][] = [
  [1, 'voltage'],
  [2, 'sensor'],
  [4, 'overheat'],
  [8, 'overcurrent'],
  [32, 'overload'],
];

function faultName(error: number): string {
  const names = FAULT_BITS.filter(([bit]) => error & bit).map(([, n]) => n);
  return names.length ? names.join(' + ') : `fault 0x${error.toString(16)}`;
}

const jointLabel = (j: JointState) => {
  if (j.id === 8 || j.name.endsWith('gripper') || j.name.endsWith('jaw')) return 'grip';
  return `J${j.id}`;
};
const clamp01 = (v: number) => Math.min(1, Math.max(0, v));

function JointRow({ j }: { j: JointState }) {
  const span = j.upper - j.lower || 1;
  const now = clamp01((j.q - j.lower) / span) * 100;
  const goal = clamp01((j.q_goal - j.lower) / span) * 100;
  const zero = (0 - j.lower) / span;
  const mA = Math.abs(j.current) * MA_PER_UNIT;
  const load = clamp01(mA / FULL_SCALE_MA);
  const fault = j.error !== 0;
  const heat = j.temp >= HOT_C ? 'hot' : j.temp >= WARM_C ? 'warm' : 'ok';

  return (
    <div className="joint" data-fault={fault}>
      <span className="joint__id">{jointLabel(j)}</span>
      <span>
        <span
          className="range"
          title={`${(j.q * DEG).toFixed(1)}° measured, ${(j.q_goal * DEG).toFixed(1)}° commanded, limits ${(j.lower * DEG).toFixed(0)}° to ${(j.upper * DEG).toFixed(0)}°`}
        >
          {zero > 0.02 && zero < 0.98 && <i className="range__zero" style={{ left: `${zero * 100}%` }} />}
          <i className="range__goal" style={{ left: `${goal}%` }} />
          <i className="range__now" style={{ left: `${now}%` }} />
        </span>
      </span>
      <span className="joint__num">{(j.q * DEG).toFixed(0)}°</span>
      <span title={`${Math.round(mA)} mA, load ${j.load}`}>
        <span className="load" data-high={load > 0.75}>
          <i style={{ transform: `scaleX(${load.toFixed(3)})` }} />
        </span>
      </span>
      {fault ? (
        <span className="joint__num">
          <span className="fault-tag" title={`servo status byte 0x${j.error.toString(16)}`}>
            {faultName(j.error)}
          </span>
        </span>
      ) : (
        <span className="joint__num joint__temp" data-heat={heat}>
          {j.temp ? `${Math.round(j.temp)}°C` : '–'}
        </span>
      )}
    </div>
  );
}

function Joints({ joints }: { joints: JointState[] | null }) {
  if (!joints || joints.length === 0) {
    return <p style={{ margin: '0.4rem 0 0.2rem', color: 'var(--ink-soft)' }}>No joint data yet.</p>;
  }
  return (
    <div className="joints">
      <span />
      <span className="joints__cap">within limits</span>
      <span className="joints__cap">angle</span>
      <span className="joints__cap">load</span>
      <span className="joints__cap">temp</span>
      {joints.map((j) => (
        <JointRow key={`${j.id}:${j.name}`} j={j} />
      ))}
    </div>
  );
}

function Manual({ arm, joints, torque }: { arm: string | null; joints: JointState[]; torque: boolean }) {
  const gestures = useStore(app, (s) => s.meta?.gestures ?? []);
  const real = useStore(app, (s) => s.status?.mode === 'real');
  const online = useStore(app, (s) => s.link === 'open');
  const pending = useStore(manualStore, (s) => s.pending);
  const result = useStore(manualStore, (s) => s.result);
  const [step, setStep] = useState(JOG_STEPS_DEG[1]);
  const [armed, setArmed] = useState(false);
  const off = !online || pending !== null;
  const withArm = (args: Record<string, unknown> = {}) => (arm ? { arm, ...args } : args);

  // Releasing torque on the real arm drops it, so it takes a second click.
  useEffect(() => {
    if (!armed) return;
    const id = window.setTimeout(() => setArmed(false), 4000);
    return () => window.clearTimeout(id);
  }, [armed]);

  const jog = (j: JointState, sign: 1 | -1) =>
    runTool(`jog-${j.id}`, 'move_joints', withArm({ joints: { [j.name]: (sign * step) / DEG, [String(j.id)]: (sign * step) / DEG }, relative: true }));

  return (
    <div className="manual">
      {gestures.length > 0 && (
        <div className="manual__group">
          <span className="manual__label">Gestures</span>
          <span className="manual__btns">
            {gestures.map((g) => (
              <button key={g} type="button" className="btn btn--robot" disabled={off} onClick={() => runTool(g, 'gesture', withArm({ name: g }))}>
                {g}
              </button>
            ))}
          </span>
        </div>
      )}
      <div className="manual__group">
        <span className="manual__label">Pose</span>
        <span className="manual__btns">
          <button type="button" className="btn" disabled={off} onClick={() => runTool('home', 'home', withArm())}>
            Home
          </button>
          <button type="button" className="btn" disabled={off} onClick={() => runTool('rest', 'rest', withArm())}>
            Rest
          </button>
        </span>
      </div>
      <div className="manual__group">
        <span className="manual__label">Gripper</span>
        <span className="manual__btns">
          <button type="button" className="btn" disabled={off} onClick={() => runTool('open', 'gripper', withArm({ open: 1 }))}>
            Open
          </button>
          <button type="button" className="btn" disabled={off} onClick={() => runTool('close', 'gripper', withArm({ open: 0 }))}>
            Close
          </button>
        </span>
      </div>
      <div className="manual__group">
        <span className="manual__label">Torque</span>
        <span className="manual__btns">
          {torque ? (
            armed ? (
              <button
                type="button"
                className="btn btn--danger"
                disabled={off}
                onClick={() => {
                  setArmed(false);
                  void setTorque(false);
                }}
              >
                The arm will drop. Release it
              </button>
            ) : (
              <button
                type="button"
                className="btn"
                disabled={off}
                onClick={() => (real ? setArmed(true) : void setTorque(false))}
              >
                Release (arm goes limp)
              </button>
            )
          ) : (
            <button type="button" className="btn btn--robot" disabled={off} onClick={() => void setTorque(true)}>
              Turn torque on
            </button>
          )}
        </span>
      </div>

      <div className="manual__group">
        <span className="manual__label">Jog step</span>
        <span className="seg" role="tablist" aria-label="Jog step size">
          {JOG_STEPS_DEG.map((d) => (
            <button key={d} type="button" role="tab" aria-selected={step === d} onClick={() => setStep(d)}>
              {d}°
            </button>
          ))}
        </span>
      </div>

      <div className="jog">
        {joints.map((j) => (
          <div className="jog__row" key={`${j.id}:${j.name}`}>
            <span className="joint__id">{jointLabel(j)}</span>
            <span>{(j.q * DEG).toFixed(0)}°</span>
            <span className="jog__pair">
              <button type="button" className="btn" disabled={off || !torque} onClick={() => jog(j, -1)} aria-label={`${jointLabel(j)} minus ${step} degrees`}>
                −
              </button>
              <button type="button" className="btn" disabled={off || !torque} onClick={() => jog(j, 1)} aria-label={`${jointLabel(j)} plus ${step} degrees`}>
                +
              </button>
            </span>
          </div>
        ))}
      </div>

      <div className="manual__result" data-ok={result ? result.ok : undefined} role="status">
        {pending ? 'working…' : (result?.text ?? 'Every button here calls a robot tool as "UI".')}
      </div>
    </div>
  );
}

const ARM_COLORS: Record<string, string> = {
  orange: '#ffbe0a',
  black: '#26324f',
  so101: '#2443d8',
};

/** Joint readouts, with the manual controls one tab away. */
export function SidePanel() {
  const [tab, setTab] = useState<'joints' | 'manual'>('joints');
  const [selectedArm, setSelectedArm] = useState<string | null>(null);
  const arms = useStore(app, (s) => s.telemetry?.arms ?? null);
  const allJoints = useStore(app, (s) => s.telemetry?.joints ?? null);
  const fallbackWidth = useStore(app, (s) => (s.telemetry ? Math.round(s.telemetry.gripper.width_mm) : null));
  const fallbackHolding = useStore(app, (s) => s.status?.holding ?? false);
  const fallbackTorque = useStore(app, (s) => s.status?.torque ?? true);
  const stale = useStore(app, (s) => s.everOpened && s.link !== 'open');

  const activeArm: ArmSummary | null =
    arms && arms.length > 0 ? (arms.find((a) => a.name === selectedArm) ?? arms[0]) : null;
  const joints = activeArm ? activeArm.joints : allJoints;
  const width = activeArm ? Math.round(activeArm.gripper.width_mm) : fallbackWidth;
  const holding = activeArm ? Boolean(activeArm.held || activeArm.gripper.holding) : fallbackHolding;
  const torque = activeArm ? activeArm.torque : fallbackTorque;

  return (
    <section className="panel" aria-label="Joints and manual controls" data-stale={stale}>
      {arms && arms.length > 1 && (
        <div className="panel__arms" role="tablist" aria-label="Robot arms">
          {arms.map((a) => (
            <button
              key={a.name}
              type="button"
              role="tab"
              className="arm-pill"
              aria-selected={activeArm?.name === a.name}
              onClick={() => setSelectedArm(a.name)}
            >
              <span className="arm-pill__dot" style={{ background: ARM_COLORS[a.name] ?? '#ffc916' }} />
              {a.name}
            </button>
          ))}
        </div>
      )}
      <div className="panel__head">
        <span className="seg" role="tablist">
          <button type="button" role="tab" aria-selected={tab === 'joints'} onClick={() => setTab('joints')}>
            Joints
          </button>
          <button type="button" role="tab" aria-selected={tab === 'manual'} onClick={() => setTab('manual')}>
            Manual
          </button>
        </span>
        {width !== null && (
          <span className="panel__note">
            gripper <b>{width} mm</b>
            {holding && <b>, holding</b>}
          </span>
        )}
      </div>
      <div className="panel__body">
        {tab === 'joints' ? (
          <Joints joints={joints} />
        ) : (
          <Manual arm={activeArm?.name ?? null} joints={joints ?? []} torque={torque} />
        )}
      </div>
    </section>
  );
}
