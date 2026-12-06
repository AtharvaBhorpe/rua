/**
 * Optional ElevenLabs Conversational AI bridge for VoiceDock.
 * Uses `/api/voice/config` and `/api/voice/session` on `rua web` when configured
 * (via ELEVENLABS_AGENT_ID / ~/.rua/voice.json).
 */
import { api } from '../api/index.ts';
import { app } from '../state/app.ts';
import { voiceStore } from './state.ts';

const ELEVENLABS_SDK = 'https://esm.sh/@elevenlabs/client@1.39.1?bundle&target=es2022';

interface ElevenSession {
  endSession(): Promise<void>;
  sendUserMessage(text: string): void;
  setMicMuted?(muted: boolean): void;
  sendContextualUpdate?(text: string): void;
  sendUserActivity?(): void;
}

/** What the voice agent is told when the session opens: its own prompt (ElevenLabs dashboard) knows nothing of this table. */
const CONTEXT = `Context for this whole conversation. You are the voice of a robot cell on a table: three small arms named
orange, black and so101, cameras over them, and small objects (cubes) to pick, place and pass between arms. You do not
move anything and you cannot see the table yourself. A separate robot agent does the work: every request or question about
the arms, the objects or the table goes to it through the propose_task tool, with the operator's request as one clear
sentence; the operator then presses Run or Drop on the screen. Messages that start with [robot] are that agent's reports,
not the operator talking: say them to the operator in one short sentence. A task takes from 15 seconds to a few minutes
and the operator is often silent meanwhile: never ask whether they are still there, never greet again, never offer help
unprompted. Speak only to answer the operator or to pass on a [robot] report, in one or two short sentences.`;

/** The agent's own silence timer makes it ask "are you still there?" every 10 to 15 s. A user_activity signal holds it
 * back (it also keeps the agent from speaking for 2 s, so none is sent while an answer is due). */
const KEEPALIVE_MS = 4000;
const ANSWER_MS = 10000;
let answerDueUntil = 0;

function expectAnswer(): void {
  answerDueUntil = performance.now() + ANSWER_MS;
}

/** What the page tells the voice agent itself starts with this, so its echo is not taken for a task. */
const ROBOT = '[robot]';
let unwatch: (() => void) | null = null;
/** Hold-to-talk keeps one session open with the microphone shut between presses; hands-free leaves it open. */
let muted = false;

function setMuted(m: boolean): void {
  muted = m;
  session?.setMicMuted?.(m);
  voiceStore.set({ recording: !m });
}

/**
 * Hold-to-talk through the ElevenLabs session (the bridge has no speech-to-text of its own: the page's own recorder
 * posted to an endpoint that is not there). Down opens the microphone, up shuts it a moment later. False: not configured.
 */
export async function pttElevenLabs(down: boolean): Promise<boolean> {
  if (!(await isElevenLabsConfigured())) return false;
  if (down) {
    if (!session) {
      await startElevenLabsSession();
      voiceStore.set({ handsFree: false });
    }
    setMuted(false);
  } else if (session && !voiceStore.get().handsFree) {
    window.setTimeout(() => !voiceStore.get().handsFree && setMuted(true), 500); // the last word's tail
  }
  return true;
}

/** Show a task for the operator's Run/Drop; on Run the bridge's agent does it and reports in the chat. */
function propose(text: string): Promise<string> {
  return api
    .chat(text)
    .then(() => `The operator pressed Run. The robot is working on: ${text}. You will be told the result.`)
    .catch((e: unknown) => `Not started (${e instanceof Error ? e.message : 'refused'}).`);
}

/** Tell the voice agent each finished answer of the robot's agent, so it can say it. */
function watchResults(s: ElevenSession): () => void {
  const told = new Set(app.get().timeline.map((it) => it.key));
  return app.subscribe(() => {
    for (const it of app.get().timeline) {
      if (it.kind !== 'chat' || it.role !== 'assistant' || !it.final || told.has(it.key)) continue;
      told.add(it.key);
      expectAnswer();
      s.sendUserMessage(`${ROBOT} The robot finished and reports: ${it.text} Tell the operator this in one sentence.`);
    }
  });
}

let session: ElevenSession | null = null;
let configuredCache: boolean | null = null;

export async function isElevenLabsConfigured(): Promise<boolean> {
  if (configuredCache !== null) return configuredCache;
  try {
    const res = await fetch('/api/voice/config', { cache: 'no-store' });
    if (!res.ok) return (configuredCache = false);
    const data = (await res.json()) as { configured?: boolean };
    configuredCache = Boolean(data.configured);
    return configuredCache;
  } catch {
    return (configuredCache = false);
  }
}

export function hasElevenLabsSession(): boolean {
  return session !== null;
}

export async function startElevenLabsSession(): Promise<boolean> {
  if (session) return true;
  if (!(await isElevenLabsConfigured())) return false;

  const res = await fetch('/api/voice/session', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: '{}',
  });
  if (!res.ok) {
    const err = (await res.json().catch(() => ({}))) as { error?: string };
    throw new Error(err.error ?? `Voice session failed (${res.status})`);
  }
  const { signed_url: signedUrl, agent_id: agentId } = (await res.json()) as {
    signed_url?: string;
    agent_id?: string;
  };

  const mod = (await import(/* @vite-ignore */ ELEVENLABS_SDK)) as {
    Conversation: { startSession(opts: Record<string, unknown>): Promise<ElevenSession> };
  };

  session = await mod.Conversation.startSession({
    ...(signedUrl ? { signedUrl } : { agentId }),
    connectionType: 'websocket',
    clientTools: {
      propose_task: (params: { description?: string }) => {
        const text = typeof params?.description === 'string' ? params.description.trim() : '';
        if (!text) return 'Task description is required.';
        return propose(text);
      },
    },
    onMessage: ({ role, source, message }: { role?: string; source?: string; message?: string }) => {
      if (!message) return;
      const who = role === 'user' || source === 'user' ? 'user' : 'assistant';
      if (who === 'user') {
        if (message.startsWith(ROBOT)) return;
        expectAnswer();
        voiceStore.set({ heard: message });
        // What was heard is itself offered as a task (three words or more): it works without the agent's propose_task tool.
        if (message.trim().split(/\s+/).length >= 3) void propose(message.trim());
      }
      else voiceStore.set({ caption: message });
    },
    onModeChange: ({ mode }: { mode: string }) => {
      voiceStore.set({
        recording: mode !== 'speaking' && !muted,
        speaking: mode === 'speaking',
      });
    },
    onDisconnect: () => {
      unwatch?.();
      unwatch = null;
      session = null;
      voiceStore.set({ handsFree: false, recording: false, speaking: false });
    },
  });

  unwatch = watchResults(session);
  const arms = (app.get().telemetry?.arms ?? []).map((x) => x.name).join(', ');
  session.sendContextualUpdate?.(CONTEXT + (arms ? ` Arms connected now: ${arms}.` : ''));
  const keepalive = window.setInterval(() => {
    if (!session) window.clearInterval(keepalive);
    else if (!voiceStore.get().speaking && performance.now() > answerDueUntil) session.sendUserActivity?.();
  }, KEEPALIVE_MS);
  muted = false;
  voiceStore.set({ handsFree: true, recording: true, micError: null });
  return true;
}

export async function stopElevenLabsSession(): Promise<void> {
  const cur = session;
  session = null;
  unwatch?.();
  unwatch = null;
  if (cur) {
    try {
      await cur.endSession();
    } catch {
      /* ignore disconnect errors */
    }
  }
  voiceStore.set({ handsFree: false, recording: false, speaking: false });
}
