/**
 * Optional ElevenLabs Conversational AI bridge for VoiceDock.
 * Uses `/api/voice/config` and `/api/voice/session` on `rua web` when configured
 * (via ELEVENLABS_AGENT_ID / ~/.rua/voice.json).
 */
import { ingest } from '../state/app.ts';
import { voiceStore } from './state.ts';

const ELEVENLABS_SDK = 'https://esm.sh/@elevenlabs/client@1.39.1?bundle&target=es2022';

interface ElevenSession {
  endSession(): Promise<void>;
}

let session: ElevenSession | null = null;
let configuredCache: boolean | null = null;
let msgSeq = 1000;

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
        ingest({
          type: 'event',
          id: ++msgSeq,
          t: Date.now() / 1000,
          kind: 'chat',
          role: 'user',
          text,
          turn_id: `el-${msgSeq}`,
          final: true,
          via: 'voice',
        });
        return `Proposed task: ${text}`;
      },
    },
    onMessage: ({ role, source, message }: { role?: string; source?: string; message?: string }) => {
      if (!message) return;
      const who = role === 'user' || source === 'user' ? 'user' : 'assistant';
      if (who === 'user') voiceStore.set({ heard: message });
      else voiceStore.set({ caption: message });
    },
    onModeChange: ({ mode }: { mode: string }) => {
      voiceStore.set({
        recording: mode !== 'speaking',
        speaking: mode === 'speaking',
      });
    },
    onDisconnect: () => {
      session = null;
      voiceStore.set({ handsFree: false, recording: false, speaking: false });
    },
  });

  voiceStore.set({ handsFree: true, recording: true, micError: null });
  return true;
}

export async function stopElevenLabsSession(): Promise<void> {
  const cur = session;
  session = null;
  if (cur) {
    try {
      await cur.endSession();
    } catch {
      /* ignore disconnect errors */
    }
  }
  voiceStore.set({ handsFree: false, recording: false, speaking: false });
}
