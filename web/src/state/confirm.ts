import { createStore } from './store.ts';

/** A task waiting for the operator's Run or Drop. One at a time: a newer proposal replaces (drops) the older one. */
export const confirmStore = createStore<{ pending: string | null }>({ pending: null });
let settle: ((ok: boolean) => void) | null = null;

export function requestConfirm(text: string): Promise<boolean> {
  settle?.(false);
  return new Promise((resolve) => {
    settle = resolve;
    confirmStore.set({ pending: text });
  });
}

export function answerConfirm(ok: boolean): void {
  const s = settle;
  settle = null;
  confirmStore.set({ pending: null });
  s?.(ok);
}
