import type {
  CommandBinding,
  WsIncomingEnvelope,
  WsMessageEnvelope,
  WsServiceEntry,
  WsTopicEntry,
} from '../types/swarm';

export interface CommandDispatchResult {
  ok: boolean;
  target: string;
  message: string;
  data?: Record<string, unknown>;
}

interface PendingRequest {
  target: string;
  resolve: (res: CommandDispatchResult) => void;
  timer: number;
}

export interface WsClientCallbacks {
  onStatusChange: (connected: boolean, reconnecting: boolean) => void;
  onTopicsUpdate: (topics: WsTopicEntry[], services: WsServiceEntry[]) => void;
  onMessage: (envelope: WsMessageEnvelope) => void;
  onRateUpdate: (hz: number) => void;
}

export class RosWebSocketClient {
  private ws: WebSocket | null = null;
  private url = 'ws://127.0.0.1:8765';
  private enabled = false;
  private hasReceivedInitialTopics = false;
  private reconnectDelayMs = 600;
  private reconnectTimer: number | null = null;
  private rateTimer: number | null = null;
  private rxTimestamps: number[] = [];
  private seqCounter = 1;
  private pendingById: Map<string, PendingRequest> = new Map();
  private pendingUnkeyed: PendingRequest[] = [];
  private syncWaiters: Array<(synced: boolean) => void> = [];
  private callbacks: WsClientCallbacks;

  constructor(callbacks: WsClientCallbacks) {
    this.callbacks = callbacks;
  }

  public start(url: string): void {
    this.url = url.trim();
    this.enabled = true;
    this.hasReceivedInitialTopics = false;
    this.clearReconnectTimer();
    this.closeSocketOnly();
    this.openConnection();
    this.ensureRateMeter();
  }

  public stop(): void {
    this.enabled = false;
    this.hasReceivedInitialTopics = false;
    this.clearReconnectTimer();
    this.closeSocketOnly();
    this.resolveAllSyncWaiters(false);
    if (this.rateTimer !== null) {
      window.clearInterval(this.rateTimer);
      this.rateTimer = null;
    }
    this.rxTimestamps = [];
    this.callbacks.onRateUpdate(0);
    this.callbacks.onStatusChange(false, false);
  }

  public isConnected(): boolean {
    return this.ws !== null && this.ws.readyState === WebSocket.OPEN;
  }

  /**
   * Resolves true once the active WebSocket connection receives its initial `op: "topics"` directory,
   * or resolves false safely after `timeoutMs` so transition overlays never block indefinitely.
   */
  public waitForInitialSync(timeoutMs = 950): Promise<boolean> {
    if (!this.enabled) return Promise.resolve(false);
    if (this.isConnected() && this.hasReceivedInitialTopics) {
      return Promise.resolve(true);
    }
    return new Promise<boolean>((resolve) => {
      let settled = false;
      const done = (ok: boolean) => {
        if (settled) return;
        settled = true;
        window.clearTimeout(timer);
        const idx = this.syncWaiters.indexOf(done);
        if (idx >= 0) {
          this.syncWaiters.splice(idx, 1);
        }
        resolve(ok);
      };
      const timer = window.setTimeout(() => done(this.isConnected()), timeoutMs);
      this.syncWaiters.push(done);
    });
  }

  private resolveAllSyncWaiters(ok: boolean): void {
    const waiters = this.syncWaiters.splice(0, this.syncWaiters.length);
    for (const w of waiters) {
      w(ok);
    }
  }

  private ensureRateMeter(): void {
    if (this.rateTimer !== null) return;
    this.rateTimer = window.setInterval(() => {
      if (!this.enabled) return;
      const now = performance.now();
      const cutoff = now - 1000;
      while (this.rxTimestamps.length > 0 && this.rxTimestamps[0] < cutoff) {
        this.rxTimestamps.shift();
      }
      this.callbacks.onRateUpdate(this.rxTimestamps.length);
    }, 350);
  }

  private clearReconnectTimer(): void {
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  private closeSocketOnly(): void {
    if (this.ws !== null) {
      const stale = this.ws;
      this.ws = null;
      stale.onopen = null;
      stale.onmessage = null;
      stale.onerror = null;
      stale.onclose = null;
      try {
        stale.close();
      } catch {
        // Ignore close errors on already-closing sockets
      }
    }
    this.flushPendingWithError('WebSocket connection closed');
  }

  private flushPendingWithError(reason: string): void {
    for (const req of this.pendingById.values()) {
      window.clearTimeout(req.timer);
      req.resolve({ ok: false, target: req.target, message: reason });
    }
    this.pendingById.clear();
    for (const req of this.pendingUnkeyed) {
      window.clearTimeout(req.timer);
      req.resolve({ ok: false, target: req.target, message: reason });
    }
    this.pendingUnkeyed = [];
  }

  private openConnection(): void {
    if (!this.enabled) return;
    try {
      const socket = new WebSocket(this.url);
      this.ws = socket;

      socket.onopen = () => {
        if (this.ws !== socket || !this.enabled) return;
        this.reconnectDelayMs = 600;
        this.callbacks.onStatusChange(true, false);
      };

      socket.onmessage = (evt: MessageEvent) => {
        if (this.ws !== socket || !this.enabled) return;
        if (typeof evt.data !== 'string') return;
        this.rxTimestamps.push(performance.now());
        try {
          const parsed = JSON.parse(evt.data) as WsIncomingEnvelope;
          this.handleParsedEnvelope(parsed);
        } catch {
          // Ignore malformed JSON frames
        }
      };

      socket.onerror = () => {
        // Handled cleanly in onclose
      };

      socket.onclose = () => {
        if (this.ws !== socket) return;
        this.ws = null;
        this.hasReceivedInitialTopics = false;
        this.flushPendingWithError('Disconnected from ROS 2 WebSocket bridge');
        if (!this.enabled) {
          this.callbacks.onStatusChange(false, false);
          return;
        }
        this.callbacks.onStatusChange(false, true);
        const delay = this.reconnectDelayMs;
        this.reconnectDelayMs = Math.min(4000, Math.round(this.reconnectDelayMs * 1.6));
        this.reconnectTimer = window.setTimeout(() => {
          this.openConnection();
        }, delay);
      };
    } catch {
      if (!this.enabled) return;
      this.callbacks.onStatusChange(false, true);
      this.reconnectTimer = window.setTimeout(() => {
        this.openConnection();
      }, 1500);
    }
  }

  private handleParsedEnvelope(envelope: WsIncomingEnvelope): void {
    if (!this.enabled) return;
    switch (envelope.op) {
      case 'topics':
        this.hasReceivedInitialTopics = true;
        this.callbacks.onTopicsUpdate(
          envelope.topics ?? [],
          envelope.services ?? []
        );
        this.resolveAllSyncWaiters(true);
        break;
      case 'message':
        this.callbacks.onMessage(envelope);
        break;
      case 'publish_result': {
        const req = this.popMatchingPending(envelope.id, envelope.topic);
        if (req) {
          req.resolve({
            ok: Boolean(envelope.ok),
            target: envelope.topic,
            message: `Published to ${envelope.topic}`,
          });
        }
        break;
      }
      case 'service_result': {
        const req = this.popMatchingPending(envelope.id, envelope.service);
        if (req) {
          req.resolve({
            ok: Boolean(envelope.ok),
            target: envelope.service,
            message: `Service ${envelope.service} succeeded`,
          });
        }
        break;
      }
      case 'pid_result': {
        const req = this.popMatchingPending(envelope.id, 'pid_tuner');
        if (req) {
          req.resolve({
            ok: Boolean(envelope.ok),
            target: 'pid_tuner',
            message:
              envelope.error ||
              envelope.message ||
              (envelope.ok ? 'PID operation succeeded' : 'PID operation failed'),
            data: envelope as unknown as Record<string, unknown>,
          });
        }
        break;
      }
      case 'error': {
        const target = envelope.topic ?? envelope.service ?? '';
        const req = this.popMatchingPending(envelope.id, target);
        if (req) {
          req.resolve({
            ok: false,
            target: req.target,
            message: envelope.error || 'Bridge rejected command',
          });
        }
        break;
      }
    }
  }

  private popMatchingPending(
    id: string | undefined,
    targetHint: string
  ): PendingRequest | null {
    if (id && this.pendingById.has(id)) {
      const req = this.pendingById.get(id)!;
      this.pendingById.delete(id);
      window.clearTimeout(req.timer);
      return req;
    }
    if (this.pendingUnkeyed.length > 0) {
      const idx = targetHint
        ? this.pendingUnkeyed.findIndex((r) => r.target === targetHint)
        : 0;
      const pickIdx = idx >= 0 ? idx : 0;
      const [req] = this.pendingUnkeyed.splice(pickIdx, 1);
      window.clearTimeout(req.timer);
      return req;
    }
    if (targetHint) {
      for (const [k, req] of this.pendingById.entries()) {
        if (req.target === targetHint) {
          this.pendingById.delete(k);
          window.clearTimeout(req.timer);
          return req;
        }
      }
    }
    const firstKey = this.pendingById.keys().next().value;
    if (firstKey !== undefined) {
      const req = this.pendingById.get(firstKey)!;
      this.pendingById.delete(firstKey);
      window.clearTimeout(req.timer);
      return req;
    }
    return null;
  }

  public dispatchRawPublish(
    topic: string,
    interfaceType: string,
    payload: Record<string, unknown>,
    timeoutMs = 1200
  ): Promise<CommandDispatchResult> {
    return this.dispatchCommand(
      {
        label: topic,
        transport: 'topic',
        targetTemplate: topic,
        interfaceType,
        payload,
      },
      topic,
      timeoutMs
    );
  }

  public dispatchCustomRequest(
    wirePayload: Record<string, unknown>,
    targetLabel: string,
    timeoutMs = 2800
  ): Promise<CommandDispatchResult> {
    if (!this.isConnected() || !this.ws) {
      return Promise.resolve({
        ok: false,
        target: targetLabel,
        message: `WebSocket DISCONNECTED (${this.url}) — request not transmitted!`,
      });
    }

    const reqId = `cmd_${this.seqCounter++}`;
    return new Promise<CommandDispatchResult>((resolve) => {
      const timer = window.setTimeout(() => {
        this.pendingById.delete(reqId);
        resolve({
          ok: false,
          target: targetLabel,
          message: `Timed out awaiting response from ${targetLabel}`,
        });
      }, timeoutMs);

      this.pendingById.set(reqId, {
        target: targetLabel,
        resolve,
        timer,
      });

      try {
        this.ws!.send(JSON.stringify({ ...wirePayload, id: reqId }));
      } catch {
        window.clearTimeout(timer);
        this.pendingById.delete(reqId);
        resolve({
          ok: false,
          target: targetLabel,
          message: `Failed sending request to ${targetLabel}`,
        });
      }
    });
  }

  public dispatchCommand(
    binding: CommandBinding,
    resolvedTarget: string,
    timeoutMs = 2600
  ): Promise<CommandDispatchResult> {
    const wirePayload =
      binding.transport === 'service'
        ? {
            op: 'call_service',
            service: resolvedTarget,
            type: binding.interfaceType,
            request: binding.payload,
          }
        : {
            op: 'publish',
            topic: resolvedTarget,
            type: binding.interfaceType,
            msg: binding.payload,
          };
    return this.dispatchCustomRequest(wirePayload, resolvedTarget, timeoutMs);
  }
}
