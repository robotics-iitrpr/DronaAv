import React, {
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from 'react';
import {
  ArrowLeft,
  ArrowRight,
  Check,
  ChevronDown,
  ChevronUp,
  Compass,
  OctagonAlert,
  RotateCcw,
  Sparkles,
  X,
  XCircle,
} from 'lucide-react';
import {
  ALWAYS_UNBLURRED_ANCHORS,
  TOUR_CUTOUT_PADDING_PX,
  TOUR_INTERNAL_SCROLL_SELECTORS,
  TOUR_PANEL_CUTOUT_PADDING_PX,
  TOUR_SCROLL_DURATION_MS,
  TOUR_TRACKS,
} from '../../config/tourConfig';
import { useSwarmStore } from '../../store/swarmStore';
import type { SpotlightRect, TourPhase, TourStepConfig } from '../../types/tour';

const PHASE_ORDER: TourPhase[] = [
  'Setup',
  'Flight',
  'Viz',
  'Telemetry',
  'Config & Safety',
];

function roundedRectSubpath(
  x: number,
  y: number,
  w: number,
  h: number,
  r: number
): string {
  const cr = Math.max(0, Math.min(r, w / 2, h / 2));
  const x1 = x + w;
  const y1 = y + h;
  return [
    `M ${x + cr} ${y}`,
    `H ${x1 - cr}`,
    `A ${cr} ${cr} 0 0 1 ${x1} ${y + cr}`,
    `V ${y1 - cr}`,
    `A ${cr} ${cr} 0 0 1 ${x1 - cr} ${y1}`,
    `H ${x + cr}`,
    `A ${cr} ${cr} 0 0 1 ${x} ${y1 - cr}`,
    `V ${y + cr}`,
    `A ${cr} ${cr} 0 0 1 ${x + cr} ${y}`,
    'Z',
  ].join(' ');
}

function buildEvenOddClipPath(
  vw: number,
  vh: number,
  holes: SpotlightRect[]
): string {
  const outer = `M 0 0 H ${vw} V ${vh} H 0 Z`;
  const inner = holes
    .filter((h) => h.w > 2 && h.h > 2)
    .map((h) => roundedRectSubpath(h.x, h.y, h.w, h.h, h.radius))
    .join(' ');
  return `path(evenodd, "${outer}${inner ? ` ${inner}` : ''}")`;
}

function clampRectToViewport(
  id: string,
  rect: DOMRect,
  pad: number,
  radius: number,
  kind: SpotlightRect['kind'],
  vw: number,
  vh: number
): SpotlightRect | null {
  const rawX = rect.left - pad;
  const rawY = rect.top - pad;
  const rawR = rect.right + pad;
  const rawB = rect.bottom + pad;

  const x = Math.max(0, rawX);
  const y = Math.max(0, rawY);
  const x2 = Math.min(vw, rawR);
  const y2 = Math.min(vh, rawB);
  const w = Math.max(0, x2 - x);
  const h = Math.max(0, y2 - y);

  if (w <= 2 || h <= 2) return null;
  return { id, x, y, w, h, radius, kind };
}

function resolveNonOverlappingRects(
  inputRects: SpotlightRect[],
  vw: number,
  vh: number
): SpotlightRect[] {
  const rects = inputRects.map((r) => ({ ...r }));
  const gap = 2;
  const halfGap = gap / 2;

  for (let i = 0; i < rects.length; i++) {
    for (let j = i + 1; j < rects.length; j++) {
      const a = rects[i];
      const b = rects[j];
      const overlapX = Math.min(a.x + a.w, b.x + b.w) - Math.max(a.x, b.x);
      const overlapY = Math.min(a.y + a.h, b.y + b.h) - Math.max(a.y, b.y);

      if (overlapX <= -gap || overlapY <= -gap) {
        continue;
      }

      if (overlapX <= overlapY) {
        const aCenterX = a.x + a.w / 2;
        const bCenterX = b.x + b.w / 2;
        const leftRect = aCenterX <= bCenterX ? a : b;
        const rightRect = aCenterX <= bCenterX ? b : a;
        const midX =
          (leftRect.x + leftRect.w + rightRect.x) / 2;
        const leftRightEdge = Math.max(leftRect.x + 2, midX - halfGap);
        const rightLeftEdge = Math.min(
          rightRect.x + rightRect.w - 2,
          midX + halfGap
        );
        leftRect.w = Math.max(2, leftRightEdge - leftRect.x);
        const origRightEnd = rightRect.x + rightRect.w;
        rightRect.x = rightLeftEdge;
        rightRect.w = Math.max(2, origRightEnd - rightRect.x);
      } else {
        const aCenterY = a.y + a.h / 2;
        const bCenterY = b.y + b.h / 2;
        const topRect = aCenterY <= bCenterY ? a : b;
        const bottomRect = aCenterY <= bCenterY ? b : a;
        const midY =
          (topRect.y + topRect.h + bottomRect.y) / 2;
        const topBottomEdge = Math.max(topRect.y + 2, midY - halfGap);
        const bottomTopEdge = Math.min(
          bottomRect.y + bottomRect.h - 2,
          midY + halfGap
        );
        topRect.h = Math.max(2, topBottomEdge - topRect.y);
        const origBottomEnd = bottomRect.y + bottomRect.h;
        bottomRect.y = bottomTopEdge;
        bottomRect.h = Math.max(2, origBottomEnd - bottomRect.y);
      }
    }
  }

  return rects
    .map((r) => {
      const x = Math.max(0, Math.min(vw - 2, r.x));
      const y = Math.max(0, Math.min(vh - 2, r.y));
      const w = Math.max(0, Math.min(vw - x, r.w));
      const h = Math.max(0, Math.min(vh - y, r.h));
      return { ...r, x, y, w, h };
    })
    .filter(
      (r) =>
        Number.isFinite(r.x) &&
        Number.isFinite(r.y) &&
        Number.isFinite(r.w) &&
        Number.isFinite(r.h) &&
        r.w >= 2 &&
        r.h >= 2
    );
}

function queryAnchorElement(id: string): Element | null {
  return document.querySelector(`[data-tour="${id}"]`);
}

function isStepMountable(step: TourStepConfig): boolean {
  if (step.autoOpenPanel !== 'none') return true;
  return step.anchors.some((id) => {
    const el = queryAnchorElement(id);
    if (!el) return false;
    const r = el.getBoundingClientRect();
    return r.width > 1 && r.height > 1;
  });
}

function findNextValidStep(
  steps: TourStepConfig[],
  fromIdx: number,
  dir: 1 | -1
): number | null {
  for (let idx = fromIdx + dir; idx >= 0 && idx < steps.length; idx += dir) {
    if (isStepMountable(steps[idx])) {
      return idx;
    }
  }
  return null;
}

function easeInOutCubic(t: number): number {
  return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
}

function isInsideAllowedScroller(target: EventTarget | null): boolean {
  if (!(target instanceof Element)) return false;
  return TOUR_INTERNAL_SCROLL_SELECTORS.some((sel) =>
    Boolean(target.closest(sel))
  );
}

function isEditableTarget(target: EventTarget | null): boolean {
  const checkEl = (el: Element | null): boolean => {
    if (!el) return false;
    const tag = el.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') {
      return true;
    }
    return el instanceof HTMLElement && el.isContentEditable;
  };
  return (
    checkEl(target instanceof Element ? target : null) ||
    checkEl(document.activeElement)
  );
}

interface FloatingPos {
  left: number;
  top: number;
  maxHeight?: number;
}

function computeFloatingCardPosition(
  anchorRects: SpotlightRect[],
  cardW: number,
  cardH: number,
  vw: number,
  vh: number,
  headerH: number
): FloatingPos {
  const margin = 12;
  const gap = 14;
  const minX = margin;
  const maxX = Math.max(minX, vw - cardW - margin);
  const headerMinY = headerH + margin;
  const maxY = Math.max(headerMinY, vh - cardH - margin);

  if (anchorRects.length === 0) {
    return {
      left: Math.round(Math.max(minX, Math.min(maxX, (vw - cardW) / 2))),
      top: Math.round(Math.max(headerMinY, Math.min(maxY, (vh - cardH) / 2))),
    };
  }

  let minLeft = Infinity;
  let minTop = Infinity;
  let maxRight = -Infinity;
  let maxBottom = -Infinity;
  for (const r of anchorRects) {
    minLeft = Math.min(minLeft, r.x);
    minTop = Math.min(minTop, r.y);
    maxRight = Math.max(maxRight, r.x + r.w);
    maxBottom = Math.max(maxBottom, r.y + r.h);
  }

  const clampX = (x: number) => Math.round(Math.max(minX, Math.min(maxX, x)));
  const clampYHeader = (y: number) =>
    Math.round(Math.max(headerMinY, Math.min(maxY, y)));
  const centerX = (minLeft + maxRight) / 2 - cardW / 2;
  const centerY = (minTop + maxBottom) / 2 - cardH / 2;

  // 1. Below
  if (vh - maxBottom - margin >= cardH + gap) {
    return {
      left: clampX(centerX),
      top: clampYHeader(maxBottom + gap),
    };
  }
  // 2. Above (preferring below sticky header first)
  if (minTop - headerMinY >= cardH + gap) {
    return {
      left: clampX(centerX),
      top: Math.round(minTop - cardH - gap),
    };
  }
  // 3. Right
  if (vw - maxRight - margin >= cardW + gap) {
    return {
      left: clampX(maxRight + gap),
      top: clampYHeader(centerY),
    };
  }
  // 4. Left
  if (minLeft - margin >= cardW + gap) {
    return {
      left: clampX(minLeft - cardW - gap),
      top: clampYHeader(centerY),
    };
  }

  // 5. Above up to top viewport margin (fixed z-[46] card clears target with 0 px overlap)
  const availAbove = Math.floor(minTop - gap - margin);
  const availBelow = Math.floor(vh - (maxBottom + gap) - margin);
  if (availAbove >= availBelow) {
    const capH = Math.max(200, availAbove);
    const usedH = Math.min(cardH, capH);
    return {
      left: clampX(centerX),
      top: Math.max(margin, Math.round(minTop - gap - usedH)),
      ...(cardH > availAbove ? { maxHeight: capH } : {}),
    };
  }
  const capH = Math.max(200, availBelow);
  return {
    left: clampX(centerX),
    top: Math.round(maxBottom + gap),
    ...(cardH > availBelow ? { maxHeight: capH } : {}),
  };
}

export const OnboardingTour: React.FC = () => {
  const tour = useSwarmStore((s) => s.tour);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const preFlightOpen = useSwarmStore((s) => s.preFlightOpen);
  const configDrawerOpen = useSwarmStore((s) => s.configDrawerOpen);
  const transitionActive = useSwarmStore((s) => s.transitionState.active);
  const safetyGuardOpen = useSwarmStore((s) => s.safetyGuard.open);
  const overrideModalOpen = useSwarmStore((s) => s.overrideModal.open);

  const stopTour = useSwarmStore((s) => s.stopTour);
  const jumpToTourStep = useSwarmStore((s) => s.jumpToTourStep);
  const executeCommand = useSwarmStore((s) => s.executeCommand);
  const setPreFlightOpen = useSwarmStore((s) => s.setPreFlightOpen);
  const setConfigDrawerOpen = useSwarmStore((s) => s.setConfigDrawerOpen);

  const track = TOUR_TRACKS[tour.trackId];
  const steps = track?.steps ?? [];
  const step: TourStepConfig | undefined = tour.active
    ? steps[tour.stepIndex]
    : undefined;

  const panelOpen = Boolean(
    step &&
      ((step.autoOpenPanel === 'preflight' && preFlightOpen) ||
        (step.autoOpenPanel === 'config' && configDrawerOpen))
  );

  const [rects, setRects] = useState<SpotlightRect[]>([]);
  const [viewport, setViewport] = useState<{
    w: number;
    h: number;
    headerH: number;
  }>(() => ({
    w: typeof window !== 'undefined' ? window.innerWidth : 1280,
    h: typeof window !== 'undefined' ? window.innerHeight : 720,
    headerH: 56,
  }));
  const [quickJumpOpen, setQuickJumpOpen] = useState(false);
  const [barExpanded, setBarExpanded] = useState(false);
  const [floatingPos, setFloatingPos] = useState<FloatingPos>({
    left: 24,
    top: 84,
  });
  const [cardSizeTick, setCardSizeTick] = useState(0);

  const scrollRafRef = useRef<number | null>(null);
  const cardRef = useRef<HTMLDivElement | null>(null);

  const prevValidIdx = useMemo(
    () => (tour.active ? findNextValidStep(steps, tour.stepIndex, -1) : null),
    [tour.active, steps, tour.stepIndex]
  );

  const nextValidIdx = useMemo(
    () => (tour.active ? findNextValidStep(steps, tour.stepIndex, 1) : null),
    [tour.active, steps, tour.stepIndex]
  );

  const handleNext = useCallback(() => {
    if (!tour.active) return;
    setQuickJumpOpen(false);
    const nextIdx = findNextValidStep(steps, tour.stepIndex, 1);
    if (nextIdx === null) {
      stopTour();
      return;
    }
    jumpToTourStep(nextIdx);
  }, [tour.active, steps, tour.stepIndex, stopTour, jumpToTourStep]);

  const handlePrev = useCallback(() => {
    if (!tour.active) return;
    setQuickJumpOpen(false);
    const prevIdx = findNextValidStep(steps, tour.stepIndex, -1);
    if (prevIdx !== null) {
      jumpToTourStep(prevIdx);
    }
  }, [tour.active, steps, tour.stepIndex, jumpToTourStep]);

  const actionsRef = useRef({ handleNext, handlePrev, stopTour });
  actionsRef.current = { handleNext, handlePrev, stopTour };

  // Safety auto-exit watcher: live mode, transitions, or critical safety overlays immediately terminate the tour
  useEffect(() => {
    if (!tour.active) return;
    if (
      sourceMode !== 'mock' ||
      transitionActive ||
      safetyGuardOpen ||
      overrideModalOpen
    ) {
      stopTour();
    }
  }, [
    tour.active,
    sourceMode,
    transitionActive,
    safetyGuardOpen,
    overrideModalOpen,
    stopTour,
  ]);

  // Reset transient dropdown / expand state on step transitions or tour close
  useEffect(() => {
    setQuickJumpOpen(false);
    setBarExpanded(false);
  }, [tour.active, tour.stepIndex]);

  const measureRects = useCallback(() => {
    if (!tour.active || !step) {
      setRects([]);
      return;
    }
    const vw = window.innerWidth;
    const vh = window.innerHeight;
    const headerH =
      document.querySelector('header')?.getBoundingClientRect().height ?? 0;

    setViewport({ w: vw, h: vh, headerH });

    const nextRects: SpotlightRect[] = [];

    if (panelOpen && step.panelAnchor) {
      // Case B: z-40 panel is open over TopCommandBar (z-30); emit ONE sharp panel cutout only
      const panelEl = queryAnchorElement(step.panelAnchor);
      if (panelEl) {
        const panelBox = clampRectToViewport(
          step.panelAnchor,
          panelEl.getBoundingClientRect(),
          TOUR_PANEL_CUTOUT_PADDING_PX,
          16,
          'target',
          vw,
          vh
        );
        if (panelBox) {
          nextRects.push(panelBox);
        }
      }
      setRects(nextRects);
      return;
    }

    // Case A: normal cockpit steps or manual-close fallback on Steps 4 & 12
    // Deduplicate strictly by anchor ID so Step 13 never emits duplicate evenodd holes for remote-estop
    const seenIds = new Set<string>();

    for (const id of step.anchors) {
      if (seenIds.has(id)) continue;
      seenIds.add(id);
      const el = queryAnchorElement(id);
      if (!el) continue;
      const raw = el.getBoundingClientRect();
      if (raw.width <= 1 || raw.height <= 1) continue;

      const kind: SpotlightRect['kind'] =
        id === 'remote-estop'
          ? 'estop'
          : id === 'tour-toggle'
            ? 'toggle'
            : 'target';
      const pad = kind === 'target' ? TOUR_CUTOUT_PADDING_PX : 4;
      const radius = kind === 'target' ? 12 : 10;
      const box = clampRectToViewport(id, raw, pad, radius, kind, vw, vh);
      if (box) nextRects.push(box);
    }

    for (const id of ALWAYS_UNBLURRED_ANCHORS) {
      if (seenIds.has(id)) continue;
      seenIds.add(id);
      const el = queryAnchorElement(id);
      if (!el) continue;
      const raw = el.getBoundingClientRect();
      if (raw.width <= 1 || raw.height <= 1) continue;

      const kind: SpotlightRect['kind'] =
        id === 'remote-estop' ? 'estop' : 'toggle';
      const box = clampRectToViewport(id, raw, 4, 10, kind, vw, vh);
      if (box) nextRects.push(box);
    }

    setRects(resolveNonOverlappingRects(nextRects, vw, vh));
  }, [tour.active, step, panelOpen]);

  // Measure rects synchronously on step/panel change + double rAF + 90ms safety tick + ResizeObserver
  useLayoutEffect(() => {
    if (!tour.active || !step) return;

    measureRects();

    let raf1 = 0;
    let raf2 = 0;
    raf1 = window.requestAnimationFrame(() => {
      measureRects();
      raf2 = window.requestAnimationFrame(() => {
        measureRects();
      });
    });
    const safetyTimer = window.setTimeout(measureRects, 90);

    const observer =
      typeof ResizeObserver !== 'undefined'
        ? new ResizeObserver(() => measureRects())
        : null;

    if (observer) {
      const idsToWatch = new Set<string>([
        ...step.anchors,
        ...ALWAYS_UNBLURRED_ANCHORS,
        ...(step.panelAnchor ? [step.panelAnchor] : []),
      ]);
      for (const id of idsToWatch) {
        const el = queryAnchorElement(id);
        if (el) observer.observe(el);
      }
      const headerEl = document.querySelector('header');
      if (headerEl) observer.observe(headerEl);
      const missionSection = queryAnchorElement('mission-controls')?.closest('section');
      if (missionSection) observer.observe(missionSection);
      if (document.body) observer.observe(document.body);
    }

    const onViewportChange = () => measureRects();
    window.addEventListener('resize', onViewportChange);
    window.addEventListener('scroll', onViewportChange, { passive: true });

    return () => {
      window.cancelAnimationFrame(raf1);
      window.cancelAnimationFrame(raf2);
      window.clearTimeout(safetyTimer);
      observer?.disconnect();
      window.removeEventListener('resize', onViewportChange);
      window.removeEventListener('scroll', onViewportChange);
    };
  }, [tour.active, step, panelOpen, measureRects]);

  // Deterministic 500ms cubic ease-in-out click-triggered scroll (ONLY on step transitions)
  useEffect(() => {
    if (scrollRafRef.current !== null) {
      window.cancelAnimationFrame(scrollRafRef.current);
      scrollRafRef.current = null;
    }

    if (!tour.active || !step || step.autoOpenPanel !== 'none') {
      return;
    }

    const primaryId = step.scrollTargetAnchor ?? step.anchors[0];
    if (!primaryId) return;
    const el = queryAnchorElement(primaryId);
    if (!el) return;

    const rect = el.getBoundingClientRect();
    if (rect.width <= 1 && rect.height <= 1) return;

    const headerH =
      document.querySelector('header')?.getBoundingClientRect().height ?? 0;

    const isInStickyHeader = Boolean(el.closest('header'));
    if (!isInStickyHeader) {
      // Hold-If-Visible: do not scroll if non-header element already fits cleanly below sticky header
      if (rect.top >= headerH + 8 && rect.bottom <= window.innerHeight - 12) {
        return;
      }
    }

    const maxScrollY = Math.max(
      0,
      document.documentElement.scrollHeight - window.innerHeight
    );
    const desiredY = isInStickyHeader
      ? 0
      : Math.max(
          0,
          Math.min(maxScrollY, window.scrollY + rect.top - headerH - 20)
        );

    const startY = window.scrollY;
    const delta = desiredY - startY;
    if (Math.abs(delta) < 4) {
      return;
    }

    const startTime = performance.now();
    const tick = (now: number) => {
      const progress = Math.min(1, (now - startTime) / TOUR_SCROLL_DURATION_MS);
      window.scrollTo(0, startY + delta * easeInOutCubic(progress));
      measureRects();
      if (progress < 1) {
        scrollRafRef.current = window.requestAnimationFrame(tick);
      } else {
        scrollRafRef.current = null;
        measureRects();
      }
    };

    scrollRafRef.current = window.requestAnimationFrame(tick);

    return () => {
      if (scrollRafRef.current !== null) {
        window.cancelAnimationFrame(scrollRafRef.current);
        scrollRafRef.current = null;
      }
    };
  }, [tour.active, tour.trackId, tour.stepIndex, step, measureRects]);

  // Background screen-hold lock & keyboard navigation (restores 100% on stopTour / unmount)
  useEffect(() => {
    if (!tour.active) return;

    const onWheel = (e: WheelEvent) => {
      if (!isInsideAllowedScroller(e.target)) {
        e.preventDefault();
      }
    };

    const onTouchMove = (e: TouchEvent) => {
      if (!isInsideAllowedScroller(e.target)) {
        e.preventDefault();
      }
    };

    const onKeyDown = (e: KeyboardEvent) => {
      // Never block global REMOTE E-STOP shortcut
      if (e.altKey && e.shiftKey && e.code === 'KeyX') {
        return;
      }
      // Never hijack typing inside validator/config inputs or selects
      if (isEditableTarget(e.target)) {
        return;
      }
      if (e.key === 'Escape') {
        e.preventDefault();
        actionsRef.current.stopTour();
        return;
      }
      if (e.key === 'ArrowRight') {
        e.preventDefault();
        actionsRef.current.handleNext();
        return;
      }
      if (e.key === 'ArrowLeft') {
        e.preventDefault();
        actionsRef.current.handlePrev();
        return;
      }
      if (
        [' ', 'PageUp', 'PageDown', 'Home', 'End', 'ArrowUp', 'ArrowDown'].includes(
          e.key
        ) &&
        !isInsideAllowedScroller(e.target)
      ) {
        e.preventDefault();
      }
    };

    window.addEventListener('wheel', onWheel, { passive: false });
    window.addEventListener('touchmove', onTouchMove, { passive: false });
    window.addEventListener('keydown', onKeyDown);

    return () => {
      window.removeEventListener('wheel', onWheel);
      window.removeEventListener('touchmove', onTouchMove);
      window.removeEventListener('keydown', onKeyDown);
    };
  }, [tour.active]);

  // Observe floating card size changes so multi-line cards never drift onto target cutouts
  useEffect(() => {
    const el = cardRef.current;
    if (!tour.active || !el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(() => setCardSizeTick((t) => t + 1));
    ro.observe(el);
    return () => ro.disconnect();
  }, [tour.active, step?.id]);

  // Auto-position floating card relative to step target rects whenever card size or target rects update
  useLayoutEffect(() => {
    if (!tour.active || !step || step.cardPlacement !== 'auto') return;
    const cardEl = cardRef.current;
    const cw = cardEl?.offsetWidth ?? 380;
    const ch = cardEl?.offsetHeight ?? 280;

    const anchorBoxes = rects.filter(
      (r) =>
        r.kind === 'target' ||
        (r.kind === 'estop' && step.anchors.includes('remote-estop')) ||
        (r.kind === 'toggle' && step.anchors.includes('tour-toggle'))
    );
    const nextPos = computeFloatingCardPosition(
      anchorBoxes,
      cw,
      ch,
      viewport.w,
      viewport.h,
      viewport.headerH
    );
    setFloatingPos((prev) =>
      prev.left === nextPos.left &&
      prev.top === nextPos.top &&
      prev.maxHeight === nextPos.maxHeight
        ? prev
        : nextPos
    );
  }, [tour.active, step, rects, viewport, quickJumpOpen, cardSizeTick]);

  if (!tour.active || !step) return null;

  const clipPathValue = buildEvenOddClipPath(viewport.w, viewport.h, rects);
  const progressPct =
    steps.length > 0 ? Math.round(((tour.stepIndex + 1) / steps.length) * 100) : 0;
  const isLastStep = nextValidIdx === null;

  const renderQuickJumpMenu = (anchorSide: 'down' | 'up') => {
    if (!quickJumpOpen) return null;
    return (
      <div
        data-tour="tour-quickjump-menu"
        className={`absolute left-0 z-10 w-[330px] max-w-[calc(100vw-32px)] max-h-[min(320px,46vh)] overflow-y-auto rounded-xl border border-[#D6E6F7] bg-white p-2 shadow-2xl ${
          anchorSide === 'up' ? 'bottom-full mb-2' : 'top-full mt-2'
        }`}
      >
        <div className="mb-1.5 flex items-center justify-between border-b border-[#E8F1FB] px-2 pb-1.5">
          <span className="text-[10px] font-extrabold uppercase tracking-wider text-[#475569]">
            Quick-Jump Walkthrough Gate
          </span>
          <span className="font-mono tabular-nums text-[10px] font-bold text-[#0284C7]">
            {tour.stepIndex + 1} / {steps.length}
          </span>
        </div>
        <div className="space-y-2">
          {PHASE_ORDER.map((phase) => {
            const phaseSteps = steps
              .map((s, idx) => ({ s, idx }))
              .filter((item) => item.s.phase === phase);
            if (phaseSteps.length === 0) return null;
            return (
              <div key={phase}>
                <div className="px-2 py-0.5 text-[10px] font-bold uppercase tracking-wider text-[#0284C7]">
                  {phase}
                </div>
                <div className="space-y-0.5">
                  {phaseSteps.map(({ s, idx }) => {
                    const isCurrent = idx === tour.stepIndex;
                    const isVisited = idx < tour.stepIndex;
                    const mountable = isStepMountable(s);
                    return (
                      <button
                        key={s.id}
                        type="button"
                        disabled={!mountable}
                        onClick={() => {
                          setQuickJumpOpen(false);
                          jumpToTourStep(idx);
                        }}
                        className={`flex w-full items-center gap-2 rounded-lg px-2 py-1.5 text-left text-xs transition ${
                          isCurrent
                            ? 'bg-sky-50 font-bold text-[#0284C7] ring-1 ring-sky-200'
                            : mountable
                              ? 'text-[#0F172A] hover:bg-[#F1F6FC]'
                              : 'cursor-not-allowed text-slate-400 opacity-60'
                        }`}
                      >
                        <span
                          className={`flex h-4 w-4 shrink-0 items-center justify-center rounded-full font-mono tabular-nums text-[9px] font-bold ${
                            isCurrent
                              ? 'bg-[#0284C7] text-white'
                              : isVisited
                                ? 'bg-emerald-500 text-white'
                                : 'bg-[#F1F6FC] text-[#475569]'
                          }`}
                        >
                          {isVisited ? <Check className="h-2.5 w-2.5" /> : idx + 1}
                        </span>
                        <span className="truncate flex-1">{s.title}</span>
                        {!mountable && (
                          <span className="rounded bg-slate-100 px-1 py-0.5 font-mono text-[9px] text-slate-500">
                            xl+
                          </span>
                        )}
                      </button>
                    );
                  })}
                </div>
              </div>
            );
          })}
        </div>
      </div>
    );
  };

  return (
    <div
      className="pointer-events-none fixed inset-0 z-[45]"
      role="region"
      aria-label="Interactive GCS Walkthrough"
    >
      {/* 1. Single Multi-Cutout evenodd Frosted Blur Backdrop */}
      <div
        className="pointer-events-auto fixed inset-0 z-[45] bg-slate-900/[0.28] backdrop-blur-md transition-[clip-path] duration-150"
        style={{ clipPath: clipPathValue }}
      />

      {/* 2. Crisp Focus Rings & Passive Click-Shields (NEVER over remote-estop or tour-toggle) */}
      {rects.map((rect) => {
        const ringClass =
          rect.kind === 'estop'
            ? 'border-2 border-[#E11D48]/80 shadow-[0_0_0_3px_rgba(225,29,72,0.16)]'
            : rect.kind === 'toggle'
              ? 'border-2 border-[#0284C7]/70'
              : 'border-2 border-[#0284C7] shadow-[0_0_0_4px_rgba(2,132,199,0.18)]';

        const showShield =
          !panelOpen &&
          !step.interactive &&
          rect.kind === 'target' &&
          rect.id !== 'remote-estop' &&
          rect.id !== 'tour-toggle';

        return (
          <React.Fragment key={rect.id}>
            <div
              className={`pointer-events-none fixed z-[45] transition-all duration-150 ${ringClass}`}
              style={{
                left: rect.x,
                top: rect.y,
                width: rect.w,
                height: rect.h,
                borderRadius: rect.radius,
              }}
            />
            {showShield && (
              <div
                aria-hidden="true"
                className="pointer-events-auto fixed z-[45] cursor-default bg-transparent"
                style={{
                  left: rect.x,
                  top: rect.y,
                  width: rect.w,
                  height: rect.h,
                  borderRadius: rect.radius,
                }}
              />
            )}
          </React.Fragment>
        );
      })}

      {/* 3A. Step 4 Compact Collapsible Bottom Bar */}
      {step.cardPlacement === 'bottom-bar' && (
        <div
          ref={cardRef}
          className="pointer-events-auto fixed bottom-3 left-1/2 z-[46] w-[min(820px,calc(100vw-24px))] -translate-x-1/2 rounded-2xl border-2 border-[#0284C7] bg-white/[0.98] px-4 py-2.5 shadow-2xl"
        >
          {barExpanded && (
            <div className="mb-2.5 max-h-[38vh] overflow-y-auto rounded-xl border border-[#D6E6F7] bg-[#F4F9FF] p-2.5">
              <p className="text-xs leading-relaxed text-[#334155]">
                {step.summary}
              </p>
              <ul className="mt-1.5 space-y-1">
                {step.highlights.map((h) => (
                  <li
                    key={h}
                    className="flex items-start gap-2 text-[11px] text-[#334155]"
                  >
                    <span className="mt-1.5 h-1.5 w-1.5 shrink-0 rounded-full bg-[#0284C7]" />
                    <span>{h}</span>
                  </li>
                ))}
              </ul>
            </div>
          )}

          <div className="flex flex-wrap items-center justify-between gap-2">
            <div className="relative flex min-w-0 flex-1 items-center gap-2">
              <button
                type="button"
                onClick={() => setQuickJumpOpen((v) => !v)}
                className="inline-flex shrink-0 items-center gap-1 rounded-lg border border-sky-200 bg-sky-50 px-2 py-1 font-mono tabular-nums text-[11px] font-bold text-[#0284C7] hover:bg-sky-100 transition"
              >
                <span>
                  Step {tour.stepIndex + 1}/{steps.length}
                </span>
                <ChevronDown className="h-3 w-3" />
              </button>
              {renderQuickJumpMenu('up')}

              <div className="min-w-0">
                <div className="flex items-center gap-1.5">
                  <span className="rounded bg-[#F1F6FC] px-1.5 py-0.5 text-[10px] font-bold text-[#475569]">
                    {step.phase}
                  </span>
                  <h3 className="truncate text-xs font-extrabold text-[#0F172A]">
                    {step.title}
                  </h3>
                </div>
                {!barExpanded && (
                  <p className="truncate text-[11px] text-[#475569]">
                    {step.summary}
                  </p>
                )}
              </div>
            </div>

            <div className="flex flex-wrap items-center gap-1.5">
              {!preFlightOpen && (
                <button
                  type="button"
                  onClick={() => setPreFlightOpen(true)}
                  className="inline-flex items-center gap-1 rounded-lg border border-sky-300 bg-sky-50 px-2.5 py-1 text-[11px] font-bold text-[#0284C7] hover:bg-sky-100 transition"
                >
                  <RotateCcw className="h-3 w-3" />
                  Re-open Validator
                </button>
              )}

              <button
                type="button"
                onClick={() => setBarExpanded((v) => !v)}
                className="inline-flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2 py-1 text-[11px] font-semibold text-[#475569] hover:bg-[#F1F6FC] hover:text-[#0F172A] transition"
              >
                <span>Details</span>
                {barExpanded ? (
                  <ChevronDown className="h-3 w-3" />
                ) : (
                  <ChevronUp className="h-3 w-3" />
                )}
              </button>

              {panelOpen && (
                <button
                  type="button"
                  onClick={() => void executeCommand('estop')}
                  title="Immediate Emergency Disarm across all drones (Alt+Shift+X)"
                  className="inline-flex items-center gap-1 rounded-lg bg-[#E11D48] px-2.5 py-1 text-[11px] font-extrabold text-white shadow-sm hover:bg-rose-700 transition"
                >
                  <OctagonAlert className="h-3.5 w-3.5" />
                  <span>E-STOP</span>
                </button>
              )}

              <button
                type="button"
                disabled={prevValidIdx === null}
                onClick={handlePrev}
                className="inline-flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1 text-[11px] font-semibold text-[#0F172A] hover:bg-[#F1F6FC] disabled:cursor-not-allowed disabled:opacity-45 transition"
              >
                <ArrowLeft className="h-3 w-3" />
                Back
              </button>

              <button
                type="button"
                onClick={handleNext}
                className="inline-flex items-center gap-1 rounded-lg bg-[#0284C7] px-3 py-1 text-[11px] font-bold text-white shadow-sm hover:bg-[#0369A1] transition"
              >
                <span>Close &amp; Next</span>
                <ArrowRight className="h-3 w-3" />
              </button>

              <button
                type="button"
                onClick={stopTour}
                className="inline-flex items-center gap-1 rounded-lg border border-amber-400 bg-amber-500 px-2.5 py-1 text-[11px] font-bold text-white shadow-sm hover:bg-amber-600 transition"
              >
                <XCircle className="h-3.5 w-3.5" />
                Stop Tour
              </button>
            </div>
          </div>
        </div>
      )}

      {/* 3B. Step 12 Left-Docked Single Card */}
      {step.cardPlacement === 'left-dock' && (() => {
        const drawerRect = panelOpen
          ? rects.find((r) => r.id === step.panelAnchor)
          : undefined;
        const maxLeftDockWidth = drawerRect
          ? Math.max(260, Math.min(392, drawerRect.x - 28))
          : 392;
        return (
        <div
          ref={cardRef}
          style={{ width: `${maxLeftDockWidth}px` }}
          className="pointer-events-auto fixed left-4 top-1/2 z-[46] max-w-[calc(100vw-32px)] -translate-y-1/2 rounded-2xl border-2 border-[#0284C7] bg-white shadow-2xl"
        >
          <div className="flex items-center justify-between gap-2 border-b border-[#D6E6F7] bg-[#F8FBFF] px-4 py-2.5 rounded-t-2xl">
            <div className="relative flex items-center gap-1.5">
              <span className="rounded-md border border-sky-200 bg-sky-50 px-2 py-0.5 text-[10px] font-bold text-[#0284C7]">
                {step.phase}
              </span>
              <button
                type="button"
                onClick={() => setQuickJumpOpen((v) => !v)}
                className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-white px-2 py-0.5 font-mono tabular-nums text-[11px] font-bold text-[#0F172A] hover:bg-[#F1F6FC] transition"
              >
                <span>
                  Step {tour.stepIndex + 1} / {steps.length}
                </span>
                <ChevronDown className="h-3 w-3 text-[#475569]" />
              </button>
              {renderQuickJumpMenu('down')}
            </div>

            <div className="flex items-center gap-1.5">
              {panelOpen && (
                <button
                  type="button"
                  onClick={() => void executeCommand('estop')}
                  title="Immediate Emergency Disarm across all drones (Alt+Shift+X)"
                  className="inline-flex items-center gap-1 rounded-lg bg-[#E11D48] px-2 py-1 text-[10px] font-extrabold text-white shadow-sm hover:bg-rose-700 transition"
                >
                  <OctagonAlert className="h-3 w-3" />
                  <span>E-STOP</span>
                </button>
              )}
              <button
                type="button"
                onClick={stopTour}
                title="Stop Walkthrough (Esc)"
                className="rounded-lg p-1 text-[#475569] hover:bg-[#E8F1FB] hover:text-[#0F172A] transition"
              >
                <X className="h-4 w-4" />
              </button>
            </div>
          </div>

          <div className="max-h-[calc(100vh-220px)] overflow-y-auto p-4">
            <h3 className="text-sm font-extrabold text-[#0F172A]">
              {step.title}
            </h3>
            <p className="mt-1.5 text-xs leading-relaxed text-[#334155]">
              {step.summary}
            </p>
            <ul className="mt-2.5 space-y-1.5">
              {step.highlights.map((h) => (
                <li
                  key={h}
                  className="flex items-start gap-2 text-[11px] leading-snug text-[#334155]"
                >
                  <span className="mt-1.5 h-1.5 w-1.5 shrink-0 rounded-full bg-[#0284C7]" />
                  <span>{h}</span>
                </li>
              ))}
            </ul>

            {!configDrawerOpen && (
              <button
                type="button"
                onClick={() => setConfigDrawerOpen(true)}
                className="mt-3 inline-flex w-full items-center justify-center gap-1.5 rounded-lg border border-sky-300 bg-sky-50 px-3 py-1.5 text-xs font-bold text-[#0284C7] hover:bg-sky-100 transition"
              >
                <RotateCcw className="h-3.5 w-3.5" />
                Re-open Config
              </button>
            )}
          </div>

          <div className="border-t border-[#E8F1FB] px-4 py-2">
            <div className="h-1.5 w-full overflow-hidden rounded-full bg-[#F1F6FC]">
              <div
                className="h-full rounded-full bg-[#0284C7] transition-all duration-200"
                style={{ width: `${progressPct}%` }}
              />
            </div>
          </div>

          <div className="flex items-center justify-between gap-2 border-t border-[#D6E6F7] bg-[#F8FBFF] px-4 py-2.5 rounded-b-2xl">
            <button
              type="button"
              disabled={prevValidIdx === null}
              onClick={handlePrev}
              className="inline-flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 text-xs font-semibold text-[#0F172A] hover:bg-[#F1F6FC] disabled:cursor-not-allowed disabled:opacity-45 transition"
            >
              <ArrowLeft className="h-3.5 w-3.5" />
              Back
            </button>

            <button
              type="button"
              onClick={stopTour}
              className="inline-flex items-center gap-1 rounded-lg border border-amber-400 bg-amber-500 px-2.5 py-1.5 text-[11px] font-bold text-white shadow-sm hover:bg-amber-600 transition"
            >
              <XCircle className="h-3.5 w-3.5" />
              Stop Tour
            </button>

            <button
              type="button"
              onClick={handleNext}
              className="inline-flex items-center gap-1 rounded-lg bg-[#0284C7] px-3 py-1.5 text-xs font-bold text-white shadow-sm hover:bg-[#0369A1] transition"
            >
              <span>Close &amp; Next</span>
              <ArrowRight className="h-3.5 w-3.5" />
            </button>
          </div>
        </div>
        );
      })()}

      {/* 3C. Standard Auto-Placed Floating Card */}
      {step.cardPlacement === 'auto' && (
        <div
          ref={cardRef}
          style={{
            left: floatingPos.left,
            top: floatingPos.top,
            ...(floatingPos.maxHeight
              ? { maxHeight: floatingPos.maxHeight }
              : {}),
          }}
          className="pointer-events-auto fixed z-[46] flex w-[380px] max-w-[calc(100vw-24px)] flex-col rounded-2xl border-2 border-[#0284C7] bg-white shadow-2xl transition-[left,top] duration-150"
        >
          {/* Card Header */}
          <div className="flex items-center justify-between gap-2 rounded-t-2xl border-b border-[#D6E6F7] bg-[#F8FBFF] px-4 py-2.5">
            <div className="relative flex items-center gap-1.5">
              <span className="inline-flex items-center gap-1 rounded-md border border-sky-200 bg-sky-50 px-2 py-0.5 text-[10px] font-bold text-[#0284C7]">
                <Compass className="h-3 w-3" />
                {step.phase}
              </span>
              <button
                type="button"
                onClick={() => setQuickJumpOpen((v) => !v)}
                className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-white px-2 py-0.5 font-mono tabular-nums text-[11px] font-bold text-[#0F172A] hover:bg-[#F1F6FC] transition"
              >
                <span>
                  Step {tour.stepIndex + 1} / {steps.length}
                </span>
                <ChevronDown className="h-3 w-3 text-[#475569]" />
              </button>
              {renderQuickJumpMenu(
                floatingPos.top > viewport.h * 0.45 ? 'up' : 'down'
              )}
            </div>

            <button
              type="button"
              onClick={stopTour}
              title="Stop Tour (Esc)"
              className="rounded-lg p-1 text-[#475569] hover:bg-[#E8F1FB] hover:text-[#0F172A] transition"
            >
              <X className="h-4 w-4" />
            </button>
          </div>

          {/* Card Body */}
          <div
            className={`min-h-0 flex-1 overflow-y-auto p-4 ${
              floatingPos.maxHeight ? '' : 'max-h-[calc(100vh-220px)]'
            }`}
          >
            <h3 className="text-sm font-extrabold text-[#0F172A]">
              {step.title}
            </h3>
            <p className="mt-1.5 text-xs leading-relaxed text-[#334155]">
              {step.summary}
            </p>
            <ul className="mt-2.5 space-y-1.5">
              {step.highlights.map((h) => (
                <li
                  key={h}
                  className="flex items-start gap-2 text-[11px] leading-snug text-[#334155]"
                >
                  <span className="mt-1.5 h-1.5 w-1.5 shrink-0 rounded-full bg-[#0284C7]" />
                  <span>{h}</span>
                </li>
              ))}
            </ul>
          </div>

          {/* Progress Bar + Clickable Mini Step Dots */}
          <div className="border-t border-[#E8F1FB] px-4 py-2">
            <div className="h-1.5 w-full overflow-hidden rounded-full bg-[#F1F6FC]">
              <div
                className="h-full rounded-full bg-[#0284C7] transition-all duration-200"
                style={{ width: `${progressPct}%` }}
              />
            </div>
            <div className="mt-2 flex items-center justify-between gap-1">
              {steps.map((s, idx) => {
                const isActive = idx === tour.stepIndex;
                const isVisited = idx < tour.stepIndex;
                const mountable = isStepMountable(s);
                return (
                  <button
                    key={s.id}
                    type="button"
                    disabled={!mountable}
                    title={`Step ${idx + 1}: ${s.title}${mountable ? '' : ' (requires xl viewport)'}`}
                    onClick={() => jumpToTourStep(idx)}
                    className={`h-2 flex-1 rounded-full transition ${
                      isActive
                        ? 'bg-[#0284C7] ring-2 ring-sky-200'
                        : isVisited
                          ? 'bg-[#059669] hover:bg-emerald-700'
                          : mountable
                            ? 'bg-slate-200 hover:bg-slate-300'
                            : 'cursor-not-allowed bg-slate-100 opacity-50'
                    }`}
                  />
                );
              })}
            </div>
          </div>

          {/* Card Footer */}
          <div className="flex items-center justify-between gap-2 rounded-b-2xl border-t border-[#D6E6F7] bg-[#F8FBFF] px-4 py-2.5">
            <button
              type="button"
              disabled={prevValidIdx === null}
              onClick={handlePrev}
              className="inline-flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 text-xs font-semibold text-[#0F172A] hover:bg-[#F1F6FC] disabled:cursor-not-allowed disabled:opacity-45 transition"
            >
              <ArrowLeft className="h-3.5 w-3.5" />
              Back
            </button>

            <span className="font-mono tabular-nums text-[10px] font-medium text-[#475569]">
              ← / → · Esc
            </span>

            {isLastStep ? (
              <button
                type="button"
                onClick={stopTour}
                className="inline-flex items-center gap-1 rounded-lg bg-[#059669] px-3 py-1.5 text-xs font-bold text-white shadow-sm hover:bg-emerald-700 transition"
              >
                <Sparkles className="h-3.5 w-3.5" />
                Finish Tour
              </button>
            ) : (
              <button
                type="button"
                onClick={handleNext}
                className="inline-flex items-center gap-1 rounded-lg bg-[#0284C7] px-3 py-1.5 text-xs font-bold text-white shadow-sm hover:bg-[#0369A1] transition"
              >
                <span>Next</span>
                <ArrowRight className="h-3.5 w-3.5" />
              </button>
            )}
          </div>
        </div>
      )}
    </div>
  );
};
