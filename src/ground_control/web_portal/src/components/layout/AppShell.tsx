import React, { useEffect } from 'react';
import { CameraPanel } from '../camera/CameraPanel';
import { AllTopicsInspectorDrawer } from '../drawers/AllTopicsInspectorDrawer';
import { ConfigMapperDrawer } from '../drawers/ConfigMapperDrawer';
import { PidTunerDrawer } from '../drawers/PidTunerDrawer';
import { PostFlightSummaryModal } from '../drawers/PostFlightSummaryModal';
import { DroneFleetSection } from '../fleet/DroneFleetSection';
import { ContinuousTelemetryGraphModal } from '../preflight/ContinuousTelemetryGraphModal';
import { PreFlightOverrideModal } from '../preflight/PreFlightOverrideModal';
import { PreFlightValidatorModal } from '../preflight/PreFlightValidatorModal';
import { ArmedDroneGuardModal } from '../safety/ArmedDroneGuardModal';
import { EventConsole } from '../safety/EventConsole';
import { SwarmHealthPanel } from '../safety/SwarmHealthPanel';
import { OnboardingTour } from '../tour/OnboardingTour';
import { VizStage } from '../visualization/VizStage';
import { MissionControlStrip } from './MissionControlStrip';
import { EStopAndSafetyBanners, TopCommandBar } from './TopCommandBar';
import { TransitionOverlay } from './TransitionOverlay';
import { useSwarmStore } from '../../store/swarmStore';

export const AppShell: React.FC = () => {
  const initializeRuntime = useSwarmStore((s) => s.initializeRuntime);

  useEffect(() => {
    const cleanup = initializeRuntime();
    return cleanup;
  }, [initializeRuntime]);

  return (
    <div className="min-h-screen w-full text-[#0F172A]">
      <TopCommandBar />
      <EStopAndSafetyBanners />
      <MissionControlStrip />

      {/* Main Two-Column Operations Workspace (~62% Viz Stage | ~38% Operations) */}
      <main className="mx-auto grid max-w-[1920px] grid-cols-1 gap-3 px-3.5 pt-2.5 lg:grid-cols-12">
        <div className="lg:col-span-7 xl:col-span-8">
          <VizStage />
        </div>

        <div className="flex flex-col gap-2.5 lg:col-span-5 xl:col-span-4">
          <CameraPanel />
          <SwarmHealthPanel />
          <EventConsole />
        </div>
      </main>

      {/* Bottom Scalable Drone Fleet Section */}
      <DroneFleetSection />

      {/* Interactive Modals, Safety Interlocks & Transition Overlay */}
      <PreFlightValidatorModal />
      <ContinuousTelemetryGraphModal />
      <PreFlightOverrideModal />
      <ConfigMapperDrawer />
      <PidTunerDrawer />
      <AllTopicsInspectorDrawer />
      <PostFlightSummaryModal />
      <OnboardingTour />
      <ArmedDroneGuardModal />
      <TransitionOverlay />
    </div>
  );
};
