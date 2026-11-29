import Head from 'next/head';
import CarControlPanel from '@/components/control/CarControlPanel';
import { useCommand } from '@/context/CommandContext';
import { COMMAND } from '@/control_definitions';

export default function RobotForgeController() {
  const { status, sendCommand, speedPct } = useCommand();
  const connected = status === 'connected';

  return (
    <main className="cyber-theme min-h-screen px-5 py-8">
      <Head><title>RobotForge Omega1 · Robot Controller</title></Head>
      <div className="mx-auto max-w-2xl space-y-4">
        <h1 className="text-2xl font-semibold">RobotForge Omega1 Controller</h1>
        <p role="status">
          {connected ? 'Connected to the local simulation backend' :
            'Waiting for the RobotForge bridge. Run robotforge-omega-controller.'}
        </p>
        <p>Use the drive pad or WASD. Watch the rover in Gazebo.</p>
        <CarControlPanel />
        <div className="flex flex-wrap items-center gap-3" aria-label="Drive speed">
          <output aria-live="polite">Speed {speedPct}%</output>
          <button type="button" disabled={!connected} onClick={() => sendCommand(COMMAND.DECREASE_SPEED)}
            className="rounded bg-slate-700 px-3 py-2 text-white disabled:opacity-50">
            Decrease speed
          </button>
          <button type="button" disabled={!connected} onClick={() => sendCommand(COMMAND.INCREASE_SPEED)}
            className="rounded bg-slate-700 px-3 py-2 text-white disabled:opacity-50">
            Increase speed
          </button>
        </div>
        <button type="button" disabled={!connected} onClick={() => sendCommand(COMMAND.STOP)}
          className="rounded bg-red-700 px-4 py-2 text-white disabled:opacity-50">
          Stop
        </button>
      </div>
    </main>
  );
}
