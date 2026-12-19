import { useCallback, useState } from 'react';

import { summarizeCommandResult } from './fleetUi';


// One in-flight regular fleet command at a time, plus an independent urgent lane (E-STOP)
// so emergency stops are NEVER blocked by a slow regular dispatch request.
export default function useFleetCommand(onDone = null) {
  const [busyKey, setBusyKey] = useState('');
  const [urgentBusyKey, setUrgentBusyKey] = useState('');
  const [feedback, setFeedback] = useState(null);

  const run = useCallback(async (key, fn) => {
    setBusyKey(key);
    try {
      setFeedback(summarizeCommandResult(await fn()));
      if (onDone) await onDone();
    } catch (err) {
      setFeedback({ level: 'danger', text: err?.message || 'Gửi lệnh thất bại.' });
    } finally {
      setBusyKey('');
    }
  }, [onDone]);

  const runUrgent = useCallback(async (key, fn) => {
    setUrgentBusyKey(key);
    try {
      setFeedback(summarizeCommandResult(await fn()));
      if (onDone) await onDone();
    } catch (err) {
      setFeedback({ level: 'danger', text: err?.message || 'Gửi lệnh dừng khẩn thất bại.' });
    } finally {
      setUrgentBusyKey('');
    }
  }, [onDone]);

  return { busyKey, urgentBusyKey, feedback, setFeedback, run, runUrgent };
}
